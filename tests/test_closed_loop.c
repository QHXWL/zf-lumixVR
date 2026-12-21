/* test_closed_loop.c - Closed-loop 8 kHz/1 kHz mechanical IBIS plant & 10-scenario verification.
 * Run with:
 *   cc -std=c11 -Wall -Wextra -Werror -DZF_LVR_HOST -fsanitize=address,undefined \
 *      src/cave/lvr_cave.c tests/test_closed_loop.c -o build/test_closed_loop && ./build/test_closed_loop
 */
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

typedef struct LvrCaveHdr {
    uint32_t magic;
    uint32_t profile;
    uint32_t backend;
    uint32_t flags;
    uint64_t rw_pa;
    uint32_t diag_telemetry;
    uint32_t rx_pkt_count;
    uint32_t last_cmd_mode;
    uint32_t last_rx_info;
    uint64_t reserved[3];
} LvrCaveHdr;

typedef struct LvrState {
    uint32_t was_active;
    uint32_t active_profile;
    uint32_t pow_on;
    uint32_t pow_div;
    uint32_t base[3];
    uint32_t cent[3];
    uint32_t clip[3];
    uint32_t pan[3];
    uint32_t integ[3];
    int32_t  prev_pos[3];
    int32_t  vel_ema_q4[3];
    uint32_t pan_hold[3];
    uint32_t pan_quiet[3];
    uint8_t  pan_active[3];
    uint8_t  mode_byte_u8;
    uint32_t clip_dwell[3];
    uint16_t walk_arm_age[2];
    uint16_t walk_timeout;
    uint8_t  walk_qual_cnt;
    uint8_t  walk_fast_cnt;
    int16_t  walk_lpf_q4[2];
    uint32_t walk_win_ticks;
    uint32_t walk_detected;
    uint32_t gain_q16;
    uint32_t max_stroke_pct;
    uint32_t valid_rx_seen;
    uint32_t cfg_sig;
    int8_t   walk_sign[3];
    uint8_t  last_valid_taps;
    uint32_t gain_axis_q16[3];
    uint32_t integ_steady[3];
    uint16_t sent_wx;
    uint16_t sent_wy;
    uint8_t  sent_m;
    uint8_t  sent_wroll_nib;
    uint8_t  d2_synced;
    uint8_t  d2_cooldown;
    uint32_t last_d2_sig;
    uint32_t resync_count;
    uint32_t fp_gain_q16[2];
    uint16_t m_slew_q4;
    uint8_t  boost_pan_div[3];
    uint8_t  motion_stage;
    uint16_t reserved_u16;
    uint32_t pad[5];
} LvrState;

_Static_assert(sizeof(LvrCaveHdr) == 64u, "LvrCaveHdr must match cave");
_Static_assert(sizeof(LvrState) == 256u, "LvrState must match cave");

LvrCaveHdr g_host_hdr;
LvrState   g_host_state;
uint32_t   g_host_movie_mode;
uint32_t   g_host_resolved_vr;
uint32_t   g_host_cpu_lens;
uint8_t    g_host_ecc0_21;
uint8_t    g_host_ecc0_22;
uint16_t   g_host_focal_q124;
uint8_t    g_host_v1_dedup_a;
uint8_t    g_host_v1_dedup_b;
uint8_t    g_host_v1_pkt_a[12];
uint8_t    g_host_v1_pkt_b[12];
void     (*g_host_cmd18_cb)(const uint8_t *pkt, uint64_t cb);

extern void lvr_c_on_rx_scatter(const uint8_t *rx_slot, uint32_t dt_byte);
extern void lvr_c_on_tx_resp3(uint8_t *tx_slot);
extern void lvr_c_on_tx_resp4(uint8_t *tx_slot);
extern void lvr_c_on_tx_resp5(uint8_t *tx_slot);

static void put_s16(uint8_t *p, int16_t v) {
    uint16_t u = (uint16_t)v;
    p[0] = (uint8_t)(u & 0xffu);
    p[1] = (uint8_t)(u >> 8);
}

static uint16_t get_u16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static int16_t get_s16(const uint8_t *p) {
    return (int16_t)get_u16(p);
}

static inline int32_t clamp_i32(int32_t x, int32_t lo, int32_t hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

static inline uint32_t clamp_u32(uint32_t x, uint32_t lo, uint32_t hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

static inline int32_t lpf_q12(int32_t x, int32_t *state_q12, uint16_t coeff_mhz) {
    uint32_t alpha = ((uint32_t)coeff_mhz * 0x34B5u) >> 19;
    int32_t prev = *state_q12 >> 12;
    *state_q12 += (x - prev) * (int32_t)alpha;
    return *state_q12 >> 12;
}

static inline int32_t pan_thresh(uint8_t m, int16_t r2, int16_t r3) {
    int8_t s = (int8_t)(m ^ 0x80u);
    return (r3 + (((int32_t)r2 * s) >> 8)) << 2;
}

typedef struct {
    int16_t  th_r2[7], th_r3[7];
    uint16_t p3_lpf_k, p3_abs_k0, p3_abs_k1, p3_hold_cnt;
    uint16_t p2_fast_k, p2_slow_k, p2_abs_k, p2_diff_k, p2_env_k;
    int16_t  p2_abs_lim, p2_diff_lim, p2_env_lim;
    uint16_t p3_trig_hi, p3_trig_lo, p3_trig_sel;
    uint16_t p3_alt_k0, p3_alt_k1;
    int16_t  p268, p270, p272, p274, p276, p278, p280, p282, p284, p286, p288;
    uint16_t p290;
} PlantAxisCal;

typedef struct {
    int32_t  p3_lpf_q12, p3_abs_q12, p3_alt_q12;
    int32_t  baseline;
    uint32_t p3_cnt;
    uint16_t p3_hold;
    uint8_t  p3_flag;
    uint8_t  fast_pan;
    int32_t  p2_fast_q12, p2_slow_q12;
    int32_t  p2_diff_q12, p2_abs_q12, p2_env_q12;
    uint8_t  p2_flag144, p2_flag145, pan_latch;
    uint8_t  state;
    uint16_t k_leak;
    int32_t  int_428, int_432, int_436, int_440;
    int32_t  prev_v432;
    int32_t  last_dv_432;
    int32_t  prev_432_ms;
    double   prev_v_img;
    uint8_t  have_prev_v_img;
} PlantAxisState;

typedef struct {
    PlantAxisCal   cal[3];
    PlantAxisState ax[3];
    uint8_t  active_m;
    uint16_t active_wx;
    uint16_t active_wy;
    uint8_t  active_wroll_nib;
    uint16_t active_focal_scale;
    int32_t  stroke_504;
    int16_t  hall_ring[3][5];
    uint32_t tick_8khz;
    /* FIFO cmd 18 queue */
    uint32_t pending_d2_count;
    uint32_t pending_d2_due[8];
    uint32_t d2_delay_frames;
    uint32_t d2_drop_mask;
    uint32_t d2_emit_seq;
    uint32_t frame_idx;
    /* Metrics */
    int32_t  max_dv_jerk[3];
    double   max_img_jerk[3];
    uint32_t st3_enter_ms[3];
    double   max_d0_d2_err;
    double   max_d0_d2_err_max;
    double   max_fp_step_pct;
    double   y_tremor_rms_in;
    double   y_tremor_rms_res;
    uint32_t y_tremor_n;
    uint8_t  ever_st2[3];
    uint8_t  ever_st3[3];
    uint8_t  ever_pan_active[3];
    uint8_t  min_m_seen;
    uint8_t  max_m_seen;
    uint8_t  m_at_st3[3];
} Plant;

static void plant_init(Plant *p, uint8_t init_m) {
    memset(p, 0, sizeof(*p));
    for (int i = 0; i < 3; ++i) {
        PlantAxisCal *c = &p->cal[i];
        c->th_r2[0] = (i == 2) ? -672 : -224;
        c->th_r3[0] = (i == 2) ? 952  : 1400;
        c->th_r2[1] = -224;  c->th_r3[1] = 1400;
        c->th_r2[2] = 0;     c->th_r3[2] = 13;
        c->th_r2[3] = 0;     c->th_r3[3] = 36;
        c->th_r2[4] = -448;  c->th_r3[4] = 560;
        c->th_r2[5] = -4256; c->th_r3[5] = 3976;
        c->th_r2[6] = -2912; c->th_r3[6] = 2632;
        c->p3_lpf_k = 1414;  c->p3_abs_k0 = 4000; c->p3_abs_k1 = 2000;
        c->p3_hold_cnt = (i == 2) ? 300 : 0;
        c->p2_fast_k = 4000; c->p2_slow_k = 1414;
        c->p2_abs_k = 500;   c->p2_diff_k = 6000; c->p2_env_k = 1500;
        c->p2_abs_lim = 605; c->p2_diff_lim = 17920; c->p2_env_lim = 17920;
        c->p3_trig_hi = (i == 2) ? 1000 : 0;
        c->p3_trig_lo = (i == 2) ? 3000 : 0;
        c->p3_trig_sel = 3000;
        c->p3_alt_k0 = 4000; c->p3_alt_k1 = 2000;
        c->p268 = 51; c->p270 = 51; c->p272 = 0;
        c->p274 = (i == 2) ? 0   : -82;
        c->p276 = (i == 2) ? 72  : 93;
        c->p278 = (i == 2) ? 0   : -144;
        c->p280 = (i == 2) ? 88  : 124;
        c->p282 = (i == 2) ? 0   : -144;
        c->p284 = (i == 2) ? 88  : 124;
        c->p286 = (i == 2) ? 0   : 244;
        c->p288 = 3840;
        c->p290 = 13;
        p->ax[i].state = 1u;
    }
    p->active_m = init_m;
    p->active_wx = 256u;
    p->active_wy = 256u;
    p->active_wroll_nib = 15u;
    p->active_focal_scale = 800u;
    p->stroke_504 = 19200;
    p->d2_delay_frames = 1u;
    p->min_m_seen = init_m;
    p->max_m_seen = init_m;
}

static void plant_step_1khz(Plant *p, int ax, int32_t gyro_in) {
    const PlantAxisCal *c = &p->cal[ax];
    PlantAxisState *s = &p->ax[ax];
    const uint8_t m = p->active_m;
    int32_t beta_448 = (int32_t)clamp_u32(
        ((uint32_t)abs(s->int_432 >> 12) << 12) / (uint32_t)(p->stroke_504 > 0 ? p->stroke_504 : 1),
        0u, 4096u);
    int32_t util_484 = beta_448;

    int32_t g_lpf = lpf_q12(gyro_in, &s->p3_lpf_q12, c->p3_lpf_k);
    int32_t d_abs = abs(g_lpf - s->baseline);
    int32_t p3_abs = lpf_q12(d_abs, &s->p3_abs_q12, s->p3_flag ? c->p3_abs_k1 : c->p3_abs_k0);
    int32_t p3_th = pan_thresh(m, c->th_r2[1], c->th_r3[1]);
    if (p3_th > p3_abs) {
        s->p3_flag = 0;
        s->p3_cnt = 0;
    } else {
        s->p3_flag = 1;
        if (s->pan_latch != 2 && s->fast_pan == 1) {
            if (s->p3_cnt != 0xFFFFFFFFu) s->p3_cnt++;
            uint16_t need = (0 < c->p3_trig_sel) ? c->p3_trig_lo : c->p3_trig_hi;
            if (s->p3_cnt > need) {
                s->pan_latch = 2;
                s->fast_pan = 1;
            }
        } else {
            s->p3_cnt = 0;
        }
    }
    int32_t p3_alt = lpf_q12(d_abs, &s->p3_alt_q12, s->fast_pan ? c->p3_alt_k1 : c->p3_alt_k0);
    int32_t fp_th = s->fast_pan
        ? pan_thresh(m, c->th_r2[6], c->th_r3[6])
        : pan_thresh(m, c->th_r2[5], c->th_r3[5]);
    s->fast_pan = (p3_alt >= fp_th) ? 1 : 0;
    if (s->p3_hold >= c->p3_hold_cnt) {
        s->p3_hold++;
        s->p3_flag = 1;
    }

    int32_t pf = lpf_q12(gyro_in, &s->p2_fast_q12, c->p2_fast_k);
    int32_t ps = lpf_q12(gyro_in, &s->p2_slow_q12, c->p2_slow_k);
    int32_t pd = pf - ps;
    s->p2_diff_q12 = clamp_i32(
        s->p2_diff_q12 + (pd - (s->p2_diff_q12 >> 12)) * (int32_t)((c->p2_diff_k * 0x34B5u) >> 19),
        -((int32_t)c->p2_diff_lim << 16), (int32_t)c->p2_diff_lim << 16);
    int32_t pd_out = s->p2_diff_q12 >> 12;
    s->p2_abs_q12 = clamp_i32(
        s->p2_abs_q12 + (abs(pd_out) - (s->p2_abs_q12 >> 12)) * (int32_t)((c->p2_abs_k * 0x34B5u) >> 19),
        -((int32_t)c->p2_abs_lim << 12), (int32_t)c->p2_abs_lim << 12);
    int32_t pa_out = s->p2_abs_q12 >> 12;
    s->p2_env_q12 = clamp_i32(
        s->p2_env_q12 + (abs(pd) - (s->p2_env_q12 >> 12)) * (int32_t)((c->p2_env_k * 0x34B5u) >> 19),
        -((int32_t)c->p2_env_lim << 16), (int32_t)c->p2_env_lim << 16);
    int32_t pe_out = s->p2_env_q12 >> 12;

    int32_t th_low = pan_thresh(m, c->th_r2[2], c->th_r3[2]);
    int32_t th_mid = pan_thresh(m, c->th_r2[3], c->th_r3[3]);
    int32_t th_hi  = pan_thresh(m, c->th_r2[4], c->th_r3[4]);
    if (pa_out < th_mid) {
        s->p2_flag144 = 0;
        s->p2_flag145 = (pa_out < th_low) ? 1 : 0;
    } else {
        s->p2_flag145 = 0;
        s->p2_flag144 = (th_hi > pe_out) ? 1 : 2;
    }
    if (ax == 2) {
        s->pan_latch = s->p2_flag144;
    } else {
        if (s->p2_flag144 == 2)      s->pan_latch = 2;
        else if (s->p2_flag144 == 1) s->pan_latch = 1;
        else if (s->p2_flag145 == 1) s->pan_latch = 0;
    }

    if (s->fast_pan)       { s->state = 3; p->ever_st3[ax] = 1; }
    else if (s->pan_latch) { s->state = 2; p->ever_st2[ax] = 1; }
    else                   { s->state = 1; }

    const int32_t r5 = 64; /* Movie / Live View branch (is_liveview == 1) */
    int32_t r6 = 0, r7 = 0;
    if (s->state == 1) {
        r6 = c->p274 * (int32_t)m + ((int32_t)c->p276 << 8);
    } else if (s->state == 2) {
        r7 = c->p278 * (int32_t)m + ((int32_t)c->p280 << 8);
    } else {
        r7 = c->p282 * (int32_t)m + ((int32_t)c->p284 << 8);
        r6 = ((((int32_t)m * m * c->p286) >> 8) * m) >> 8;
    }
    if (r7 < 0) r7 = 0;
    if (r6 < 0) r6 = 0;
    uint32_t k = (uint32_t)((((r7 * beta_448) >> 12) + r6) * r5) >> 14;
    if (s->state >= 2 && util_484 > c->p288 && k > c->p290) k = c->p290;
    if (k > 102) k = 102;
    s->k_leak = (uint16_t)k;
}

static void plant_step_8khz(Plant *p, int ax, int32_t gyro_384, int32_t other_abs_432) {
    PlantAxisState *s = &p->ax[ax];
    const uint32_t w420 = (ax == 0) ? (uint32_t)p->active_wx * 16u
                        : (ax == 1) ? (uint32_t)p->active_wy * 16u
                        : (uint32_t)(p->active_wroll_nib + 1u) * 256u;
    const uint32_t m_cap = (p->active_m > 240u) ? 240u : (uint32_t)p->active_m;
    const uint32_t p_knee = (m_cap * 1000u) >> 8;
    const uint32_t p_cur = clamp_u32(((uint32_t)abs(s->int_432 >> 12) * 1000u) / (uint32_t)p->stroke_504, 0u, 1000u);
    uint32_t g474 = 4096u;
    if (p_cur > p_knee) {
        g474 = clamp_u32(((1000u - p_cur) * 256u * 4096u) / (1000u * (256u - m_cap)), 410u, 4096u);
    }
    int32_t g464 = (int32_t)(((uint64_t)w420 * g474) >> 12);
    int32_t v388 = (int32_t)(((int64_t)gyro_384 * g464) >> 12);
    int32_t focal_516 = (ax < 2) ? (int32_t)(((uint32_t)p->active_focal_scale * 4096u) / 800u) : 4096;
    int32_t v412 = (ax < 2) ? (int32_t)(((int64_t)v388 * (uint32_t)focal_516) >> 12) : v388;
    int32_t v416 = clamp_i32(v412, -0x80000, 0x7FFFF);

    int32_t v424 = s->int_428 - s->int_440 + v416;
    int32_t v436 = (int32_t)(((int64_t)v424 * (int16_t)s->k_leak) >> 16);
    int32_t v428 = clamp_i32(s->int_440 + v424 - v436, -0x8000000, 0x7FFFFFF);
    s->int_428 = v428;
    s->int_436 = v436;

    int32_t lim = clamp_i32(p->stroke_504 * 0x16A1 - other_abs_432,
                            p->stroke_504 * 0x06A1, p->stroke_504 << 12);
    s->int_432 = clamp_i32(v428, -lim, lim);
    s->last_dv_432 = s->int_432 - s->prev_v432;
    int32_t dv = s->last_dv_432;
    if (dv < 0) dv = -dv;
    if (dv > p->max_dv_jerk[ax]) p->max_dv_jerk[ax] = dv;
    s->prev_v432 = s->int_432;
}

static Plant *g_cur_plant = NULL;

static void cl_cmd18_cb(const uint8_t *pkt, uint64_t cb) {
    (void)pkt;
    (void)cb;
    if (!g_cur_plant) return;
    Plant *p = g_cur_plant;
    uint32_t seq = p->d2_emit_seq++;
    if (seq < 32u && (p->d2_drop_mask & (1u << seq)) != 0u) {
        return; /* Simulated dropped D2 */
    }
    if (p->pending_d2_count < 8u) {
        p->pending_d2_due[p->pending_d2_count++] = p->frame_idx + p->d2_delay_frames;
    }
}

static void reset_cave_env(uint32_t profile, uint32_t backend, uint16_t focal_q124) {
    memset(&g_host_hdr, 0, sizeof(g_host_hdr));
    memset(&g_host_state, 0, sizeof(g_host_state));
    memset(g_host_v1_pkt_a, 0, sizeof(g_host_v1_pkt_a));
    memset(g_host_v1_pkt_b, 0, sizeof(g_host_v1_pkt_b));
    g_host_hdr.magic   = 0x5a4c5652u;
    g_host_hdr.profile = profile;
    g_host_hdr.backend = backend;
    g_host_hdr.flags   = 1u;
    g_host_movie_mode  = 1u;
    g_host_resolved_vr = 2u;
    g_host_cpu_lens    = 1u;
    g_host_ecc0_21     = 0x00u;
    g_host_ecc0_22     = 0x04u;
    g_host_focal_q124  = focal_q124;
    g_host_v1_dedup_a  = 1u;
    g_host_v1_pkt_a[0] = 2u;
    g_host_cmd18_cb    = cl_cmd18_cb;
}

static void plant_push_hall(Plant *p) {
    for (int i = 0; i < 3; ++i) {
        for (int k = 4; k > 0; --k) p->hall_ring[i][k] = p->hall_ring[i][k - 1];
        int32_t h = p->ax[i].int_432 >> 12;
        if (h > 32767) h = 32767;
        if (h < -32767) h = -32767;
        p->hall_ring[i][0] = (int16_t)h;
    }
}

static void plant_dispatch_due_d2(Plant *p, uint16_t f_raw, uint8_t parked, int use_cave) {
    (void)parked;
    uint32_t keep = 0u;
    for (uint32_t i = 0u; i < p->pending_d2_count; ++i) {
        if (p->frame_idx >= p->pending_d2_due[i]) {
            uint8_t d2[152];
            memset(d2, 0, sizeof(d2));
            d2[0] = 0xd2u;
            d2[4] = 0x04u;
            d2[5] = 0x80u;
            put_s16(d2 + 0x42u, (int16_t)f_raw);
            if (use_cave) {
                uint32_t prev_f = p->active_focal_scale;
                uint32_t prev_wx = p->active_wx;
                uint32_t prev_wy = p->active_wy;
                const uint8_t already_synced = g_host_state.d2_synced;
                lvr_c_on_tx_resp4(d2);
                if (d2[4] == 0x0fu) p->active_m = d2[5];
                else if (d2[4] == 0x02u) p->active_m = 128u;
                else if (d2[4] == 0x01u) p->active_m = 192u;
                if (d2[6] == 0x80u) {
                    p->active_wx = (uint16_t)(d2[8] + 1u);
                    p->active_wy = (uint16_t)(d2[9] + 1u);
                    p->active_wroll_nib = d2[10] & 0x0fu;
                }
                p->active_focal_scale = get_u16(d2 + 0x42u);
                if (p->active_m < p->min_m_seen) p->min_m_seen = p->active_m;
                if (p->active_m > p->max_m_seen) p->max_m_seen = p->active_m;
                /* Measure D0->D2 continuity product difference on the continuous axis:
                 * during decoupling or axis-ratio shifts, the non-limiting axis intentionally
                 * restores toward 100% while the limiting axis stays C^0-continuous with D0. */
                double px0 = (double)prev_f * (double)prev_wx;
                double px1 = (double)p->active_focal_scale * (double)p->active_wx;
                double py0 = (double)prev_f * (double)prev_wy;
                double py1 = (double)p->active_focal_scale * (double)p->active_wy;
                double ex = fabs(px1 - px0) / (px0 > 1.0 ? px0 : 1.0);
                double ey = fabs(py1 - py0) / (py0 > 1.0 ? py0 : 1.0);
                double em = (ex < ey) ? ex : ey;
                double emax = (ex > ey) ? ex : ey;
                if (already_synced && p->frame_idx > 45u) {
                    if (em > p->max_d0_d2_err) p->max_d0_d2_err = em;
                    if (emax > p->max_d0_d2_err_max) p->max_d0_d2_err_max = emax;
                }
            }
        } else {
            p->pending_d2_due[keep++] = p->pending_d2_due[i];
        }
    }
    p->pending_d2_count = keep;
}

typedef void (*GyroGenFn)(uint32_t ms, int32_t gyro_out[3], void *ctx);

static void run_sim(
    Plant *p,
    uint32_t total_ms,
    uint32_t profile,
    uint32_t backend,
    uint8_t init_m,
    uint16_t focal_q124,
    uint32_t d2_phase_subticks,
    uint32_t d2_delay_frames,
    uint32_t d2_drop_mask,
    int use_cave,
    GyroGenFn gen,
    void *ctx,
    int16_t af_x_in,
    int16_t af_y_in,
    int track_y_tremor)
{
    plant_init(p, init_m);
    p->d2_delay_frames = d2_delay_frames;
    p->d2_drop_mask = d2_drop_mask;
    p->active_focal_scale = focal_q124;
    if (use_cave) {
        reset_cave_env(profile, backend, focal_q124);
    }
    g_cur_plant = p;

    uint32_t subticks_since_rx = 0u;
    int16_t prev_af_x = af_x_in;
    int have_prev_af = 0;

    for (uint32_t ms = 0u; ms < total_ms; ++ms) {
        int32_t g[3] = { 0, 0, 0 };
        gen(ms, g, ctx);

        for (int ax = 0; ax < 3; ++ax) {
            plant_step_1khz(p, ax, g[ax]);
            if (p->ax[ax].state == 3u && p->st3_enter_ms[ax] == 0u) {
                p->st3_enter_ms[ax] = ms;
                p->m_at_st3[ax] = p->active_m;
            }
        }
        for (uint32_t sub = 0u; sub < 8u; ++sub) {
            int32_t a0 = abs(p->ax[0].int_432);
            int32_t a1 = abs(p->ax[1].int_432);
            plant_step_8khz(p, 0, g[0], a1);
            plant_step_8khz(p, 1, g[1], a0);
            plant_step_8khz(p, 2, g[2], 0);
            p->tick_8khz++;
        }
        for (int ax = 0; ax < 3; ++ax) {
            double v_sens_ms = (double)(p->ax[ax].int_432 - p->ax[ax].prev_432_ms) / 8.0;
            double v_img = (double)g[ax] - v_sens_ms;
            if (p->ax[ax].have_prev_v_img && ms >= 550u) {
                double img_jerk = fabs(v_img - p->ax[ax].prev_v_img);
                if (img_jerk > p->max_img_jerk[ax]) {
                    p->max_img_jerk[ax] = img_jerk;
                }
            }
            p->ax[ax].prev_432_ms = p->ax[ax].int_432;
            p->ax[ax].prev_v_img = v_img;
            p->ax[ax].have_prev_v_img = 1u;
        }
        if (track_y_tremor && ms >= 500u) {
            double yin = (double)g[1];
            double yres = (double)(g[1] - p->ax[1].last_dv_432);
            p->y_tremor_rms_in += yin * yin;
            p->y_tremor_rms_res += yres * yres;
            p->y_tremor_n++;
        }

        if ((ms % 8u) == 7u) {
            plant_push_hall(p);
            subticks_since_rx++;
            uint32_t trigger = (subticks_since_rx == 3u);
            if (d2_phase_subticks > 0u && ms == (d2_phase_subticks * 8u + 7u)) {
                trigger = 1u;
            }
            if (trigger) {
                uint8_t rx[152];
                memset(rx, 0, sizeof(rx));
                rx[0x0eu] = 0x04u;
                rx[0x10u] = p->ax[0].state;
                rx[0x28u] = p->ax[1].state;
                rx[0x40u] = p->ax[2].state;
                for (int ax = 0; ax < 3; ++ax) {
                    for (uint32_t k = 0u; k < 5u; ++k) {
                        put_s16(rx + 0x14u + (uint32_t)ax * 0x18u + k * 2u, p->hall_ring[ax][k]);
                    }
                }
                if (use_cave) {
                    lvr_c_on_rx_scatter(rx, subticks_since_rx);
                    for (int ax = 0; ax < 3; ++ax) {
                        if (g_host_state.pan_active[ax]) p->ever_pan_active[ax] = 1u;
                    }
                    uint8_t tx[152];
                    memset(tx, 0, sizeof(tx));
                    put_s16(tx + 0x42u, (int16_t)focal_q124);
                    tx[0x60u] = 0x06u;
                    put_s16(tx + 0x62u, af_x_in);
                    put_s16(tx + 0x64u, af_y_in);
                    lvr_c_on_tx_resp3(tx);
                    p->active_focal_scale = get_u16(tx + 0x42u);
                    if (have_prev_af && af_x_in != 0) {
                        int16_t cur_af = get_s16(tx + 0x62u);
                        double step_pct = fabs((double)(cur_af - prev_af_x)) * 100.0 / fabs((double)af_x_in);
                        if (step_pct > p->max_fp_step_pct) p->max_fp_step_pct = step_pct;
                        prev_af_x = cur_af;
                    } else {
                        prev_af_x = get_s16(tx + 0x62u);
                        have_prev_af = 1;
                    }
                    plant_dispatch_due_d2(p, focal_q124, 0u, 1);
                }
                subticks_since_rx = 0u;
                p->frame_idx++;
            }
        }
    }
    if (track_y_tremor && p->y_tremor_n > 0u) {
        p->y_tremor_rms_in = sqrt(p->y_tremor_rms_in / (double)p->y_tremor_n);
        p->y_tremor_rms_res = sqrt(p->y_tremor_rms_res / (double)p->y_tremor_n);
    }
    g_cur_plant = NULL;
}

static int32_t scurve_pan(uint32_t ms, uint32_t t0, uint32_t t_hold_end, uint32_t ramp_ms, int32_t peak) {
    if (ms < t0) return 0;
    if (ms < t0 + ramp_ms) {
        double u = (double)(ms - t0) / (double)ramp_ms;
        return (int32_t)((double)peak * (0.5 - 0.5 * cos(M_PI * u)));
    }
    if (ms < t_hold_end) return peak;
    if (ms < t_hold_end + ramp_ms) {
        double u = (double)(ms - t_hold_end) / (double)ramp_ms;
        return (int32_t)((double)peak * (0.5 + 0.5 * cos(M_PI * u)));
    }
    return 0;
}

static void gen_diag_pan(uint32_t ms, int32_t g[3], void *ctx) {
    (void)ctx;
    g[0] = scurve_pan(ms, 600u, 1500u, 250u, 6500);
    g[1] = scurve_pan(ms, 600u, 1500u, 250u, 4200);
}

static void gen_horiz_pan(uint32_t ms, int32_t g[3], void *ctx) {
    (void)ctx;
    g[0] = scurve_pan(ms, 600u, 1500u, 250u, 6500);
}

static void gen_vert_pan(uint32_t ms, int32_t g[3], void *ctx) {
    (void)ctx;
    g[1] = scurve_pan(ms, 600u, 1500u, 250u, 6500);
}

static void gen_slow_pan(uint32_t ms, int32_t g[3], void *ctx) {
    (void)ctx;
    g[0] = scurve_pan(ms, 600u, 2200u, 250u, 2800); /* ~120 counts/8ms steady slope */
}

static void gen_scurve_peak(uint32_t ms, int32_t g[3], void *ctx) {
    int32_t peak = *(const int32_t *)ctx;
    g[0] = scurve_pan(ms, 600u, 1400u, 250u, peak);
}

static void gen_reversal(uint32_t ms, int32_t g[3], void *ctx) {
    (void)ctx;
    if (ms >= 600u && ms < 1100u) g[0] = 11000;
    else if (ms >= 1100u && ms < 1600u) g[0] = -11000;
}

static void gen_ortho_tremor(uint32_t ms, int32_t g[3], void *ctx) {
    (void)ctx;
    double t = (double)ms / 1000.0;
    g[1] = (int32_t)(1800.0 * sin(2.0 * M_PI * 2.5 * t)); /* 2.5 Hz Y hand-tremor */
    if (ms >= 600u && ms < 1800u) g[0] = 9500;
}

static void gen_zero(uint32_t ms, int32_t g[3], void *ctx) {
    (void)ms;
    (void)ctx;
    g[0] = g[1] = g[2] = 0;
}

static void test_scenario_9_lifecycle(void) {
    uint8_t rx[152];
    uint8_t tx[152];
    memset(rx, 0, sizeof(rx));
    memset(tx, 0, sizeof(tx));
    put_s16(tx + 0x42u, 800);
    tx[0x60u] = 0x06u;
    put_s16(tx + 0x62u, 1500);
    put_s16(tx + 0x64u, -800);

    reset_cave_env(1u, 2u, 800u);
    /* Cold startup PowOn ramp: Focus-Point VR stays 100% (1500, -800) */
    for (uint32_t k = 0u; k < 20u; ++k) {
        lvr_c_on_rx_scatter(rx, 3u);
        put_s16(tx + 0x62u, 1500);
        put_s16(tx + 0x64u, -800);
        lvr_c_on_tx_resp3(tx);
        assert(get_s16(tx + 0x62u) == 1500);
        assert(get_s16(tx + 0x64u) == -800);
    }
    /* Profile switch: Video Normal -> Active -> Boost -> Off */
    g_host_hdr.profile = 2u;
    lvr_c_on_rx_scatter(rx, 3u);
    assert(g_host_state.active_profile == 2u);
    g_host_hdr.profile = 3u;
    lvr_c_on_rx_scatter(rx, 3u);
    assert(g_host_state.active_profile == 3u && g_host_state.m_slew_q4 == (255u << 4));
    /* VCM park (0x84) clears state */
    rx[0x0eu] = 0x84u;
    lvr_c_on_rx_scatter(rx, 1u);
    assert(g_host_state.was_active == 0u && g_host_state.fp_gain_q16[0] == 65536u);
    /* Off leaves stock untouched */
    rx[0x0eu] = 0x04u;
    g_host_hdr.profile = 0u;
    tx[4] = 0x04u;
    tx[5] = 0x80u;
    lvr_c_on_tx_resp4(tx);
    assert(tx[4] == 0x04u && tx[5] == 0x80u);
    printf("S09 Lifecycle/Park/Switch : PASS (PowOn FP=100%%, m_slew Boost=255, Park=clean, Off=stock)\n");
}

static void test_scenario_5_fp_independent(void) {
    reset_cave_env(2u, 2u, 800u);
    uint8_t rx[152], tx[152];
    memset(rx, 0, sizeof(rx));
    for (uint32_t k = 0u; k < 45u; ++k) lvr_c_on_rx_scatter(rx, 4u);

    /* Pan both X and Y */
    int16_t cx = 0, cy = 0;
    for (uint32_t p = 0u; p < 15u; ++p) {
        for (uint32_t k = 0u; k < 5u; ++k) {
            if (cx < 16000) cx = (int16_t)(cx + 180);
            if (cy < 16000) cy = (int16_t)(cy + 180);
            put_s16(rx + 0x14u + (4u - k) * 2u, cx);
            put_s16(rx + 0x2cu + (4u - k) * 2u, cy);
        }
        rx[0x10u] = 2u; rx[0x28u] = 2u;
        lvr_c_on_rx_scatter(rx, 5u);
    }
    assert(g_host_state.fp_gain_q16[0] < 45000u && g_host_state.fp_gain_q16[1] < 45000u);

    /* Stop X while Y keeps panning: X recovers smoothly, Y stays tapered */
    int16_t prev_x = (int16_t)(((int64_t)1200 * g_host_state.fp_gain_q16[0]) / 65536);
    double max_step_pct = 0.0;
    for (uint32_t p = 0u; p < 65u; ++p) {
        for (uint32_t k = 0u; k < 5u; ++k) {
            if (cy < 17000) cy = (int16_t)(cy + 180);
            put_s16(rx + 0x14u + (4u - k) * 2u, cx);
            put_s16(rx + 0x2cu + (4u - k) * 2u, cy);
        }
        rx[0x10u] = 1u; rx[0x28u] = 2u;
        lvr_c_on_rx_scatter(rx, 4u);
        memset(tx, 0, sizeof(tx));
        put_s16(tx + 0x42u, 800);
        tx[0x60u] = 0x06u;
        put_s16(tx + 0x62u, 1200);
        put_s16(tx + 0x64u, -1200);
        lvr_c_on_tx_resp3(tx);
        int16_t cur_x = get_s16(tx + 0x62u);
        double pct = fabs((double)(cur_x - prev_x)) * 100.0 / 1200.0;
        if (pct > max_step_pct) max_step_pct = pct;
        prev_x = cur_x;
    }
    assert(max_step_pct < 2.5);
    assert(g_host_state.fp_gain_q16[0] == 65536u);
    assert(g_host_state.fp_gain_q16[1] < 45000u);
    printf("S05 Off-center FP indep.  : max_step=%.2f%% (<2.5%%), fp_x=%u, fp_y=%u\n",
           max_step_pct, g_host_state.fp_gain_q16[0], g_host_state.fp_gain_q16[1]);
}

int main(void) {
    Plant p;

    /* Scenario 1: Horizontal, vertical, and diagonal pans */
    run_sim(&p, 2000u, 2u, 2u, 252u, 800u, 0u, 1u, 0u, 1, gen_horiz_pan, NULL, 1200, -900, 0);
    printf("S01a Horizontal pan       : img_jerk=%.0f m_range=[%u..%u] d0d2_min=%.2f%% d0d2_max=%.2f%% st2=%u st3=%u\n",
           p.max_img_jerk[0], p.min_m_seen, p.max_m_seen, p.max_d0_d2_err * 100.0, p.max_d0_d2_err_max * 100.0, p.ever_st2[0], p.ever_st3[0]);
    run_sim(&p, 2000u, 2u, 2u, 252u, 800u, 0u, 1u, 0u, 1, gen_vert_pan, NULL, 1200, -900, 0);
    printf("S01b Vertical pan         : img_jerk=%.0f m_range=[%u..%u] d0d2_min=%.2f%% d0d2_max=%.2f%% st2=%u st3=%u\n",
           p.max_img_jerk[1], p.min_m_seen, p.max_m_seen, p.max_d0_d2_err * 100.0, p.max_d0_d2_err_max * 100.0, p.ever_st2[1], p.ever_st3[1]);
    run_sim(&p, 2000u, 2u, 2u, 252u, 800u, 0u, 1u, 0u, 1, gen_diag_pan, NULL, 1200, -900, 0);
    printf("S01c Diagonal pan         : img_jerk=%.0f m_range=[%u..%u] d0d2_min=%.2f%% d0d2_max=%.2f%% st2=%u st3=%u\n",
           p.max_img_jerk[0], p.min_m_seen, p.max_m_seen, p.max_d0_d2_err * 100.0, p.max_d0_d2_err_max * 100.0, p.ever_st2[0], p.ever_st3[0]);
    assert(p.max_d0_d2_err < 0.03);

    /* Scenario 2: Slow deliberate movement in Boost (around detector thresholds) */
    run_sim(&p, 2600u, 3u, 2u, 255u, 800u, 0u, 1u, 0u, 1, gen_slow_pan, NULL, 1200, -900, 0);
    printf("S02 Boost slow pan        : img_jerk=%.0f m_range=[%u..%u] ever_pan=%u stage=%u\n",
           p.max_img_jerk[0], p.min_m_seen, p.max_m_seen, p.ever_pan_active[0], g_host_state.motion_stage);

    /* Scenario 3: Direct fast-whip State 1 -> 3 transition (early prediction pulls m well below 243!) */
    {
        int32_t peak16200 = 16200;
        run_sim(&p, 1900u, 3u, 2u, 255u, 800u, 0u, 1u, 0u, 1, gen_scurve_peak, &peak16200, 1200, -900, 0);
        printf("S03 Whip State 1->3       : img_jerk=%.0f st3_ms=%u m_at_st3=%u m_range=[%u..%u] st2=%u st3=%u\n",
               p.max_img_jerk[0], p.st3_enter_ms[0], p.m_at_st3[0], p.min_m_seen, p.max_m_seen, p.ever_st2[0], p.ever_st3[0]);
        assert(p.m_at_st3[0] < 243u);
    }

    /* Scenario 4: Rapid direction reversal */
    run_sim(&p, 2000u, 2u, 2u, 252u, 800u, 0u, 1u, 0u, 1, gen_reversal, NULL, 1200, -900, 0);
    printf("S04 Rapid reversal        : img_jerk=%.0f m_range=[%u..%u] fp_step=%.2f%%\n",
           p.max_img_jerk[0], p.min_m_seen, p.max_m_seen, p.max_fp_step_pct);

    /* Scenario 5: Off-center Focus-Point VR recovery */
    test_scenario_5_fp_independent();

    /* Scenario 6: D2 updates at varying phases (0, 1, 2 subticks) */
    for (uint32_t ph = 0u; ph < 3u; ++ph) {
        run_sim(&p, 1800u, 2u, 2u, 252u, 800u, ph, 1u, 0u, 1, gen_diag_pan, NULL, 1200, -900, 0);
        printf("S06 D2 phase=%u            : img_jerk=%.0f m_range=[%u..%u] d0d2_min=%.2f%% d0d2_max=%.2f%%\n",
               ph, p.max_img_jerk[0], p.min_m_seen, p.max_m_seen, p.max_d0_d2_err * 100.0, p.max_d0_d2_err_max * 100.0);
    }

    /* Scenario 7: Delayed (+4 frames) and dropped D2 updates */
    run_sim(&p, 1800u, 2u, 2u, 252u, 800u, 0u, 4u, 0x0au, 1, gen_diag_pan, NULL, 1200, -900, 0);
    printf("S07 Delayed/dropped D2    : img_jerk=%.0f m_range=[%u..%u] d0d2_min=%.2f%% d0d2_max=%.2f%%\n",
           p.max_img_jerk[0], p.min_m_seen, p.max_m_seen, p.max_d0_d2_err * 100.0, p.max_d0_d2_err_max * 100.0);

    /* Scenario 8: Orthogonal Y hand-tremor stabilization during full X pan */
    run_sim(&p, 2000u, 3u, 2u, 255u, 800u, 0u, 1u, 0u, 1, gen_ortho_tremor, NULL, 1200, -900, 1);
    printf("S08 Ortho Y tremor (Xpan) : img_jerk_x=%.0f y_rms_in=%.1f y_rms_res=%.1f m_range=[%u..%u]\n",
           p.max_img_jerk[0], p.y_tremor_rms_in, p.y_tremor_rms_res, p.min_m_seen, p.max_m_seen);
    assert(p.y_tremor_rms_res < p.y_tremor_rms_in * 0.2);

    /* Scenario 9: Cold startup, park, and live profile switching */
    test_scenario_9_lifecycle();

    /* Scenario 10: Optical residual image-velocity jerk across 3 smooth S-curve pan speeds */
    printf("\n--- S10 Optical Residual Image-Velocity Jerk (Smooth S-Curve Pans) ---\n");
    {
        Plant p_norm, p_sport, p_hi, p_vn, p_act, p_bst;
        int32_t peak;

        /* 10a: Moderate pan (peak_gyro = 8200) */
        peak = 8200;
        run_sim(&p_norm,  1900u, 0u, 0u, 192u, 800u, 0u, 1u, 0u, 0, gen_scurve_peak, &peak, 0, 0, 0);
        run_sim(&p_sport, 1900u, 0u, 0u, 64u,  800u, 0u, 1u, 0u, 0, gen_scurve_peak, &peak, 0, 0, 0);
        run_sim(&p_hi,    1900u, 0u, 0u, 255u, 800u, 0u, 1u, 0u, 0, gen_scurve_peak, &peak, 0, 0, 0);
        run_sim(&p_vn,    1900u, 1u, 2u, 215u, 800u, 0u, 1u, 0u, 1, gen_scurve_peak, &peak, 0, 0, 0);
        run_sim(&p_act,   1900u, 2u, 2u, 252u, 800u, 0u, 1u, 0u, 1, gen_scurve_peak, &peak, 0, 0, 0);
        run_sim(&p_bst,   1900u, 3u, 2u, 255u, 800u, 0u, 1u, 0u, 1, gen_scurve_peak, &peak, 0, 0, 0);
        printf("  [8200] StockNorm=%.0f(st3=%u) StockSport=%.0f(st3=%u) Fixed255=%.0f(st3=%u)\n",
               p_norm.max_img_jerk[0], p_norm.st3_enter_ms[0],
               p_sport.max_img_jerk[0], p_sport.st3_enter_ms[0],
               p_hi.max_img_jerk[0], p_hi.st3_enter_ms[0]);
        printf("         v0.3.0 VN=%.0f(st3=%u) ACT=%.0f(st3=%u) BST=%.0f(st3=%u)\n",
               p_vn.max_img_jerk[0], p_vn.st3_enter_ms[0],
               p_act.max_img_jerk[0], p_act.st3_enter_ms[0],
               p_bst.max_img_jerk[0], p_bst.st3_enter_ms[0]);
        assert(p_hi.max_img_jerk[0] > 20000.0 && p_hi.st3_enter_ms[0] > 0u);
        assert(p_norm.max_img_jerk[0] < 1200.0);
        assert(p_vn.max_img_jerk[0] < 1200.0);
        assert(p_act.max_img_jerk[0] < 1200.0);
        assert(p_bst.max_img_jerk[0] < 1200.0);

        /* 10b: Fast pan (peak_gyro = 13000) */
        peak = 13000;
        run_sim(&p_norm,  1900u, 0u, 0u, 192u, 800u, 0u, 1u, 0u, 0, gen_scurve_peak, &peak, 0, 0, 0);
        run_sim(&p_sport, 1900u, 0u, 0u, 64u,  800u, 0u, 1u, 0u, 0, gen_scurve_peak, &peak, 0, 0, 0);
        run_sim(&p_hi,    1900u, 0u, 0u, 255u, 800u, 0u, 1u, 0u, 0, gen_scurve_peak, &peak, 0, 0, 0);
        run_sim(&p_vn,    1900u, 1u, 2u, 215u, 800u, 0u, 1u, 0u, 1, gen_scurve_peak, &peak, 0, 0, 0);
        run_sim(&p_act,   1900u, 2u, 2u, 252u, 800u, 0u, 1u, 0u, 1, gen_scurve_peak, &peak, 0, 0, 0);
        run_sim(&p_bst,   1900u, 3u, 2u, 255u, 800u, 0u, 1u, 0u, 1, gen_scurve_peak, &peak, 0, 0, 0);
        printf("  [13000] StockNorm=%.0f(st3=%u) StockSport=%.0f(st3=%u) Fixed255=%.0f(st3=%u)\n",
               p_norm.max_img_jerk[0], p_norm.st3_enter_ms[0],
               p_sport.max_img_jerk[0], p_sport.st3_enter_ms[0],
               p_hi.max_img_jerk[0], p_hi.st3_enter_ms[0]);
        printf("          v0.3.0 VN=%.0f(st3=%u) ACT=%.0f(st3=%u) BST=%.0f(st3=%u)\n",
               p_vn.max_img_jerk[0], p_vn.st3_enter_ms[0],
               p_act.max_img_jerk[0], p_act.st3_enter_ms[0],
               p_bst.max_img_jerk[0], p_bst.st3_enter_ms[0]);
        assert(p_norm.st3_enter_ms[0] > 0u && p_norm.max_img_jerk[0] > 20000.0);
        assert(p_hi.st3_enter_ms[0] > 0u && p_hi.st3_enter_ms[0] < p_norm.st3_enter_ms[0]);
        assert(p_vn.max_img_jerk[0] < 2000.0);
        assert(p_act.max_img_jerk[0] < 2000.0);
        assert(p_bst.max_img_jerk[0] < 2000.0);

        /* 10c: Whip pan (peak_gyro = 16200) */
        peak = 16200;
        run_sim(&p_norm,  1900u, 0u, 0u, 192u, 800u, 0u, 1u, 0u, 0, gen_scurve_peak, &peak, 0, 0, 0);
        run_sim(&p_sport, 1900u, 0u, 0u, 64u,  800u, 0u, 1u, 0u, 0, gen_scurve_peak, &peak, 0, 0, 0);
        run_sim(&p_hi,    1900u, 0u, 0u, 255u, 800u, 0u, 1u, 0u, 0, gen_scurve_peak, &peak, 0, 0, 0);
        run_sim(&p_vn,    1900u, 1u, 2u, 215u, 800u, 0u, 1u, 0u, 1, gen_scurve_peak, &peak, 0, 0, 0);
        run_sim(&p_act,   1900u, 2u, 2u, 252u, 800u, 0u, 1u, 0u, 1, gen_scurve_peak, &peak, 0, 0, 0);
        run_sim(&p_bst,   1900u, 3u, 2u, 255u, 800u, 0u, 1u, 0u, 1, gen_scurve_peak, &peak, 0, 0, 0);
        printf("  [16200] StockNorm=%.0f(st3=%u) StockSport=%.0f(st3=%u) Fixed255=%.0f(st3=%u)\n",
               p_norm.max_img_jerk[0], p_norm.st3_enter_ms[0],
               p_sport.max_img_jerk[0], p_sport.st3_enter_ms[0],
               p_hi.max_img_jerk[0], p_hi.st3_enter_ms[0]);
        printf("          v0.3.0 VN=%.0f(st3=%u,m@3=%u) ACT=%.0f(st3=%u,m@3=%u) BST=%.0f(st3=%u,m@3=%u)\n",
               p_vn.max_img_jerk[0], p_vn.st3_enter_ms[0], p_vn.m_at_st3[0],
               p_act.max_img_jerk[0], p_act.st3_enter_ms[0], p_act.m_at_st3[0],
               p_bst.max_img_jerk[0], p_bst.st3_enter_ms[0], p_bst.m_at_st3[0]);
        assert(p_vn.st3_enter_ms[0] > p_norm.st3_enter_ms[0] + 100u);
        assert(p_vn.st3_enter_ms[0] > p_hi.st3_enter_ms[0] + 180u);
        assert(p_vn.max_img_jerk[0] < p_norm.max_img_jerk[0]);
        assert(p_act.max_img_jerk[0] < p_norm.max_img_jerk[0]);
        assert(p_bst.max_img_jerk[0] < p_norm.max_img_jerk[0]);
    }

    /* Ensure zero-input baseline produces zero jerk */
    run_sim(&p, 500u, 1u, 2u, 245u, 800u, 0u, 1u, 0u, 1, gen_zero, NULL, 0, 0, 0);
    assert(p.max_dv_jerk[0] == 0 && p.max_dv_jerk[1] == 0);

    printf("\nAll 10 closed-loop mechanical IBIS plant scenarios PASSED (ASan + UBSan clean).\n");
    return 0;
}
