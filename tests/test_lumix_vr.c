/* test_lumix_vr.c - Standalone host unit & 200k fuzz tests for zf-lumix-vr EL1 logic.
 * Run with:
 *   cc -std=c11 -Wall -Wextra -Werror -DZF_LVR_HOST -fsanitize=address,undefined \
 *      src/cave/lvr_cave.c tests/test_lumix_vr.c -o build/test_lumix_vr && ./build/test_lumix_vr
 */
#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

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
_Static_assert(offsetof(LvrState, mode_byte_u8)  == 0x7fu, "mode_byte_u8 offset");
_Static_assert(offsetof(LvrState, walk_arm_age)  == 0x8cu, "walk_arm_age offset");
_Static_assert(offsetof(LvrState, walk_timeout)  == 0x90u, "walk_timeout offset");
_Static_assert(offsetof(LvrState, walk_qual_cnt) == 0x92u, "walk_qual_cnt offset");
_Static_assert(offsetof(LvrState, walk_fast_cnt) == 0x93u, "walk_fast_cnt offset");
_Static_assert(offsetof(LvrState, walk_lpf_q4)   == 0x94u, "walk_lpf_q4 offset");
_Static_assert(offsetof(LvrState, walk_win_ticks)== 0x98u, "walk_win_ticks offset");
_Static_assert(offsetof(LvrState, walk_detected) == 0x9cu, "walk_detected offset");
_Static_assert(offsetof(LvrState, gain_q16)      == 0xa0u, "gain_q16 offset");
_Static_assert(offsetof(LvrState, gain_axis_q16) == 0xb4u, "gain_axis_q16 offset");
_Static_assert(offsetof(LvrState, sent_m)        == 0xd0u, "sent_m offset");
_Static_assert(offsetof(LvrState, fp_gain_q16)   == 0xdcu, "fp_gain_q16 offset");
_Static_assert(offsetof(LvrState, m_slew_q4)     == 0xe4u, "m_slew_q4 offset");
_Static_assert(offsetof(LvrState, boost_pan_div) == 0xe6u, "boost_pan_div offset");
_Static_assert(offsetof(LvrState, motion_stage)  == 0xe9u, "motion_stage offset");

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

static uint32_t g_cmd18_calls;
static uint8_t  g_cmd18_last_pkt[12];
static uint8_t  g_cmd18_last_tx[152];
static uint32_t g_cmd18_auto_dispatch_d2;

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

static void host_cmd18_handler(const uint8_t *pkt, uint64_t cb) {
    (void)cb;
    const uint32_t w0 = (uint32_t)pkt[0]
                      | ((uint32_t)pkt[1] << 8)
                      | ((uint32_t)pkt[2] << 16)
                      | ((uint32_t)pkt[3] << 24);
    assert(w0 == 2u);
    g_cmd18_calls += 1u;
    memcpy(g_cmd18_last_pkt, pkt, 12u);
    if (g_cmd18_auto_dispatch_d2) {
        memset(g_cmd18_last_tx, 0, sizeof(g_cmd18_last_tx));
        g_cmd18_last_tx[0] = 0xd2u;
        g_cmd18_last_tx[4] = 0x04u;
        g_cmd18_last_tx[5] = 0x80u;
        lvr_c_on_tx_resp4(g_cmd18_last_tx);
    }
}

static void build_rx_packet(uint8_t *rx, const int16_t x[5], const int16_t y[5], const int16_t r[5]) {
    memset(rx, 0, 152u);
    /* Newest-first storage: +0x14 = idx 4 (newest), +0x1C = idx 0 (oldest) */
    for (uint32_t k = 0u; k < 5u; ++k) {
        put_s16(rx + 0x14u + k * 2u, x[4u - k]);
        put_s16(rx + 0x2cu + k * 2u, y[4u - k]);
        put_s16(rx + 0x44u + k * 2u, r[4u - k]);
    }
}

static void reset_env(uint32_t profile, uint32_t backend) {
    memset(&g_host_hdr, 0, sizeof(g_host_hdr));
    memset(&g_host_state, 0, sizeof(g_host_state));
    memset(g_host_v1_pkt_a, 0, sizeof(g_host_v1_pkt_a));
    memset(g_host_v1_pkt_b, 0, sizeof(g_host_v1_pkt_b));
    memset(g_cmd18_last_pkt, 0, sizeof(g_cmd18_last_pkt));
    memset(g_cmd18_last_tx, 0, sizeof(g_cmd18_last_tx));
    g_cmd18_calls      = 0u;
    g_cmd18_auto_dispatch_d2 = 0u;
    g_host_cmd18_cb    = NULL;
    g_host_hdr.magic   = 0x5a4c5652u;
    g_host_hdr.profile = profile;
    g_host_hdr.backend = backend;
    g_host_hdr.flags   = 1u;
    g_host_movie_mode  = 1u;  /* Movie */
    g_host_resolved_vr = 2u;  /* Sport */
    g_host_cpu_lens    = 1u;  /* Z-mount non-VR CPU lens */
    g_host_ecc0_21     = 0x00u;
    g_host_ecc0_22     = 0x04u; /* bit 7 (cap 0x30 VR) == 0 */
    g_host_focal_q124  = 800u;  /* 50.0 mm */
    g_host_v1_dedup_a  = 1u;
    g_host_v1_dedup_b  = 1u;
    g_host_v1_pkt_a[0] = 2u;    /* Cached Sport D2 request */
    g_host_v1_pkt_b[0] = 2u;
}

/* Replicate dual 26-anchor stepped/fine fc_mHz lookup */
static uint32_t expected_fc_mhz(uint32_t profile, uint32_t integ) {
    static const uint8_t k_d[26] = {
        0u, 1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u, 9u, 11u, 13u, 17u,
        21u, 31u, 41u, 51u, 61u, 71u, 81u, 91u, 101u, 141u, 181u, 221u, 229u
    };
    static const uint16_t k_fc_step[26] = {
        0u, 19u, 31u, 41u, 48u, 76u, 95u, 114u, 153u, 191u, 229u, 305u, 381u,
        458u, 611u, 763u, 916u, 1222u, 1529u, 1835u, 2450u, 3065u, 3681u, 4918u, 6160u, 6500u
    };
    if (integ >= 1000u) return 0u;
    const uint32_t d = 1000u - integ;
    if (profile == 2u) {
        if (d >= 229u) return 6500u;
        for (uint32_t i = 0u; i < 25u; ++i) {
            if (d <= k_d[i + 1u]) {
                const uint32_t f0 = (i == 23u) ? 4981u : (uint32_t)k_fc_step[i];
                const uint32_t f1 = (i + 1u == 23u) ? 4981u : (uint32_t)k_fc_step[i + 1u];
                const uint32_t span = k_d[i + 1u] - k_d[i];
                return f0 + ((f1 - f0) * (d - k_d[i]) + span - 1u) / span;
            }
        }
        return 6500u;
    }
    uint32_t val = 0u;
    for (uint32_t i = 0u; i < 25u; ++i) {
        if (d >= (uint32_t)k_d[i]) val = (uint32_t)k_fc_step[i];
        else break;
    }
    return val;
}

static void test_predicate_isolation(void) {
    uint8_t tx[152];

    /* 1. Strict ResolvedVR == 2 matrix across D2 (resp=4) and D3 (resp=5) */
    for (uint32_t rv = 0u; rv < 4u; ++rv) {
        reset_env(1u, 2u); /* 50 mm Video Normal Direct 0x0F -> m = 215 (466 mHz ~ 458 mHz) */
        g_host_resolved_vr = rv;
        memset(tx, 0, sizeof(tx));
        tx[4] = 0x04u;
        tx[5] = 0x80u;
        tx[6] = 0x11u;
        tx[7] = 0x22u;
        lvr_c_on_tx_resp4(tx);
        if (rv == 2u) {
            assert(tx[4] == 0x0fu && tx[5] == 215u);
            assert(tx[6] == 0x80u && tx[7] == 0x00u);
            assert(tx[8] == 255u && tx[9] == 255u && tx[10] == 15u);
            assert(tx[11] == 255u && tx[12] == 255u);
        } else {
            assert(tx[4] == 0x04u && tx[5] == 0x80u && tx[6] == 0x11u && tx[7] == 0x22u);
        }

        /* D3 MUST preserve tx_slot[6..12] exposure delay bytes */
        memset(tx, 0, sizeof(tx));
        tx[4] = 0x64u;
        tx[5] = 0x80u;
        tx[6] = 0x33u;
        tx[7] = 0x44u;
        tx[8] = 0x55u;
        lvr_c_on_tx_resp5(tx);
        if (rv == 2u) {
            assert(tx[4] == 0x6fu && tx[5] == 215u);
            assert(tx[6] == 0x33u && tx[7] == 0x44u && tx[8] == 0x55u);
        } else {
            assert(tx[4] == 0x64u && tx[5] == 0x80u);
        }
    }

    /* 2. Photo Sport must remain 100% stock */
    reset_env(1u, 2u);
    g_host_movie_mode = 0u;
    memset(tx, 0, sizeof(tx));
    tx[4] = 0x04u;
    tx[5] = 0x80u;
    lvr_c_on_tx_resp4(tx);
    assert(tx[4] == 0x04u && tx[5] == 0x80u);

    /* 3. Video Normal (0x01) must remain 100% stock */
    reset_env(1u, 2u);
    g_host_resolved_vr = 1u;
    tx[4] = 0x01u;
    tx[5] = 0x80u;
    lvr_c_on_tx_resp4(tx);
    assert(tx[4] == 0x01u && tx[5] == 0x80u);

    /* 4. Optical-VR Z/FTZ Lens (cap 0x30 bit 7 or cap 0x2D bit 2) MUST be excluded even if cpu_lens == 0 */
    reset_env(1u, 2u);
    g_host_ecc0_22 = 0x84u;
    tx[4] = 0x04u;
    tx[5] = 0x80u;
    lvr_c_on_tx_resp4(tx);
    assert(tx[4] == 0x04u && tx[5] == 0x80u);

    reset_env(1u, 2u);
    g_host_cpu_lens = 0u;
    g_host_ecc0_21 = 0x04u;
    lvr_c_on_tx_resp4(tx);
    assert(tx[4] == 0x04u && tx[5] == 0x80u);

    /* 5. Unpopulated CPU capability snapshot (cpu_lens==1, focal_q124==0) or unknown cpu_lens==2 fails closed */
    reset_env(1u, 2u);
    g_host_focal_q124 = 0u;
    lvr_c_on_tx_resp4(tx);
    assert(tx[4] == 0x04u && tx[5] == 0x80u);

    reset_env(1u, 2u);
    g_host_cpu_lens = 2u;
    lvr_c_on_tx_resp4(tx);
    assert(tx[4] == 0x04u && tx[5] == 0x80u);

    /* 6. Genuine non-CPU manual lens (cpu_lens==0, zero VR bits, even with focal_q124==0 -> 50 mm -> m=215) activates */
    reset_env(1u, 2u);
    g_host_cpu_lens = 0u;
    g_host_ecc0_21 = 0x00u;
    g_host_ecc0_22 = 0x00u;
    g_host_focal_q124 = 0u;
    tx[4] = 0x04u;
    tx[5] = 0x80u;
    lvr_c_on_tx_resp4(tx);
    assert(tx[4] == 0x0fu && tx[5] == 215u);

    /* 7. Builder resp=5 (D3 00) preserves upper flags w25 (0x64 -> 0x6F m=255 Boost, 0x54 -> 0x51) */
    reset_env(3u, 2u);
    tx[4] = 0x64u;
    tx[5] = 0x80u;
    tx[6] = 0x77u;
    lvr_c_on_tx_resp5(tx);
    assert(tx[4] == 0x6fu && tx[5] == 255u && tx[6] == 0x77u);
    assert((g_host_hdr.last_cmd_mode & 0xffffu) == ((0x6fu << 8) | 255u));

    reset_env(1u, 0u);
    tx[4] = 0x54u;
    tx[5] = 0x80u;
    lvr_c_on_tx_resp5(tx);
    assert(tx[4] == 0x51u && tx[5] == 0x80u);
}

static void test_cold_start_and_audit_counterexamples(void) {
    uint8_t tx[152];
    uint8_t rx[152];

    /* 1. Cold pre-RX D0 (zero-initialized state): MUST NOT modulate 800 -> 128 */
    reset_env(1u, 0u);
    memset(tx, 0, sizeof(tx));
    put_s16(tx + 0x42u, 800);
    lvr_c_on_tx_resp3(tx);
    assert(get_u16(tx + 0x42u) == 800u);

    /* 2. Oldest X = -32768 sentinel followed by four 0 samples: MUST NOT spike stroke/EMA/hold */
    reset_env(1u, 0u);
    memset(rx, 0, sizeof(rx));
    put_s16(rx + 0x1cu, (int16_t)-32768); /* tap 4 (oldest) invalid */
    lvr_c_on_rx_scatter(rx, 5u);
    assert(g_host_state.last_valid_taps == 4u);
    assert(g_host_state.max_stroke_pct == 0u);
    assert(g_host_state.vel_ema_q4[0] == 0);
    assert(g_host_state.pan_hold[0] == 0u);

    /* 3. Thirty duplicate packets with dt_byte == 0: MUST NOT advance PowOn ramp or enable modulation */
    reset_env(2u, 0u);
    memset(rx, 0, sizeof(rx));
    for (uint32_t i = 0u; i < 30u; ++i) {
        lvr_c_on_rx_scatter(rx, 0u);
    }
    assert(g_host_state.pow_on == 940u);
    assert(g_host_state.valid_rx_seen == 0u);

    /* 4. Time discontinuity (dt_byte == 255) after offset position: MUST rebase velocity cleanly */
    reset_env(2u, 0u);
    const int16_t hi[5] = { 12000, 12000, 12000, 12000, 12000 };
    const int16_t z[5]  = { 0, 0, 0, 0, 0 };
    build_rx_packet(rx, hi, z, z);
    lvr_c_on_rx_scatter(rx, 5u);
    build_rx_packet(rx, z, z, z);
    lvr_c_on_rx_scatter(rx, 255u);
    assert(g_host_state.vel_ema_q4[0] == 0);
    assert(g_host_state.pan_hold[0] == 0u);
    assert(g_host_state.pan_active[0] == 0u);

    /* 5. Parked packet (rx[0x0E] = 0x84) following active pan: MUST clear pan flag, diagnostics & history */
    reset_env(2u, 0u);
    memset(rx, 0, sizeof(rx));
    for (int32_t i = 0; i < 15; ++i) {
        put_s16(rx + 0x14u, (int16_t)(i * 240));
        lvr_c_on_rx_scatter(rx, 1u);
    }
    assert(g_host_state.pan_active[0] == 1u);
    assert((g_host_hdr.diag_telemetry & (1u << 31)) != 0u);

    rx[0x0eu] = 0x84u;
    lvr_c_on_rx_scatter(rx, 1u);
    assert(g_host_state.pan_active[0] == 0u);
    assert(g_host_state.valid_rx_seen == 0u);
    assert(g_host_state.gain_q16 == 65536u);
    assert(g_host_hdr.diag_telemetry == 0u);

    /* 6. Intermediate velocity dip resets pan_hold so partial runs cannot accumulate */
    reset_env(1u, 0u);
    memset(rx, 0, sizeof(rx));
    int16_t pos = 0;
    for (uint32_t i = 0u; i < 4u; ++i) {
        pos = (int16_t)(pos + 220);
        put_s16(rx + 0x14u, pos);
        lvr_c_on_rx_scatter(rx, 1u);
    }
    assert(g_host_state.pan_active[0] == 0u && g_host_state.pan_hold[0] > 0u);
    /* Inject one intermediate velocity step (vel = +20 <= 45, while EMA remains > exit_th) */
    pos = (int16_t)(pos + 20);
    put_s16(rx + 0x14u, pos);
    lvr_c_on_rx_scatter(rx, 1u);
    assert(g_host_state.pan_hold[0] == 0u);

    /* 7. Diagnostic mode code reflects requested backend (0x01, 0x02, or 215 at 50 mm) & invalidates V1 dedup on switch */
    reset_env(1u, 0u);
    build_rx_packet(rx, z, z, z);
    lvr_c_on_rx_scatter(rx, 1u);
    assert(((g_host_hdr.diag_telemetry >> 16) & 0xffu) == 0x01u);

    g_host_v1_dedup_a = 1u;
    g_host_v1_dedup_b = 1u;
    g_host_hdr.backend = 1u;
    lvr_c_on_rx_scatter(rx, 1u);
    assert(g_host_v1_dedup_a == 0u && g_host_v1_dedup_b == 0u);
    assert(((g_host_hdr.diag_telemetry >> 16) & 0xffu) == 0x02u);

    g_host_hdr.backend = 2u;
    lvr_c_on_rx_scatter(rx, 1u);
    assert(((g_host_hdr.diag_telemetry >> 16) & 0xffu) == 215u);

    /* 8. Active -> inactive transition emits one stock restoration cmd 18 from cached Sport D2 entry */
    reset_env(1u, 2u);
    g_host_cmd18_cb = host_cmd18_handler;
    build_rx_packet(rx, z, z, z);
    lvr_c_on_rx_scatter(rx, 1u);
    assert(g_host_state.was_active == 1u);
    g_host_hdr.profile = 0u; /* Deactivate */
    lvr_c_on_rx_scatter(rx, 1u);
    assert(g_cmd18_calls == 1u);
    assert(g_host_v1_dedup_a == 0u && g_host_v1_dedup_b == 0u);
    assert(g_host_state.was_active == 0u);
}

/* Audit §4 #1: Monotonic PowOn ramp with zero U-shaped dip across all 3 profiles at 14 mm and 50 mm */
static void test_powon_monotonic_no_dip(void) {
    static const uint16_t k_focals[2] = { 224u, 800u }; /* 14 mm, 50 mm */
    uint8_t rx[152];
    const int16_t z[5] = { 0, 0, 0, 0, 0 };

    for (uint32_t prof = 1u; prof <= 3u; ++prof) {
        for (uint32_t fi = 0u; fi < 2u; ++fi) {
            reset_env(prof, 0u);
            g_host_focal_q124 = k_focals[fi];
            uint32_t prev_g = 0u;
            for (uint32_t k = 0u; k < 42u; ++k) {
                build_rx_packet(rx, z, z, z);
                lvr_c_on_rx_scatter(rx, 4u);
                const uint32_t g = g_host_state.gain_q16;
                if (k == 0u) {
                    assert(g >= 55706u);
                } else {
                    assert(g >= prev_g); /* Strictly non-decreasing: zero U-dip */
                }
                if (k == 34u) {
                    assert(g >= 65530u); /* >99.99% by 35 packets */
                }
                prev_g = g;
            }
            assert(g_host_state.pow_on == 1000u);
            assert(g_host_state.gain_q16 == 65536u);
            assert(g_host_state.gain_axis_q16[0] == 65536u);
            assert(g_host_state.gain_axis_q16[1] == 65536u);
            assert(g_host_state.gain_axis_q16[2] == 65536u);
        }
    }
}

/* Audit §4 #2: Zooming never resets LvrState */
static void test_zoom_no_state_reset(void) {
    reset_env(1u, 2u);
    g_host_focal_q124 = 384u; /* 24 mm */
    uint8_t rx[152];
    const int16_t z[5] = { 0, 0, 0, 0, 0 };

    for (uint32_t p = 0u; p < 25u; ++p) {
        build_rx_packet(rx, z, z, z);
        lvr_c_on_rx_scatter(rx, 4u);
    }
    assert(g_host_state.pow_on == 1000u);
    assert(g_host_state.valid_rx_seen == 1u);

    /* Enter active X pan */
    int16_t pos = 0;
    for (uint32_t p = 0u; p < 10u; ++p) {
        pos = (int16_t)(pos + 180);
        memset(rx, 0, sizeof(rx));
        put_s16(rx + 0x14u, pos);
        lvr_c_on_rx_scatter(rx, 1u);
    }
    assert(g_host_state.pan_active[0] == 1u);

    /* Sweep focal length 24 mm -> 70 mm during active pan */
    for (uint16_t f = 384u; f <= 1120u; f = (uint16_t)(f + 64u)) {
        g_host_focal_q124 = f;
        pos = (int16_t)(pos + 180);
        memset(rx, 0, sizeof(rx));
        put_s16(rx + 0x14u, pos);
        lvr_c_on_rx_scatter(rx, 1u);
        assert(g_host_state.pow_on == 1000u);
        assert(g_host_state.pan_active[0] == 1u);
        assert(g_host_state.valid_rx_seen == 1u);
    }
}

/* Focal-adaptive 0x0F scalar matching verified resting poles across Normal, Active, and Boost */
static void test_focal_0f_scalar_tracking(void) {
    uint8_t rx[152];
    uint8_t tx[152];
    const int16_t z[5] = { 0, 0, 0, 0, 0 };

    /* Video Normal: 14/50/135/140 mm -> 215 (Base 970, 458 mHz stepped), 200 mm -> 252 (Base 988, 229 mHz stepped) */
    static const uint16_t k_nf[5] = { 224u, 800u, 2160u, 2240u, 3200u };
    static const uint8_t  k_nm[5] = { 215u, 215u, 215u,  215u,  252u  };
    for (uint32_t i = 0u; i < 5u; ++i) {
        reset_env(1u, 2u);
        g_host_focal_q124 = k_nf[i];
        build_rx_packet(rx, z, z, z);
        lvr_c_on_rx_scatter(rx, 1u);
        assert(g_host_state.mode_byte_u8 == k_nm[i]);
        memset(tx, 0, sizeof(tx));
        tx[4] = 0x04u;
        lvr_c_on_tx_resp4(tx);
        assert(tx[4] == 0x0fu && tx[5] == k_nm[i]);
    }

    /* Active I.S.: 14 -> 168 (959, 763 mHz), 24 -> 215 (979, 458 mHz), 29/50/200 -> 252 (989, 229 mHz) */
    static const uint16_t k_af[5] = { 224u, 384u, 464u, 800u, 3200u };
    static const uint8_t  k_am[5] = { 168u, 215u, 252u, 252u, 252u  };
    for (uint32_t i = 0u; i < 5u; ++i) {
        reset_env(2u, 2u);
        g_host_focal_q124 = k_af[i];
        build_rx_packet(rx, z, z, z);
        lvr_c_on_rx_scatter(rx, 1u);
        assert(g_host_state.mode_byte_u8 == k_am[i]);
        if (k_af[i] == 384u) {
            assert(g_host_state.base[0] == 979u);
            assert(g_host_state.base[2] == 979u);
        } else if (k_af[i] >= 464u) {
            assert(g_host_state.base[0] == 989u);
            assert(g_host_state.base[2] == 989u);
        }
        memset(tx, 0, sizeof(tx));
        tx[4] = 0x04u;
        lvr_c_on_tx_resp4(tx);
        assert(tx[4] == 0x0fu && tx[5] == k_am[i]);
    }

    /* Boost I.S.: 14/50/140 -> 255 (Base 999), 200 -> Base 993 (m=255), 240 -> Base 988 (m=252) */
    static const uint16_t k_bf[5] = { 224u, 800u, 2240u, 3200u, 3840u };
    static const uint8_t  k_bm[5] = { 255u, 255u, 255u,  255u,  252u  };
    for (uint32_t i = 0u; i < 5u; ++i) {
        reset_env(3u, 2u);
        g_host_focal_q124 = k_bf[i];
        build_rx_packet(rx, z, z, z);
        lvr_c_on_rx_scatter(rx, 1u);
        assert(g_host_state.mode_byte_u8 == k_bm[i]);
        if (k_bf[i] == 3200u) {
            assert(g_host_state.base[0] == 993u || g_host_state.base[0] == 992u);
            assert(g_host_state.base[2] == g_host_state.base[0]);
        }
        if (k_bf[i] == 2240u) {
            assert(g_host_state.base[0] == 999u);
            assert(g_host_state.base[2] == 994u); /* Roll capped at 994 */
        }
        if (k_bf[i] == 3840u) {
            assert(g_host_state.base[0] == 988u);
            assert(g_host_state.base[2] == 988u);
        }
        memset(tx, 0, sizeof(tx));
        tx[4] = 0x04u;
        lvr_c_on_tx_resp4(tx);
        assert(tx[4] == 0x0fu && tx[5] == k_bm[i]);
    }
}

/* Boost I.S. co-tuned 64 ms pan entry below 85% stroke */
static void test_boost_pan_below_85_pct(void) {
    reset_env(3u, 2u);
    uint8_t rx[152];
    const int16_t z[5] = { 0, 0, 0, 0, 0 };

    /* Settle pow_on to 1000 */
    for (uint32_t p = 0u; p < 45u; ++p) {
        build_rx_packet(rx, z, z, z);
        lvr_c_on_rx_scatter(rx, 4u);
    }
    assert(g_host_state.pow_on == 1000u);

    /* Sustained +160 counts/8ms pan from pos=0: EMA (5/8, 3/8) crosses 1760 on tick 3; 8 hold ticks -> tick 10 */
    int16_t pos = 0;
    for (uint32_t t = 1u; t <= 10u; ++t) {
        pos = (int16_t)(pos + 160);
        memset(rx, 0, sizeof(rx));
        put_s16(rx + 0x14u, pos);
        lvr_c_on_rx_scatter(rx, 1u);
        if (t < 10u) {
            assert(g_host_state.pan_active[0] == 0u);
        }
    }
    assert(g_host_state.pan_active[0] == 1u);
    assert(g_host_state.max_stroke_pct < 12u);
    assert(g_host_state.pan[0] == 999u); /* Bumpless preload 1000 - 1 step */

    /* Next tick slews smoothly down -1/8ms toward 900 (abs_ema >= 2400 -> fast 1/8ms) */
    pos = (int16_t)(pos + 160);
    memset(rx, 0, sizeof(rx));
    put_s16(rx + 0x14u, pos);
    lvr_c_on_rx_scatter(rx, 1u);
    assert(g_host_state.pan[0] == 998u);

    /* Slow deliberate Boost pan (+120 counts/8ms, outward p_permil >= 350 with bvr_st == 1) is NOT blinded */
    reset_env(3u, 2u);
    for (uint32_t p = 0u; p < 45u; ++p) {
        build_rx_packet(rx, z, z, z);
        lvr_c_on_rx_scatter(rx, 4u);
    }
    int16_t slow_pos = 7200; /* 37.5% stroke (>= 35%) */
    memset(rx, 0, sizeof(rx));
    put_s16(rx + 0x14u, slow_pos);
    rx[0x10u] = 0x01u;
    lvr_c_on_rx_scatter(rx, 1u);
    for (uint32_t t = 1u; t <= 18u; ++t) {
        slow_pos = (int16_t)(slow_pos + 120);
        memset(rx, 0, sizeof(rx));
        put_s16(rx + 0x14u, slow_pos);
        rx[0x10u] = 0x01u;
        lvr_c_on_rx_scatter(rx, 1u);
    }
    assert(g_host_state.pan_active[0] == 1u);
    uint32_t pan_before_div = g_host_state.pan[0];
    /* Gentle slow pan (<150 counts/8ms) steps by -1 every 16 ms (2 ticks -> delta == 1) */
    slow_pos = (int16_t)(slow_pos + 120);
    memset(rx, 0, sizeof(rx));
    put_s16(rx + 0x14u, slow_pos);
    rx[0x10u] = 0x01u;
    lvr_c_on_rx_scatter(rx, 1u);
    slow_pos = (int16_t)(slow_pos + 120);
    memset(rx, 0, sizeof(rx));
    put_s16(rx + 0x14u, slow_pos);
    rx[0x10u] = 0x01u;
    lvr_c_on_rx_scatter(rx, 1u);
    assert(pan_before_div - g_host_state.pan[0] == 1u);
}

/* Audit §4 #5: S5M2X Clip[i] slew rate -2 down / +1 up */
static void test_clip_slew_rate_s5m2x(void) {
    reset_env(1u, 0u);
    uint8_t rx[152];
    const int16_t z[5] = { 0, 0, 0, 0, 0 };

    for (uint32_t p = 0u; p < 45u; ++p) {
        build_rx_packet(rx, z, z, z);
        lvr_c_on_rx_scatter(rx, 4u);
    }

    /* Hold p_permil = 800 (15360) with vel = 0 (no pan): dt=5 steps ticks 1..5 at 15360 */
    const int16_t hi[5] = { 15360, 15360, 15360, 15360, 15360 };
    build_rx_packet(rx, hi, z, z);
    lvr_c_on_rx_scatter(rx, 5u);
    assert(g_host_state.pan_active[0] == 0u);
    assert(g_host_state.clip_dwell[0] == 5u);
    assert(g_host_state.clip[0] == 1000u);

    for (uint32_t t = 6u; t <= 35u; ++t) {
        memset(rx, 0, sizeof(rx));
        put_s16(rx + 0x14u, 15360);
        lvr_c_on_rx_scatter(rx, 1u);
        assert(g_host_state.pan_active[0] == 0u);
        const uint32_t exp_c = 1000u - 2u * (t - 5u);
        assert(g_host_state.clip[0] == exp_c);
    }
    assert(g_host_state.clip[0] == 940u);

    /* Drop to p_permil = 500 (9600) and verify +1/tick recovery */
    for (uint32_t t = 1u; t <= 5u; ++t) {
        memset(rx, 0, sizeof(rx));
        put_s16(rx + 0x14u, 9600);
        lvr_c_on_rx_scatter(rx, 1u);
        assert(g_host_state.clip[0] == 940u + t);
    }
}

/* Audit §4 #6: Active I.S. walking PanTarget focal lerp 50..70 mm -> 960..900 */
static void test_active_walk_pan_focal_lerp(void) {
    static const uint16_t k_foc[3] = { 560u, 960u, 1360u }; /* 35 mm, 60 mm, 85 mm */
    static const uint32_t k_tgt[3] = { 960u, 930u, 900u };
    static const int16_t k_sin_q14[17] = {
          0,  1606,  3196,  4756,  6270,  7723,  9102, 10394,
      11585, 12665, 13623, 14449, 15137, 15679, 16069, 16305, 16384
    };
    uint8_t rx[152];

    for (uint32_t c = 0u; c < 3u; ++c) {
        reset_env(2u, 0u);
        g_host_focal_q124 = k_foc[c];
        /* Drive 3 windows of 1.953 Hz walking bounce on Y to latch walk_detected == 1 */
        for (uint32_t step = 0u; step < 192u; ++step) {
            const uint32_t ph = step & 63u;
            int32_t s_q14;
            if (ph <= 16u) s_q14 = k_sin_q14[ph];
            else if (ph <= 32u) s_q14 = k_sin_q14[32u - ph];
            else if (ph <= 48u) s_q14 = -k_sin_q14[ph - 32u];
            else s_q14 = -k_sin_q14[64u - ph];
            memset(rx, 0, sizeof(rx));
            put_s16(rx + 0x2cu, (int16_t)((1200 * s_q14) >> 14));
            lvr_c_on_rx_scatter(rx, 1u);
        }
        assert(g_host_state.walk_detected == 1u);

        /* Trigger X pan and hold within one 64-tick window so walk_detected stays 1 */
        int16_t x = 0;
        for (uint32_t t = 0u; t < 60u; ++t) {
            if (x < 11000) x = (int16_t)(x + 200);
            else x = (int16_t)(x + 120);
            memset(rx, 0, sizeof(rx));
            put_s16(rx + 0x14u, x);
            lvr_c_on_rx_scatter(rx, 1u);
        }
        assert(g_host_state.pan_active[0] == 1u);
        assert(g_host_state.pan[0] == k_tgt[c]);
    }
}

/* Audit §4 #7: pan_quiet resets on non-quiet ticks (requires 8 consecutive quiet ticks) */
static void test_pan_quiet_consecutive_reset(void) {
    reset_env(1u, 0u);
    uint8_t rx[152];
    int16_t x = 0;

    for (uint32_t t = 0u; t < 12u; ++t) {
        x = (int16_t)(x + 200);
        memset(rx, 0, sizeof(rx));
        put_s16(rx + 0x14u, x);
        lvr_c_on_rx_scatter(rx, 1u);
    }
    assert(g_host_state.pan_active[0] == 1u);

    /* Alternate 4 quiet ticks and 4 medium-pan ticks (vel = +70 -> ema > 720) for 40 ticks */
    for (uint32_t blk = 0u; blk < 5u; ++blk) {
        for (uint32_t q = 0u; q < 4u; ++q) {
            memset(rx, 0, sizeof(rx));
            put_s16(rx + 0x14u, x);
            lvr_c_on_rx_scatter(rx, 1u);
        }
        for (uint32_t m = 0u; m < 4u; ++m) {
            x = (int16_t)(x + 70);
            memset(rx, 0, sizeof(rx));
            put_s16(rx + 0x14u, x);
            lvr_c_on_rx_scatter(rx, 1u);
        }
        assert(g_host_state.pan_active[0] == 1u);
    }

    /* Now feed 8 consecutive quiet ticks and confirm exit */
    for (uint32_t q = 0u; q < 10u; ++q) {
        memset(rx, 0, sizeof(rx));
        put_s16(rx + 0x14u, x);
        lvr_c_on_rx_scatter(rx, 1u);
    }
    assert(g_host_state.pan_active[0] == 0u);
}

/* Audit §4 #8: No double attenuation in Active 0x02 when fc_now < fc_mcu (1010 mHz) */
static void test_no_double_attenuation(void) {
    reset_env(1u, 1u); /* LVR_BACK_ACTIVE_ENV (0x02, fc_mcu = 1010 mHz) */
    uint8_t rx[152];
    const int16_t z[5] = { 0, 0, 0, 0, 0 };

    for (uint32_t p = 0u; p < 45u; ++p) {
        build_rx_packet(rx, z, z, z);
        lvr_c_on_rx_scatter(rx, 4u);
    }
    assert(g_host_state.pow_on == 1000u);
    assert(g_host_state.gain_axis_q16[0] == 65536u);

    /* Hold p_permil = 800 (15360) -> Cent = 960..974 (fc_now <= 748 mHz < 1010 mHz) */
    const int16_t hi[5] = { 15360, 15360, 15360, 15360, 15360 };
    build_rx_packet(rx, hi, z, z);
    lvr_c_on_rx_scatter(rx, 5u);
    for (uint32_t t = 0u; t < 4u; ++t) {
        memset(rx, 0, sizeof(rx));
        put_s16(rx + 0x14u, 15360);
        lvr_c_on_rx_scatter(rx, 1u);
    }
    assert(g_host_state.cent[0] < g_host_state.base[0]);
    assert(g_host_state.gain_axis_q16[0] == 65536u);
    assert(g_host_state.gain_q16 == 65536u);
}

/* Dual 26-anchor stepped/fine fc_mHz curve verification */
static void test_lut_24_anchor_accuracy(void) {
    static const uint32_t k_fine_chk[16][2] = {
        { 1000u, 0u },   { 999u, 19u },   { 998u, 31u },   { 997u, 41u },
        { 996u, 48u },   { 994u, 95u },   { 992u, 153u },  { 991u, 191u },
        { 989u, 229u },  { 979u, 458u },  { 970u, 596u },  { 959u, 763u },
        { 940u, 1192u }, { 930u, 1499u }, { 900u, 3004u }, { 770u, 6500u }
    };
    static const uint32_t k_step_chk[14][2] = {
        { 1000u, 0u },   { 999u, 19u },   { 995u, 76u },   { 992u, 153u },
        { 991u, 191u },  { 990u, 191u },  { 989u, 229u },  { 988u, 229u },
        { 987u, 305u },  { 979u, 458u },  { 970u, 458u },  { 960u, 611u },
        { 900u, 2450u }, { 770u, 6160u }
    };
    for (uint32_t i = 0u; i < 16u; ++i) {
        assert(expected_fc_mhz(2u, k_fine_chk[i][0]) == k_fine_chk[i][1]);
    }
    for (uint32_t i = 0u; i < 14u; ++i) {
        assert(expected_fc_mhz(1u, k_step_chk[i][0]) == k_step_chk[i][1]);
    }
    uint8_t rx[152];
    const int16_t z[5] = { 0, 0, 0, 0, 0 };
    reset_env(3u, 2u);
    g_host_focal_q124 = 3200u; /* 200 mm Boost -> m=255 */
    build_rx_packet(rx, z, z, z);
    lvr_c_on_rx_scatter(rx, 1u);
    assert(g_host_state.mode_byte_u8 == 255u);
    reset_env(1u, 2u);
    g_host_focal_q124 = 224u;  /* 14 mm Normal -> Base 970 (458 mHz stepped -> m=215) */
    build_rx_packet(rx, z, z, z);
    lvr_c_on_rx_scatter(rx, 1u);
    assert(g_host_state.base[0] == 970u && g_host_state.mode_byte_u8 == 215u);
    reset_env(2u, 2u);
    g_host_focal_q124 = 224u;  /* 14 mm Active -> Base 959 (763 mHz fine -> m=168) */
    build_rx_packet(rx, z, z, z);
    lvr_c_on_rx_scatter(rx, 1u);
    assert(g_host_state.base[0] == 959u && g_host_state.mode_byte_u8 == 168u);
}

static void test_powon_stationary_and_stroke_knees(void) {
    reset_env(1u, 0u);
    uint8_t rx[152];
    const int16_t z[5] = { 100, 110, 95, 105, 100 };

    for (uint32_t p = 0u; p < 75u; ++p) {
        build_rx_packet(rx, z, z, z);
        lvr_c_on_rx_scatter(rx, 4u);
    }
    assert(g_host_state.pow_on == 1000u);
    assert(g_host_state.base[0] == 970u); /* 50 mm Video Normal stepped base */
    assert(g_host_state.cent[0] == 970u);
    assert(g_host_state.clip[0] == 1000u);
    assert(g_host_state.pan[0]  == 1000u);
    assert(g_host_state.integ[0] == 970u);
    assert(g_host_state.gain_q16 >= 65500u);

    /* Hold sensor at 78% stroke (15000 / 19200 = 781 permille > 60% Cent & > 70% Clip) */
    const int16_t hi[5] = { 15000, 15000, 15000, 15000, 15000 };
    for (uint32_t p = 0u; p < 5u; ++p) {
        build_rx_packet(rx, hi, z, z);
        lvr_c_on_rx_scatter(rx, 4u);
    }
    assert(g_host_state.cent[0] < 970u && g_host_state.cent[0] >= 960u);
    assert(g_host_state.clip[0] < 1000u && g_host_state.clip[0] >= 940u);
    assert(g_host_state.gain_axis_q16[0] < 65000u);
}

/* Independent 1-axis X-pan D2 weights, f_eff recovery, and BVR9 458[axis] raw-gyro fusion */
static void test_independent_d2_weights_and_bvr9_fusion(void) {
    reset_env(2u, 2u); /* Active I.S. + Direct 0x0F */
    g_host_cmd18_cb = host_cmd18_handler;
    g_cmd18_auto_dispatch_d2 = 0u; /* Inspect pre-sync f_eff first */

    uint8_t rx[152];
    uint8_t tx[152];
    const int16_t z[5] = { 0, 0, 0, 0, 0 };

    for (uint32_t p = 0u; p < 45u; ++p) {
        build_rx_packet(rx, z, z, z);
        lvr_c_on_rx_scatter(rx, 4u);
    }
    assert(g_host_state.pow_on == 1000u);

    /* Steady horizontal X-only pan across 20 packets (Y stays at 0) */
    int16_t cur = 0;
    for (uint32_t p = 0u; p < 20u; ++p) {
        int16_t x[5];
        for (uint32_t k = 0u; k < 5u; ++k) {
            if (cur < 17000) cur = (int16_t)(cur + 180);
            x[k] = cur;
        }
        build_rx_packet(rx, x, z, z);
        lvr_c_on_rx_scatter(rx, 5u);
    }
    assert(g_host_state.pan_active[0] == 1u);
    assert(g_host_state.pan_active[1] == 0u);
    assert(g_host_state.gain_axis_q16[0] < 32000u);
    assert(g_host_state.gain_axis_q16[1] == 65536u);
    assert(g_host_state.mode_byte_u8 >= 150u && g_host_state.mode_byte_u8 <= 172u); /* Staged 1-axis pan pull */

    /* Pre-sync D0 scales f_eff down and triggers cmd 18 (adaptive cooldown 1 urgent / 2 normal) */
    memset(tx, 0, sizeof(tx));
    put_s16(tx + 0x42u, 800);
    tx[0x60u] = 0x04u;
    put_s16(tx + 0x62u, 1200);
    put_s16(tx + 0x64u, -900);
    lvr_c_on_tx_resp3(tx);
    assert(get_u16(tx + 0x42u) >= 0x0080u && get_u16(tx + 0x42u) < 420u);
    assert(get_s16(tx + 0x62u) > 0 && get_s16(tx + 0x62u) < 900);
    assert(get_s16(tx + 0x64u) == -900); /* Y untouched during X-only pan! */
    const uint8_t cd = g_host_state.d2_cooldown;
    assert(g_cmd18_calls == 1u && (cd == 1u || cd == 2u));

    /* Next `cd` D0 packets respect cooldown (no cmd 18 spam) */
    for (uint32_t c = 0u; c < (uint32_t)cd; ++c) {
        memset(tx, 0, sizeof(tx));
        put_s16(tx + 0x42u, 800);
        lvr_c_on_tx_resp3(tx);
        assert(g_cmd18_calls == 1u);
    }

    /* First D2 syncs initial weights (d2_synced was 0 -> jumps directly to target) */
    memset(tx, 0, sizeof(tx));
    tx[4] = 0x04u;
    tx[5] = 0x80u;
    put_s16(tx + 0x42u, 800);
    lvr_c_on_tx_resp4(tx);
    assert(tx[4] == 0x0fu);
    assert(tx[5] == g_host_state.mode_byte_u8);
    assert(tx[6] == 0x80u && tx[7] == 0x00u);
    assert(g_host_state.sent_wx < 120u);
    assert(g_host_state.sent_wy == 256u);
    assert(g_host_state.sent_wroll_nib == 15u);
    assert(tx[8] == (uint8_t)(g_host_state.sent_wx - 1u) && tx[9] == 255u && tx[10] == 15u);
    assert(tx[11] == tx[8] && tx[12] == 255u);
    assert(g_host_state.d2_synced == 1u);

    /* Subsequent synced D2 updates slew sent_wx / sent_wy by at most +-16 counts per D2! */
    {
        uint32_t prev_wx = g_host_state.sent_wx;
        uint32_t prev_wy = g_host_state.sent_wy;
        const int16_t settled_x[5] = { 4000, 4000, 4000, 4000, 4000 };
        for (uint32_t k = 0u; k < 5u; ++k) {
            build_rx_packet(rx, settled_x, z, z);
            lvr_c_on_rx_scatter(rx, 4u);
        }
        /* Trigger one D2 update during recovery and verify |d_wx| <= 16 */
        memset(tx, 0, sizeof(tx));
        tx[4] = 0x04u;
        tx[5] = 0x80u;
        put_s16(tx + 0x42u, 800);
        lvr_c_on_tx_resp4(tx);
        int32_t dwx = (int32_t)g_host_state.sent_wx - (int32_t)prev_wx;
        int32_t dwy = (int32_t)g_host_state.sent_wy - (int32_t)prev_wy;
        if (dwx < 0) dwx = -dwx;
        if (dwy < 0) dwy = -dwy;
        assert(dwx <= 16 && dwy <= 16);
    }

    /* Reset into steady Active 0x0F X-pan for C^0 handoff check */
    reset_env(2u, 2u);
    g_host_cmd18_cb = host_cmd18_handler;
    g_cmd18_auto_dispatch_d2 = 0u;
    cur = 0;
    for (uint32_t p = 0u; p < 45u; ++p) {
        build_rx_packet(rx, z, z, z);
        lvr_c_on_rx_scatter(rx, 4u);
    }
    for (uint32_t p = 0u; p < 20u; ++p) {
        int16_t x[5];
        for (uint32_t k = 0u; k < 5u; ++k) {
            if (cur < 17000) cur = (int16_t)(cur + 180);
            x[k] = cur;
        }
        build_rx_packet(rx, x, z, z);
        lvr_c_on_rx_scatter(rx, 5u);
    }
    memset(tx, 0, sizeof(tx));
    tx[4] = 0x04u;
    tx[5] = 0x80u;
    put_s16(tx + 0x42u, 800);
    lvr_c_on_tx_resp4(tx);

    /* Once D2 syncs, TXslot+0x42..+0x43 returns near 100% (800) so Y keeps full stabilization! */
    memset(tx, 0, sizeof(tx));
    put_s16(tx + 0x42u, 800);
    lvr_c_on_tx_resp3(tx);
    assert(get_u16(tx + 0x42u) >= 780u);

    /* Roll-only D2 refresh check: X/Y stationary & synced, Roll pan drops want_wroll_nib < 15 -> emits cmd 18 */
    {
        reset_env(1u, 2u);
        g_host_cmd18_cb = host_cmd18_handler;
        g_cmd18_auto_dispatch_d2 = 0u;
        for (uint32_t p = 0u; p < 45u; ++p) {
            build_rx_packet(rx, z, z, z);
            lvr_c_on_rx_scatter(rx, 4u);
        }
        memset(tx, 0, sizeof(tx));
        tx[4] = 0x04u;
        tx[5] = 0x80u;
        put_s16(tx + 0x42u, 800);
        lvr_c_on_tx_resp4(tx);
        assert(g_host_state.d2_synced == 1u && g_host_state.sent_wroll_nib == 15u);
        assert(g_cmd18_calls == 0u);

        int16_t rr = 0;
        for (uint32_t p = 0u; p < 15u; ++p) {
            int16_t rv[5];
            for (uint32_t k = 0u; k < 5u; ++k) {
                if (rr < 17000) rr = (int16_t)(rr + 220);
                rv[k] = rr;
            }
            build_rx_packet(rx, z, z, rv);
            rx[0x40u] = 0x02u;
            lvr_c_on_rx_scatter(rx, 5u);
        }
        assert(g_host_state.pan_active[2] == 1u && g_host_state.pan_active[0] == 0u && g_host_state.pan_active[1] == 0u);
        /* Match sent_m to current mode_byte_u8 so ONLY wroll_nib differs! */
        g_host_state.sent_m = g_host_state.mode_byte_u8;
        g_host_state.d2_cooldown = 0u;
        memset(tx, 0, sizeof(tx));
        put_s16(tx + 0x42u, 800);
        lvr_c_on_tx_resp3(tx);
        assert(g_cmd18_calls == 1u);
        assert(g_host_state.d2_cooldown == 2u); /* Roll-only uses hardware-safe cooldown = 2 */
        memset(tx, 0, sizeof(tx));
        tx[4] = 0x04u;
        tx[5] = 0x80u;
        put_s16(tx + 0x42u, 800);
        lvr_c_on_tx_resp4(tx);
        assert(g_host_state.sent_wroll_nib < 15u && g_host_state.sent_wx == 256u && g_host_state.sent_wy == 256u);

        /* Settle Roll back to rest -> emits another Roll-only refresh returning to 15 */
        g_cmd18_calls = 0u;
        g_host_state.d2_cooldown = 0u;
        const int16_t r_stop[5] = { rr, rr, rr, rr, rr };
        for (uint32_t p = 0u; p < 30u; ++p) {
            build_rx_packet(rx, z, z, r_stop);
            rx[0x40u] = 0x01u;
            lvr_c_on_rx_scatter(rx, 4u);
        }
        g_host_state.sent_m = g_host_state.mode_byte_u8;
        memset(tx, 0, sizeof(tx));
        put_s16(tx + 0x42u, 800);
        lvr_c_on_tx_resp3(tx);
        assert(g_cmd18_calls == 1u && g_host_state.d2_cooldown == 2u);
    }

    /* Restore Active X-pan state for diagonal C^0 continuity check */
    reset_env(2u, 2u);
    g_host_cmd18_cb = host_cmd18_handler;
    g_cmd18_auto_dispatch_d2 = 0u;
    cur = 0;
    for (uint32_t p = 0u; p < 45u; ++p) {
        build_rx_packet(rx, z, z, z);
        lvr_c_on_rx_scatter(rx, 4u);
    }
    for (uint32_t p = 0u; p < 20u; ++p) {
        int16_t x[5];
        for (uint32_t k = 0u; k < 5u; ++k) {
            if (cur < 17000) cur = (int16_t)(cur + 180);
            x[k] = cur;
        }
        build_rx_packet(rx, x, z, z);
        lvr_c_on_rx_scatter(rx, 5u);
    }
    memset(tx, 0, sizeof(tx));
    tx[4] = 0x04u;
    tx[5] = 0x80u;
    put_s16(tx + 0x42u, 800);
    lvr_c_on_tx_resp4(tx);

    /* Diagonal-pan D0 -> D2 -> D0 C^0 continuity check (Gx != Gy) */
    {
        /* Create asymmetric pan: X already deep, Y enters pan partway */
        int16_t cy = 0;
        for (uint32_t p = 0u; p < 3u; ++p) {
            int16_t x2[5], y2[5];
            for (uint32_t k = 0u; k < 5u; ++k) {
                if (cur < 17000) cur = (int16_t)(cur + 180);
                if (cy < 17000) cy = (int16_t)(cy + 140);
                x2[k] = cur;
                y2[k] = cy;
            }
            build_rx_packet(rx, x2, y2, z);
            rx[0x10u] = 0x02u;
            rx[0x28u] = 0x02u;
            lvr_c_on_rx_scatter(rx, 5u);
        }
        uint8_t d0_a[152], d2_b[152], d0_c[152];
        memset(d0_a, 0, sizeof(d0_a));
        memset(d2_b, 0, sizeof(d2_b));
        memset(d0_c, 0, sizeof(d0_c));
        put_s16(d0_a + 0x42u, 800);
        put_s16(d2_b + 0x42u, 800);
        put_s16(d0_c + 0x42u, 800);
        d2_b[4] = 0x04u;
        d2_b[5] = 0x80u;
        uint32_t wx_before = g_host_state.sent_wx;
        uint32_t wy_before = g_host_state.sent_wy;
        lvr_c_on_tx_resp3(d0_a);
        uint32_t f_before = get_u16(d0_a + 0x42u);
        double prod_x_before = (double)f_before * (double)wx_before;
        double prod_y_before = (double)f_before * (double)wy_before;
        lvr_c_on_tx_resp4(d2_b);
        uint32_t f_d2 = get_u16(d2_b + 0x42u);
        uint32_t wx_after = g_host_state.sent_wx;
        uint32_t wy_after = g_host_state.sent_wy;
        lvr_c_on_tx_resp3(d0_c);
        uint32_t f_after = get_u16(d0_c + 0x42u);
        double prod_x_after = (double)f_d2 * (double)wx_after;
        double prod_y_after = (double)f_d2 * (double)wy_after;
        double err_x = (prod_x_after - prod_x_before) / (prod_x_before > 1.0 ? prod_x_before : 1.0);
        double err_y = (prod_y_after - prod_y_before) / (prod_y_before > 1.0 ? prod_y_before : 1.0);
        if (err_x < 0.0) err_x = -err_x;
        if (err_y < 0.0) err_y = -err_y;
        /* F_d2 matches F_after identically (C^0 handoff) and error stays <= 1.5% when axis ratio unchanged */
        assert(f_d2 == f_after);
        assert(err_x <= 0.015 || err_y <= 0.015);
    }

    /* When BOTH X and Y pan simultaneously (2-axis diagonal pan), shared m pulls down <= 152 */
    int16_t cur_y = 0;
    for (uint32_t p = 0u; p < 15u; ++p) {
        int16_t x2[5], y2[5];
        for (uint32_t k = 0u; k < 5u; ++k) {
            if (cur < 17000) cur = (int16_t)(cur + 180);
            if (cur_y < 17000) cur_y = (int16_t)(cur_y + 180);
            x2[k] = cur;
            y2[k] = cur_y;
        }
        build_rx_packet(rx, x2, y2, z);
        rx[0x10u] = 0x02u;
        rx[0x28u] = 0x02u;
        lvr_c_on_rx_scatter(rx, 5u);
    }
    assert(g_host_state.pan_active[0] == 1u && g_host_state.pan_active[1] == 1u);
    assert(g_host_state.mode_byte_u8 >= 96u && g_host_state.mode_byte_u8 <= 152u);

    /* Test BVR9 458[axis] raw-gyro FastPan (bvr_st == 3) while wall-pinned at 19200 (100% stroke) */
    reset_env(1u, 0u);
    const int16_t wall[5] = { 19200, 19200, 19200, 19200, 19200 };
    build_rx_packet(rx, wall, z, z);
    rx[0x10u] = 0x03u; /* BVR9 raw-gyro FastPan on X */
    lvr_c_on_rx_scatter(rx, 5u);
    for (uint32_t t = 0u; t < 8u; ++t) {
        memset(rx, 0, sizeof(rx));
        put_s16(rx + 0x14u, 19200);
        rx[0x10u] = 0x03u;
        lvr_c_on_rx_scatter(rx, 1u);
    }
    assert(g_host_state.pan_active[0] == 1u); /* Caught despite Hall wall clamp! */

    /* Test BVR9 458[axis] == 1 (Still) raises enter_th_q4 by +25% (1760 -> 2200) and cancels passive leak */
    reset_env(1u, 0u);
    /* Ramp +125 counts/8ms (ema approaches 2000: > 1760 nominal, < 2200 Still threshold) */
    int16_t sp = 0;
    for (uint32_t t = 0u; t < 15u; ++t) {
        sp = (int16_t)(sp + 125);
        memset(rx, 0, sizeof(rx));
        put_s16(rx + 0x14u, sp);
        rx[0x10u] = 0x01u; /* BVR9 confirms Still */
        lvr_c_on_rx_scatter(rx, 1u);
    }
    assert(g_host_state.pan_active[0] == 0u);

    /* Passive spring recentering (15000 -> 14546 -> 14105 ...) produces ~0 deconvolved velocity */
    reset_env(1u, 0u);
    int16_t dec_pos = 15000;
    memset(rx, 0, sizeof(rx));
    put_s16(rx + 0x14u, dec_pos);
    rx[0x10u] = 0x01u;
    lvr_c_on_rx_scatter(rx, 1u);
    for (uint32_t t = 0u; t < 12u; ++t) {
        dec_pos = (int16_t)(((int32_t)dec_pos * (1024 - 31) + 512) / 1024);
        memset(rx, 0, sizeof(rx));
        put_s16(rx + 0x14u, dec_pos);
        rx[0x10u] = 0x01u;
        lvr_c_on_rx_scatter(rx, 1u);
        assert(g_host_state.pan_active[0] == 0u);
    }
}

static void test_pan_slew_walk_and_feff_modulation(void) {
    reset_env(2u, 0u); /* Active I.S. */
    uint8_t rx[152];
    uint8_t tx[152];
    const int16_t z[5] = { 0, 0, 0, 0, 0 };

    for (uint32_t p = 0u; p < 45u; ++p) {
        build_rx_packet(rx, z, z, z);
        lvr_c_on_rx_scatter(rx, 4u);
    }
    assert(g_host_state.pow_on == 1000u);

    /* 1. ~1.953 Hz walking waveform across 3 full 64-tick windows (192 samples) */
    static const int16_t k_sin_q16[17] = {
          0,  1606,  3196,  4756,  6270,  7723,  9102, 10394,
      11585, 12665, 13623, 14449, 15137, 15679, 16069, 16305, 16384
    };
    for (uint32_t step = 0u; step < 192u; ++step) {
        const uint32_t ph = step & 63u;
        int32_t s_q14;
        if (ph <= 16u) s_q14 = k_sin_q16[ph];
        else if (ph <= 32u) s_q14 = k_sin_q16[32u - ph];
        else if (ph <= 48u) s_q14 = -k_sin_q16[ph - 32u];
        else s_q14 = -k_sin_q16[64u - ph];
        const int16_t y_walk = (int16_t)((1200 * s_q14) >> 14);
        memset(rx, 0, sizeof(rx));
        put_s16(rx + 0x2cu, y_walk);
        lvr_c_on_rx_scatter(rx, 1u);
    }
    assert(g_host_state.walk_detected == 1u);

    /* 2. Timed-crossing walking detector: positive controls (1.8, 1.953, 2.2, 2.5 Hz) */
    static const double k_pos_hz[4] = { 1.8, 1.953, 2.2, 2.5 };
    for (uint32_t hi = 0u; hi < 4u; ++hi) {
        reset_env(2u, 0u);
        for (uint32_t step = 0u; step < 300u; ++step) {
            const double t = (double)step * 0.008;
            const int16_t y_w = (int16_t)(1200.0 * sin(2.0 * 3.14159265358979323846 * k_pos_hz[hi] * t));
            memset(rx, 0, sizeof(rx));
            put_s16(rx + 0x2cu, y_w);
            lvr_c_on_rx_scatter(rx, 1u);
        }
        assert(g_host_state.walk_detected == 1u);
    }

    /* 3. Negative control: 7.8125 Hz high-frequency vibration clears/rejects walking */
    for (uint32_t step = 0u; step < 192u; ++step) {
        const uint32_t ph = (step & 15u) * 4u;
        int32_t s_q14;
        if (ph <= 16u) s_q14 = k_sin_q16[ph];
        else if (ph <= 32u) s_q14 = k_sin_q16[32u - ph];
        else if (ph <= 48u) s_q14 = -k_sin_q16[ph - 32u];
        else s_q14 = -k_sin_q16[64u - ph];
        const int16_t y_vib = (int16_t)((450 * s_q14) >> 14);
        memset(rx, 0, sizeof(rx));
        put_s16(rx + 0x2cu, y_vib);
        lvr_c_on_rx_scatter(rx, 1u);
    }
    assert(g_host_state.walk_detected == 0u);

    /* 4. Negative controls: 4.5 Hz vibration, tiny amplitude (< th_walk), steady 1-way pan */
    reset_env(2u, 0u);
    for (uint32_t step = 0u; step < 250u; ++step) {
        const double t = (double)step * 0.008;
        const int16_t y_vib45 = (int16_t)(800.0 * sin(2.0 * 3.14159265358979323846 * 4.5 * t));
        memset(rx, 0, sizeof(rx));
        put_s16(rx + 0x2cu, y_vib45);
        lvr_c_on_rx_scatter(rx, 1u);
    }
    assert(g_host_state.walk_detected == 0u);

    reset_env(2u, 0u);
    for (uint32_t step = 0u; step < 250u; ++step) {
        const double t = (double)step * 0.008;
        const int16_t y_tiny = (int16_t)(100.0 * sin(2.0 * 3.14159265358979323846 * 2.0 * t));
        memset(rx, 0, sizeof(rx));
        put_s16(rx + 0x2cu, y_tiny);
        lvr_c_on_rx_scatter(rx, 1u);
    }
    assert(g_host_state.walk_detected == 0u);

    reset_env(2u, 0u);
    {
        int16_t px = 0;
        for (uint32_t step = 0u; step < 250u; ++step) {
            if (px < 19000) px = (int16_t)(px + 75);
            memset(rx, 0, sizeof(rx));
            put_s16(rx + 0x14u, px);
            lvr_c_on_rx_scatter(rx, 1u);
        }
    }
    assert(g_host_state.walk_detected == 0u);

    /* 5. Walking hold timeout: latches for ~2.0 s (250 ticks), then clears cleanly */
    reset_env(2u, 0u);
    for (uint32_t step = 0u; step < 192u; ++step) {
        const double t = (double)step * 0.008;
        const int16_t y_w = (int16_t)(1200.0 * sin(2.0 * 3.14159265358979323846 * 1.953 * t));
        memset(rx, 0, sizeof(rx));
        put_s16(rx + 0x2cu, y_w);
        lvr_c_on_rx_scatter(rx, 1u);
    }
    assert(g_host_state.walk_detected == 1u);
    for (uint32_t step = 0u; step < 260u; ++step) {
        memset(rx, 0, sizeof(rx));
        lvr_c_on_rx_scatter(rx, 1u);
    }
    assert(g_host_state.walk_detected == 0u);

    /* Re-settle pow_on for pan slew + bidirectional Focus-Point VR slew verification */
    reset_env(2u, 0u);
    for (uint32_t p = 0u; p < 45u; ++p) {
        build_rx_packet(rx, z, z, z);
        lvr_c_on_rx_scatter(rx, 4u);
    }
    /* Ramp steady horizontal pan (+180 Hall counts per 8 ms subtick) across 20 packets;
     * verify downward Focus-Point VR slew <= 1500 Q16 (<= 2.29% per packet)! */
    int16_t cur = 0;
    uint32_t prev_fp_x = g_host_state.fp_gain_q16[0];
    int32_t max_dn_fp_q16 = 0;
    for (uint32_t p = 0u; p < 20u; ++p) {
        int16_t x[5];
        for (uint32_t k = 0u; k < 5u; ++k) {
            if (cur < 17000) cur = (int16_t)(cur + 180);
            x[k] = cur;
        }
        build_rx_packet(rx, x, z, z);
        lvr_c_on_rx_scatter(rx, 5u);
        int32_t dn = (int32_t)prev_fp_x - (int32_t)g_host_state.fp_gain_q16[0];
        if (dn > max_dn_fp_q16) max_dn_fp_q16 = dn;
        prev_fp_x = g_host_state.fp_gain_q16[0];
    }
    assert(max_dn_fp_q16 > 0 && max_dn_fp_q16 <= 1500);
    assert(g_host_state.pan_active[0] == 1u);
    assert(g_host_state.pan[0] < 950u);
    assert(g_host_state.gain_q16 < 45000u);

    memset(tx, 0, sizeof(tx));
    put_s16(tx + 0x42u, 800);
    tx[0x60u] = 0x04u;
    put_s16(tx + 0x62u, 1200);
    put_s16(tx + 0x64u, -900);
    lvr_c_on_tx_resp3(tx);
    const uint16_t f_mod = get_u16(tx + 0x42u);
    assert(f_mod >= 0x0080u && f_mod < 600u);
    assert(get_s16(tx + 0x62u) > 0 && get_s16(tx + 0x62u) < 900);
    assert(get_s16(tx + 0x64u) == -900); /* Per-axis Focus-Point VR leaves stationary Y intact */

    /* Continuous Focus-Point VR recovery: max single-frame AF step < 2.5% on pan exit */
    int16_t prev_af_x = get_s16(tx + 0x62u);
    const int16_t settled[5] = { 4000, 4000, 4000, 4000, 4000 };
    int32_t max_af_step = 0;
    for (uint32_t p = 0u; p < 60u; ++p) {
        build_rx_packet(rx, settled, z, z);
        lvr_c_on_rx_scatter(rx, 4u);
        memset(tx, 0, sizeof(tx));
        put_s16(tx + 0x42u, 800);
        tx[0x60u] = 0x04u;
        put_s16(tx + 0x62u, 1200);
        put_s16(tx + 0x64u, -900);
        lvr_c_on_tx_resp3(tx);
        int16_t cur_af_x = get_s16(tx + 0x62u);
        int32_t step = cur_af_x - prev_af_x;
        if (step < 0) step = -step;
        if (step > max_af_step) max_af_step = step;
        prev_af_x = cur_af_x;
    }
    assert(max_af_step < 30); /* < 2.5% of 1200 per frame! */
    assert(prev_af_x == 1200);
    assert(g_host_state.pan_active[0] == 0u);
    assert(g_host_state.pan[0] == 1000u);
    assert(g_host_state.gain_q16 >= 65000u);
}

static uint32_t g_rng_seed = 53u;
static uint32_t next_rand(void) {
    g_rng_seed = 1664525u * g_rng_seed + 1013904223u;
    return g_rng_seed >> 8;
}

static void test_fuzz_200k(void) {
    static const int16_t k_hall[8] = { -32768, -32767, 32767, 0, 11520, 13440, 19200, -19200 };
    static const uint16_t k_focal[4] = { 0u, 16u, 800u, 65535u };
    static const uint32_t k_dt[4] = { 0u, 1u, 5u, 255u };
    uint8_t rx[152];
    uint8_t tx[152];

    reset_env(1u, 0u);
    g_host_cmd18_cb = host_cmd18_handler;
    g_cmd18_auto_dispatch_d2 = 1u;

    for (uint32_t k = 0u; k < 200000u; ++k) {
        memset(rx, 0, sizeof(rx));
        memset(tx, 0, sizeof(tx));
        g_host_hdr.profile = next_rand() % 4u;
        g_host_hdr.backend = next_rand() % 3u;
        g_host_movie_mode  = next_rand() % 2u;
        g_host_resolved_vr = next_rand() % 4u;
        g_host_cpu_lens    = next_rand() % 3u;
        g_host_ecc0_21     = (uint8_t)(next_rand() & 0x04u);
        g_host_ecc0_22     = (uint8_t)(next_rand() & 0x80u);
        g_host_focal_q124  = k_focal[next_rand() % 4u];
        g_host_v1_dedup_a  = (uint8_t)(next_rand() & 1u);
        g_host_v1_pkt_a[0] = 2u;
        rx[0x0eu]          = (next_rand() % 16u == 0u) ? 0x84u : 0x04u;
        rx[0x10u]          = (uint8_t)(next_rand() & 0x13u);
        rx[0x28u]          = (uint8_t)(next_rand() & 0x13u);
        rx[0x40u]          = (uint8_t)(next_rand() & 0x13u);

        for (uint32_t i = 0u; i < 3u; ++i) {
            for (uint32_t j = 0u; j < 5u; ++j) {
                put_s16(rx + 0x14u + i * 0x18u + j * 2u, k_hall[next_rand() % 8u]);
            }
        }
        lvr_c_on_rx_scatter(rx, k_dt[next_rand() % 4u]);
        assert(g_host_state.gain_q16 >= 22938u && g_host_state.gain_q16 <= 65536u);
        assert(g_host_state.gain_axis_q16[0] >= 22938u && g_host_state.gain_axis_q16[0] <= 65536u);
        assert(g_host_state.gain_axis_q16[1] >= 22938u && g_host_state.gain_axis_q16[1] <= 65536u);
        assert(g_host_state.gain_axis_q16[2] >= 22938u && g_host_state.gain_axis_q16[2] <= 65536u);
        assert(g_host_state.d2_cooldown <= 2u);
        assert(g_host_state.sent_wx >= 64u && g_host_state.sent_wx <= 256u);
        assert(g_host_state.sent_wy >= 64u && g_host_state.sent_wy <= 256u);

        put_s16(tx + 0x42u, (int16_t)g_host_focal_q124);
        tx[0x60u] = 6u;
        put_s16(tx + 0x62u, 32767);
        put_s16(tx + 0x64u, (int16_t)-32768);
        lvr_c_on_tx_resp3(tx);
        assert(get_u16(tx + 0x42u) <= g_host_focal_q124);

        const uint8_t hi = (uint8_t)(next_rand() & 0xf0u);
        tx[4] = (uint8_t)(hi | 0x04u);
        tx[5] = 0x80u;
        tx[6] = 0x33u;
        tx[7] = 0x44u;
        lvr_c_on_tx_resp5(tx);
        assert((tx[4] & 0xf0u) == hi);
        assert(tx[6] == 0x33u && tx[7] == 0x44u);
        if (g_host_resolved_vr != 2u || g_host_movie_mode != 1u || g_host_hdr.profile == 0u) {
            assert(tx[4] == (uint8_t)(hi | 0x04u) && tx[5] == 0x80u);
        }
    }
}

int main(void) {
    test_predicate_isolation();
    test_cold_start_and_audit_counterexamples();
    test_powon_monotonic_no_dip();
    test_zoom_no_state_reset();
    test_focal_0f_scalar_tracking();
    test_boost_pan_below_85_pct();
    test_clip_slew_rate_s5m2x();
    test_active_walk_pan_focal_lerp();
    test_pan_quiet_consecutive_reset();
    test_no_double_attenuation();
    test_lut_24_anchor_accuracy();
    test_powon_stationary_and_stroke_knees();
    test_independent_d2_weights_and_bvr9_fusion();
    test_pan_slew_walk_and_feff_modulation();
    test_fuzz_200k();
    printf("All zf-lumix-vr v0.3.0 EL1 unit, dual-LUT, D2 slew, walk & 200k fuzz tests PASSED (ASan + UBSan clean).\n");
    return 0;
}
