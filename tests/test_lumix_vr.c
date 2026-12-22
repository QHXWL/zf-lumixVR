/* Host ASan/UBSan verification & fault-injection suite for L3.1 observation-only controller. */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define ZF_L3_HOST
#define ZF_L3_HOST_LOCK_TEST
#include "../src/cave/l3_cave.c"

#undef assert
#include <assert.h>

L3CaveHdr g_host_hdr;
L3State   g_host_state;
uint32_t  g_host_movie_mode;
uint32_t  g_host_resolved_vr;
uint32_t  g_host_cpu_lens;
uint8_t   g_host_ecc0_21;
uint8_t   g_host_ecc0_22;
uint16_t  g_host_focal_q124;
uint64_t  g_host_now_us;
static uint8_t s_emdm_buf[0x0b00];
const uint8_t *g_host_emdm_cache = s_emdm_buf;
uint8_t   g_host_f2_reply[256];

static uint32_t s_f1_target_va;
static uint8_t  s_f1_enabled;
static int32_t  s_sim_384[3] = { 12000, -8500, 4200 };
static uint32_t s_sim_516[2] = { 6144u, 6144u };
static int      s_drop_io = 0;
static int      s_drop_cb = 0;
static uint64_t s_delay_next_cb_us = 0ULL;
static int      s_cb_err = 0;
static int      s_bad_f2_cal = 0;
static int      s_vrlock_held = 0;
static uint32_t s_enq_this_call = 0u;
static uint32_t s_push_calls = 0u;
static uint32_t s_enq_calls = 0u;
static uint32_t s_max_inflight = 0u;
static uint32_t s_d7_attempts = 0u;

/* Async BVRSVC FIFO ring mock (tracks vrLockObj ownership + supports delayed late callbacks). */
typedef struct {
    uint64_t ready_us;
    uint32_t cmd;
    uint32_t addr;
    uint32_t len;
    uint8_t *dst;
    uint8_t  f1_en;
    uint32_t f1_va;
    void   (*cb)(uint32_t, const uint32_t *);
} MockRingEntry;

static MockRingEntry s_ring[8];
static uint32_t s_ring_rd = 0u;
static uint32_t s_ring_wr = 0u;

static void write_le16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void write_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

static int mock_ring_push_common(uint32_t cmd, const void *pkt_v, uint32_t len, uint64_t cb) {
    assert(len == 0x30u);
    assert(cb != 0u);
    s_enq_this_call++;
    if (cmd == 9u) { s_d7_attempts++; return 0; }
    if (s_drop_io) return 0;
    const uint32_t used = s_ring_wr - s_ring_rd;
    assert(used < 8u);
    MockRingEntry *e = &s_ring[s_ring_wr & 7u];
    memset(e, 0, sizeof(*e));

    const uint8_t *pkt = (const uint8_t *)pkt_v;
    uint64_t lat = 6000ULL;
    if (s_delay_next_cb_us > 0ULL) {
        lat = s_delay_next_cb_us;
        s_delay_next_cb_us = 0ULL;
    }
    if (cmd == BVRSVC_CMD_F1_WRITE) {
        const uint32_t addr = rd_u32_le(pkt + 4u);
        const uint32_t n    = rd_u32_le(pkt + 8u);
        uint64_t ptr_u64 = (uint64_t)rd_u32_le(pkt + 0x18u) | ((uint64_t)rd_u32_le(pkt + 0x1cu) << 32);
        const uint8_t *body = (const uint8_t *)(uintptr_t)ptr_u64;
        assert(addr == BVR9_F1_WIN_ADDR && n == 5u);
        e->f1_en = body[0];
        e->f1_va = ((uint32_t)body[1] << 24) | ((uint32_t)body[2] << 16) |
                   ((uint32_t)body[3] <<  8) | (uint32_t)body[4];
        e->cmd = cmd; e->addr = addr; e->len = n; e->dst = NULL;
    } else if (cmd == BVRSVC_CMD_F2_READ) {
        const uint32_t addr = rd_u32_le(pkt + 4u);
        const uint32_t n    = rd_u32_le(pkt + 8u);
        uint64_t dst_u64 = (uint64_t)rd_u32_le(pkt + 0x20u) | ((uint64_t)rd_u32_le(pkt + 0x24u) << 32);
        assert(dst_u64 != 0u);
        e->cmd = cmd; e->addr = addr; e->len = n; e->dst = (uint8_t *)(uintptr_t)dst_u64;
    } else {
        return 0;
    }
    e->cb       = (void (*)(uint32_t, const uint32_t *))(uintptr_t)cb;
    uint64_t start_us = g_host_now_us;
    if (s_ring_wr > s_ring_rd) {
        const uint64_t prev_end = s_ring[(s_ring_wr - 1u) & 7u].ready_us;
        if (prev_end > start_us) start_us = prev_end; /* BVRSVC single-task FIFO serialization */
    }
    e->ready_us = start_us + lat;
    s_ring_wr++;
    if ((s_ring_wr - s_ring_rd) > s_max_inflight) s_max_inflight = (s_ring_wr - s_ring_rd);
    return 1;
}

static int mock_enqueue(uint32_t cmd, const void *pkt_v, uint32_t len, uint64_t cb) {
    /* Public 0x40E82F4C acquires non-recursive vrLockObj 0x0A03CA0C48 -> MUST NOT be called while held! */
    assert(!s_vrlock_held);
    s_enq_calls++;
    return mock_ring_push_common(cmd, pkt_v, len, cb);
}

static int mock_push(uint32_t cmd, uint32_t len, const void *pkt_v, uint64_t cb) {
    /* Leaf ring push 0x40E82D64 acquires only 0x0A03CA0430 -> lock-safe when vrLockObj IS held! */
    assert(s_vrlock_held);
    s_push_calls++;
    return mock_ring_push_common(cmd, pkt_v, len, cb);
}

static void mock_pump_bvrsvc(uint64_t target_us) {
    while (s_ring_rd != s_ring_wr) {
        MockRingEntry *head = &s_ring[s_ring_rd & 7u];
        if (head->ready_us > target_us) break;
        MockRingEntry cur = *head;
        s_ring_rd++;
        g_host_now_us = cur.ready_us;
        if (s_drop_cb) {
            continue; /* Simulate genuinely lost callback */
        }
        if (cur.cmd == BVRSVC_CMD_F1_WRITE) {
            s_f1_enabled   = cur.f1_en;
            s_f1_target_va = cur.f1_va;
        } else if (cur.cmd == BVRSVC_CMD_F2_READ) {
            memset(g_host_f2_reply, 0, sizeof(g_host_f2_reply));
            if (cur.addr == BVR9_EMDM_CAL_ADDR) {
                assert(cur.len == BVR9_EMDM_CAL_LEN);
                if (!s_bad_f2_cal) {
                    write_le16(g_host_f2_reply + 0x00u, 0u);
                    write_le16(g_host_f2_reply + 0x0eu, 23437u);
                    write_le16(g_host_f2_reply + 0x10u, (uint16_t)(int16_t)-1950);
                    write_le16(g_host_f2_reply + 0x12u, 37200u);
                }
            } else if (cur.addr == BVR9_F2_WIN_ADDR) {
                assert(s_f1_enabled == 1u && cur.len == 4u);
                if (s_f1_target_va == BVR9_AX0_516_VA) write_le32(g_host_f2_reply, s_sim_516[0]);
                else if (s_f1_target_va == BVR9_AX1_516_VA) write_le32(g_host_f2_reply, s_sim_516[1]);
                else if (s_f1_target_va == BVR9_AX0_384_VA) write_le32(g_host_f2_reply, (uint32_t)s_sim_384[0]);
                else if (s_f1_target_va == BVR9_AX1_384_VA) write_le32(g_host_f2_reply, (uint32_t)s_sim_384[1]);
                else if (s_f1_target_va == BVR9_AX2_384_VA) write_le32(g_host_f2_reply, (uint32_t)s_sim_384[2]);
            }
            memcpy(cur.dst, g_host_f2_reply, cur.len);
        }
        uint32_t res[2] = { s_cb_err ? 0u : 1u, 0u };
        s_enq_this_call = 0u;
        /* Stock 0x40E83430 holds vrLockObj 0x0A03CA0C48 and passes w0 = 0x40E83D04(5/6) = 0x04290023! */
        s_vrlock_held = 1;
        cur.cb(ZF_BVRSVC_MAPPED_F1F2, res);
        s_vrlock_held = 0;
        assert(s_enq_this_call <= 1u);
    }
    g_host_now_us = target_us;
}

int (*g_host_enqueue_cb)(uint32_t, const void *, uint32_t, uint64_t) = mock_enqueue;
int (*g_host_push_cb)(uint32_t, uint32_t, const void *, uint64_t)    = mock_push;

static void reset_env(uint32_t mode, uint32_t span, int valid_eg_cal) {
    memset(&g_host_hdr, 0, sizeof(g_host_hdr));
    memset(&g_host_state, 0, sizeof(g_host_state));
    memset(s_emdm_buf, 0, sizeof(s_emdm_buf));
    if (valid_eg_cal) {
        write_le16(s_emdm_buf + 0x0a3cu, 23437u);
        write_le16(s_emdm_buf + 0x0a3eu, (uint16_t)(int16_t)-2000);
        write_le16(s_emdm_buf + 0x0a40u, 37500u);
    }

    g_host_hdr.magic        = L3_MAGIC;
    g_host_hdr.mode         = mode;
    g_host_hdr.span         = span;
    g_host_hdr.profile      = L3_PROF_NORMAL;
    g_host_hdr.cb_dt_min_us = 0xffffffffu;

    g_host_movie_mode  = 1u;
    g_host_resolved_vr = 2u;
    g_host_cpu_lens    = 1u;
    g_host_ecc0_21     = 0u;
    g_host_ecc0_22     = 0u;
    g_host_focal_q124  = 800u;
    g_host_now_us      = 1000000ULL;
    s_drop_io = 0;
    s_drop_cb = 0;
    s_delay_next_cb_us = 0ULL;
    s_cb_err = 0;
    s_bad_f2_cal = 0;
    s_vrlock_held = 0;
    s_f1_enabled = 0u;
    s_f1_target_va = 0u;
    s_ring_rd = 0u;
    s_ring_wr = 0u;
    s_push_calls = 0u;
    s_enq_calls = 0u;
    s_max_inflight = 0u;
    s_d7_attempts = 0u;
}

static void step_tick(const uint8_t *rx, uint64_t dt_us) {
    const uint64_t next_us = g_host_now_us + dt_us;
    mock_pump_bvrsvc(next_us);
    s_enq_this_call = 0u;
    l3_c_on_d0_done(rx);
    assert(s_enq_this_call <= 1u); /* Strictly <= 1 BVRSVC enqueue per callback! */
    assert(s_d7_attempts == 0u);   /* L3.1 strictly observation-only! */
}

static void test_passive_mode_zero_f1_zero_d7(void) {
    uint8_t rx[152];
    memset(rx, 0, sizeof(rx));
    rx[0x10u] = 1u; rx[0x28u] = 1u; rx[0x40u] = 1u;

    reset_env(L3_MODE_CAL_PASSIVE, 4000u, 1);
    for (int i = 0; i < 10; i++) step_tick(rx, 24000ULL);
    assert(g_host_hdr.f1_count == 0u);
    assert(g_host_hdr.f2_count == 1u);
    assert(g_host_hdr.cal_source == L3_CAL_SRC_BOTH);
    assert(g_host_hdr.cal_slope == -1950 && g_host_hdr.cal_bias == 37200u);
    assert(g_host_hdr.lifecycle == L3_LC_TELEM_INIT);
    assert(g_host_hdr.shadow_ticks == 0u);
    assert(g_host_hdr.cb_dt_us == 24000u);
    printf("PASS test_passive_mode_zero_f1_zero_d7 (f1=0 f2=1 cal=-1950/37200)\n");
}

static void test_p0_invalid_cal_blocks_shadow(void) {
    uint8_t rx[152];
    memset(rx, 0, sizeof(rx));
    reset_env(L3_MODE_SHADOW_R6, 4000u, 0);
    s_bad_f2_cal = 1;
    for (int i = 0; i < 20; i++) step_tick(rx, 24000ULL);
    assert((g_host_hdr.state_flags & L3_FLG_CAL_VALID) == 0u);
    assert((g_host_hdr.fault_mask & L3_FLT_CAL_INVALID) != 0u);
    assert(g_host_hdr.lifecycle == L3_LC_FAULT_LATCHED);
    assert(g_host_hdr.shadow_ticks == 0u);
    assert(g_host_hdr.f1_count == 0u); /* Refuses even F1 polling without valid cal */
    printf("PASS test_p0_invalid_cal_blocks_shadow (lc=%u fault=0x%x shadow=0)\n",
           g_host_hdr.lifecycle, g_host_hdr.fault_mask);
}

static void test_p0_stale_gyro_watchdog_and_recovery(void) {
    uint8_t rx[152];
    memset(rx, 0, sizeof(rx));
    rx[0x10u] = 1u; rx[0x28u] = 1u; rx[0x40u] = 1u;

    reset_env(L3_MODE_SHADOW_R6, 4000u, 1);
    for (int i = 0; i < 15; i++) step_tick(rx, 24000ULL);
    assert(g_host_hdr.lifecycle == L3_LC_SHADOW_ACTIVE);
    assert((g_host_hdr.state_flags & L3_FLG_MEAS_VALID) != 0u);
    assert(g_host_hdr.meas_seq >= 10u); /* cb-chained ~24..36 ms cadence! */
    assert(g_host_hdr.frame_period_us <= 36000u);
    assert(g_host_hdr.inter_axis_skew_us <= 120000u); /* Includes true Roll age when Roll skips 3/4 sweeps */
    assert(g_host_hdr.shadow_rx_max_gap == 0u);
    assert(s_push_calls > 0u && s_enq_calls > 0u); /* Proves lock-safe split: 0x40E82F4C (D0) vs 0x40E82D64 (cb)! */

    /* 1. Simulate DELAYED late callback (delivered AFTER 4-tick watchdog fires, NOT dropped!) */
    uint32_t seq_before_delay = g_host_hdr.meas_seq;
    s_delay_next_cb_us = 130000ULL; /* > 4 * 24 ms watchdog -> orphan late cb arrives later */
    for (int i = 0; i < 12; i++) step_tick(rx, 24000ULL);
    assert(g_host_hdr.meas_seq > seq_before_delay);
    assert(g_host_state.io_orphan_cnt == 0u);
    assert(g_host_state.io_inflight <= 1u);

    /* 1b. Simulate genuinely lost BVRSVC completion callback: watchdog recovers cleanly */
    uint32_t seq_before_drop = g_host_hdr.meas_seq;
    s_drop_cb = 1;
    for (int i = 0; i < 5; i++) step_tick(rx, 24000ULL);
    s_drop_cb = 0;
    for (int i = 0; i < 12; i++) step_tick(rx, 24000ULL);
    assert(g_host_hdr.meas_seq > seq_before_drop);

    /* 1c. Startup stale-gyro test: Mode 2 with valid EG cal, 0 frames ever committed -> STALE_GYRO! */
    reset_env(L3_MODE_SHADOW_R6, 4000u, 1);
    s_drop_io = 1;
    for (int i = 0; i < 25; i++) step_tick(rx, 24000ULL);
    assert(g_host_hdr.meas_seq == 0u);
    assert((g_host_hdr.fault_mask & L3_FLT_STALE_GYRO) != 0u);
    assert(g_host_hdr.lifecycle == L3_LC_FAULT_LATCHED);

    /* 1d. Negative test: mismatched stock mapped_cmd (e.g. 0x04290017 != 0x04290023) must reject! */
    reset_env(L3_MODE_SHADOW_R6, 4000u, 1);
    step_tick(rx, 24000ULL);
    assert(g_host_state.io_inflight == 1u);
    uint32_t ok_res[2] = { 1u, 0u };
    s_vrlock_held = 1;
    l3_c_on_io_done(0x04290017u, ok_res);
    s_vrlock_held = 0;
    assert((g_host_hdr.fault_mask & L3_FLT_IO_REJECT) != 0u);
    assert(g_host_state.io_stage == L3_IO_IDLE);

    /* 1e. Mid-G516 focal-epoch zoom test: focal change while G516_0_F2_WAIT in flight discards stale 516 */
    reset_env(L3_MODE_SHADOW_R6, 4000u, 1);
    s_sim_516[0] = 4096u; s_sim_516[1] = 4096u;
    step_tick(rx, 24000ULL); /* cal F2 -> G516_0 F1/F2 */
    g_host_focal_q124 = 1120u; /* zoom to 70mm mid-sweep */
    s_sim_516[0] = 5734u; s_sim_516[1] = 5734u;
    for (int i = 0; i < 6; i++) step_tick(rx, 24000ULL);
    assert(g_host_hdr.frame_516[0] == 5734u && g_host_hdr.frame_516[1] == 5734u);

    /* Restore normal running state for remaining checks */
    reset_env(L3_MODE_SHADOW_R6, 4000u, 1);
    for (int i = 0; i < 15; i++) step_tick(rx, 24000ULL);
    assert(g_host_hdr.lifecycle == L3_LC_SHADOW_ACTIVE);

    /* 2. Simulate BVRSVC cb error (res[0] != 0) */
    s_cb_err = 1;
    step_tick(rx, 24000ULL);
    assert((g_host_hdr.fault_mask & L3_FLT_IO_REJECT) != 0u);
    s_cb_err = 0;
    for (int i = 0; i < 3; i++) step_tick(rx, 24000ULL);
    assert((g_host_hdr.fault_mask & L3_FLT_IO_REJECT) == 0u);

    /* 3. Reject all new I/O for 40 callbacks: must trip STALE_GYRO and stop shadow_ticks! */
    s_drop_io = 1;
    uint32_t sh_before = g_host_hdr.shadow_ticks;
    for (int i = 0; i < 40; i++) step_tick(rx, 24000ULL);
    assert((g_host_hdr.state_flags & L3_FLG_MEAS_VALID) == 0u);
    assert((g_host_hdr.fault_mask & (L3_FLT_STALE_GYRO | L3_FLT_IO_REJECT)) ==
           (L3_FLT_STALE_GYRO | L3_FLT_IO_REJECT));
    assert(g_host_hdr.lifecycle == L3_LC_FAULT_LATCHED);
    assert(g_host_hdr.shadow_ticks - sh_before <= L3_MAX_STALE_TICKS);
    uint32_t sh_stopped = g_host_hdr.shadow_ticks;
    for (int i = 0; i < 10; i++) step_tick(rx, 24000ULL);
    assert(g_host_hdr.shadow_ticks == sh_stopped);

    /* 4. Re-enable I/O: must recover cleanly once a fresh coherent frame commits */
    s_drop_io = 0;
    for (int i = 0; i < 10; i++) step_tick(rx, 24000ULL);
    assert(g_host_hdr.lifecycle == L3_LC_SHADOW_ACTIVE);
    assert((g_host_hdr.fault_mask & L3_FLT_STALE_GYRO) == 0u);
    assert(g_host_hdr.shadow_ticks > sh_stopped);
    printf("PASS test_p0_stale_gyro_watchdog_and_recovery (period=%uus skew=%uus seq=%u)\n",
           g_host_hdr.frame_period_us, g_host_hdr.inter_axis_skew_us, g_host_hdr.meas_seq);
}

static void test_lumix_supervisor_focals_and_pan(void) {
    L3State st;
    int32_t zero3[3] = {0, 0, 0};
    uint32_t fc[3][3];

    /* 1. Active wide-angle focal ramp: 14mm -> 763, 24mm -> 458, 50mm -> 229/381/381 */
    memset(&st, 0, sizeof(st));
    l3_reset_lumix_sup(&st, L3_PROF_ACTIVE, 14u * 16u);
    l3_step_lumix_8ms(&st, L3_PROF_ACTIVE, 14u * 16u, zero3, zero3, 19200, 19200, fc);
    assert(fc[0][0] == 763u && fc[0][1] == 763u && fc[0][2] == 763u);

    l3_reset_lumix_sup(&st, L3_PROF_ACTIVE, 24u * 16u);
    l3_step_lumix_8ms(&st, L3_PROF_ACTIVE, 24u * 16u, zero3, zero3, 19200, 19200, fc);
    assert(fc[0][0] == 458u && fc[0][1] == 458u && fc[0][2] == 458u);

    l3_reset_lumix_sup(&st, L3_PROF_ACTIVE, 50u * 16u);
    l3_step_lumix_8ms(&st, L3_PROF_ACTIVE, 50u * 16u, zero3, zero3, 19200, 19200, fc);
    assert(fc[0][0] == 229u && fc[0][1] == 381u && fc[0][2] == 381u);

    /* 2. Boost stage 1/2 <= 983 cap + Roll <= 994 cap + 240mm taper (exact arm.txt match) */
    l3_reset_lumix_sup(&st, L3_PROF_BOOST, 50u * 16u);
    l3_step_lumix_8ms(&st, L3_PROF_BOOST, 50u * 16u, zero3, zero3, 19200, 19200, fc);
    assert(fc[0][0] == 19u && fc[0][1] == 381u && fc[0][2] == 381u);
    assert(fc[2][0] == 95u && fc[2][1] == 381u && fc[2][2] == 381u); /* Roll 994 -> 95 mHz */

    l3_reset_lumix_sup(&st, L3_PROF_BOOST, 200u * 16u);
    l3_step_lumix_8ms(&st, L3_PROF_BOOST, 200u * 16u, zero3, zero3, 19200, 19200, fc);
    assert(fc[0][0] == 114u && fc[2][0] == 114u && fc[0][1] == 381u);

    l3_reset_lumix_sup(&st, L3_PROF_BOOST, 240u * 16u);
    l3_step_lumix_8ms(&st, L3_PROF_BOOST, 240u * 16u, zero3, zero3, 19200, 19200, fc);
    assert(fc[0][0] == 229u && fc[2][0] == 229u && fc[0][1] == 381u);

    /* 2b. Normal Roll follows focal curve (14mm->458, 200mm->229/381) + Active Roll = 989 (229/381) */
    l3_reset_lumix_sup(&st, L3_PROF_NORMAL, 14u * 16u);
    l3_step_lumix_8ms(&st, L3_PROF_NORMAL, 14u * 16u, zero3, zero3, 19200, 19200, fc);
    assert(fc[0][0] == 458u && fc[2][0] == 458u);
    l3_reset_lumix_sup(&st, L3_PROF_ACTIVE, 14u * 16u);
    l3_step_lumix_8ms(&st, L3_PROF_ACTIVE, 14u * 16u, zero3, zero3, 19200, 19200, fc);
    assert(fc[0][0] == 763u && fc[2][0] == 229u && fc[2][1] == 381u);

    /* 2c. Exact Fine LUT (0/229 mismatches vs lut.csv: d=181->4981, d=180->4949, d=100->3004, d=40->748) */
    assert(l3_lumix_lut(181u, 1) == 4981u);
    assert(l3_lumix_lut(180u, 1) == 4949u);
    assert(l3_lumix_lut(100u, 1) == 3004u);
    assert(l3_lumix_lut(40u,  1) == 748u);
    assert(l3_lumix_lut(220u, 1) == 6131u);

    /* 2d. [BIN] 0x476890..0x476950 single scalar 60% Cent knee across all 3 axes in body-only video */
    int32_t roll50[3] = { 0, 0, 6000 }; /* 50% of 12000 -> no centering */
    int32_t roll80[3] = { 0, 0, 9600 }; /* 80% of 12000 -> half-way from 60% to 100% -> 965 */
    l3_reset_lumix_sup(&st, L3_PROF_NORMAL, 50u * 16u);
    l3_step_lumix_8ms(&st, L3_PROF_NORMAL, 50u * 16u, zero3, roll50, 19200, 19200, fc);
    assert(st.sup_prev_i[2] == 970u);
    l3_step_lumix_8ms(&st, L3_PROF_NORMAL, 50u * 16u, zero3, roll80, 19200, 19200, fc);
    assert(st.sup_prev_i[2] == 965u);

    /* 2e. Extreme INT32_MAX / INT32_MIN moving-average & pos stroke: zero signed overflow UB! */
    int32_t ext_hi[3] = { 2147483647, -2147483647 - 1, 2147483647 };
    l3_reset_lumix_sup(&st, L3_PROF_NORMAL, 50u * 16u);
    for (int s = 0; s < 20; s++) {
        l3_step_lumix_8ms(&st, L3_PROF_NORMAL, 50u * 16u, ext_hi, ext_hi, 19200, 19200, fc);
    }
    assert(st.sup_pan_active[0] == 1u && st.sup_pan_active[1] == 1u && st.sup_pan_active[2] == 1u);

    /* 3. Active Y-axis focal-dependent pan floor: 50mm -> 960, 60mm -> 930, 70mm -> 900 */
    int32_t pan_xy[3] = { 20000, 20000, 0 };
    const uint16_t exp_pan_y[3] = { 960u, 930u, 900u };
    const uint16_t test_mm[3]   = { 50u, 60u, 70u };
    for (int m = 0; m < 3; m++) {
        l3_reset_lumix_sup(&st, L3_PROF_ACTIVE, (uint16_t)(test_mm[m] * 16u));
        for (int s = 0; s < 120; s++) {
            l3_step_lumix_8ms(&st, L3_PROF_ACTIVE, (uint16_t)(test_mm[m] * 16u), pan_xy, zero3, 19200, 19200, fc);
        }
        assert(st.sup_pan_active[0] == 1u && st.sup_pan_active[1] == 1u);
        assert(st.sup_pan[0] == 900u && st.sup_pan[1] == exp_pan_y[m]);
    }

    /* 4. Sign-crossing pan-exit on rapid reversal */
    int32_t rev_xy[3] = { -40000, -40000, 0 };
    int exited = 0;
    for (int s = 0; s < 20; s++) {
        l3_step_lumix_8ms(&st, L3_PROF_ACTIVE, 50u * 16u, rev_xy, zero3, 19200, 19200, fc);
        if (st.sup_pan_active[0] == 0u) exited = 1;
    }
    assert(exited == 1);
    printf("PASS test_lumix_supervisor_focals_and_pan (14/24/50/200mm + Active panY + sign-exit)\n");
}

static void test_cohesive_lumix_detectors(void) {
    L3State st;
    int32_t zero3[3] = {0, 0, 0};
    uint32_t fc[3][3];

    /* 1. Timed Walking Detector (0x1090D8/0x106CDC): 2.0 Hz asserts, 4.5 Hz & pan reject, 1992 ms release */
    memset(&st, 0, sizeof(st));
    l3_reset_lumix_sup_ex(&st, L3_PROF_AUTO, 50u * 16u, 1000u, 1u);
    for (int k = 0; k < 200; k++) { /* 1.6 s of 2.0 Hz gait */
        double t = (double)k * 0.008;
        int32_t g[3] = { 0, (int32_t)(4000.0 * sin(2.0 * 3.141592653589793 * 2.0 * t)), 0 };
        l3_step_lumix_8ms(&st, L3_PROF_AUTO, 50u * 16u, g, zero3, 19200, 19200, fc);
    }
    assert(st.det_walk == 1u && st.walk_events >= 2u && st.det_eff_mode == 1u); /* Auto -> Active */

    /* Release after >= 1992 ms of stillness */
    for (int k = 0; k < 260; k++) { /* 2080 ms */
        l3_step_lumix_8ms(&st, L3_PROF_AUTO, 50u * 16u, zero3, zero3, 19200, 19200, fc);
    }
    assert(st.det_walk == 0u && st.walk_events == 0u);

    /* Reject 4.5 Hz vibration (half-period 111 ms < 166 ms gate) */
    l3_reset_lumix_sup_ex(&st, L3_PROF_AUTO, 50u * 16u, 1000u, 1u);
    for (int k = 0; k < 250; k++) {
        double t = (double)k * 0.008;
        int32_t g[3] = { (int32_t)(4000.0 * sin(2.0 * 3.141592653589793 * 4.5 * t)), 0, 0 };
        l3_step_lumix_8ms(&st, L3_PROF_AUTO, 50u * 16u, g, zero3, 19200, 19200, fc);
    }
    assert(st.det_walk == 0u);

    /* Reject constant steady pan (no periodic gait) */
    l3_reset_lumix_sup_ex(&st, L3_PROF_AUTO, 50u * 16u, 1000u, 1u);
    int32_t cpan[3] = { 6000, 0, 0 };
    for (int k = 0; k < 250; k++) {
        l3_step_lumix_8ms(&st, L3_PROF_AUTO, 50u * 16u, cpan, zero3, 19200, 19200, fc);
    }
    assert(st.det_walk == 0u && st.sup_pan_active[0] == 1u);

    /* 2. 25-Block Tripod Stillness + Adaptive Thermal DC Bias + 2-Tick Pickup Breakout */
    l3_reset_lumix_sup_ex(&st, L3_PROF_AUTO, 50u * 16u, 1000u, 1u);
    for (int k = 0; k < 420; k++) { /* 3.36 s of +400 DC bias + tiny +-40 ripple */
        int32_t ripple = (k & 1) ? 40 : -40;
        int32_t g[3] = { 400 + ripple, -200 + ripple, 100 };
        l3_step_lumix_8ms(&st, L3_PROF_AUTO, 50u * 16u, g, zero3, 19200, 19200, fc);
    }
    assert(st.det_tripod == 1u && st.det_eff_mode == 2u); /* Auto -> Boost lock */
    assert(fc[0][0] == 19u && fc[2][0] == 95u);          /* Boost 50mm: 19 mHz XY, 95 mHz Roll */
    assert(st.ref_off[0] >= 350 && st.ref_off[0] <= 420);
    assert(st.ref_off[1] <= -160 && st.ref_off[1] >= -220);

    /* 2 consecutive high-motion ticks immediately break tripod lock (16 ms pickup) */
    int32_t pickup[3] = { 3000, 0, 0 };
    l3_step_lumix_8ms(&st, L3_PROF_AUTO, 50u * 16u, pickup, zero3, 19200, 19200, fc);
    l3_step_lumix_8ms(&st, L3_PROF_AUTO, 50u * 16u, pickup, zero3, 19200, 19200, fc);
    assert(st.det_tripod == 0u && st.det_eff_mode == 0u); /* Back to Normal */

    /* 3. Secondary Walking Fast-Pan (68FA/C/E: 4988 / 200 ms -> telemetry byte3.bit0 ONLY;
     *    mechanical IBIS cut.asm strictly waits for 6983 primary walk pan gate!) */
    l3_reset_lumix_sup_ex(&st, L3_PROF_AUTO, 50u * 16u, 1000u, 1u);
    st.det_walk = 1u;
    st.walk_last_ev_ms = 0u;
    int32_t wpan[3] = { 5500, 0, 0 }; /* Between 4988 secondary and 6983 primary */
    for (int k = 0; k < 30; k++) { /* 240 ms */
        l3_step_lumix_8ms(&st, L3_PROF_AUTO, 50u * 16u, wpan, zero3, 19200, 19200, fc);
    }
    assert(st.sup_fast_pan[0] == 1u && st.sup_pan_active[0] == 0u);

    /* 3b. L3.1.1 Diagonal single-swing anti-double-count + 80 mm Lumix walk gate + whip rejection */
    l3_reset_lumix_sup_ex(&st, L3_PROF_AUTO, 50u * 16u, 1000u, 1u);
    for (int k = 0; k < 110; k++) {
        int32_t v = (k < 30) ? 0 : ((k < 60) ? 5000 : -5000);
        int32_t diag[3] = { v, v, 0 };
        l3_step_lumix_detectors_8ms(&st, diag);
    }
    assert(st.walk_events == 1u && st.det_walk == 0u);

    /* [BIN] 0x485A2C EEP[0x681C]=80 mm walking gate */
    l3_reset_lumix_sup_ex(&st, L3_PROF_AUTO, 85u * 16u, 1000u, 1u);
    st.det_walk = 1u;
    st.walk_last_ev_ms = 0u;
    l3_step_lumix_8ms(&st, L3_PROF_AUTO, 85u * 16u, zero3, zero3, 19200, 19200, fc);
    assert(st.det_eff_mode == 0u); /* >80 mm stays Normal */
    l3_step_lumix_8ms(&st, L3_PROF_AUTO, 80u * 16u, zero3, zero3, 19200, 19200, fc);
    assert(st.det_eff_mode == 1u); /* <=80 mm engages Active */

    /* Whip pan rejection (>18k residual never latches walking) */
    l3_reset_lumix_sup_ex(&st, L3_PROF_AUTO, 50u * 16u, 1000u, 1u);
    for (int k = 0; k < 300; k++) {
        int32_t v = ((k / 40) & 1) ? -38000 : 38000;
        int32_t whip[3] = { v, 0, 0 };
        l3_step_lumix_8ms(&st, L3_PROF_AUTO, 50u * 16u, whip, zero3, 19200, 19200, fc);
    }
    assert(st.det_walk == 0u);

    /* 3c. L3.1.1 Receiver coupled XY + zero-end-velocity guard (#4750 Boost cb 41 witness!) */
    int rx_cur[3]  = { -14644, 12480, 0 };
    int rx_goal[3] = { -15236, 11912, 0 };
    l3_guard_rx_segment(rx_cur, rx_goal, 192, 19200, 19200, -2000, 37500u, 23437u);
    assert(l3_rx_segment_ok(rx_cur, rx_goal, 192, 19200, 19200, -2000, 37500u, 23437u) == 1);
    for (int a = 0; a < 3; a++) {
        int ad = abs(rx_goal[a] - rx_cur[a]);
        int sp = max2(1, min2(127, (ad + 191) / 192));
        assert(ad <= 191 * sp); /* Guarantees tick 192 v == 0 -> 0 boundary reversals */
    }

    /* 3d. L3.1.1 Persistent 8 ms supervisor clock across 23 ms + 25 ms jittered callbacks */
    uint8_t rx_j[152];
    memset(rx_j, 0, sizeof(rx_j));
    reset_env(L3_MODE_SHADOW_R6, 19200u, 1);
    g_host_hdr.profile = L3_PROF_AUTO;
    for (int i = 0; i < 10; i++) step_tick(rx_j, 24000ULL);
    assert(g_host_hdr.lifecycle == L3_LC_SHADOW_ACTIVE);
    uint32_t t0_ms = g_host_state.sup_time_ms;
    step_tick(rx_j, 23000ULL);
    step_tick(rx_j, 25000ULL);
    assert(g_host_state.sup_time_ms - t0_ms == 48u); /* Exact 6 x 8 ms updates, ZERO drift! */

    /* 4. PowOn startup ramp (770 -> 1000 at +2 / 16 ms = 1840 ms) */
    l3_reset_lumix_sup_ex(&st, L3_PROF_AUTO, 50u * 16u, 770u, 1u);
    assert(st.sup_pow == 770u);
    l3_step_lumix_8ms(&st, L3_PROF_AUTO, 50u * 16u, zero3, zero3, 19200, 19200, fc);
    assert(st.sup_pow == 770u); /* +8 ms: odd half-step */
    l3_step_lumix_8ms(&st, L3_PROF_AUTO, 50u * 16u, zero3, zero3, 19200, 19200, fc);
    assert(st.sup_pow == 772u); /* +16 ms: +2 */
    for (int k = 0; k < 228; k++) { /* total 230 * 8 ms = 1840 ms */
        l3_step_lumix_8ms(&st, L3_PROF_AUTO, 50u * 16u, zero3, zero3, 19200, 19200, fc);
    }
    assert(st.sup_pow == 1000u);

    /* 5. Exact Boost+Walk (1,1) tier (Roll cap 991 -> 191 mHz, Cent target 940) */
    l3_reset_lumix_sup_ex(&st, L3_PROF_BOOST_WALK, 50u * 16u, 1000u, 1u);
    l3_step_lumix_8ms(&st, L3_PROF_BOOST_WALK, 50u * 16u, zero3, zero3, 19200, 19200, fc);
    assert(fc[0][0] == 19u && fc[2][0] == 191u && fc[2][1] == 381u);
    int32_t edge_x[3] = { 19200, 0, 0 };
    l3_step_lumix_8ms(&st, L3_PROF_BOOST_WALK, 50u * 16u, zero3, edge_x, 19200, 19200, fc);
    assert(st.sup_prev_i[0] == 940u);

    /* 6. Portrait orientation (ori=0) swaps vertical walking pan floor 960 from Y to X */
    l3_reset_lumix_sup_ex(&st, L3_PROF_ACTIVE, 50u * 16u, 1000u, 0u);
    int32_t pan_xy[3] = { 20000, 20000, 0 };
    for (int s = 0; s < 120; s++) {
        l3_step_lumix_8ms(&st, L3_PROF_ACTIVE, 50u * 16u, pan_xy, zero3, 19200, 19200, fc);
    }
    assert(st.sup_pan[0] == 960u && st.sup_pan[1] == 900u);

    /* 7. Extreme INT32_MAX / INT32_MIN in Auto mode with nonzero ref_off: zero UB */
    l3_reset_lumix_sup_ex(&st, L3_PROF_AUTO, 50u * 16u, 770u, 1u);
    st.ref_off[0] = 800; st.ref_off[1] = -800; st.ref_off[2] = 800;
    int32_t ext[3] = { -2147483647 - 1, 2147483647, -2147483647 - 1 };
    for (int s = 0; s < 20; s++) {
        l3_step_lumix_8ms(&st, L3_PROF_AUTO, 50u * 16u, ext, ext, 19200, 19200, fc);
    }
    assert(st.sup_pan_active[0] == 1u && st.sup_pan_active[1] == 1u);

    printf("PASS test_cohesive_lumix_detectors (Walk+Tripod+Bias+FastPan+PowOn+BoostWalk+Portrait)\n");
}

static void test_epoch_mismatch_and_fuzz(void) {
    uint8_t rx[152];
    memset(rx, 0, sizeof(rx));
    uint32_t rng = 0x13579bdfu;

    reset_env(L3_MODE_SHADOW_R6, 12000u, 1);
    for (int i = 0; i < 8; i++) step_tick(rx, 24000ULL);
    uint32_t ep0 = g_host_hdr.focal_epoch;
    g_host_focal_q124 = 1120u; /* zoom to 70 mm */
    step_tick(rx, 24000ULL);
    assert(g_host_hdr.focal_epoch == ep0 + 1u);

    /* 20,000-tick randomized ASan/UBSan shadow fuzz */
    for (int t = 0; t < 20000; t++) {
        rng = rng * 1664525u + 1013904223u;
        s_sim_384[0] = (int32_t)((rng >> 12) & 0x3ffffu) - 0x20000;
        rng = rng * 1664525u + 1013904223u;
        s_sim_384[1] = (int32_t)((rng >> 12) & 0x3ffffu) - 0x20000;
        rng = rng * 1664525u + 1013904223u;
        s_sim_384[2] = (int32_t)((rng >> 14) & 0x0ffffu) - 0x08000;
        rx[0x10u] = (uint8_t)(rng & 3u);
        rx[0x28u] = (uint8_t)((rng >> 2) & 3u);
        rx[0x40u] = (uint8_t)((rng >> 4) & 3u);
        if ((t % 1000) == 0) g_host_hdr.profile = (uint32_t)((t / 1000) % 4);
        step_tick(rx, 20000ULL + (rng % 8000u));
        assert(g_host_hdr.r6_turns == 0u);
        assert(g_host_hdr.r6_peak_act <= 19200u);
        assert(g_host_hdr.shadow_rx_max_gap == 0u);
    }
    assert(s_max_inflight == 1u && s_d7_attempts == 0u);
    printf("PASS test_epoch_mismatch_and_fuzz (20000 ticks, seq=%u, peak_act=%u, rx_gap=%u, rx_dv=%u)\n",
           g_host_hdr.meas_seq, g_host_hdr.r6_peak_act,
           g_host_hdr.shadow_rx_max_gap, g_host_hdr.shadow_rx_max_dv);
}


static void test_v041_fixes(void) {
    /* 1. Exact Panasonic S5M2X Boost 140..240 mm interpolation (144 mm -> 998, 170 -> 993, 240 -> 988) */
    assert(l3_lumix_base_i(1, 0, 0, 140u) == 999u);
    assert(l3_lumix_base_i(1, 0, 0, 144u) == 998u);
    assert(l3_lumix_base_i(1, 0, 0, 170u) == 993u);
    assert(l3_lumix_base_i(1, 0, 0, 200u) == 993u);
    assert(l3_lumix_base_i(1, 0, 0, 240u) == 988u);

    /* 2. Asymmetric live RXslot span clamping (1000 / 800) with configured 19200 span */
    uint8_t rx[152];
    memset(rx, 0, sizeof(rx));
    reset_env(L3_MODE_SHADOW_R6, 19200u, 1);
    g_host_hdr.profile = L3_PROF_NORMAL;
    g_host_hdr.cadence_ms = 8u;
    rx[0x12u] = (uint8_t)(1000 & 0xff); rx[0x13u] = (uint8_t)(1000 >> 8);
    rx[0x2au] = (uint8_t)(800 & 0xff);  rx[0x2bu] = (uint8_t)(800 >> 8);
    int16_t dg = 2000, dt = 600;
    rx[0x22u] = (uint8_t)(dg & 0xff); rx[0x23u] = (uint8_t)((dg >> 8) & 0xff);
    rx[0x24u] = (uint8_t)(dt & 0xff); rx[0x25u] = (uint8_t)((dt >> 8) & 0xff);
    rx[0x3au] = (uint8_t)(dg & 0xff); rx[0x3bu] = (uint8_t)((dg >> 8) & 0xff);
    rx[0x3cu] = (uint8_t)(dt & 0xff); rx[0x3du] = (uint8_t)((dt >> 8) & 0xff);
    for (int k = 0; k < 40; k++) {
        g_host_now_us += 8000ULL;
        l3_c_on_d0_done(rx);
        assert(g_host_hdr.live_span_x == 1000u && g_host_hdr.live_span_y == 800u);
        assert(g_host_hdr.live_span_xy == 800u);
        assert(abs(g_host_hdr.shadow_cmd[0]) <= 1000);
        assert(abs(g_host_hdr.shadow_cmd[1]) <= 800);
        assert(fits_xy_rx(g_host_hdr.shadow_cmd[0], g_host_hdr.shadow_cmd[1], 1000, 800));
    }
    assert(g_host_hdr.zero_delta_streak == 0u);

    /* 3. Zero-delta streak counter diagnostic */
    memset(rx + 0x22u, 0, 4);
    memset(rx + 0x3au, 0, 4);
    memset(rx + 0x52u, 0, 2);
    for (int k = 0; k < 40; k++) {
        g_host_now_us += 8000ULL;
        l3_c_on_d0_done(rx);
    }
    assert(g_host_hdr.zero_delta_streak == 40u);

    /* 4. P1-02 Exponential backoff on repeated F1/F2 rejections + non-zero fast-D0 recovery */
    memset(rx, 0, sizeof(rx));
    reset_env(L3_MODE_SHADOW_R6, 4000u, 1);
    s_cb_err = 1; /* force res[0] == 0 */
    for (int k = 0; k < 100; k++) {
        step_tick(rx, 8000ULL);
    }
    /* With exponential backoff (1,2,4,8,16,32,64), 100 ticks must emit far fewer than 20 F1/F2 calls! */
    assert(g_host_hdr.io_fail_count < 15u);
    assert((g_host_hdr.fault_mask & L3_FLT_IO_REJECT) != 0u);
    /* Non-zero fresh fast-D0 clears stale IO_REJECT */
    rx[0x12u] = (uint8_t)(4000 & 0xff); rx[0x13u] = (uint8_t)(4000 >> 8);
    rx[0x2au] = (uint8_t)(4000 & 0xff); rx[0x2bu] = (uint8_t)(4000 >> 8);
    rx[0x22u] = 10; rx[0x24u] = 20;
    g_host_now_us += 8000ULL;
    l3_c_on_d0_done(rx);
    assert((g_host_hdr.fault_mask & L3_FLT_IO_REJECT) == 0u);
    assert(g_host_hdr.lifecycle == L3_LC_SHADOW_ACTIVE);

    printf("PASS test_v041_fixes (Boost144=998, AsymSpan=1000/800, ZeroStreak=40, Backoff=%u<15+Recovery)\n",
           g_host_hdr.io_fail_count);
}

static void test_photo_boot_and_rapid_mode_switches(void) {
    uint8_t rx[152];
    memset(rx, 0, sizeof(rx));
    rx[0x10u] = 1u; rx[0x28u] = 1u; rx[0x40u] = 1u;

    /* 1. Cold boot in Photo mode (movie_mode == 0, no EG cal cache yet):
     *    ZERO F1/F2 enqueues, ZERO cal_f2_tried latch, ZERO STALE_GYRO, standby L1, VIDEO_MODE=0. */
    reset_env(L3_MODE_SHADOW_R6, 4000u, 0);
    g_host_hdr.cadence_ms = 8u;
    g_host_movie_mode = 0u;
    for (int i = 0; i < 40; i++) {
        step_tick(rx, 24000ULL);
        l3_c_on_bvrsvc_evt(2u);
    }
    assert(g_host_hdr.f1_count == 0u && g_host_hdr.f2_count == 0u);
    assert(g_host_hdr.cyc_d0_pushed == 0u && g_host_hdr.cycid == 0);
    assert(g_host_state.cal_f2_tried == 0u);
    assert((g_host_hdr.fault_mask & (L3_FLT_STALE_GYRO | L3_FLT_CAL_INVALID)) == 0u);
    assert((g_host_hdr.state_flags & L3_FLG_VIDEO_MODE) == 0u);
    assert(g_host_hdr.lifecycle == L3_LC_TELEM_INIT);
    assert(g_host_hdr.shadow_ticks == 0u);
    assert(g_host_hdr.cb_dt_us == 0u && g_host_hdr.cb_dt_max_us == 0u);

    /* 2. Switch Photo -> Video with 1 transient F2 cal reject: MUST retry & reach SHADOW_ACTIVE! */
    g_host_movie_mode = 1u;
    s_cb_err = 1;
    step_tick(rx, 24000ULL);
    assert(g_host_state.cal_f2_tried == 0u); /* 1 transient error must NOT permanently latch! */
    s_cb_err = 0;
    for (int i = 0; i < 15; i++) step_tick(rx, 24000ULL);
    assert(g_host_hdr.lifecycle == L3_LC_SHADOW_ACTIVE);
    assert((g_host_hdr.state_flags & (L3_FLG_VIDEO_MODE | L3_FLG_CAL_VALID | L3_FLG_SHADOW_RUN)) ==
           (L3_FLG_VIDEO_MODE | L3_FLG_CAL_VALID | L3_FLG_SHADOW_RUN));

    /* 3. Rapid Video <-> Photo lever flicks with live Hall shift, dropped/late callbacks & >100 ms gap */
    rx[0x12u] = (uint8_t)(4000 & 0xff); rx[0x13u] = (uint8_t)(4000 >> 8);
    rx[0x2au] = (uint8_t)(4000 & 0xff); rx[0x2bu] = (uint8_t)(4000 >> 8);
    for (int flick = 0; flick < 6; flick++) {
        /* Video active with fast-D0 + cyclic H1 active */
        g_host_movie_mode = 1u;
        int16_t hx = (int16_t)(flick * 250 - 500);
        rx[0x14u] = (uint8_t)(hx & 0xff); rx[0x15u] = (uint8_t)((hx >> 8) & 0xff);
        rx[0x22u] = 40; rx[0x24u] = 80;
        for (int k = 0; k < 4; k++) {
            step_tick(rx, 8000ULL);
            l3_c_on_bvrsvc_evt(4u);
        }
        assert(g_host_hdr.lifecycle == L3_LC_SHADOW_ACTIVE);
        const int32_t cyc_before = g_host_hdr.cycid;
        const uint32_t push_before = g_host_hdr.cyc_d0_pushed;

        /* Flick to Photo: cycid preserved (no acre/del churn!), ZERO cmd17 pushes, ZERO F1/F2! */
        g_host_movie_mode = 0u;
        const uint32_t f1_before = g_host_hdr.f1_count;
        const uint32_t f2_before = g_host_hdr.f2_count;
        int16_t hx_photo = (int16_t)(1200 - flick * 150);
        rx[0x14u] = (uint8_t)(hx_photo & 0xff); rx[0x15u] = (uint8_t)((hx_photo >> 8) & 0xff);
        for (int k = 0; k < 5; k++) {
            step_tick(rx, 24000ULL);
            l3_c_on_bvrsvc_evt(2u);
        }
        assert(g_host_hdr.cycid == cyc_before);
        assert(g_host_hdr.cyc_d0_pushed == push_before);
        assert(g_host_hdr.f1_count == f1_before && g_host_hdr.f2_count == f2_before);
        assert(g_host_hdr.lifecycle == L3_LC_TELEM_INIT);
        assert((g_host_hdr.fault_mask & L3_FLT_STALE_GYRO) == 0u);

        /* Late orphan F2 callback arriving during Photo mode must drain cleanly with no chaining */
        uint32_t ok_res[2] = { 1u, 0u };
        g_host_state.io_inflight = 1u;
        g_host_state.io_stage = L3_IO_AX0_F2_WAIT;
        s_vrlock_held = 1;
        l3_c_on_io_done(ZF_BVRSVC_MAPPED_F1F2, ok_res);
        s_vrlock_held = 0;
        assert(g_host_state.io_inflight == 0u && g_host_state.io_stage == L3_IO_IDLE);

        /* Flick back to Video: reseeds cleanly to live Hall hx_photo (direct_seq reset to 8ms=32 ticks, smooth ramp toward 0), zero dt spike! */
        g_host_movie_mode = 1u;
        rx[0x22u] = 0; rx[0x24u] = 0;
        step_tick(rx, 250000ULL); /* 250 ms dwell across switch */
        assert(g_host_hdr.lifecycle == L3_LC_SHADOW_ACTIVE);
        assert(g_host_hdr.cb_dt_max_us <= 100000u);
        assert(g_host_state.direct_seq == 32u); /* Proves full Shadow R6 reset on Video re-entry! */
        assert(g_host_hdr.shadow_cmd[0] > 0 && g_host_hdr.shadow_cmd[0] < hx_photo);
        assert(g_host_hdr.r6_turns == 0u);
    }

    /* 4. Unobserved rapid Video->Photo->Video gap (>100 ms with no Photo D0): reseeds cleanly */
    rx[0x14u] = (uint8_t)(900 & 0xff); rx[0x15u] = (uint8_t)(900 >> 8);
    rx[0x22u] = 0; rx[0x24u] = 0;
    step_tick(rx, 180000ULL);
    assert(g_host_hdr.cb_dt_us == 0u && g_host_hdr.cb_dt_max_us <= 100000u);
    assert(g_host_state.direct_seq == 32u);
    assert(g_host_hdr.shadow_cmd[0] > 0 && g_host_hdr.shadow_cmd[0] < 900);
    printf("PASS test_photo_boot_and_rapid_mode_switches (6 flicks, 0 Photo F1/F2/cmd17, 0 dt spike, clean Hall reseed)\n");
}

int main(void) {
    test_passive_mode_zero_f1_zero_d7();
    test_p0_invalid_cal_blocks_shadow();
    test_p0_stale_gyro_watchdog_and_recovery();
    test_lumix_supervisor_focals_and_pan();
    test_cohesive_lumix_detectors();
    test_epoch_mismatch_and_fuzz();
    test_v041_fixes();
    test_photo_boot_and_rapid_mode_switches();
    printf("ALL L3.1 HOST TESTS PASSED\n");
    return 0;
}
