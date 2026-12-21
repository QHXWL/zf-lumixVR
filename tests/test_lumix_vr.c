/* test_lumix_vr.c - Standalone host unit & 200k fuzz tests for zf-lumix-vr EL1 logic.
 * Run with:
 *   cc -std=c11 -Wall -Wextra -Werror -DZF_LVR_HOST -fsanitize=address,undefined \
 *      src/cave/lvr_cave.c tests/test_lumix_vr.c -o build/test_lumix_vr && ./build/test_lumix_vr
 */
#include <assert.h>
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
    uint32_t walk_zc_cnt[3];
    uint32_t walk_win_ticks;
    uint32_t walk_detected;
    uint32_t gain_q16;
    uint32_t max_stroke_pct;
    uint32_t valid_rx_seen;
    uint32_t cfg_sig;
    int8_t   walk_sign[3];
    uint8_t  last_valid_taps;
    uint32_t pad[19];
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
    g_host_hdr.magic   = 0x5a4c5652u;
    g_host_hdr.profile = profile;
    g_host_hdr.backend = backend;
    g_host_hdr.flags   = 1u;
    g_host_movie_mode  = 1u;  /* Movie */
    g_host_resolved_vr = 2u;  /* Sport */
    g_host_cpu_lens    = 1u;  /* Z-mount non-VR CPU lens (e.g. 24-120 f/4 S) */
    g_host_ecc0_21     = 0x00u;
    g_host_ecc0_22     = 0x04u; /* bit 7 (cap 0x30 VR) == 0 */
    g_host_focal_q124  = 800u;  /* 50.0 mm */
    g_host_v1_dedup_a  = 1u;
    g_host_v1_dedup_b  = 1u;
}

static void test_predicate_isolation(void) {
    uint8_t tx[152];

    /* 1. Strict ResolvedVR == 2 matrix across D2 (resp=4) and D3 (resp=5) */
    for (uint32_t rv = 0u; rv < 4u; ++rv) {
        reset_env(1u, 2u);
        g_host_resolved_vr = rv;
        memset(tx, 0, sizeof(tx));
        tx[4] = 0x04u;
        tx[5] = 0x80u;
        lvr_c_on_tx_resp4(tx);
        if (rv == 2u) {
            assert(tx[4] == 0x0fu && tx[5] == 168u);
        } else {
            assert(tx[4] == 0x04u && tx[5] == 0x80u);
        }

        tx[4] = 0x64u;
        tx[5] = 0x80u;
        lvr_c_on_tx_resp5(tx);
        if (rv == 2u) {
            assert(tx[4] == 0x6fu && tx[5] == 168u);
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

    /* 6. Genuine non-CPU manual lens (cpu_lens==0, zero VR bits, even with focal_q124==0) activates */
    reset_env(1u, 2u);
    g_host_cpu_lens = 0u;
    g_host_ecc0_21 = 0x00u;
    g_host_ecc0_22 = 0x00u;
    g_host_focal_q124 = 0u;
    tx[4] = 0x04u;
    tx[5] = 0x80u;
    lvr_c_on_tx_resp4(tx);
    assert(tx[4] == 0x0fu && tx[5] == 168u);

    /* 7. Builder resp=5 (D3 00) preserves upper flags w25 (0x64 -> 0x6F, 0x54 -> 0x51) */
    reset_env(3u, 2u);
    tx[4] = 0x64u;
    tx[5] = 0x80u;
    lvr_c_on_tx_resp5(tx);
    assert(tx[4] == 0x6fu && tx[5] == 236u);
    assert((g_host_hdr.last_cmd_mode & 0xffffu) == ((0x6fu << 8) | 236u));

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

    /* 7. Diagnostic mode code reflects requested backend (0x01, 0x02, or 168/236) & invalidates V1 dedup on switch */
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
    assert(((g_host_hdr.diag_telemetry >> 16) & 0xffu) == 168u);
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
    assert(g_host_state.base[0] == 988u);
    assert(g_host_state.cent[0] == 988u);
    assert(g_host_state.clip[0] == 1000u);
    assert(g_host_state.pan[0]  == 1000u);
    assert(g_host_state.integ[0] == 988u);
    assert(g_host_state.gain_q16 >= 65500u);

    /* Hold sensor at 78% stroke (15000 / 19200 = 781 permille > 60% Cent & > 70% Clip) */
    const int16_t hi[5] = { 15000, 15000, 15000, 15000, 15000 };
    for (uint32_t p = 0u; p < 5u; ++p) {
        build_rx_packet(rx, hi, z, z);
        lvr_c_on_rx_scatter(rx, 4u);
    }
    assert(g_host_state.cent[0] < 988u && g_host_state.cent[0] >= 960u);
    assert(g_host_state.clip[0] < 1000u && g_host_state.clip[0] >= 940u);
    assert(g_host_state.gain_q16 < 62000u);
}

static void test_pan_slew_walk_and_feff_modulation(void) {
    reset_env(2u, 0u); /* Active I.S. */
    uint8_t rx[152];
    uint8_t tx[152];
    const int16_t z[5] = { 0, 0, 0, 0, 0 };

    for (uint32_t p = 0u; p < 30u; ++p) {
        build_rx_packet(rx, z, z, z);
        lvr_c_on_rx_scatter(rx, 4u);
    }
    assert(g_host_state.pow_on == 1000u);

    /* 1. Physically representative ~1.953 Hz walking waveform at 125 Hz (64-sample = 512 ms period,
     * amplitude 1200 Hall counts = 6.25% stroke) evaluated across 3 full 64-tick windows (192 samples):
     */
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
        put_s16(rx + 0x2cu, y_walk); /* Vertical Y walking bounce */
        lvr_c_on_rx_scatter(rx, 1u);
    }
    assert(g_host_state.walk_detected == 1u);

    /* 2. Negative control: 7.8125 Hz vibration (16-sample period at 125 Hz -> 8 reversals / 64 ticks)
     * across 3 full 64-tick windows MUST NOT be classified as walking!
     */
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

    /* Ramp steady horizontal pan (+180 Hall counts per 8 ms subtick) across 20 packets */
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
    assert(get_s16(tx + 0x64u) < 0 && get_s16(tx + 0x64u) > -700);

    const int16_t settled[5] = { 4000, 4000, 4000, 4000, 4000 };
    for (uint32_t p = 0u; p < 36u; ++p) {
        build_rx_packet(rx, settled, z, z);
        lvr_c_on_rx_scatter(rx, 4u);
    }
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
        rx[0x0eu]          = (next_rand() % 16u == 0u) ? 0x84u : 0x04u;

        for (uint32_t i = 0u; i < 3u; ++i) {
            for (uint32_t j = 0u; j < 5u; ++j) {
                put_s16(rx + 0x14u + i * 0x18u + j * 2u, k_hall[next_rand() % 8u]);
            }
        }
        lvr_c_on_rx_scatter(rx, k_dt[next_rand() % 4u]);
        assert(g_host_state.gain_q16 >= 22938u && g_host_state.gain_q16 <= 65536u);

        put_s16(tx + 0x42u, (int16_t)g_host_focal_q124);
        tx[0x60u] = 6u;
        put_s16(tx + 0x62u, 32767);
        put_s16(tx + 0x64u, (int16_t)-32768);
        lvr_c_on_tx_resp3(tx);
        assert(get_u16(tx + 0x42u) <= g_host_focal_q124);

        const uint8_t hi = (uint8_t)(next_rand() & 0xf0u);
        tx[4] = (uint8_t)(hi | 0x04u);
        tx[5] = 0x80u;
        lvr_c_on_tx_resp5(tx);
        assert((tx[4] & 0xf0u) == hi);
        if (g_host_resolved_vr != 2u || g_host_movie_mode != 1u || g_host_hdr.profile == 0u) {
            assert(tx[4] == (uint8_t)(hi | 0x04u) && tx[5] == 0x80u);
        }
    }
}

int main(void) {
    test_predicate_isolation();
    test_cold_start_and_audit_counterexamples();
    test_powon_stationary_and_stroke_knees();
    test_pan_slew_walk_and_feff_modulation();
    test_fuzz_200k();
    printf("All zf-lumix-vr EL1 unit, counterexample & 200k fuzz tests PASSED (ASan + UBSan clean).\n");
    return 0;
}
