/* lvr_cave.c - Freestanding EL1 Lumix-Inspired Mechanical Video VR Supervisory Cave
 * for Nikon Zf C 3.01 (0x412D0000..0x412D3FFF, 16 KiB).
 *
 * Strictly Non-VR Lenses in Movie Sport VR ONLY:
 *   - Movie mode prop 0x1F8C (0x0A03E5C3F8) == 1
 *   - Resolved VR prop 0x1F7B (0x0A03E5C3B0) == 2 (Sport)
 *   - Non-VR lens (fail-closed):
 *       * Both optical-VR capability bits MUST be clear: (ECC0[0x21] & 0x04) == 0 && (ECC0[0x22] & 0x80) == 0
 *       * AND either non-CPU manual lens (ECC0+0x48 == 0)
 *         or populated CPU lens snapshot (ECC0+0x48 == 1 && ECC0[0x26..0x27] focal_q124 != 0)
 *
 * Zero FP/SIMD/x18 instructions (-mgeneral-regs-only -ffixed-x18).
 */
#include <stdint.h>

#define LVR_CAVE_VA             UINT64_C(0x412d0000)
#define LVR_CAVE_BYTES          0x00004000u
#define LVR_MAGIC               0x5a4c5652u  /* 'ZLVR' */
#define LVR_DRAM_MIN            UINT64_C(0x0a00000000)
#define LVR_DRAM_MAX            UINT64_C(0x0a40000000)

#define ZF_PROP_MOVIE_MODE_VA   UINT64_C(0x0a03e5c3f8)
#define ZF_PROP_RESOLVED_VR_VA  UINT64_C(0x0a03e5c3b0)
#define ZF_ECC0_CAP21_VA        UINT64_C(0x0a03c9ece1)
#define ZF_ECC0_CAP22_VA        UINT64_C(0x0a03c9ece2)
#define ZF_ECC0_FOCAL_Q124_VA   UINT64_C(0x0a03c9ece6)
#define ZF_ECC0_CPU_LENS_VA     UINT64_C(0x0a03c9ed08)
#define ZF_V1_DEDUP_A_VA        UINT64_C(0x0a03ca0e24)
#define ZF_V1_DEDUP_B_VA        UINT64_C(0x0a03ca0e34)

enum {
    LVR_PROF_OFF       = 0u,
    LVR_PROF_VIDEO_STD = 1u, /* Video Normal envelope: Base 970..988, Cent 960, Pan -1/8ms -> 900 */
    LVR_PROF_ACTIVE_IS = 2u, /* Active I.S. envelope: Cent 930, Pan -2/8ms -> 900 (walk 960) */
    LVR_PROF_BOOST_IS  = 3u  /* Boost I.S. envelope: Base 999 (or 0x0F m=236 0.33 Hz), pan gated < 85% stroke */
};

enum {
    LVR_BACK_NORMAL_ENV = 0u, /* 0x01 Normal (0.602 Hz / 75% stroke knee) + 42 Hz f_eff(t) envelope */
    LVR_BACK_ACTIVE_ENV = 1u, /* 0x02 Active (1.011 Hz / 50% stroke knee) + 42 Hz f_eff(t) envelope */
    LVR_BACK_DIRECT_0F  = 2u  /* 0x0F Direct (m=168 smooth 0.76 Hz/66% knee, or m=236 0.33 Hz/92% in Boost) + f_eff */
};

typedef struct LvrCaveHdr {
    uint32_t magic;          /* +0x00: LVR_MAGIC when armed */
    uint32_t profile;        /* +0x04: LVR_PROF_* (0..3) */
    uint32_t backend;        /* +0x08: LVR_BACK_* (0..2) */
    uint32_t flags;          /* +0x0C: bit 0 = taper Focus-Point VR offset during active pan */
    uint64_t rw_pa;          /* +0x10: linear RW DRAM PA of 0x412D0000 */
    uint32_t diag_telemetry; /* +0x18: {active[31], pan[30], req_mode[23:16], gain_pct[15:8], stroke_pct[7:0]} */
    uint32_t rx_pkt_count;   /* +0x1C: live RX packet counter */
    uint32_t last_cmd_mode;  /* +0x20: {valid[31], is_d3[30], tx4[15:8], tx5[7:0]} last emitted D2/D3 */
    uint32_t last_rx_info;   /* +0x24: {valid_taps[15:8], dt_raw[7:0]} */
    uint64_t reserved[3];    /* +0x28..+0x3F */
} LvrCaveHdr;

typedef struct LvrState {
    uint32_t was_active;      /* +0x00 */
    uint32_t active_profile;  /* +0x04 */
    uint32_t pow_on;          /* +0x08: 940..1000 (+4 per 16 ms = 240 ms soft-entry) */
    uint32_t pow_div;         /* +0x0C: 1-bit 125 Hz -> 62.5 Hz divider */
    uint32_t base[3];         /* +0x10: per-axis Base[X, Y, Roll] in 770..1000 */
    uint32_t cent[3];         /* +0x1C: per-axis Cent[X, Y, Roll] in 770..1000 */
    uint32_t clip[3];         /* +0x28: per-axis Clip[X, Y, Roll] in 770..1000 */
    uint32_t pan[3];          /* +0x34: per-axis Pan[X, Y, Roll]  in 770..1000 */
    uint32_t integ[3];        /* +0x40: per-axis Integ[X, Y, Roll] in 770..1000 */
    int32_t  prev_pos[3];     /* +0x4C: previous 8 ms Hall sample */
    int32_t  vel_ema_q4[3];   /* +0x58: directional 8 ms Hall velocity EMA (Q4) */
    uint32_t pan_hold[3];     /* +0x64: consecutive directional pan-entry ticks */
    uint32_t pan_quiet[3];    /* +0x70: consecutive low-velocity ticks */
    uint8_t  pan_active[3];   /* +0x7C: per-axis active pan boolean */
    uint8_t  mode_byte_u8;    /* +0x7F: requested BVR9 mode/scalar code (0x01, 0x02, 168, or 236) */
    uint32_t clip_dwell[3];   /* +0x80: consecutive >70% stroke 8 ms ticks */
    uint32_t walk_zc_cnt[3];  /* +0x8C: Schmitt-trigger zero-crossing counter */
    uint32_t walk_win_ticks;  /* +0x98: 64-tick (512 ms) walking window counter */
    uint32_t walk_detected;   /* +0x9C: 1 when ~1.5..3 Hz walking oscillation is present */
    uint32_t gain_q16;        /* +0xA0: supervisory shared X/Y f_eff multiplier in Q16 (22938..65536) */
    uint32_t max_stroke_pct;  /* +0xA4: peak |pos|/19200 in 0..100 for UI telemetry */
    uint32_t valid_rx_seen;   /* +0xA8: 1 only after valid active RX history is established */
    uint32_t cfg_sig;         /* +0xAC: packed (profile, backend, lens) signature */
    int8_t   walk_sign[3];    /* +0xB0: Schmitt-trigger velocity sign (-1, 0, +1) */
    uint8_t  last_valid_taps; /* +0xB3: contiguous valid newest taps (0..5) */
    uint32_t pad[19];         /* +0xB4..+0xFF: pad to 256 B */
} LvrState;

_Static_assert(sizeof(LvrCaveHdr) == 64u, "LvrCaveHdr must be 64 B");
_Static_assert(sizeof(LvrState) == 256u, "LvrState must be 256 B");

#ifdef ZF_LVR_HOST
extern LvrCaveHdr g_host_hdr;
extern LvrState   g_host_state;
extern uint32_t   g_host_movie_mode;
extern uint32_t   g_host_resolved_vr;
extern uint32_t   g_host_cpu_lens;
extern uint8_t    g_host_ecc0_21;
extern uint8_t    g_host_ecc0_22;
extern uint16_t   g_host_focal_q124;
extern uint8_t    g_host_v1_dedup_a;
extern uint8_t    g_host_v1_dedup_b;

static inline const volatile LvrCaveHdr *lvr_ro(void) { return &g_host_hdr; }
static inline volatile LvrCaveHdr *lvr_hdr_rw(void)   { return &g_host_hdr; }
static inline volatile LvrState   *lvr_state_rw(void) { return &g_host_state; }
static inline uint32_t lvr_movie_mode(void)           { return g_host_movie_mode; }
static inline uint32_t lvr_resolved_vr(void)          { return g_host_resolved_vr; }
static inline uint32_t lvr_cpu_lens(void)             { return g_host_cpu_lens; }
static inline uint8_t  lvr_cap21(void)                { return g_host_ecc0_21; }
static inline uint8_t  lvr_cap22(void)                { return g_host_ecc0_22; }
static inline uint16_t lvr_focal_q124(void)           { return g_host_focal_q124; }
static inline void     lvr_invalidate_v1_dedup(void)  { g_host_v1_dedup_a = 0u; g_host_v1_dedup_b = 0u; }
#else
__attribute__((section(".hdr"), used))
const LvrCaveHdr lvr_cave_hdr = { 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, { 0u, 0u, 0u } };

__attribute__((section(".state"), used))
const LvrState lvr_cave_state_init = { .gain_q16 = 65536u };

static inline const volatile LvrCaveHdr *lvr_ro(void) {
    return (const volatile LvrCaveHdr *)(uintptr_t)LVR_CAVE_VA;
}

static inline volatile LvrCaveHdr *lvr_hdr_rw(void) {
    const uint64_t pa = lvr_ro()->rw_pa;
    if (pa < LVR_DRAM_MIN || pa >= LVR_DRAM_MAX - LVR_CAVE_BYTES) return (volatile LvrCaveHdr *)0;
    return (volatile LvrCaveHdr *)(uintptr_t)pa;
}

static inline volatile LvrState *lvr_state_rw(void) {
    const uint64_t pa = lvr_ro()->rw_pa;
    if (pa < LVR_DRAM_MIN || pa >= LVR_DRAM_MAX - LVR_CAVE_BYTES) return (volatile LvrState *)0;
    return (volatile LvrState *)(uintptr_t)(pa + 64u);
}

static inline uint32_t lvr_movie_mode(void) {
    return *(const volatile uint32_t *)(uintptr_t)ZF_PROP_MOVIE_MODE_VA;
}
static inline uint32_t lvr_resolved_vr(void) {
    return *(const volatile uint32_t *)(uintptr_t)ZF_PROP_RESOLVED_VR_VA;
}
static inline uint32_t lvr_cpu_lens(void) {
    return *(const volatile uint32_t *)(uintptr_t)ZF_ECC0_CPU_LENS_VA;
}
static inline uint8_t lvr_cap21(void) {
    return *(const volatile uint8_t *)(uintptr_t)ZF_ECC0_CAP21_VA;
}
static inline uint8_t lvr_cap22(void) {
    return *(const volatile uint8_t *)(uintptr_t)ZF_ECC0_CAP22_VA;
}
static inline uint16_t lvr_focal_q124(void) {
    return *(const volatile uint16_t *)(uintptr_t)ZF_ECC0_FOCAL_Q124_VA;
}
static inline void lvr_invalidate_v1_dedup(void) {
    *(volatile uint8_t *)(uintptr_t)ZF_V1_DEDUP_A_VA = 0u;
    *(volatile uint8_t *)(uintptr_t)ZF_V1_DEDUP_B_VA = 0u;
}
#endif

/* Clean-room mathematical cutoff curve fc_mHz(d) for d = 1000 - Integ in [0..230],
 * piece-wise interpolated across the 13 discrete pole anchors (0..6500 mHz).
 */
static uint32_t lvr_integ_to_fc_mhz(uint32_t integ) {
    static const uint8_t  k_d[13]  = {  0u,  1u,  6u,  9u, 12u, 17u, 30u, 40u,  60u,  70u, 100u, 150u, 230u };
    static const uint16_t k_fc[13] = {  0u, 19u, 95u, 191u, 267u, 381u, 596u, 748u, 1192u, 1499u, 3004u, 4370u, 6500u };
    if (integ >= 1000u) return 0u;
    uint32_t d = 1000u - integ;
    if (d >= 230u) return 6500u;
    for (uint32_t i = 0u; i < 12u; ++i) {
        const uint32_t d0 = k_d[i];
        const uint32_t d1 = k_d[i + 1u];
        if (d <= d1) {
            const uint32_t f0 = k_fc[i];
            const uint32_t f1 = k_fc[i + 1u];
            return f0 + ((f1 - f0) * (d - d0)) / (d1 - d0);
        }
    }
    return 6500u;
}

static inline uint32_t clamp_u32(uint32_t v, uint32_t lo, uint32_t hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline int32_t abs_i32(int32_t v) {
    return v < 0 ? -v : v;
}

static inline int16_t rd_s16le(const uint8_t *p) {
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint16_t rd_u16le(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline void wr_u16le(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)(v >> 8);
}

/* Fail-closed Non-VR lens check:
 *   1. Any optical-VR capability flag (Z/FTZ cap 0x2D bit 2 or cap 0x30 bit 7) -> excluded (0).
 *   2. cpu_lens == 0 -> explicit non-CPU manual lens -> eligible (1).
 *   3. cpu_lens == 1 -> attached Z-mount or FTZ CPU lens; require populated focal_q124 != 0
 *      so an unpopulated FTZ capability snapshot (0x41054854 state != 3) fails closed (0).
 *   4. Any other cpu_lens value -> unknown/unattached state -> excluded (0).
 */
static inline uint32_t lvr_is_non_vr_lens(void) {
    if ((lvr_cap21() & 0x04u) != 0u || (lvr_cap22() & 0x80u) != 0u) return 0u;
    const uint32_t cpu = lvr_cpu_lens();
    if (cpu == 0u) return 1u;
    if (cpu == 1u) return lvr_focal_q124() != 0u;
    return 0u;
}

static inline uint32_t lvr_is_active(const volatile LvrCaveHdr *ro) {
    if (ro->magic != LVR_MAGIC || ro->profile == LVR_PROF_OFF || ro->profile > LVR_PROF_BOOST_IS) return 0u;
    if (ro->backend > LVR_BACK_DIRECT_0F) return 0u;
    if (lvr_movie_mode() != 1u) return 0u;
    if (lvr_resolved_vr() != 2u) return 0u;
    return lvr_is_non_vr_lens();
}

static uint8_t lvr_default_0f_scalar(uint32_t profile) {
    /* Boost I.S. uses 0.33 Hz resting pole & 92.2% stroke knee (m = 236);
     * Video Normal / Active I.S. use smooth 0.76 Hz / 65.6% knee (m = 168).
     */
    return (profile == LVR_PROF_BOOST_IS) ? 236u : 168u;
}

static uint8_t lvr_requested_mode_code(uint32_t profile, uint32_t backend) {
    if (backend == LVR_BACK_DIRECT_0F) return lvr_default_0f_scalar(profile);
    if (backend == LVR_BACK_ACTIVE_ENV) return 0x02u;
    return 0x01u;
}

static uint32_t lvr_cfg_sig(const volatile LvrCaveHdr *ro) {
    const uint32_t cpu_bits = (lvr_cpu_lens() & 3u);
    const uint32_t f_bucket = (uint32_t)(lvr_focal_q124() >> 4) & 0x3fu;
    return ((ro->profile & 7u) << 25)
         | ((ro->backend & 3u) << 23)
         | (cpu_bits << 21)
         | (f_bucket << 15)
         | (((uint32_t)lvr_cap21() & 0x7fu) << 8)
         | (uint32_t)lvr_cap22();
}

static void lvr_clear_inactive(volatile LvrState *st, volatile LvrCaveHdr *hdr) {
    st->was_active = 0u;
    st->active_profile = 0u;
    st->pow_on = 940u;
    st->pow_div = 0u;
    for (uint32_t i = 0u; i < 3u; ++i) {
        st->vel_ema_q4[i] = 0;
        st->pan_hold[i] = 0u;
        st->pan_quiet[i] = 0u;
        st->pan_active[i] = 0u;
        st->clip_dwell[i] = 0u;
        st->walk_zc_cnt[i] = 0u;
        st->walk_sign[i] = 0;
        st->pan[i] = 1000u;
        st->clip[i] = 1000u;
    }
    st->walk_win_ticks = 0u;
    st->walk_detected = 0u;
    st->gain_q16 = 65536u;
    st->max_stroke_pct = 0u;
    st->valid_rx_seen = 0u;
    st->cfg_sig = 0u;
    st->last_valid_taps = 0u;
    if (hdr) {
        hdr->diag_telemetry = 0u;
    }
}

static void lvr_reset_state(volatile LvrState *st, uint32_t profile, uint32_t backend, uint32_t sig) {
    st->was_active = 1u;
    st->active_profile = profile;
    st->pow_on = 940u; /* 240 ms gentle soft-entry (BVR9 already runs hardware VCM power-on ramp) */
    st->pow_div = 0u;
    for (uint32_t i = 0u; i < 3u; ++i) {
        st->base[i] = (profile == LVR_PROF_BOOST_IS) ? ((i == 2u) ? 994u : 999u) : ((i == 2u) ? 991u : 980u);
        st->cent[i] = st->base[i];
        st->clip[i] = 1000u;
        st->pan[i] = 1000u;
        st->integ[i] = st->base[i];
        st->prev_pos[i] = 0;
        st->vel_ema_q4[i] = 0;
        st->pan_hold[i] = 0u;
        st->pan_quiet[i] = 0u;
        st->pan_active[i] = 0u;
        st->clip_dwell[i] = 0u;
        st->walk_zc_cnt[i] = 0u;
        st->walk_sign[i] = 0;
    }
    st->walk_win_ticks = 0u;
    st->walk_detected = 0u;
    st->gain_q16 = 65536u;
    st->mode_byte_u8 = lvr_requested_mode_code(profile, backend);
    st->max_stroke_pct = 0u;
    st->valid_rx_seen = 0u;
    st->cfg_sig = sig;
    st->last_valid_taps = 0u;
}

static uint32_t lvr_compute_base(uint32_t profile, uint32_t axis, uint16_t f_q124) {
    if (profile == LVR_PROF_BOOST_IS) {
        return (axis == 2u) ? 994u : 999u;
    }
    if (axis == 2u) {
        return 991u;
    }
    /* Focal interpolation: 970 (0.596 Hz) at <= 14.0 mm (224 Q12.4) -> 988 (0.267 Hz) at >= 20.0 mm (320 Q12.4) */
    const uint32_t f = (f_q124 == 0u) ? 640u : (uint32_t)f_q124;
    if (f <= 224u) return 970u;
    if (f >= 320u) return 988u;
    return 970u + ((f - 224u) * 18u) / 96u;
}

/* Count contiguous valid 8 ms Hall triples from newest (k = 0) toward oldest (k = 4).
 * BVR9 saturates valid Hall readings to [-32767, +32767], reserving -32768 (0x8000) as invalid.
 */
static uint32_t lvr_count_valid_taps(const uint8_t *rx_slot) {
    uint32_t valid = 0u;
    for (uint32_t k = 0u; k < 5u; ++k) {
        const uint32_t off = k * 2u;
        const int16_t xk = rd_s16le(rx_slot + 0x14u + off);
        const int16_t yk = rd_s16le(rx_slot + 0x2cu + off);
        const int16_t rk = rd_s16le(rx_slot + 0x44u + off);
        if (xk == (int16_t)-32768 || yk == (int16_t)-32768 || rk == (int16_t)-32768) {
            break;
        }
        valid = k + 1u;
    }
    return valid;
}

/* Hook 1 C handler: runs on every RXslot packet (~42 Hz), stepping 0..5 fresh 125.0 Hz (8.000 ms) Hall taps */
void lvr_c_on_rx_scatter(const uint8_t *rx_slot, uint32_t dt_byte) {
    const volatile LvrCaveHdr *ro = lvr_ro();
    volatile LvrCaveHdr *hdr = lvr_hdr_rw();
    volatile LvrState *st = lvr_state_rw();
    if (!hdr || !st || !rx_slot) return;

    hdr->rx_pkt_count += 1u;

    if (!lvr_is_active(ro)) {
        if (st->was_active) {
            lvr_invalidate_v1_dedup();
            hdr->last_cmd_mode = 0u;
        }
        lvr_clear_inactive(st, hdr);
        return;
    }

    /* Parked VCM state (bit 7 of rx_slot[0x0E], e.g. 0x84) clears active pan/history cleanly */
    if ((rx_slot[0x0eu] & 0x80u) != 0u) {
        lvr_clear_inactive(st, hdr);
        return;
    }

    const uint32_t valid_taps = lvr_count_valid_taps(rx_slot);
    hdr->last_rx_info = ((valid_taps & 0xffu) << 8) | (dt_byte & 0xffu);
    if (valid_taps == 0u) {
        lvr_clear_inactive(st, hdr);
        return;
    }

    const uint32_t profile = ro->profile;
    const uint32_t backend = ro->backend;
    const uint32_t sig = lvr_cfg_sig(ro);
    if (!st->was_active || st->cfg_sig != sig) {
        if (st->was_active) {
            lvr_invalidate_v1_dedup();
        }
        lvr_reset_state(st, profile, backend, sig);
    }
    st->last_valid_taps = (uint8_t)valid_taps;
    st->mode_byte_u8 = lvr_requested_mode_code(profile, backend);

    /* Duplicate / sub-8ms poll (dt_byte == 0): zero new 8 ms Hall samples arrived; do not advance state */
    if (dt_byte == 0u) {
        return;
    }

    const uint32_t n_req = (dt_byte > 5u) ? 5u : dt_byte;
    const uint32_t n_steps = (n_req < valid_taps) ? n_req : valid_taps;

    /* Rebase velocity history on initial entry, dropped-packet gap (dt_byte > 5), or truncated valid ring */
    if (!st->valid_rx_seen || dt_byte > 5u || valid_taps < n_req) {
        const uint32_t oldest_off = (n_steps - 1u) * 2u;
        st->prev_pos[0] = (int32_t)rd_s16le(rx_slot + 0x14u + oldest_off);
        st->prev_pos[1] = (int32_t)rd_s16le(rx_slot + 0x2cu + oldest_off);
        st->prev_pos[2] = (int32_t)rd_s16le(rx_slot + 0x44u + oldest_off);
        for (uint32_t i = 0u; i < 3u; ++i) {
            st->vel_ema_q4[i] = 0;
            st->pan_hold[i] = 0u;
            st->walk_sign[i] = 0;
        }
        st->valid_rx_seen = 1u;
    }

    const uint16_t f_q124 = lvr_focal_q124();
    uint32_t peak_permil = 0u;

    /* Step oldest -> newest across verified valid 8.000 ms (125.0 Hz) subticks */
    for (uint32_t s = n_steps; s > 0u; --s) {
        const uint32_t byte_off = (s - 1u) * 2u;
        int32_t pos[3];
        pos[0] = (int32_t)rd_s16le(rx_slot + 0x14u + byte_off);
        pos[1] = (int32_t)rd_s16le(rx_slot + 0x2cu + byte_off);
        pos[2] = (int32_t)rd_s16le(rx_slot + 0x44u + byte_off);

        /* 1. PowOn soft-entry: +4 every 16.0 ms (every 2nd 8 ms subtick) from 940 -> 1000 (240 ms) */
        st->pow_div ^= 1u;
        if (st->pow_div == 0u && st->pow_on < 1000u) {
            st->pow_on = clamp_u32(st->pow_on + 4u, 770u, 1000u);
        }

        /* Walking cadence window (64 * 8 ms = 512 ms):
         *   1.5..3.9 Hz human walking bounce produces 2..4 Schmitt-trigger reversals per axis;
         *   reject >= 5 reversals on either axis (high-frequency vibration >= 4.9 Hz).
         */
        st->walk_win_ticks += 1u;
        if (st->walk_win_ticks >= 64u) {
            const uint32_t zx = st->walk_zc_cnt[0];
            const uint32_t zy = st->walk_zc_cnt[1];
            st->walk_detected = (((zx >= 2u && zx <= 4u) || (zy >= 2u && zy <= 4u)) &&
                                 zx <= 4u && zy <= 4u) ? 1u : 0u;
            st->walk_zc_cnt[0] = 0u;
            st->walk_zc_cnt[1] = 0u;
            st->walk_zc_cnt[2] = 0u;
            st->walk_win_ticks = 0u;
        }

        for (uint32_t i = 0u; i < 3u; ++i) {
            const uint32_t base_i = lvr_compute_base(profile, i, f_q124);
            st->base[i] = base_i;

            /* Normalized mechanical stroke ratio in permille (0..1000) against BVR9 ±19200 (0x4B00) Hall range */
            const uint32_t p_permil = clamp_u32(((uint32_t)abs_i32(pos[i]) * 1000u) / 19200u, 0u, 1000u);
            if (i < 2u && p_permil > peak_permil) peak_permil = p_permil;

            /* Directional 8 ms Hall velocity EMA (Q4): ema = (3*ema + 16*vel) / 4 (C11 UB-clean) */
            const int32_t vel = pos[i] - st->prev_pos[i];
            st->prev_pos[i] = pos[i];
            const int32_t prev_ema = st->vel_ema_q4[i];
            const int32_t ema = (prev_ema * 3 + vel * 16) / 4;
            st->vel_ema_q4[i] = ema;

            /* Schmitt-trigger zero-crossing counter (catches smooth reversals through [-240, +240]) */
            if (ema > 240) {
                if (st->walk_sign[i] < 0) st->walk_zc_cnt[i] += 1u;
                st->walk_sign[i] = 1;
            } else if (ema < -240) {
                if (st->walk_sign[i] > 0) st->walk_zc_cnt[i] += 1u;
                st->walk_sign[i] = -1;
            }

            /* 2. Panning state detector (sustained one-way velocity + stroke excursion) */
            const int32_t abs_ema = abs_i32(ema);
            const int32_t abs_vel = abs_i32(vel);
            const int32_t same_dir = ((prev_ema == 0) || ((prev_ema ^ ema) >= 0)) && ((vel ^ ema) >= 0);
            /* Enter pan only on 6 consecutive live motion ticks (> 45 counts/8ms instant & > 110 EMA = 48 ms) */
            const int32_t enter_th_q4 = 1760; /* 110 * 16 */
            const int32_t exit_th_q4  = 720;  /*  45 * 16 */
            const uint32_t allow_pan = (profile != LVR_PROF_BOOST_IS) || (p_permil > 850u);

            if (allow_pan && abs_vel > 45 && abs_ema > enter_th_q4 && same_dir) {
                if (st->pan_hold[i] < 16u) st->pan_hold[i] += 1u;
                st->pan_quiet[i] = 0u;
                if (!st->pan_active[i] && st->pan_hold[i] >= 6u) {
                    /* Bumpless pan pre-load: Pan[i] = clamp(Integ[i] * 1000 / Base[i], 770, 1000) */
                    st->pan[i] = clamp_u32((st->integ[i] * 1000u) / base_i, 770u, 1000u);
                    st->pan_active[i] = 1u;
                }
            } else {
                /* Do not retain partial pan_hold runs across intermediate or reversed velocities */
                st->pan_hold[i] = 0u;
                if (abs_ema < exit_th_q4 && st->pan_active[i]) {
                    st->pan_quiet[i] += 1u;
                    if (st->pan_quiet[i] >= 8u) { /* 64 ms settle */
                        st->pan_active[i] = 0u;
                        st->pan_quiet[i] = 0u;
                    }
                }
            }

            if (st->pan_active[i]) {
                const uint32_t step_dn = (profile == LVR_PROF_ACTIVE_IS) ? 2u : 1u;
                const uint32_t pan_tgt = (profile == LVR_PROF_ACTIVE_IS && st->walk_detected && i < 2u) ? 960u : 900u;
                if (st->pan[i] > pan_tgt) {
                    st->pan[i] = (st->pan[i] - pan_tgt > step_dn) ? (st->pan[i] - step_dn) : pan_tgt;
                } else if (st->pan[i] < pan_tgt) {
                    st->pan[i] = clamp_u32(st->pan[i] + 2u, 770u, pan_tgt);
                }
            } else if (st->pan[i] < 1000u) {
                st->pan[i] = clamp_u32(st->pan[i] + 2u, 770u, 1000u);
            }

            /* 3. Proportional Stroke Centering Cent[i]: 60% knee (600 permille), suppressed during pan */
            if (st->pan_active[i] || p_permil <= 600u) {
                st->cent[i] = base_i;
            } else {
                const uint32_t cent_tgt = (profile == LVR_PROF_ACTIVE_IS)
                                              ? ((i == 2u) ? 940u : 930u)
                                              : 960u;
                if (base_i > cent_tgt) {
                    const uint32_t pull = ((base_i - cent_tgt) * (p_permil - 600u)) / 400u;
                    st->cent[i] = base_i - pull;
                } else {
                    st->cent[i] = base_i;
                }
            }

            /* 4. Anti-Snap End-Stop Damping Clip[i]: 70% knee (700 permille), 6-tick (48 ms) dwell -> 940 */
            if (st->pan_active[i]) {
                st->clip_dwell[i] = 0u;
                st->clip[i] = 1000u;
            } else if (p_permil > 700u) {
                if (st->clip_dwell[i] < 16u) st->clip_dwell[i] += 1u;
                if (st->clip_dwell[i] >= 6u && st->clip[i] > 940u) {
                    st->clip[i] = (st->clip[i] > 948u) ? (st->clip[i] - 8u) : 940u;
                }
            } else {
                st->clip_dwell[i] = 0u;
                if (st->clip[i] < 1000u) {
                    st->clip[i] = clamp_u32(st->clip[i] + 4u, 940u, 1000u);
                }
            }

            /* 5. Supervisory Multiplicative Cascade */
            const uint32_t t1 = (st->pan[i] * st->pow_on) / 1000u;
            const uint32_t t2 = (t1 * st->clip[i]) / 1000u;
            const uint32_t integ_i = (t2 * st->cent[i]) / 1000u;
            st->integ[i] = clamp_u32(integ_i, 770u, 1000u);
        }
    }

    /* Combine X/Y binding Integ -> fc_mHz -> shared X/Y f_eff gain_q16 */
    const uint32_t min_xy_integ = (st->integ[0] < st->integ[1]) ? st->integ[0] : st->integ[1];
    const uint32_t min_xy_base  = (st->base[0]  < st->base[1])  ? st->base[0]  : st->base[1];
    const uint32_t fc_now  = lvr_integ_to_fc_mhz(min_xy_integ);
    const uint32_t fc_base = lvr_integ_to_fc_mhz(min_xy_base);

    uint32_t target_gain_q16 = 65536u;
    if (fc_now > fc_base && fc_now > 0u) {
        const uint32_t num = (fc_base < 267u ? 267u : fc_base) * 65536u;
        const uint32_t den = (fc_base < 267u ? 267u : fc_base) + ((fc_now - fc_base) * 5u) / 8u;
        target_gain_q16 = clamp_u32(num / den, 22938u, 65536u);
    }
    /* Smooth 1-pole packet-rate filter on gain_q16 without truncation stall below 65536 */
    if (target_gain_q16 >= st->gain_q16) {
        st->gain_q16 = (st->gain_q16 * 3u + target_gain_q16 + 3u) >> 2;
    } else {
        st->gain_q16 = (st->gain_q16 * 3u + target_gain_q16) >> 2;
    }
    st->max_stroke_pct = peak_permil / 10u;

    const uint32_t any_pan = (st->pan_active[0] || st->pan_active[1]) ? 1u : 0u;
    const uint32_t gain_pct = (st->gain_q16 * 100u) >> 16;
    hdr->diag_telemetry = (1u << 31)
                        | (any_pan << 30)
                        | ((uint32_t)st->mode_byte_u8 << 16)
                        | ((gain_pct & 0xffu) << 8)
                        | (st->max_stroke_pct & 0xffu);
}

/* Hook 2 C handler: Builder resp=3 (D0 00, ~42 Hz) TXslot modulator */
void lvr_c_on_tx_resp3(uint8_t *tx_slot) {
    const volatile LvrCaveHdr *ro = lvr_ro();
    const volatile LvrState *st = lvr_state_rw();
    if (!tx_slot || !st || !lvr_is_active(ro)) return;

    /* Require fresh, valid telemetry for the current active (profile, backend, lens) signature */
    if (st->was_active != 1u || st->valid_rx_seen != 1u || st->cfg_sig != lvr_cfg_sig(ro)) return;

    const uint32_t gain_q16 = st->gain_q16;
    if (gain_q16 < 22938u || gain_q16 >= 65200u) return;

    const uint16_t f_raw = rd_u16le(tx_slot + 0x42u);
    if (f_raw > 0x0080u) { /* Only modulate above 8.0 mm (0x0080 Q12.4 floor) */
        uint32_t f_mod = ((uint32_t)f_raw * gain_q16) >> 16;
        if (f_mod < 0x0080u) f_mod = 0x0080u;
        if (f_mod > 0xffffu) f_mod = 0xffffu;
        wr_u16le(tx_slot + 0x42u, (uint16_t)f_mod);
    }

    /* Optional Focus-Point VR AF-box pan taper (prevents off-center rotation whip during pans) */
    if ((ro->flags & 1u) != 0u && (st->pan_active[0] || st->pan_active[1]) && (tx_slot[0x60u] & 0x06u) != 0u) {
        const int32_t dx = ((int32_t)rd_s16le(tx_slot + 0x62u) * (int32_t)gain_q16) >> 16;
        const int32_t dy = ((int32_t)rd_s16le(tx_slot + 0x64u) * (int32_t)gain_q16) >> 16;
        wr_u16le(tx_slot + 0x62u, (uint16_t)(int16_t)dx);
        wr_u16le(tx_slot + 0x64u, (uint16_t)(int16_t)dy);
    }
}

static void lvr_rewrite_mode_bytes(uint8_t *tx_slot, const volatile LvrCaveHdr *ro, uint32_t is_d3) {
    const uint8_t b4 = tx_slot[4];
    if ((b4 & 0x0fu) != 0x04u) return; /* Rewrite Sport (low nibble 4) ONLY */
    if (!lvr_is_active(ro)) return;    /* Enforce complete Movie + ResolvedVR==2 + Non-VR predicate */

    const uint8_t hi = (uint8_t)(b4 & 0xf0u);
    if (ro->backend == LVR_BACK_DIRECT_0F) {
        tx_slot[4] = (uint8_t)(hi | 0x0fu);
        tx_slot[5] = lvr_default_0f_scalar(ro->profile);
    } else if (ro->backend == LVR_BACK_ACTIVE_ENV) {
        tx_slot[4] = (uint8_t)(hi | 0x02u);
    } else {
        tx_slot[4] = (uint8_t)(hi | 0x01u);
    }

    volatile LvrCaveHdr *hdr = lvr_hdr_rw();
    if (hdr) {
        hdr->last_cmd_mode = (1u << 31)
                           | ((is_d3 & 1u) << 30)
                           | ((uint32_t)tx_slot[4] << 8)
                           | (uint32_t)tx_slot[5];
    }
}

/* Hook 3 C handler: Builder resp=4 (D2 00) post-build commit */
void lvr_c_on_tx_resp4(uint8_t *tx_slot) {
    if (!tx_slot) return;
    lvr_rewrite_mode_bytes(tx_slot, lvr_ro(), 0u);
}

/* Hook 4 C handler: Builder resp=5 (D3 00) post-TXslot[5] commit */
void lvr_c_on_tx_resp5(uint8_t *tx_slot) {
    if (!tx_slot) return;
    lvr_rewrite_mode_bytes(tx_slot, lvr_ro(), 1u);
}
