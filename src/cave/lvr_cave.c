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
#define ZF_V1_PKT_A_VA          UINT64_C(0x0a03ca0e28)
#define ZF_V1_DEDUP_B_VA        UINT64_C(0x0a03ca0e34)
#define ZF_V1_PKT_B_VA          UINT64_C(0x0a03ca0e38)
#define ZF_CMD18_FN_VA          UINT64_C(0x40e7fbf0)
#define ZF_CMD18_PREIMAGE       0xaa0103e8u  /* mov x8, x1 */

enum {
    LVR_PROF_OFF       = 0u,
    LVR_PROF_VIDEO_STD = 1u, /* Video Normal envelope: Base 970..988 (140..200mm), Cent 960, Pan -1/8ms -> 900 */
    LVR_PROF_ACTIVE_IS = 2u, /* Active I.S. envelope: Base 959..989 (14..29mm), Cent 930, Pan -2/8ms -> 900 */
    LVR_PROF_BOOST_IS  = 3u  /* Boost I.S. envelope: Base 999..988 (140..240mm), 0x0F m=255..252, slow pan */
};

enum {
    LVR_BACK_NORMAL_ENV = 0u, /* 0x01 Normal (0.602 Hz / 75% stroke knee) + 42 Hz D2/f_eff envelope */
    LVR_BACK_ACTIVE_ENV = 1u, /* 0x02 Active (1.010 Hz / 50% stroke knee) + 42 Hz D2/f_eff envelope */
    LVR_BACK_DIRECT_0F  = 2u  /* 0x0F Direct (focal-adaptive m=168..255, slewed weights, dynamic pull) */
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
    uint32_t was_active;         /* +0x00 */
    uint32_t active_profile;     /* +0x04 */
    uint32_t pow_on;             /* +0x08: 940..1000 (+2 per 16 ms = 480 ms soft-entry) */
    uint32_t pow_div;            /* +0x0C: 1-bit 125 Hz -> 62.5 Hz divider */
    uint32_t base[3];            /* +0x10: per-axis Base[X, Y, Roll] in 770..1000 */
    uint32_t cent[3];            /* +0x1C: per-axis Cent[X, Y, Roll] in 770..1000 */
    uint32_t clip[3];            /* +0x28: per-axis Clip[X, Y, Roll] in 770..1000 */
    uint32_t pan[3];             /* +0x34: per-axis Pan[X, Y, Roll]  in 770..1000 */
    uint32_t integ[3];           /* +0x40: per-axis Integ[X, Y, Roll] (with PowOn) in 770..1000 */
    int32_t  prev_pos[3];        /* +0x4C: previous 8 ms Hall sample */
    int32_t  vel_ema_q4[3];      /* +0x58: directional 8 ms Hall velocity EMA (Q4) */
    uint32_t pan_hold[3];        /* +0x64: consecutive directional pan-entry ticks */
    uint32_t pan_quiet[3];       /* +0x70: consecutive low-velocity ticks */
    uint8_t  pan_active[3];      /* +0x7C: per-axis active pan boolean */
    uint8_t  mode_byte_u8;       /* +0x7F: requested BVR9 mode/scalar code (0x01, 0x02, or 0x0F m) */
    uint32_t clip_dwell[3];      /* +0x80: consecutive >70% stroke 8 ms ticks */
    uint16_t walk_arm_age[2];    /* +0x8C: elapsed 8 ms ticks since positive crossing armed on X/Y (0=disarmed) */
    uint16_t walk_timeout;       /* +0x90: remaining 8 ms ticks of 2.0 s (250-tick) walking hold timeout */
    uint8_t  walk_qual_cnt;      /* +0x92: count of qualifying timed [160..1064 ms] half-cycles */
    uint8_t  walk_fast_cnt;      /* +0x93: count of out-of-band <120 ms (>4.17 Hz) fast reversals */
    int16_t  walk_lpf_q4[2];     /* +0x94: slow (~0.4 Hz) velocity baseline EMA (Q4) for DC removal */
    uint32_t walk_win_ticks;     /* +0x98: 64-tick (512 ms) walking fast-count decay counter */
    uint32_t walk_detected;      /* +0x9C: 1 when ~1.5..3 Hz walking oscillation is present */
    uint32_t gain_q16;           /* +0xA0: min(X,Y) gain_axis_q16 in Q16 (22938..65536) for telemetry */
    uint32_t max_stroke_pct;     /* +0xA4: peak |pos|/19200 in 0..100 for UI telemetry */
    uint32_t valid_rx_seen;      /* +0xA8: 1 only after valid active RX history is established */
    uint32_t cfg_sig;            /* +0xAC: packed (profile, backend, lens_flags) signature (zoom-safe) */
    int8_t   walk_sign[3];       /* +0xB0: Schmitt-trigger velocity sign (-1, 0, +1) */
    uint8_t  last_valid_taps;    /* +0xB3: contiguous valid newest taps (0..5) */
    uint32_t gain_axis_q16[3];   /* +0xB4: per-axis [X, Y, Roll] gain multiplier in Q16 (22938..65536) */
    uint32_t integ_steady[3];    /* +0xC0: per-axis steady Integ (without PowOn) in 770..1000 */
    uint16_t sent_wx;            /* +0xCC: last sent D2 X weight (64..256; 256 = 1.0x) */
    uint16_t sent_wy;            /* +0xCE: last sent D2 Y weight (64..256; 256 = 1.0x) */
    uint8_t  sent_m;             /* +0xD0: last sent D2/D3 effective scalar m (64..255) */
    uint8_t  sent_wroll_nib;     /* +0xD1: last sent D2 Roll nibble (5..15; 15 = 1.0x) */
    uint8_t  d2_synced;          /* +0xD2: 1 after D2/D3 commit observed for current active session */
    uint8_t  d2_cooldown;        /* +0xD3: remaining D0 packets before next live cmd 18 resync */
    uint32_t last_d2_sig;        /* +0xD4: packed last-committed (mode, m, wx, wy, wroll) signature */
    uint32_t resync_count;       /* +0xD8: count of live cmd 18 D2 resync requests emitted */
    uint32_t fp_gain_q16[2];     /* +0xDC: per-axis [X, Y] continuous Focus-Point VR multiplier (22938..65536) */
    uint16_t m_slew_q4;          /* +0xE4: slewed 0x0F scalar in Q4 (1024..4080) */
    uint8_t  boost_pan_div[3];   /* +0xE6: per-axis 1-bit divider for Boost gentle (-1/16ms) slow-pan slew */
    uint8_t  motion_stage;       /* +0xE9: 0=hold, 1=early_prot, 2=pan_follow, 3=travel_prot, 4=recovery */
    uint16_t reserved_u16;       /* +0xEA: alignment pad */
    uint32_t pad[5];             /* +0xEC..+0xFF: pad to exact 256 B */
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
extern uint8_t    g_host_v1_pkt_a[12];
extern uint8_t    g_host_v1_pkt_b[12];
extern void     (*g_host_cmd18_cb)(const uint8_t *pkt, uint64_t cb);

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

static inline uint32_t lvr_read_cached_sport_d2(uint8_t out[12]) {
    if (g_host_v1_dedup_a != 0u) {
        const uint32_t w0 = (uint32_t)g_host_v1_pkt_a[0]
                          | ((uint32_t)g_host_v1_pkt_a[1] << 8)
                          | ((uint32_t)g_host_v1_pkt_a[2] << 16)
                          | ((uint32_t)g_host_v1_pkt_a[3] << 24);
        if (w0 == 2u) {
            for (uint32_t k = 0u; k < 12u; ++k) out[k] = g_host_v1_pkt_a[k];
            return 1u;
        }
    }
    if (g_host_v1_dedup_b != 0u) {
        const uint32_t w0 = (uint32_t)g_host_v1_pkt_b[0]
                          | ((uint32_t)g_host_v1_pkt_b[1] << 8)
                          | ((uint32_t)g_host_v1_pkt_b[2] << 16)
                          | ((uint32_t)g_host_v1_pkt_b[3] << 24);
        if (w0 == 2u) {
            for (uint32_t k = 0u; k < 12u; ++k) out[k] = g_host_v1_pkt_b[k];
            return 1u;
        }
    }
    return 0u;
}

static inline uint32_t lvr_emit_cmd18(const uint8_t pkt[12]) {
    if (!g_host_cmd18_cb) return 0u;
    g_host_cmd18_cb(pkt, 0ULL);
    return 1u;
}
#else
__attribute__((section(".hdr"), used))
const LvrCaveHdr lvr_cave_hdr = { 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, { 0u, 0u, 0u } };

__attribute__((section(".state"), used))
const LvrState lvr_cave_state_init = {
    .gain_q16 = 65536u,
    .gain_axis_q16 = { 65536u, 65536u, 65536u },
    .sent_wx = 256u,
    .sent_wy = 256u,
    .sent_m = 192u,
    .sent_wroll_nib = 15u,
    .fp_gain_q16 = { 65536u, 65536u },
    .m_slew_q4 = (uint16_t)(192u << 4)
};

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

static inline uint32_t lvr_read_cached_sport_d2(uint8_t out[12]) {
    const volatile uint8_t *flag_a = (const volatile uint8_t *)(uintptr_t)ZF_V1_DEDUP_A_VA;
    const volatile uint8_t *pkt_a  = (const volatile uint8_t *)(uintptr_t)ZF_V1_PKT_A_VA;
    if (*flag_a != 0u && *(const volatile uint32_t *)(uintptr_t)ZF_V1_PKT_A_VA == 2u) {
        for (uint32_t k = 0u; k < 12u; ++k) out[k] = pkt_a[k];
        return 1u;
    }
    const volatile uint8_t *flag_b = (const volatile uint8_t *)(uintptr_t)ZF_V1_DEDUP_B_VA;
    const volatile uint8_t *pkt_b  = (const volatile uint8_t *)(uintptr_t)ZF_V1_PKT_B_VA;
    if (*flag_b != 0u && *(const volatile uint32_t *)(uintptr_t)ZF_V1_PKT_B_VA == 2u) {
        for (uint32_t k = 0u; k < 12u; ++k) out[k] = pkt_b[k];
        return 1u;
    }
    return 0u;
}

static inline uint32_t lvr_emit_cmd18(const uint8_t pkt[12]) {
    typedef void (*LvrCmd18Fn)(const uint8_t *, uint64_t);
    if (*(const volatile uint32_t *)(uintptr_t)ZF_CMD18_FN_VA != ZF_CMD18_PREIMAGE) {
        return 0u;
    }
    ((LvrCmd18Fn)(uintptr_t)ZF_CMD18_FN_VA)(pkt, 0ULL);
    return 1u;
}
#endif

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

/* Dual clean-room cutoff curves fc_mHz(d) for d = 1000 - Integ in [0..230],
 * derived from 26 discrete pole anchors:
 *   - step curve (Video Normal, Boost I.S.): exact piecewise-constant plateau lookup
 *   - fine curve (Active I.S.): piecewise-linear interpolation across the same anchors
 */
static uint32_t lvr_integ_to_fc_mhz(uint32_t profile, uint32_t integ) {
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
    if (profile == LVR_PROF_ACTIVE_IS) {
        if (d >= 229u) return 6500u;
        for (uint32_t i = 0u; i < 25u; ++i) {
            const uint32_t d0 = k_d[i];
            const uint32_t d1 = k_d[i + 1u];
            if (d <= d1) {
                const uint32_t f0 = (i == 23u) ? 4981u : (uint32_t)k_fc_step[i];
                const uint32_t f1 = (i + 1u == 23u) ? 4981u : (uint32_t)k_fc_step[i + 1u];
                const uint32_t span = d1 - d0;
                return f0 + ((f1 - f0) * (d - d0) + span - 1u) / span;
            }
        }
        return 6500u;
    }
    uint32_t val = 0u;
    for (uint32_t i = 0u; i < 25u; ++i) {
        if (d >= (uint32_t)k_d[i]) {
            val = (uint32_t)k_fc_step[i];
        } else {
            break;
        }
    }
    return val;
}

/* Fail-closed Non-VR lens check:
 *   1. Any optical-VR capability flag (Z/FTZ cap 0x2D bit 2 or cap 0x30 bit 7) -> excluded (0).
 *   2. cpu_lens == 0 -> explicit non-CPU manual lens -> eligible (1).
 *   3. cpu_lens == 1 -> attached Z-mount or FTZ CPU lens; require populated focal_q124 != 0
 *      so an unpopulated FTZ capability snapshot fails closed (0).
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

static uint32_t lvr_compute_base(uint32_t profile, uint32_t axis, uint16_t f_q124) {
    /* Non-CPU lens (f_q124 == 0) defaults to 50.0 mm (800 Q12.4) */
    const uint32_t f = (f_q124 == 0u) ? 800u : (uint32_t)f_q124;
    if (profile == LVR_PROF_ACTIVE_IS) {
        /* Active I.S.: 959 (763 mHz fine) <= 14 mm -> 989 (229 mHz fine) >= 29 mm (24 mm -> 979 = 458 mHz) */
        uint32_t b;
        if (f <= 224u)      b = 959u;
        else if (f >= 464u) b = 989u;
        else                b = 959u + ((f - 224u) * 30u) / 240u;
        return (axis == 2u && b > 991u) ? 991u : b;
    }

    /* Video Normal: 970 (458 mHz stepped) <= 140 mm -> 988 (229 mHz stepped) >= 200 mm */
    uint32_t norm_base;
    if (f <= 2240u)      norm_base = 970u;
    else if (f >= 3200u) norm_base = 988u;
    else                 norm_base = 970u + ((f - 2240u) * 18u) / 960u;

    if (profile == LVR_PROF_BOOST_IS) {
        /* Boost I.S.: hold 999 (19 mHz) <= 140 mm, linearly taper to 988 (229 mHz) by 240 mm */
        uint32_t b;
        if (f <= 2240u)      b = 999u;
        else if (f >= 3840u) b = 988u;
        else                 b = 999u - ((f - 2240u) * 11u) / 1600u;
        return (axis == 2u && b > 994u) ? 994u : b;
    }
    return (axis == 2u && norm_base > 991u) ? 991u : norm_base;
}

static uint32_t lvr_mcu_eff_m(uint32_t backend, uint8_t sent_m) {
    if (backend == LVR_BACK_ACTIVE_ENV) return 128u;
    if (backend == LVR_BACK_DIRECT_0F)  return (uint32_t)sent_m;
    return 192u;
}

static uint32_t lvr_mcu_k_leak(uint32_t backend, uint8_t sent_m) {
    const uint32_t m = lvr_mcu_eff_m(backend, sent_m);
    const uint32_t r6 = (23808u > 82u * m) ? (23808u - 82u * m) : 0u;
    return clamp_u32(r6 >> 8, 0u, 102u);
}

static uint32_t lvr_mcu_resting_fc_mhz(uint32_t backend, uint8_t sent_m) {
    const uint32_t k = lvr_mcu_k_leak(backend, sent_m);
    return (k * 19428u + 500u) / 1000u;
}

static uint8_t lvr_base_to_0f_scalar(uint32_t profile, uint16_t f_q124) {
    const uint32_t base_xy = lvr_compute_base(profile, 0u, f_q124);
    const uint32_t fc_tgt  = lvr_integ_to_fc_mhz(profile, base_xy);
    const uint32_t m_lo    = (profile == LVR_PROF_ACTIVE_IS) ? 168u : 192u;
    uint32_t best_m   = 255u;
    int32_t  best_err = 100000;
    for (uint32_t m = m_lo; m <= 255u; ++m) {
        const uint32_t fc_m = lvr_mcu_resting_fc_mhz(LVR_BACK_DIRECT_0F, (uint8_t)m);
        const int32_t  err  = abs_i32((int32_t)fc_m - (int32_t)fc_tgt);
        if (err <= best_err) {
            best_err = err;
            best_m   = m;
        }
    }
    return (uint8_t)best_m;
}

static uint8_t lvr_requested_mode_code(uint32_t profile, uint32_t backend, uint16_t f_q124) {
    if (backend == LVR_BACK_DIRECT_0F)  return lvr_base_to_0f_scalar(profile, f_q124);
    if (backend == LVR_BACK_ACTIVE_ENV) return 0x02u;
    return 0x01u;
}

/* Zoom-safe config signature: excludes focal length so zooming never resets LvrState. */
static uint32_t lvr_cfg_sig(const volatile LvrCaveHdr *ro) {
    const uint32_t cpu_bits = (lvr_cpu_lens() & 3u);
    return ((ro->profile & 7u) << 25)
         | ((ro->backend & 3u) << 23)
         | (cpu_bits << 21)
         | (((uint32_t)lvr_cap21() & 0x7fu) << 8)
         | (uint32_t)lvr_cap22();
}

static uint32_t lvr_pack_d2_sig(uint32_t backend, uint8_t m_byte, uint32_t wx, uint32_t wy, uint8_t wroll) {
    return ((backend & 3u) << 30)
         | ((uint32_t)(wroll & 0x0fu) << 26)
         | (((wy - 1u) & 0xffu) << 18)
         | (((wx - 1u) & 0xffu) << 10)
         | (uint32_t)m_byte;
}

static void lvr_compute_want_d2_weights(
    const volatile LvrState *st,
    uint32_t *out_wx,
    uint32_t *out_wy,
    uint8_t *out_wroll_nib)
{
    const uint32_t gx = clamp_u32(st->gain_axis_q16[0], 22938u, 65536u);
    const uint32_t gy = clamp_u32(st->gain_axis_q16[1], 22938u, 65536u);
    const uint32_t gr = clamp_u32(st->gain_axis_q16[2], 22938u, 65536u);
    const uint32_t g_max_xy = (gx > gy) ? gx : gy;
    uint32_t wx = clamp_u32((gx * 256u + (g_max_xy >> 1)) / g_max_xy, 64u, 256u);
    uint32_t wy = clamp_u32((gy * 256u + (g_max_xy >> 1)) / g_max_xy, 64u, 256u);
    if (st->d2_synced) {
        /* Cap per-D2 weight step to +-16 counts (6.25%): cuts median command discontinuity ~50%
         * while tracking X/Y pan quickly enough to keep f_eff from attenuating the orthogonal axis. */
        const uint32_t sx = (st->sent_wx >= 64u && st->sent_wx <= 256u) ? (uint32_t)st->sent_wx : 256u;
        const uint32_t sy = (st->sent_wy >= 64u && st->sent_wy <= 256u) ? (uint32_t)st->sent_wy : 256u;
        const uint32_t x_lo = (sx > 80u) ? (sx - 16u) : 64u;
        const uint32_t x_hi = (sx + 16u < 256u) ? (sx + 16u) : 256u;
        const uint32_t y_lo = (sy > 80u) ? (sy - 16u) : 64u;
        const uint32_t y_hi = (sy + 16u < 256u) ? (sy + 16u) : 256u;
        wx = clamp_u32(wx, x_lo, x_hi);
        wy = clamp_u32(wy, y_lo, y_hi);
    }
    *out_wx = wx;
    *out_wy = wy;
    if (st->pan_active[2]) {
        const uint32_t raw_nib = (gr * 16u + 32768u) >> 16;
        const uint32_t nib_m1 = (raw_nib > 0u) ? (raw_nib - 1u) : 0u;
        *out_wroll_nib = (uint8_t)clamp_u32(nib_m1, 5u, 15u);
    } else {
        *out_wroll_nib = 15u;
    }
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
        st->walk_sign[i] = 0;
        st->pan[i] = 1000u;
        st->clip[i] = 1000u;
        st->gain_axis_q16[i] = 65536u;
        st->integ_steady[i] = 1000u;
    }
    st->walk_arm_age[0] = 0u;
    st->walk_arm_age[1] = 0u;
    st->walk_timeout = 0u;
    st->walk_qual_cnt = 0u;
    st->walk_fast_cnt = 0u;
    st->walk_lpf_q4[0] = 0;
    st->walk_lpf_q4[1] = 0;
    st->walk_win_ticks = 0u;
    st->walk_detected = 0u;
    st->gain_q16 = 65536u;
    st->max_stroke_pct = 0u;
    st->valid_rx_seen = 0u;
    st->cfg_sig = 0u;
    st->last_valid_taps = 0u;
    st->sent_wx = 256u;
    st->sent_wy = 256u;
    st->sent_m = 192u;
    st->sent_wroll_nib = 15u;
    st->d2_synced = 0u;
    st->d2_cooldown = 0u;
    st->last_d2_sig = 0u;
    st->fp_gain_q16[0] = 65536u;
    st->fp_gain_q16[1] = 65536u;
    st->m_slew_q4 = (uint16_t)(192u << 4);
    st->boost_pan_div[0] = 0u;
    st->boost_pan_div[1] = 0u;
    st->boost_pan_div[2] = 0u;
    st->motion_stage = 0u;
    st->reserved_u16 = 0u;
    if (hdr) {
        hdr->diag_telemetry = 0u;
    }
}

static void lvr_reset_state(volatile LvrState *st, uint32_t profile, uint32_t backend, uint32_t sig) {
    const uint16_t f_q124 = lvr_focal_q124();
    const uint8_t req_mode = lvr_requested_mode_code(profile, backend, f_q124);
    const uint8_t m_rest = (backend == LVR_BACK_DIRECT_0F)
                               ? req_mode
                               : (uint8_t)lvr_mcu_eff_m(backend, 0u);

    st->was_active = 1u;
    st->active_profile = profile;
    st->pow_on = 940u; /* +2 per 16 ms -> 1000 in 480 ms monotonic soft-entry */
    st->pow_div = 0u;
    for (uint32_t i = 0u; i < 3u; ++i) {
        const uint32_t base_i = lvr_compute_base(profile, i, f_q124);
        const uint32_t hi_cap = (i == 2u) ? ((profile == LVR_PROF_BOOST_IS) ? 994u : 991u) : 1000u;
        st->base[i] = base_i;
        st->cent[i] = base_i;
        st->clip[i] = 1000u;
        st->pan[i] = 1000u;
        st->integ_steady[i] = clamp_u32(base_i, 770u, hi_cap);
        st->integ[i] = clamp_u32((base_i * 940u) / 1000u, 770u, hi_cap);
        st->prev_pos[i] = 0;
        st->vel_ema_q4[i] = 0;
        st->pan_hold[i] = 0u;
        st->pan_quiet[i] = 0u;
        st->pan_active[i] = 0u;
        st->clip_dwell[i] = 0u;
        st->walk_sign[i] = 0;
        st->gain_axis_q16[i] = 55706u; /* 85.0% matches pow_env_q16 at pow_on == 940 (zero U-dip) */
    }
    st->walk_arm_age[0] = 0u;
    st->walk_arm_age[1] = 0u;
    st->walk_timeout = 0u;
    st->walk_qual_cnt = 0u;
    st->walk_fast_cnt = 0u;
    st->walk_lpf_q4[0] = 0;
    st->walk_lpf_q4[1] = 0;
    st->walk_win_ticks = 0u;
    st->walk_detected = 0u;
    st->gain_q16 = 55706u; /* 85.0% monotonic entry */
    st->mode_byte_u8 = req_mode;
    st->max_stroke_pct = 0u;
    st->valid_rx_seen = 0u;
    st->cfg_sig = sig;
    st->last_valid_taps = 0u;
    st->sent_wx = 256u;
    st->sent_wy = 256u;
    st->sent_m = m_rest;
    st->sent_wroll_nib = 15u;
    st->d2_synced = 0u;
    st->d2_cooldown = 0u;
    st->last_d2_sig = 0u;
    st->fp_gain_q16[0] = 65536u;
    st->fp_gain_q16[1] = 65536u;
    st->m_slew_q4 = (uint16_t)((uint32_t)m_rest << 4);
    st->boost_pan_div[0] = 0u;
    st->boost_pan_div[1] = 0u;
    st->boost_pan_div[2] = 0u;
    st->motion_stage = 0u;
    st->reserved_u16 = 0u;
}

/* Count contiguous valid 8 ms Hall triples from newest (k = 0) toward oldest (k = 4).
 * Valid Hall readings saturate to [-32767, +32767], reserving -32768 (0x8000) as invalid.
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
            uint8_t restore_pkt[12];
            const uint32_t have_restore = lvr_read_cached_sport_d2(restore_pkt);
            lvr_invalidate_v1_dedup();
            hdr->last_cmd_mode = 0u;
            if (have_restore) {
                (void)lvr_emit_cmd18(restore_pkt);
            }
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

    const uint16_t f_q124 = lvr_focal_q124();
    const uint8_t m_rest_u8 = (backend == LVR_BACK_DIRECT_0F)
                                  ? lvr_base_to_0f_scalar(profile, f_q124)
                                  : (uint8_t)lvr_mcu_eff_m(backend, 0u);
    if (backend != LVR_BACK_DIRECT_0F) {
        st->mode_byte_u8 = (backend == LVR_BACK_ACTIVE_ENV) ? 0x02u : 0x01u;
    } else if (!st->valid_rx_seen) {
        st->mode_byte_u8 = m_rest_u8;
    }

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
        st->walk_arm_age[0] = 0u;
        st->walk_arm_age[1] = 0u;
        st->walk_lpf_q4[0] = 0;
        st->walk_lpf_q4[1] = 0;
        st->valid_rx_seen = 1u;
    }

    uint32_t peak_permil = 0u;
    uint32_t last_p_permil[3] = { 0u, 0u, 0u };
    const uint8_t bvr_st_axis[3] = {
        (uint8_t)(rx_slot[0x10u] & 0x0fu),
        (uint8_t)(rx_slot[0x28u] & 0x0fu),
        (uint8_t)(rx_slot[0x40u] & 0x0fu)
    };

    /* Step oldest -> newest across verified valid 8.000 ms (125.0 Hz) subticks */
    for (uint32_t s = n_steps; s > 0u; --s) {
        const uint32_t byte_off = (s - 1u) * 2u;
        int32_t pos[3];
        pos[0] = (int32_t)rd_s16le(rx_slot + 0x14u + byte_off);
        pos[1] = (int32_t)rd_s16le(rx_slot + 0x2cu + byte_off);
        pos[2] = (int32_t)rd_s16le(rx_slot + 0x44u + byte_off);

        /* 1. PowOn soft-entry: +2 every 16.0 ms (every 2nd 8 ms subtick) from 940 -> 1000 (480 ms) */
        st->pow_div ^= 1u;
        if (st->pow_div == 0u && st->pow_on < 1000u) {
            st->pow_on = clamp_u32(st->pow_on + 2u, 770u, 1000u);
        }

        /* Timed-crossing walking hold timeout (2.0 s = 250 ticks) & fast-count decay (every 64 ticks) */
        if (st->walk_timeout > 0u) {
            st->walk_timeout = (uint16_t)(st->walk_timeout - 1u);
            if (st->walk_timeout == 0u) {
                st->walk_detected = 0u;
                st->walk_qual_cnt = 0u;
            }
        }
        st->walk_win_ticks += 1u;
        if (st->walk_win_ticks >= 64u) {
            if (st->walk_fast_cnt > 0u) {
                st->walk_fast_cnt = (uint8_t)(st->walk_fast_cnt - 1u);
            }
            st->walk_win_ticks = 0u;
        }

        for (uint32_t i = 0u; i < 3u; ++i) {
            const uint32_t base_i = lvr_compute_base(profile, i, f_q124);
            st->base[i] = base_i;

            /* Normalized mechanical stroke ratio in permille (0..1000) against +/-19200 (0x4B00) range */
            const uint32_t p_permil = clamp_u32(((uint32_t)abs_i32(pos[i]) * 1000u) / 19200u, 0u, 1000u);
            last_p_permil[i] = p_permil;
            if (i < 2u && p_permil > peak_permil) peak_permil = p_permil;

            /* Deconvolved 8 ms Hall velocity: subtract passive 64-tick (8 ms) leaky-integrator decay.
             * Symmetric division by 1024 keeps signed rounding exact and C11 UB-clean.
             */
            const uint32_t k_mcu = (i == 2u) ? 72u : lvr_mcu_k_leak(backend, st->sent_m);
            const int64_t  prod  = (int64_t)st->prev_pos[i] * (int64_t)(1024u - k_mcu);
            const int32_t  decay_pos  = (int32_t)((prod >= 0 ? (prod + 512) : (prod - 512)) / 1024);
            const int32_t  vel_raw    = pos[i] - st->prev_pos[i];
            const int32_t  vel_deconv = pos[i] - decay_pos;
            const uint8_t  bvr_st     = bvr_st_axis[i];
            int32_t vel;
            if (bvr_st >= 2u) {
                /* Live MCU pan/fast-pan: full deconvolution recovers steady & wall-pinned velocity */
                vel = vel_deconv;
            } else if (vel_raw < 0 && st->prev_pos[i] > 0) {
                /* Cancel passive spring-recentering leak without turning static offset into phantom pan */
                vel = (vel_deconv < 0) ? vel_deconv : 0;
            } else if (vel_raw > 0 && st->prev_pos[i] < 0) {
                vel = (vel_deconv > 0) ? vel_deconv : 0;
            } else {
                vel = vel_raw;
            }
            st->prev_pos[i] = pos[i];

            const int32_t prev_ema = st->vel_ema_q4[i];
            const int32_t ema = (prev_ema * 5 + vel * 48) / 8;
            st->vel_ema_q4[i] = ema;

            /* Timed-crossing + amplitude-qualified walking detector on X/Y:
             * removes slow (~0.4 Hz) velocity baseline, arms on positive crossing > th_walk,
             * qualifies half-cycles in [160..1064 ms] (0.47..3.125 Hz), and rejects <120 ms (>4.17 Hz).
             */
            if (i < 2u) {
                const int32_t lpf_prev = (int32_t)st->walk_lpf_q4[i];
                int32_t lpf_next = lpf_prev + (ema - lpf_prev) / 32;
                if (lpf_next > 32767) lpf_next = 32767;
                else if (lpf_next < -32768) lpf_next = -32768;
                st->walk_lpf_q4[i] = (int16_t)lpf_next;
                const int32_t w_res = ema - (int32_t)st->walk_lpf_q4[i];
                const int32_t th_walk = 280;

                if (st->walk_arm_age[i] > 0u && st->walk_arm_age[i] < 250u) {
                    st->walk_arm_age[i] = (uint16_t)(st->walk_arm_age[i] + 1u);
                }
                if (w_res > th_walk) {
                    if (st->walk_arm_age[i] == 0u || st->walk_arm_age[i] > 140u) {
                        st->walk_arm_age[i] = 1u;
                    }
                } else if (w_res < -th_walk && st->walk_arm_age[i] > 0u) {
                    const uint16_t age = st->walk_arm_age[i];
                    st->walk_arm_age[i] = 0u;
                    if (age >= 20u && age <= 133u) {
                        if (st->walk_qual_cnt < 8u) st->walk_qual_cnt = (uint8_t)(st->walk_qual_cnt + 1u);
                        st->walk_fast_cnt = 0u;
                        st->walk_timeout = 250u;
                        if (st->walk_qual_cnt >= 2u) st->walk_detected = 1u;
                    } else if (age < 15u) {
                        if (st->walk_fast_cnt < 8u) st->walk_fast_cnt = (uint8_t)(st->walk_fast_cnt + 1u);
                        if (st->walk_fast_cnt >= 3u) {
                            st->walk_detected = 0u;
                            st->walk_qual_cnt = 0u;
                            st->walk_timeout = 0u;
                        }
                    }
                }
            }

            /* 2. Panning state detector (unified 110-count threshold; outward-aware Still guard) */
            const int32_t abs_ema = abs_i32(ema);
            const int32_t abs_vel = abs_i32(vel);
            const int32_t same_dir = ((prev_ema == 0) || ((prev_ema ^ ema) >= 0)) && ((vel ^ ema) >= 0);
            int32_t enter_th_q4 = 1760;
            if (bvr_st == 1u && (((pos[i] ^ vel) < 0) || p_permil < 350u)) {
                /* Raw-gyro confirms Still: raise threshold +25% only for inward recentering or <35% jitter */
                enter_th_q4 = (enter_th_q4 * 5) / 4;
            }
            const int32_t  exit_th_q4      = 720; /* 45 * 16 */
            const uint32_t pan_enter_ticks = (profile == LVR_PROF_BOOST_IS) ? 8u : 5u;
            const uint32_t wall_fastpan = (bvr_st == 3u && ema != 0 &&
                ((p_permil > 850u && (pos[i] ^ ema) >= 0) || (abs_ema > enter_th_q4))) ? 1u : 0u;
            const uint32_t motion_ok = ((abs_vel > 45 && abs_ema > enter_th_q4 && same_dir) ||
                (wall_fastpan && (vel == 0 || (vel ^ ema) >= 0))) ? 1u : 0u;

            if (motion_ok) {
                if (st->pan_hold[i] < 16u) st->pan_hold[i] += 1u;
                st->pan_quiet[i] = 0u;
                if (!st->pan_active[i] && st->pan_hold[i] >= pan_enter_ticks) {
                    /* Bumpless pan pre-load: Pan[i] = clamp(IntegSteady[i] * 1000 / Base[i], 770, 1000) */
                    st->pan[i] = clamp_u32((st->integ_steady[i] * 1000u) / base_i, 770u, 1000u);
                    st->pan_active[i] = 1u;
                }
            } else {
                /* Do not retain partial pan_hold runs across intermediate or reversed velocities */
                st->pan_hold[i] = 0u;
                if (abs_ema < exit_th_q4 && st->pan_active[i]) {
                    st->pan_quiet[i] += 1u;
                    if (st->pan_quiet[i] >= 8u) { /* 64 ms consecutive settle */
                        st->pan_active[i] = 0u;
                        st->pan_quiet[i] = 0u;
                    }
                } else {
                    st->pan_quiet[i] = 0u;
                }
            }

            if (st->pan_active[i]) {
                uint32_t step_dn;
                if (profile == LVR_PROF_ACTIVE_IS) {
                    step_dn = 2u;
                    st->boost_pan_div[i] = 0u;
                } else if (profile == LVR_PROF_BOOST_IS) {
                    if (abs_ema < 2400) {
                        /* Gentle slow pan (<150 counts/8ms): average -1 per 16 ms */
                        st->boost_pan_div[i] ^= 1u;
                        step_dn = (st->boost_pan_div[i] != 0u) ? 1u : 0u;
                    } else {
                        st->boost_pan_div[i] = 0u;
                        step_dn = 1u;
                    }
                } else {
                    step_dn = 1u;
                    st->boost_pan_div[i] = 0u;
                }
                uint32_t pan_tgt = 900u;
                if (profile == LVR_PROF_ACTIVE_IS && st->walk_detected && i < 2u) {
                    /* Focal lerp on Active I.S. walking target: 960 (<= 50 mm) -> 900 (>= 70 mm) */
                    const uint32_t f_mm = (f_q124 == 0u) ? 50u : (uint32_t)(f_q124 >> 4);
                    if (f_mm <= 50u)      pan_tgt = 960u;
                    else if (f_mm >= 70u) pan_tgt = 900u;
                    else                  pan_tgt = 960u - ((f_mm - 50u) * 60u) / 20u;
                }
                if (st->pan[i] > pan_tgt) {
                    st->pan[i] = (st->pan[i] - pan_tgt > step_dn) ? (st->pan[i] - step_dn) : pan_tgt;
                } else if (st->pan[i] < pan_tgt) {
                    st->pan[i] = clamp_u32(st->pan[i] + 2u, 770u, pan_tgt);
                }
            } else {
                st->boost_pan_div[i] = 0u;
                if (st->pan[i] < 1000u) {
                    st->pan[i] = clamp_u32(st->pan[i] + 2u, 770u, 1000u);
                }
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

            /* 4. Anti-Snap End-Stop Damping Clip[i]: 70% knee, 6-tick dwell, -2/+1 slew -> 940 */
            if (st->pan_active[i]) {
                st->clip_dwell[i] = 0u;
                st->clip[i] = 1000u;
            } else if (p_permil > 700u) {
                if (st->clip_dwell[i] < 16u) st->clip_dwell[i] += 1u;
                if (st->clip_dwell[i] >= 6u && st->clip[i] > 940u) {
                    st->clip[i] = (st->clip[i] > 942u) ? (st->clip[i] - 2u) : 940u;
                }
            } else {
                st->clip_dwell[i] = 0u;
                if (st->clip[i] < 1000u) {
                    st->clip[i] = clamp_u32(st->clip[i] + 1u, 940u, 1000u);
                }
            }

            /* 5. Supervisory Multiplicative Cascade (exact Integ[i] + decoupled IntegSteady[i]) */
            const uint32_t hi_cap = (i == 2u) ? ((profile == LVR_PROF_BOOST_IS) ? 994u : 991u) : 1000u;
            const uint32_t ts = (st->pan[i] * st->clip[i]) / 1000u;
            const uint32_t integ_s = (ts * st->cent[i]) / 1000u;
            st->integ_steady[i] = clamp_u32(integ_s, 770u, hi_cap);

            const uint32_t t1 = (st->pan[i] * st->pow_on) / 1000u;
            const uint32_t t2 = (t1 * st->clip[i]) / 1000u;
            const uint32_t integ_i = (t2 * st->cent[i]) / 1000u;
            st->integ[i] = clamp_u32(integ_i, 770u, hi_cap);
        }
    }

    /* Per-axis steady_gain_q16[i] with anti-double-attenuation (fc_ref & g_474) + monotonic pow_env_q16 */
    const uint32_t m_cur_eff = lvr_mcu_eff_m(backend, st->sent_m);
    const uint32_t m_cap     = (m_cur_eff > 240u) ? 240u : m_cur_eff;
    const uint32_t p_knee    = (m_cap * 1000u) >> 8;
    const uint32_t pow_env_q16 = 55706u + ((clamp_u32(st->pow_on, 940u, 1000u) - 940u) * (65536u - 55706u)) / 60u;

    for (uint32_t i = 0u; i < 3u; ++i) {
        const uint32_t fc_now_i  = lvr_integ_to_fc_mhz(profile, st->integ_steady[i]);
        const uint32_t fc_base_i = lvr_integ_to_fc_mhz(profile, st->base[i]);
        const uint32_t fc_mcu_i  = (i == 2u) ? 1399u : lvr_mcu_resting_fc_mhz(backend, (backend == LVR_BACK_DIRECT_0F) ? m_rest_u8 : st->sent_m);
        const uint32_t fc_ref_i  = (fc_mcu_i > fc_base_i) ? fc_mcu_i : fc_base_i;

        uint32_t sg = 65536u;
        if (fc_now_i > fc_ref_i && fc_now_i > 0u) {
            const uint32_t base_den = (fc_ref_i < 267u) ? 267u : fc_ref_i;
            const uint32_t num = base_den * 65536u;
            const uint32_t den = base_den + ((fc_now_i - fc_ref_i) * 5u) / 8u;
            sg = clamp_u32(num / den, 22938u, 65536u);
        }
        if (last_p_permil[i] > p_knee && sg < 65536u) {
            const uint32_t g474_permil = clamp_u32(((1000u - last_p_permil[i]) * 256u) / (256u - m_cap), 100u, 1000u);
            sg = clamp_u32((sg * 1000u) / g474_permil, sg, 65536u);
        }

        const uint32_t raw_tgt = (uint32_t)(((uint64_t)sg * (uint64_t)pow_env_q16) >> 16);
        const uint32_t tgt_i   = clamp_u32(raw_tgt, 22938u, 65536u);
        if (tgt_i >= st->gain_axis_q16[i]) {
            st->gain_axis_q16[i] = (st->gain_axis_q16[i] * 3u + tgt_i + 3u) >> 2;
        } else {
            st->gain_axis_q16[i] = (st->gain_axis_q16[i] * 3u + tgt_i) >> 2;
        }
    }
    st->gain_q16 = (st->gain_axis_q16[0] < st->gain_axis_q16[1])
                       ? st->gain_axis_q16[0] : st->gain_axis_q16[1];

    /* Continuous, per-axis, PowOn-independent Focus-Point VR taper & recovery */
    for (uint32_t i = 0u; i < 2u; ++i) {
        const uint32_t pan_only_integ = clamp_u32((st->pan[i] * st->base[i]) / 1000u, 770u, 1000u);
        const uint32_t fc_pan_i = lvr_integ_to_fc_mhz(profile, pan_only_integ);
        const uint32_t fc_base_i = lvr_integ_to_fc_mhz(profile, st->base[i]);
        uint32_t fp_tgt = 65536u;
        if ((st->pan_active[i] || st->pan[i] < 1000u) && fc_pan_i > fc_base_i) {
            const uint32_t base_den = (fc_base_i < 267u) ? 267u : fc_base_i;
            const uint32_t num = base_den * 65536u;
            const uint32_t den = base_den + ((fc_pan_i - fc_base_i) * 5u) / 8u;
            fp_tgt = clamp_u32(num / den, 22938u, 65536u);
        }
        if (fp_tgt >= st->fp_gain_q16[i]) {
            uint32_t next_fp = (st->fp_gain_q16[i] * 3u + fp_tgt + 3u) >> 2;
            const uint32_t max_up = st->fp_gain_q16[i] + 1500u; /* <= 2.29% per-frame upward AF slew */
            if (next_fp > max_up) next_fp = max_up;
            if (fp_tgt == 65536u && next_fp >= 65520u) next_fp = 65536u;
            st->fp_gain_q16[i] = clamp_u32(next_fp, 22938u, 65536u);
        } else {
            uint32_t next_fp = (st->fp_gain_q16[i] * 3u + fp_tgt) >> 2;
            const uint32_t min_dn = (st->fp_gain_q16[i] > 24438u) ? (st->fp_gain_q16[i] - 1500u) : 22938u; /* <= 2.29% downward AF slew */
            if (next_fp < min_dn) next_fp = min_dn;
            st->fp_gain_q16[i] = clamp_u32(next_fp, 22938u, 65536u);
        }
    }

    /* Staged 5-state anti-cliff 0x0F scalar controller with slewed m_slew_q4 & State 3 freeze */
    if (backend == LVR_BACK_DIRECT_0F) {
        const uint32_t fc_x = lvr_integ_to_fc_mhz(profile, st->integ_steady[0]);
        const uint32_t fc_y = lvr_integ_to_fc_mhz(profile, st->integ_steady[1]);
        const uint32_t fc_min_xy = (fc_x < fc_y) ? fc_x : fc_y;
        const uint32_t fc_bx = lvr_integ_to_fc_mhz(profile, st->base[0]);
        const uint32_t fc_by = lvr_integ_to_fc_mhz(profile, st->base[1]);
        const uint32_t fc_base_xy = (fc_bx > fc_by) ? fc_bx : fc_by;

        const uint32_t both_pan = ((st->pan_active[0] && st->pan_active[1]) || (fc_min_xy > fc_base_xy + 15u)) ? 1u : 0u;
        const uint32_t one_pan = (st->pan_active[0] || st->pan_active[1]) ? 1u : 0u;
        const uint32_t high_risk = (one_pan && (peak_permil > 620u
                                 || abs_i32(st->vel_ema_q4[0]) > 2880
                                 || abs_i32(st->vel_ema_q4[1]) > 2880
                                 || ((bvr_st_axis[0] >= 2u || bvr_st_axis[1] >= 2u) && peak_permil > 500u))) ? 1u : 0u;
        const uint32_t early_prot = (bvr_st_axis[0] == 2u || bvr_st_axis[1] == 2u
                                 || st->pan_hold[0] >= 2u || st->pan_hold[1] >= 2u
                                 || peak_permil > 520u) ? 1u : 0u;
        const uint32_t recovering = (st->pan[0] < 1000u || st->pan[1] < 1000u
                                 || st->clip[0] < 1000u || st->clip[1] < 1000u
                                 || ((uint32_t)st->m_slew_q4 + 8u) < ((uint32_t)m_rest_u8 << 4)) ? 1u : 0u;

        uint32_t tgt_m = (uint32_t)m_rest_u8;
        if (both_pan) {
            st->motion_stage = 3u;
            const uint32_t k_tgt = clamp_u32((fc_min_xy * 527u + 5120u) / 10240u, 11u, 60u);
            const uint32_t num_m = (23808u > 256u * k_tgt) ? (23808u - 256u * k_tgt) : 0u;
            tgt_m = clamp_u32(num_m / 82u, 96u, 152u);
            if (tgt_m > (uint32_t)m_rest_u8) tgt_m = (uint32_t)m_rest_u8;
        } else if (high_risk) {
            st->motion_stage = 3u;
            tgt_m = (m_rest_u8 < 152u) ? (uint32_t)m_rest_u8 : 152u;
        } else if (one_pan) {
            st->motion_stage = 2u;
            tgt_m = (m_rest_u8 < 168u) ? (uint32_t)m_rest_u8 : 168u;
        } else if (early_prot) {
            st->motion_stage = 1u;
            tgt_m = (m_rest_u8 < 180u) ? (uint32_t)m_rest_u8 : 180u;
        } else {
            st->motion_stage = recovering ? 4u : 0u;
            tgt_m = (uint32_t)m_rest_u8;
        }

        const uint32_t whip_risk = ((st->pan_hold[0] >= 2u && abs_i32(st->vel_ema_q4[0]) > 3000)
                                 || (st->pan_hold[1] >= 2u && abs_i32(st->vel_ema_q4[1]) > 3000)) ? 1u : 0u;
        if (whip_risk) {
            if (tgt_m > 152u) tgt_m = 152u;
            if (st->motion_stage < 3u) st->motion_stage = 3u;
        }

        const uint32_t tgt_q4 = tgt_m << 4;
        uint32_t cur_q4 = (uint32_t)st->m_slew_q4;
        if (tgt_q4 < cur_q4) {
            if (bvr_st_axis[0] == 3u || bvr_st_axis[1] == 3u) {
                const uint32_t step = 4u * n_steps;
                const uint32_t floor_q4 = (st->sent_m > 8u) ? ((uint32_t)(st->sent_m - 8u) << 4) : 1024u;
                cur_q4 = (cur_q4 - tgt_q4 > step) ? (cur_q4 - step) : tgt_q4;
                if (cur_q4 < floor_q4) cur_q4 = floor_q4;
            } else {
                const uint32_t step = (whip_risk ? 96u : 64u) * n_steps;
                cur_q4 = (cur_q4 - tgt_q4 > step) ? (cur_q4 - step) : tgt_q4;
            }
        } else if (tgt_q4 > cur_q4) {
            const uint32_t step = 24u * n_steps;
            cur_q4 = (tgt_q4 - cur_q4 > step) ? (cur_q4 + step) : tgt_q4;
        }
        st->m_slew_q4 = (uint16_t)clamp_u32(cur_q4, 1024u, 4080u);
        st->mode_byte_u8 = (uint8_t)clamp_u32(((uint32_t)st->m_slew_q4 + 8u) >> 4, 64u, 255u);
    } else {
        st->motion_stage = 0u;
        st->mode_byte_u8 = (backend == LVR_BACK_ACTIVE_ENV) ? 0x02u : 0x01u;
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

/* Atomic C^0-continuous focal-length (TXslot+0x42..0x43) and Focus-Point VR (TXslot+0x62..0x65) modulator */
static void lvr_modulate_tx_focal_and_fp(
    uint8_t *tx_slot,
    const volatile LvrCaveHdr *ro,
    const volatile LvrState *st,
    uint32_t eff_wx,
    uint32_t eff_wy)
{
    const uint32_t wx = (eff_wx >= 64u && eff_wx <= 256u) ? eff_wx : 256u;
    const uint32_t wy = (eff_wy >= 64u && eff_wy <= 256u) ? eff_wy : 256u;
    const uint32_t rem_gx = clamp_u32((st->gain_axis_q16[0] * 256u + (wx >> 1)) / wx, 22938u, 65536u);
    const uint32_t rem_gy = clamp_u32((st->gain_axis_q16[1] * 256u + (wy >> 1)) / wy, 22938u, 65536u);
    const uint32_t feff_q16 = (rem_gx < rem_gy) ? rem_gx : rem_gy;

    if (feff_q16 < 65200u) {
        const uint16_t f_raw = rd_u16le(tx_slot + 0x42u);
        if (f_raw > 0x0080u) { /* Only modulate above 8.0 mm (0x0080 Q12.4 floor) */
            uint32_t f_mod = ((uint32_t)f_raw * feff_q16 + 32768u) >> 16;
            if (f_mod < 0x0080u) f_mod = 0x0080u;
            if (f_mod > 0xffffu) f_mod = 0xffffu;
            wr_u16le(tx_slot + 0x42u, (uint16_t)f_mod);
        }
    }

    /* Continuous, per-axis, PowOn-independent Focus-Point VR AF-box taper */
    if ((ro->flags & 1u) != 0u && (tx_slot[0x60u] & 0x06u) != 0u) {
        const uint32_t fpx = clamp_u32(st->fp_gain_q16[0], 22938u, 65536u);
        const uint32_t fpy = clamp_u32(st->fp_gain_q16[1], 22938u, 65536u);
        if (fpx < 65536u) {
            const int32_t dx = (int32_t)(((int64_t)rd_s16le(tx_slot + 0x62u) * (int64_t)fpx) / 65536);
            wr_u16le(tx_slot + 0x62u, (uint16_t)(int16_t)dx);
        }
        if (fpy < 65536u) {
            const int32_t dy = (int32_t)(((int64_t)rd_s16le(tx_slot + 0x64u) * (int64_t)fpy) / 65536);
            wr_u16le(tx_slot + 0x64u, (uint16_t)(int16_t)dy);
        }
    }
}

/* Hook 2 C handler: Builder resp=3 (D0 00, ~42 Hz) TXslot modulator + live cmd 18 D2 resync */
void lvr_c_on_tx_resp3(uint8_t *tx_slot) {
    const volatile LvrCaveHdr *ro = lvr_ro();
    volatile LvrState *st = lvr_state_rw();
    if (!tx_slot || !st || !lvr_is_active(ro)) return;

    /* Require fresh, valid telemetry for the current active (profile, backend, lens) signature */
    if (st->was_active != 1u || st->valid_rx_seen != 1u || st->cfg_sig != lvr_cfg_sig(ro)) return;

    const uint32_t swx = (st->sent_wx >= 64u && st->sent_wx <= 256u) ? (uint32_t)st->sent_wx : 256u;
    const uint32_t swy = (st->sent_wy >= 64u && st->sent_wy <= 256u) ? (uint32_t)st->sent_wy : 256u;
    lvr_modulate_tx_focal_and_fp(tx_slot, ro, st, swx, swy);

    /* Adaptive rate-limited live cmd 18 D2 resync (cooldown = 1 urgent / 2 normal) */
    if (st->d2_cooldown > 0u) {
        st->d2_cooldown = (uint8_t)(st->d2_cooldown - 1u);
        return;
    }

    uint32_t want_wx = 256u;
    uint32_t want_wy = 256u;
    uint8_t  want_wroll_nib = 15u;
    lvr_compute_want_d2_weights(st, &want_wx, &want_wy, &want_wroll_nib);

    const uint32_t backend = ro->backend;
    const uint32_t m_rest  = (backend == LVR_BACK_DIRECT_0F)
                                 ? (uint32_t)lvr_base_to_0f_scalar(ro->profile, lvr_focal_q124())
                                 : lvr_mcu_eff_m(backend, 0u);
    const uint32_t want_m  = (backend == LVR_BACK_DIRECT_0F)
                                 ? (uint32_t)st->mode_byte_u8
                                 : m_rest;
    const uint32_t is_rest      = (want_m == m_rest && want_wx == 256u && want_wy == 256u && want_wroll_nib == 15u) ? 1u : 0u;
    const uint32_t sent_is_rest = ((uint32_t)st->sent_m == m_rest && swx == 256u && swy == 256u && st->sent_wroll_nib == 15u) ? 1u : 0u;

    const uint32_t need_sync = (!st->d2_synced)
                            || (abs_i32((int32_t)want_m - (int32_t)st->sent_m) >= 8)
                            || (want_wx != swx)
                            || (want_wy != swy)
                            || (want_wroll_nib != st->sent_wroll_nib)
                            || (is_rest && !sent_is_rest);
    if (need_sync) {
        uint8_t pkt[12];
        const int32_t prev_m = (int32_t)st->sent_m;
        if (lvr_read_cached_sport_d2(pkt) && lvr_emit_cmd18(pkt)) {
            st->d2_cooldown = ((prev_m - (int32_t)want_m) >= 12 || want_wx != swx || want_wy != swy) ? 1u : 2u;
            st->resync_count += 1u;
        }
    }
}

static void lvr_rewrite_mode_bytes(uint8_t *tx_slot, const volatile LvrCaveHdr *ro, uint32_t is_d3) {
    const uint8_t b4 = tx_slot[4];
    if ((b4 & 0x0fu) != 0x04u) return; /* Rewrite Sport (low nibble 4) ONLY */
    if (!lvr_is_active(ro)) return;    /* Enforce complete Movie + ResolvedVR==2 + Non-VR predicate */

    volatile LvrState *st = lvr_state_rw();
    const uint32_t backend = ro->backend;
    const uint32_t sig = lvr_cfg_sig(ro);
    const uint32_t st_ok = (st && st->was_active == 1u && st->cfg_sig == sig) ? 1u : 0u;
    const uint8_t hi = (uint8_t)(b4 & 0xf0u);
    uint8_t m_eff = (uint8_t)lvr_mcu_eff_m(backend, 0u);

    if (backend == LVR_BACK_DIRECT_0F) {
        m_eff = (st_ok && st->valid_rx_seen)
                    ? st->mode_byte_u8
                    : lvr_base_to_0f_scalar(ro->profile, lvr_focal_q124());
        tx_slot[4] = (uint8_t)(hi | 0x0fu);
        tx_slot[5] = m_eff;
    } else if (backend == LVR_BACK_ACTIVE_ENV) {
        tx_slot[4] = (uint8_t)(hi | 0x02u);
    } else {
        tx_slot[4] = (uint8_t)(hi | 0x01u);
    }

    if (!is_d3) {
        /* D2 00 only: write TXslot[6..12] 8-bit direct weights (TXslot[6]=0x80) */
        uint32_t want_wx = 256u;
        uint32_t want_wy = 256u;
        uint8_t  want_wroll_nib = 15u;
        if (st_ok && st->valid_rx_seen) {
            lvr_compute_want_d2_weights(st, &want_wx, &want_wy, &want_wroll_nib);
            lvr_modulate_tx_focal_and_fp(tx_slot, ro, st, want_wx, want_wy);
        }
        tx_slot[6]  = 0x80u;
        tx_slot[7]  = 0x00u;
        tx_slot[8]  = (uint8_t)(want_wx - 1u);
        tx_slot[9]  = (uint8_t)(want_wy - 1u);
        tx_slot[10] = want_wroll_nib;
        tx_slot[11] = (uint8_t)(want_wx - 1u);
        tx_slot[12] = (uint8_t)(want_wy - 1u);
        if (st) {
            st->sent_m = m_eff;
            st->sent_wx = (uint16_t)want_wx;
            st->sent_wy = (uint16_t)want_wy;
            st->sent_wroll_nib = want_wroll_nib;
            st->d2_synced = 1u;
            st->last_d2_sig = lvr_pack_d2_sig(backend, m_eff, want_wx, want_wy, want_wroll_nib);
        }
    } else if (st) {
        /* D3 00: never touch tx_slot[6..12] (exposure delay bytes); record neutral weights */
        st->sent_m = m_eff;
        st->sent_wx = 256u;
        st->sent_wy = 256u;
        st->sent_wroll_nib = 15u;
        st->d2_synced = 1u;
        st->last_d2_sig = lvr_pack_d2_sig(backend, m_eff, 256u, 256u, 15u);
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
