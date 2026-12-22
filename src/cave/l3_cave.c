/* l3_cave.c - L3.1 Observation-Only Telemetry Integrity & Shadow R6 Controller
 * for Nikon Zf C 3.01 (0x412D8000..0x412DFFFF, 32 KiB stock-zeroed RX cave).
 *
 * STRICTLY OBSERVATION-ONLY (ZERO D7 ACTUATION):
 *   - No cmd 9 (D7 00) path exists in L3.1; physical IBIS stays 100% under stock Nikon control.
 *   - Validates unit EMDM calibration (0x0A2E..0x0A47) from EG cache (*[0x0A03C9EC50]) and
 *     live BVR9 cmd 5 (F2 00); refuses to run Shadow R6 on missing/invalid calibration (no fake defaults).
 *   - Measures actual hardware callback timing via cntpct_el0 (24 MHz -> us), per-axis 384[0..2]
 *     capture timestamps, inter-axis skew, complete-frame period, measurement age, and focal epoch.
 *   - Enforces atomic 3-axis frame publication, focal-epoch coherence, stale-gyro timeout,
 *     explicit 7-state lifecycle, latched fault diagnostics, and at most 1 BVRSVC submission/callback.
 *   - Runs Shadow R6 (direct_tick + move_pair + simulated receiver follower divergence check)
 *     in RAM only while logging live Hall feedback.
 *
 * Strictly zero FP/SIMD/x18 (-mgeneral-regs-only -ffixed-x18).
 */
#include <stdint.h>

#define RANGE_SDK
#include "range.h"

#define L3_CAVE_VA              UINT64_C(0x412d8000)
#define L3_CAVE_BYTES           0x00008000u
#define L3_MAGIC                0x5a4c5233u /* 'ZLR3' */
#define L3_DRAM_MIN             UINT64_C(0x0a00000000)
#define L3_DRAM_MAX             UINT64_C(0x0a40000000)

/* Stock Nikon Zf C 3.01 EG VAs (verified against eg2110_030100.bi) */
#define ZF_PROP_MOVIE_MODE_VA   UINT64_C(0x0a03e5c3f8)
#define ZF_MOVIE_REC_STATE_VA   UINT64_C(0x0a03cd061c) /* 0=Standby, 1..2=Start, 3=Rec, 4..6=Stop */
#define ZF_PROP_RESOLVED_VR_VA  UINT64_C(0x0a03e5c3b0)
#define ZF_ECC0_CAP21_VA        UINT64_C(0x0a03c9ece1)
#define ZF_ECC0_CAP22_VA        UINT64_C(0x0a03c9ece2)
#define ZF_ECC0_FOCAL_Q124_VA   UINT64_C(0x0a03c9ece6)
#define ZF_ECC0_CPU_LENS_VA     UINT64_C(0x0a03c9ed08)
#define ZF_PROP_NONCPU_SLOT_VA  UINT64_C(0x0a03e500dc) /* u32: Non-CPU lens slot 0..19 */
#define ZF_PROP_NONCPU_FOCAL0_VA UINT64_C(0x0a03e500e0) /* u32[20]: Non-CPU focal in 0.1 mm */
#define ZF_POSTURE_READY_VA     UINT64_C(0x0a02f69e10) /* u8: 1 when ICM-426xx accel live */
#define ZF_POSTURE_RAW_X_VA     UINT64_C(0x0a02f69e4a) /* s16: newest raw X (16384 LSB/g) */
#define ZF_POSTURE_RAW_Y_VA     UINT64_C(0x0a02f69e6a) /* s16: newest raw Y (16384 LSB/g) */
#define ZF_POSTURE_RAW_Z_VA     UINT64_C(0x0a02f69e8a) /* s16: newest raw Z (16384 LSB/g) */
#define ZF_POSTURE_ORIENT_VA    UINT64_C(0x0a02f69eb8) /* u32: 0=0,1=90CCW,2=90CW,3=180,4=steep */
#define ZF_POSTURE_LAST_ORI_VA  UINT64_C(0x0a0280fdd4) /* u32: last valid 0..3 orientation */
#define ZF_EMDM_CACHE_PTR_VA    UINT64_C(0x0a03c9ec50)
#define ZF_F2_REPLY_BUF_VA      UINT64_C(0x0a03c9ef94)
#define ZF_BVRSVC_RING_TAIL_VA  UINT64_C(0x0a03ca0c40)
#define ZF_BVRSVC_RING_HEAD_VA  UINT64_C(0x0a03ca0c44)
#define ZF_BVRSVC_STATE_VA      UINT64_C(0x0a03ca0c70)
#define ZF_BVRSVC_PUSH_VA       UINT64_C(0x40e82d64)
#define ZF_BVRSVC_PUSH_PREIMAGE 0xf81b0ffau /* str x26, [sp, #-0x50]! */
#define ZF_BVRSVC_ENQUEUE_VA    UINT64_C(0x40e82f4c)
#define ZF_BVRSVC_ENQ_PREIMAGE  0xf81b0ffau /* str x26, [sp, #-0x50]! */
#define ZF_BVRSVC_MAPPED_F1F2   0x04290023u /* exact return of stock 0x40E83D04(cmd 5 or 6) */
#define ZF_UITRON_ACRE_CYC_VA   UINT64_C(0x40177eec)
#define ZF_UITRON_ACRE_PREIMAGE 0xd10203ffu /* sub sp, sp, #0x80 */
#define ZF_UITRON_DEL_CYC_VA    UINT64_C(0x40178150)
#define ZF_UITRON_DEL_PREIMAGE  0xd53b4228u /* mrs x8, daif */
#define ZF_UITRON_STA_CYC_VA    UINT64_C(0x401782f8)
#define ZF_UITRON_STA_PREIMAGE  0xd53b4229u /* mrs x9, daif */
#define ZF_UITRON_STP_CYC_VA    UINT64_C(0x40178618)

/* Explicit cyclic timer lifecycle states (hdr->cyc_state) */
enum {
    L3_CYC_IDLE     = 0u,
    L3_CYC_ACTIVE   = 1u,
    L3_CYC_RETIRING = 2u,
    L3_CYC_FAILED   = 3u
};

#define L3_CYC_MAX_RETIRE_ATTEMPTS  8u
#define L3_IO_MAX_BACKOFF           64u

/* Stock BVR9 RX RAM VAs (verified against vr2110_010200.bi / bvr9_ram.bin) */
#define BVR9_EMDM_CAL_ADDR      0x0a2eu /* 26 B: 0x0A2E..0x0A47 */
#define BVR9_EMDM_CAL_LEN       26u
#define BVR9_F1_WIN_ADDR        0x10f4u /* 5 B RAM-only window: {0x01, be32(va)} */
#define BVR9_F2_WIN_ADDR        0x3000u /* arbitrary RAM read trigger */
#define BVR9_AX0_384_VA         0x000141b8u /* s32 384[0] (post-filter, pre-knee X gyro) */
#define BVR9_AX1_384_VA         0x00014424u /* s32 384[1] (post-filter, pre-knee Y gyro) */
#define BVR9_AX2_384_VA         0x00014690u /* s32 384[2] (post-filter, pre-knee Roll gyro) */
#define BVR9_AX0_516_VA         0x0001423cu /* u32 516[0] (Q12 focal gain X) */
#define BVR9_AX1_516_VA         0x000144a8u /* u32 516[1] (Q12 focal gain Y) */

/* Stock BVRSVC command IDs (read-only / RAM-window / D0 poll only; ZERO D7 in L3.2!) */
#define BVRSVC_CMD_F2_READ      5u
#define BVRSVC_CMD_F1_WRITE     6u
#define BVRSVC_CMD_D0_POLL      17u

/* Freshness threshold: if no coherent 3-axis frame completes within 20 callbacks, fault stale. */
#define L3_MAX_STALE_TICKS      20u

/* Operating modes (observation-only) */
enum {
    L3_MODE_OFF         = 0u,
    L3_MODE_CAL_PASSIVE = 1u, /* Cal F2 + RXslot + callback timing only (ZERO F1, ZERO D7) */
    L3_MODE_SHADOW_R6   = 2u  /* Cal + timestamped 384/516 F1/F2 + Shadow R6 (ZERO D7) */
};

/* Shadow R6 profile selector */
enum {
    L3_PROF_NORMAL     = 0u, /* Lumix Video Normal (0,0) */
    L3_PROF_ACTIVE     = 1u, /* Lumix Active I.S.  (0,1) */
    L3_PROF_BOOST      = 2u, /* Lumix Boost I.S.   (1,0) */
    L3_PROF_AUTO       = 3u, /* Cohesive Auto (Lumix): fuses Tripod, Normal, Walk/Active & FastPan */
    L3_PROF_BOOST_WALK = 4u  /* Exact decoded Lumix Boost+Walk (1,1) tier */
};

/* Live cohesive Lumix detector flags (hdr->det_flags) */
enum {
    L3_DET_WALK     = (1u << 0), /* 0x106A90 timed walking detector active */
    L3_DET_TRIPOD   = (1u << 1), /* 0x475CA0 25-block stillness / tripod lock active */
    L3_DET_PAN_X    = (1u << 2), /* 0x474BC0 X-axis pan active */
    L3_DET_PAN_Y    = (1u << 3), /* 0x474BC0 Y-axis pan active */
    L3_DET_PAN_R    = (1u << 4), /* 0x474BC0 Roll-axis pan active */
    L3_DET_FAST_PAN = (1u << 5), /* 68FA/C/E secondary walking fast-pan active */
    L3_DET_CLIP     = (1u << 6), /* Normal end-stop clip cushion active */
    L3_DET_POW_RAMP = (1u << 7)  /* PowOn 770->1000 soft-start ramp in progress */
};

/* Explicit 7-state lifecycle */
enum {
    L3_LC_OFF_STOCK        = 0u,
    L3_LC_TELEM_INIT       = 1u,
    L3_LC_CAL_VALIDATE     = 2u,
    L3_LC_MEAS_VALIDATE    = 3u,
    L3_LC_SHADOW_ACTIVE    = 4u,
    L3_LC_FAULT_LATCHED    = 5u,
    L3_LC_HANDBACK_PENDING = 6u
};

/* Calibration provenance */
enum {
    L3_CAL_SRC_NONE = 0u,
    L3_CAL_SRC_EG   = 1u,
    L3_CAL_SRC_F2   = 2u,
    L3_CAL_SRC_BOTH = 3u
};

/* Status flags (hdr->state_flags) */
enum {
    L3_FLG_CAL_EG_OK    = (1u << 0),
    L3_FLG_CAL_F2_OK    = (1u << 1),
    L3_FLG_CAL_VALID    = (1u << 2),
    L3_FLG_MEAS_VALID   = (1u << 3),
    L3_FLG_ELIGIBLE     = (1u << 4),
    L3_FLG_SHADOW_RUN   = (1u << 5),
    L3_FLG_OBS_ONLY     = (1u << 6), /* Always set in L3.2 */
    L3_FLG_FAST_D0_GYRO = (1u << 7), /* Live RXslot+0x22/+0x24/+0x3A/+0x3C/+0x52 zero-F1/F2 active */
    L3_FLG_VIDEO_MODE   = (1u << 8)  /* Live [0x0A03E5C3F8] == 1 (Video mode active; 0 = Photo standby) */
};

/* Latched fault bits (hdr->fault_mask) */
enum {
    L3_FLT_NONE           = 0u,
    L3_FLT_CAL_INVALID    = (1u << 0),
    L3_FLT_STALE_GYRO     = (1u << 1),
    L3_FLT_IO_REJECT      = (1u << 2),
    L3_FLT_EPOCH_MISMATCH = (1u << 3),
    L3_FLT_HALL_INVALID   = (1u << 4),
    L3_FLT_R6_ERR         = (1u << 5)
};

/* Queue completion state (hdr->queue_state) */
enum {
    L3_Q_IDLE        = 0u,
    L3_Q_F1_INFLIGHT = 1u,
    L3_Q_F2_INFLIGHT = 2u
};

/* Acquisition FSM stages (strictly <= 1 BVRSVC enqueue per callback) */
enum {
    L3_IO_IDLE = 0u,
    L3_IO_CAL_F2_WAIT,
    L3_IO_G516_0_F1_WAIT,
    L3_IO_G516_0_F2_WAIT,
    L3_IO_G516_1_F1_WAIT,
    L3_IO_G516_1_F2_WAIT,
    L3_IO_AX0_F1_WAIT,
    L3_IO_AX0_F2_WAIT,
    L3_IO_AX1_F1_WAIT,
    L3_IO_AX1_F2_WAIT,
    L3_IO_AX2_F1_WAIT,
    L3_IO_AX2_F2_WAIT
};

typedef struct L3CaveHdr {
    uint32_t magic;                 /* +0x00: L3_MAGIC when armed */
    uint32_t mode;                  /* +0x04: L3_MODE_* (0..2) */
    uint32_t span;                  /* +0x08: shadow XY span cap (2000..19200) */
    uint32_t profile;               /* +0x0C: L3_PROF_* (0..4) */
    uint64_t rw_pa;                 /* +0x10: linear RW DRAM PA of 0x412D8000 */
    uint32_t state_flags;           /* +0x18: L3_FLG_* */
    uint32_t fault_mask;            /* +0x1C: latched L3_FLT_* */
    uint32_t lifecycle;             /* +0x20: L3_LC_* (0..6) */
    uint32_t tick_count;            /* +0x24: monotonic D0 callback count */
    uint32_t f1_count;              /* +0x28: accepted cmd 6 (F1) count */
    uint32_t f2_count;              /* +0x2C: accepted cmd 5 (F2) count */
    uint32_t io_fail_count;         /* +0x30: rejected BVRSVC enqueue count */
    uint32_t meas_seq;              /* +0x34: complete coherent 3-axis frame seq */
    uint32_t focal_epoch;           /* +0x38: increments on every zoom change */
    uint32_t meas_age_ticks;        /* +0x3C: tick_count - oldest_axis_tick */
    uint32_t inter_axis_skew_ticks; /* +0x40: ts_ax_tick[2] - ts_ax_tick[0] */
    uint32_t inter_axis_skew_us;    /* +0x44: ts_ax_us[2] - ts_ax_us[0] */
    uint32_t frame_period_us;       /* +0x48: elapsed us between complete frames */
    uint32_t cb_dt_us;              /* +0x4C: latest callback dt (us, cntpct_el0) */
    uint32_t cb_dt_min_us;          /* +0x50: min observed callback dt (us) */
    uint32_t cb_dt_max_us;          /* +0x54: max observed callback dt (us) */
    int16_t  cal_slope;             /* +0x58: validated 0x0A3E s16 (0 until valid!) */
    uint16_t cal_bias;              /* +0x5A: validated 0x0A40 u16 (0 until valid!) */
    uint16_t cal_cap;               /* +0x5C: validated 0x0A3C u16 (0 until valid!) */
    uint16_t cal_override;          /* +0x5E: validated 0x0A2E u16 */
    uint8_t  cal_source;            /* +0x60: L3_CAL_SRC_* */
    uint8_t  queue_state;           /* +0x61: L3_Q_* */
    uint8_t  hall_valid_mask;       /* +0x62: bit0=X, bit1=Y, bit2=Roll valid */
    uint8_t  ownership_state;       /* +0x63: 0=STOCK (always 0 in L3.1 obs-only) */
    int32_t  frame_384[3];          /* +0x64: atomically published coherent 384[0..2] */
    uint32_t frame_516[2];          /* +0x70: focal gain 516[0..1] for active frame */
    int32_t  frame_412[3];          /* +0x78: exact 0x2445D Q12 cnt/125us inputs */
    uint32_t ts_ax_tick[3];         /* +0x84: capture callback tick for X, Y, Roll */
    uint32_t ts_ax_us[3];           /* +0x90: capture timestamp (us low 32) for X, Y, Roll */
    int16_t  last_hall[3];          /* +0x9C: newest RXslot Hall (X, Y, Roll) */
    int16_t  shadow_cmd[3];         /* +0xA2: shadow R6 planned (X, Y, Roll) */
    int16_t  shadow_rx_pos[3];      /* +0xA8: simulated receiver endpoint follower pos */
    uint8_t  pan_state[3];          /* +0xAE: live 458[0..2] pan classifier (0..3) */
    uint8_t  status_0e;             /* +0xB1: live RXslot+0x0E */
    uint16_t shadow_rx_max_gap;     /* +0xB2: max |planned - sim_receiver| gap */
    uint16_t shadow_rx_max_dv;      /* +0xB4: max sim_receiver speed delta */
    uint16_t pad_u16;               /* +0xB6 */
    uint32_t r6_peak_act;           /* +0xB8: max |A0/A1/A2| planned by shadow R6 */
    uint32_t r6_turns;              /* +0xBC: shadow R6 reversal count (must stay 0) */
    uint32_t r6_braked;             /* +0xC0: shadow R6 braking count */
    uint32_t shadow_ticks;          /* +0xC4: shadow R6 iterations executed */
    uint32_t det_flags;             /* +0xC8: live L3_DET_* bits + (eff_mode << 8) */
    uint16_t det_pow;               /* +0xCC: live PowOn multiplier (770..1000) */
    uint8_t  det_walk_cnt;          /* +0xCE: qualifying walking strides */
    uint8_t  det_tripod_cnt;        /* +0xCF: still blocks out of 25 */
    int16_t  det_ref_off[3];        /* +0xD0: adaptive gyro DC offset (X, Y, Roll) */
    uint8_t  orientation;           /* +0xD6: 1=Landscape (default), 0=Portrait */
    uint8_t  det_pad;               /* +0xD7 */
    uint16_t cadence_ms;            /* +0xD8: 0=Stock(~24ms), 8=125Hz (default), 4=250Hz */
    uint8_t  stop_req;              /* +0xDA: 1=EL0 requests cyclic timer teardown before unpatch */
    uint8_t  rec_state;             /* +0xDB: live MovieRecState [0x0A03CD061C] (0..6) */
    int32_t  cycid;                 /* +0xDC: active uITRON cyclic timer ID (0 = none/deleted) */
    uint32_t cyc_ticks;             /* +0xE0: cyclic timer BVRSVC bit-1 wakeup count */
    uint32_t cyc_d0_pushed;         /* +0xE4: cyclic D0 (cmd 17) polls pushed when idle */
    uint32_t f8_bypass_cnt;         /* +0xE8: H3 V1 f8 sleep bypass count (L3 RAM-window only) */
    uint16_t eff_focal_q124;        /* +0xEC: unified CPU + Non-CPU focal length (Q12.4 mm) */
    uint16_t live_span_xy;          /* +0xEE: live BVR9 RXslot+0x12 dynamic travel span */
    int16_t  accel_xyz[3];          /* +0xF0: live POSTSERV ICM-426xx raw s16 X/Y/Z */
    uint8_t  posture_ready;         /* +0xF6: live [0x0A02F69E10] (1=ICM-426xx valid) */
    uint8_t  posture_ori_raw;       /* +0xF7: live [0x0A02F69EB8] (0..4) */
    uint8_t  shadow_d7_tx[8];       /* +0xF8..+0xFF: preview D7 tx[4..11] (OBS-ONLY, 0 emitted!) */
    /* +0x100..+0x13F: v0.4.1 verifiable cyclic retirement & per-axis live span diagnostics */
    uint32_t cyc_state;             /* +0x100: L3_CYC_{IDLE,ACTIVE,RETIRING,FAILED} */
    uint32_t cyc_gen;               /* +0x104: monotonic generation on cyc_state/cycid changes */
    uint32_t cyc_retire_flags;      /* +0x108: bit0=del_confirmed, bit1=non_retryable */
    uint32_t cyc_retire_attempts;   /* +0x10C: saturating del_cyc retry count */
    int32_t  cyc_last_sta_err;      /* +0x110: last acre_cyc / sta_cyc error (0=OK) */
    int32_t  cyc_last_del_err;      /* +0x114: last del_cyc error (0=OK) */
    uint16_t live_span_x;           /* +0x118: live BVR9 RXslot+0x12 X dynamic span */
    uint16_t live_span_y;           /* +0x11A: live BVR9 RXslot+0x2A Y dynamic span */
    uint32_t zero_delta_streak;     /* +0x11C: consecutive all-zero D0 delta frames (diagnostic) */
    uint32_t hdr_reserved[8];       /* +0x120..+0x13F: reserved zero (total 320 B) */
} L3CaveHdr;

typedef struct L3State {
    Planner  planner;               /* Shadow R6 coupled XY + 3-act Roll planner */
    Direct   direct;                /* Shadow R6 3-stage Lumix integrator */
    Target   target;                /* Shadow R6 Q16 target */
    uint32_t direct_seq;            /* Monotonic 4 kHz sequence */
    uint32_t io_stage;              /* L3_IO_* */
    uint32_t io_issued_epoch;       /* focal_epoch when in-flight cmd was issued */
    uint32_t io_submit_tick;        /* tick_count when current in-flight BVRSVC cmd was submitted */
    uint32_t sweep_count;           /* Completed acquisition sweeps (Roll refreshed every 4th) */
    uint8_t  io_kick_pending;       /* 1 if a D0 arrived while previous sweep was finishing */
    uint8_t  io_inflight;           /* Actual uncompleted commands pushed to BVRSVC ring */
    uint8_t  io_orphan_cnt;         /* Watchdog-timed-out commands whose late cb must be discarded */
    uint8_t  io_expected_cmd;       /* Expected BVRSVC cmd (5 or 6) for active io_stage */
    uint32_t shadow_start_tick;     /* First tick in Mode 2 with valid cal (startup stale timeout) */
    uint32_t active_mode;           /* Last mode for reset detection */
    uint32_t active_span;           /* Last span for reset detection */
    uint32_t active_profile;        /* Last profile for reset detection */
    uint64_t last_cb_us;            /* Previous hardware timestamp (us) */
    uint64_t last_frame_us;         /* Timestamp of previous complete 3-axis frame */
    uint32_t frame_pub_tick;        /* tick_count when frame_384 was last published */
    uint32_t frame_oldest_tick;     /* Oldest axis tick in published frame_384 */
    /* Staging buffer for atomic coherent 3-axis frame publication */
    int32_t  stg_384[3];
    uint32_t stg_516[2];
    uint32_t stg_tick[3];
    uint32_t stg_us[3];
    uint32_t stg_epoch;
    uint8_t  stg_mask;              /* bit0..2 = 384[0..2], bit3..4 = 516[0..1] */
    uint8_t  cal_f2_tried;          /* 1 once live F2 0x0A2E read attempted */
    uint16_t last_focal_q124;       /* Previous ECC0 focal_q124 */
    /* Lumix S5M2X-faithful integer supervisory controller state (8 ms cadence) */
    int32_t  sup_ma_ring[3][16];    /* 128 ms moving-average gyro window (16 x 8 ms) */
    int64_t  sup_ma_sum[3];         /* Running 64-bit sum of ma_ring (zero int32 UB) */
    int32_t  sup_prev_mean[3];      /* Previous 128 ms mean for zero-crossing exit */
    uint8_t  sup_ma_idx;            /* Ring write cursor 0..15 */
    uint8_t  sup_ma_fill;           /* Fill count 0..16 (0x472DF0 divide-by-count on startup) */
    uint8_t  sup_pan_active[3];     /* Lumix 0x474BC0 pan latch per axis */
    uint8_t  sup_fast_pan[3];       /* Lumix 68FA/C/E secondary walking fast-pan latch */
    uint16_t sup_pan_cnt_ms[3];     /* Qualifying primary pan duration (ms) */
    uint16_t sup_fast_cnt_ms[3];    /* Qualifying secondary walking fast-pan duration (ms) */
    uint16_t sup_clip_dwell_ms[3];  /* High-stroke (>70%) dwell duration (ms) */
    uint16_t sup_pan[3];            /* Pan factor 770..1000 */
    uint16_t sup_clip[3];           /* Clip factor 940..1000 */
    uint16_t sup_prev_i[3];         /* Previous combined I (770..1000) for pan preload */
    uint16_t sup_pow;               /* Lumix PowOn startup slew factor 770..1000 (+2/16ms) */
    uint8_t  sup_pow_div;           /* 8ms/16ms divider for PowOn */
    uint8_t  sup_ori;               /* 1=Landscape (Y vertical), 0=Portrait (X vertical) */
    uint8_t  sup_ms_rem;            /* Persistent 0..7 ms phase accumulator (zero jitter drift) */
    uint32_t last_fc[3][3];         /* Persistent active 3x3 cutoff table across variable callbacks */
    /* Lumix 0x1090D8/0x106CDC timed walking detector (0.4Hz Q=1.33 Q30 biquad + [166,1062]ms) */
    int64_t  walk_x1[2];
    int64_t  walk_x2[2];
    int64_t  walk_y1[2];
    int64_t  walk_y2[2];
    uint32_t sup_time_ms;           /* Monotonic supervisor clock (ms, +8 per step) */
    uint32_t walk_rise_ms[2];       /* Rising +th crossing timestamp per axis */
    uint32_t walk_last_ev_ms;       /* Last qualifying stride timestamp (1992 ms timeout) */
    uint8_t  walk_armed[2];         /* Rising-edge arm latch per axis */
    uint8_t  walk_events;           /* Qualifying stride counter (>=2 asserts walking) */
    uint8_t  det_walk;              /* 1 when walking gait is latched */
    uint8_t  det_tripod;            /* 1 when 25-block tripod stillness is latched */
    /* Lumix 0x474880/0x475220/0x475CA0 25-block tripod stillness & adaptive DC offset tracker */
    int64_t  blk_sum[3];
    int32_t  blk_min[3];
    int32_t  blk_max[3];
    int32_t  ref_off[3];            /* Slow thermal gyro bias reference (bounded +-800) */
    uint32_t tripod_hist;           /* 25-bit sliding window of still 128 ms blocks */
    uint8_t  blk_cnt;               /* Sample cursor within 16-sample (128 ms) block */
    uint8_t  tripod_consec;         /* Consecutive still blocks (need >= 6) */
    uint8_t  tripod_break_cnt;      /* Consecutive high-motion ticks for instant pickup breakout */
    uint8_t  det_eff_mode;          /* Effective resolved mode 0=Norm,1=Active,2=Boost,3=BoostWalk */
    /* Simulated receiver follower state for shadow divergence tracking */
    int32_t  sim_rx_pos[3];
    int32_t  sim_rx_v[3];
    uint8_t  f1_body[16];           /* Persistent zero-padded RAM-only F1 payload {0x01, be32(va)} */
    uint8_t  pkt_scratch[48];       /* Persistent 0x30-byte BVRSVC enqueue packet */
    uint8_t  f2_dst_buf[32];        /* Persistent F2 reply destination (pkt+0x20, max 26 B) */
    /* L3.2 multi-hook fast D0 gyro + cyclic scheduler state */
    uint16_t active_cadence_ms;
    uint8_t  fast_d0_primed;
    uint8_t  sup_g384_ms;
    uint32_t cb_us_rem;             /* Persistent 0..999 us fractional callback accumulator */
    int64_t  sup_g384_sum[3];
    uint16_t io_backoff_cnt;        /* Remaining D0 ticks before next fallback F1/F2 retry */
    uint16_t io_backoff_lim;        /* Current exponential backoff window (0,1,2,4..64) */
    uint8_t  video_settled;         /* 1 after >=1 D0 completed in Video mode (cleared on Photo) */
    uint8_t  last_rx_span_ok;       /* 1 if previous Video D0 had rx_span_x/y > 0 */
    uint8_t  cal_f2_fail_streak;    /* Consecutive Video F2 cal transport rejects before latching */
    uint8_t  sw_pad;
} L3State;

_Static_assert(sizeof(L3CaveHdr) == 320u, "L3CaveHdr must be 320 B");

#ifdef ZF_L3_HOST
extern L3CaveHdr g_host_hdr;
extern L3State   g_host_state;
extern uint32_t  g_host_movie_mode;
extern uint32_t  g_host_resolved_vr;
extern uint32_t  g_host_cpu_lens;
extern uint8_t   g_host_ecc0_21;
extern uint8_t   g_host_ecc0_22;
extern uint16_t  g_host_focal_q124;
extern uint64_t  g_host_now_us;
extern const uint8_t *g_host_emdm_cache;
extern uint8_t   g_host_f2_reply[256];
extern int (*g_host_enqueue_cb)(uint32_t cmd, const void *pkt, uint32_t len, uint64_t cb);
#ifdef ZF_L3_HOST_LOCK_TEST
extern int (*g_host_push_cb)(uint32_t cmd, uint32_t len, const void *pkt, uint64_t cb);
#endif

static inline const volatile L3CaveHdr *l3_ro(void) { return &g_host_hdr; }
static inline volatile L3CaveHdr *l3_hdr_rw(void)   { return &g_host_hdr; }
static inline L3State *l3_state_rw(void)            { return &g_host_state; }
static inline uint32_t l3_movie_mode(void)          { return g_host_movie_mode; }
static inline uint32_t l3_resolved_vr(void)         { return g_host_resolved_vr; }
static inline uint32_t l3_cpu_lens(void)            { return g_host_cpu_lens; }
static inline uint8_t  l3_ecc0_21(void)             { return g_host_ecc0_21; }
static inline uint8_t  l3_ecc0_22(void)             { return g_host_ecc0_22; }
static inline uint16_t l3_focal_q124(void)          { return g_host_focal_q124; }
static inline uint16_t l3_effective_focal_q124(void) { return g_host_focal_q124 ? g_host_focal_q124 : 800u; }
static inline uint32_t l3_rec_state(void)           { return 0u; }
static inline void l3_poll_posture(volatile L3CaveHdr *hdr) { (void)hdr; }
static inline uint64_t l3_now_us(void)              { return g_host_now_us; }
static inline const uint8_t *l3_emdm_cache(void)    { return g_host_emdm_cache; }
static inline int l3_bvrsvc_enqueue(uint32_t cmd, const void *pkt, uint32_t len, uint64_t cb, int from_cb) {
#ifdef ZF_L3_HOST_LOCK_TEST
    if (from_cb) return g_host_push_cb ? g_host_push_cb(cmd, len, pkt, cb) : 0;
#else
    (void)from_cb;
#endif
    return g_host_enqueue_cb ? g_host_enqueue_cb(cmd, pkt, len, cb) : 0;
}
static inline int l3_bvrsvc_idle_for_d0(void) { return 1; }
static inline int32_t l3_cyc_acre_raw(uint32_t period_ms) { (void)period_ms; return 1; }
static inline int32_t l3_cyc_sta_raw(int32_t cycid) { (void)cycid; return 0; }
static inline int32_t l3_cyc_del_raw(int32_t cycid) { (void)cycid; return 0; }
static inline void l3_dmb_ishst(void) {}
static inline void l3_clean_hdr_cyc(volatile L3CaveHdr *hdr) { (void)hdr; }
#else
extern void l3_cyc_isr(intptr_t exinf);

typedef struct {
    uint32_t cycatr;
    uint32_t pad;
    uint64_t exinf;
    uint64_t cychdr;
    uint32_t cyctim;
    uint32_t cycphs;
} L3Ccyc;

__attribute__((section(".hdr"), used, aligned(64)))
volatile L3CaveHdr l3_cave_hdr = {
    0u, L3_MODE_OFF, 4000u, L3_PROF_NORMAL, 0u,
    L3_FLG_OBS_ONLY, L3_FLT_NONE, L3_LC_OFF_STOCK,
    0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0xffffffffu, 0u,
    0, 0u, 0u, 0u, /* cal_slope/bias/cap/override = 0 until validated! */
    L3_CAL_SRC_NONE, L3_Q_IDLE, 0u, 0u,
    {0, 0, 0}, {0u, 0u}, {0, 0, 0},
    {0u, 0u, 0u}, {0u, 0u, 0u},
    {0, 0, 0}, {0, 0, 0}, {0, 0, 0},
    {0u, 0u, 0u}, 0u, 0u, 0u, 0u,
    0u, 0u, 0u, 0u,
    0u, 770u, 0u, 0u, {0, 0, 0}, 1u, 0u,
    8u, 0u, 0u, 0, 0u, 0u, 0u, 800u, 0u,
    {0, 0, 0}, 0u, 4u, {0u},
    L3_CYC_IDLE, 0u, 0u, 0u, 0, 0, 0u, 0u, 0u, {0u}
};

__attribute__((section(".state"), used, aligned(64)))
static L3State l3_cave_state;

static inline const volatile L3CaveHdr *l3_ro(void) { return &l3_cave_hdr; }

static inline uint64_t l3_rw_base(void) {
    const uint64_t pa = l3_ro()->rw_pa;
    if (pa < L3_DRAM_MIN || pa + L3_CAVE_BYTES > L3_DRAM_MAX || (pa & 0xfffu) != 0u) {
        return 0u;
    }
    return pa;
}

static inline volatile L3CaveHdr *l3_hdr_rw(void) {
    const uint64_t pa = l3_rw_base();
    return pa ? (volatile L3CaveHdr *)(uintptr_t)pa : (volatile L3CaveHdr *)0;
}

static inline L3State *l3_state_rw(void) {
    const uint64_t pa = l3_rw_base();
    const uint64_t off = (uint64_t)((uintptr_t)&l3_cave_state - (uintptr_t)&l3_cave_hdr);
    return pa ? (L3State *)(uintptr_t)(pa + off) : (L3State *)0;
}

static inline uint32_t l3_movie_mode(void)  { return *(const volatile uint32_t *)(uintptr_t)ZF_PROP_MOVIE_MODE_VA; }
static inline uint32_t l3_resolved_vr(void) { return *(const volatile uint32_t *)(uintptr_t)ZF_PROP_RESOLVED_VR_VA; }
static inline uint32_t l3_cpu_lens(void)    { return *(const volatile uint32_t *)(uintptr_t)ZF_ECC0_CPU_LENS_VA; }
static inline uint8_t  l3_ecc0_21(void)     { return *(const volatile uint8_t  *)(uintptr_t)ZF_ECC0_CAP21_VA; }
static inline uint8_t  l3_ecc0_22(void)     { return *(const volatile uint8_t  *)(uintptr_t)ZF_ECC0_CAP22_VA; }
static inline uint16_t l3_focal_q124(void)  { return *(const volatile uint16_t *)(uintptr_t)ZF_ECC0_FOCAL_Q124_VA; }
static inline uint32_t l3_rec_state(void)   { return *(const volatile uint32_t *)(uintptr_t)ZF_MOVIE_REC_STATE_VA; }

/* Lock-free unified CPU + Non-CPU manual lens focal length (Q12.4 mm). */
static inline uint16_t l3_effective_focal_q124(void) {
    const uint16_t f_q124 = l3_focal_q124();
    if (f_q124 != 0u) return f_q124;
    if (l3_cpu_lens() == 0u) {
        const uint32_t slot = *(const volatile uint32_t *)(uintptr_t)ZF_PROP_NONCPU_SLOT_VA;
        if (slot < 20u) {
            const uint32_t f_01mm = *(const volatile uint32_t *)(uintptr_t)(ZF_PROP_NONCPU_FOCAL0_VA + (uint64_t)slot * 4u);
            if (f_01mm >= 10u && f_01mm <= 20000u) {
                return (uint16_t)((f_01mm * 16u + 5u) / 10u);
            }
        }
    }
    return 800u; /* 50.0 mm fallback only if Non-CPU lens slot is unset */
}

/* Lock-free POSTSERV ICM-426xx 3-axis accelerometer & camera orientation read. */
static inline void l3_poll_posture(volatile L3CaveHdr *hdr) {
    const uint8_t ready = *(const volatile uint8_t *)(uintptr_t)ZF_POSTURE_READY_VA;
    hdr->posture_ready = ready;
    if (ready == 1u) {
        hdr->accel_xyz[0] = *(const volatile int16_t *)(uintptr_t)ZF_POSTURE_RAW_X_VA;
        hdr->accel_xyz[1] = *(const volatile int16_t *)(uintptr_t)ZF_POSTURE_RAW_Y_VA;
        hdr->accel_xyz[2] = *(const volatile int16_t *)(uintptr_t)ZF_POSTURE_RAW_Z_VA;
        uint32_t ori = *(const volatile uint32_t *)(uintptr_t)ZF_POSTURE_ORIENT_VA;
        hdr->posture_ori_raw = (ori <= 4u) ? (uint8_t)ori : 4u;
        if (ori > 3u) {
            ori = *(const volatile uint32_t *)(uintptr_t)ZF_POSTURE_LAST_ORI_VA;
        }
        if (ori <= 3u) {
            hdr->orientation = (ori == 1u || ori == 2u) ? 0u : 1u; /* 1,2=Portrait(0), 0,3=Landscape(1) */
        }
    }
}

typedef int32_t (*l3_acre_cyc_fn)(const L3Ccyc *pk);
typedef int32_t (*l3_cyc_id_fn)(int32_t cycid);

static inline int l3_bvrsvc_idle_for_d0(void) {
    if (*(const volatile uint32_t *)(uintptr_t)ZF_BVRSVC_STATE_VA != 2u) return 0;
    const uint32_t tail = *(const volatile uint32_t *)(uintptr_t)ZF_BVRSVC_RING_TAIL_VA;
    const uint32_t head = *(const volatile uint32_t *)(uintptr_t)ZF_BVRSVC_RING_HEAD_VA;
    return (head == tail) ? 1 : 0;
}

static inline int32_t l3_cyc_acre_raw(uint32_t period_ms) {
    if (*(const volatile uint32_t *)(uintptr_t)ZF_UITRON_ACRE_CYC_VA != ZF_UITRON_ACRE_PREIMAGE) {
        return -41; /* E_OBJ */
    }
    L3Ccyc pk;
    pk.cycatr = 0u;
    pk.pad    = 0u;
    pk.exinf  = 0u;
    pk.cychdr = (uint64_t)(uintptr_t)&l3_cyc_isr;
    pk.cyctim = period_ms;
    pk.cycphs = period_ms;
    return ((l3_acre_cyc_fn)(uintptr_t)ZF_UITRON_ACRE_CYC_VA)(&pk);
}

static inline int32_t l3_cyc_sta_raw(int32_t cycid) {
    if (*(const volatile uint32_t *)(uintptr_t)ZF_UITRON_STA_CYC_VA != ZF_UITRON_STA_PREIMAGE) {
        return -41; /* E_OBJ */
    }
    return ((l3_cyc_id_fn)(uintptr_t)ZF_UITRON_STA_CYC_VA)(cycid);
}

static inline int32_t l3_cyc_del_raw(int32_t cycid) {
    if (*(const volatile uint32_t *)(uintptr_t)ZF_UITRON_DEL_CYC_VA != ZF_UITRON_DEL_PREIMAGE) {
        return -41; /* E_OBJ */
    }
    return ((l3_cyc_id_fn)(uintptr_t)ZF_UITRON_DEL_CYC_VA)(cycid);
}

/* Clean the two cache lines spanning cycid (+0xDC) and cyc_state..cyc_last_del_err (+0x100..+0x11F)
 * to Point of Coherency so EL0 reads via g_cave_pa never observe stale dirty lines. */
static inline void l3_clean_hdr_cyc(volatile L3CaveHdr *hdr) {
    const uint64_t base = (uint64_t)(uintptr_t)hdr;
    const uint64_t line0 = base + 0xc0u;
    const uint64_t line1 = base + 0x100u;
    __asm__ volatile(
        "dmb ishst\n\t"
        "dc cvac, %0\n\t"
        "dc cvac, %1\n\t"
        "dsb ish"
        :
        : "r"(line0), "r"(line1)
        : "memory"
    );
}

/* Exact match to stock EG 0x40C7D584: 24 MHz ARM generic timer cntpct_el0 / 24 = us. */
static inline uint64_t l3_now_us(void) {
    uint64_t cnt;
    __asm__ volatile("mrs %0, cntpct_el0" : "=r"(cnt));
    return cnt / 24u;
}

static inline const uint8_t *l3_emdm_cache(void) {
    const uint64_t p = *(const volatile uint64_t *)(uintptr_t)ZF_EMDM_CACHE_PTR_VA;
    if (p < L3_DRAM_MIN || p + 0x0b00u > L3_DRAM_MAX) return (const uint8_t *)0;
    return (const uint8_t *)(uintptr_t)p;
}

typedef int (*l3_bvrsvc_enq_fn)(uint32_t cmd, const void *pkt, uint32_t len, uint64_t cb);
typedef int (*l3_bvrsvc_push_fn)(uint32_t cmd, uint32_t len, const void *pkt, uint64_t cb);

/* Lock-safe BVRSVC submit:
 *  - from_cb==0 (D0 hook 0x40E86144, vrLockObj NOT held): calls public 0x40E82F4C(cmd, pkt, len, cb).
 *  - from_cb==1 (l3_c_on_io_done inside 0x40E83430, vrLockObj 0x0A03CA0C48 IS held): checks BVRSVC
 *    state [0x0A03CA0C70] in {2,3,4} and calls leaf ring push 0x40E82D64(cmd, len, pkt, cb) (acquires
 *    only ring mutex 0x0A03CA0430, matching stock 0x40E83430 calls at 0x40E83660/36F4/37F8/385C). */
static inline int l3_bvrsvc_enqueue(uint32_t cmd, const void *pkt, uint32_t len, uint64_t cb, int from_cb) {
    const uint32_t bvr_st = *(const volatile uint32_t *)(uintptr_t)ZF_BVRSVC_STATE_VA;
    if (bvr_st < 2u || bvr_st > 4u) return 0;
    if (from_cb) {
        if (*(const volatile uint32_t *)(uintptr_t)ZF_BVRSVC_PUSH_VA != ZF_BVRSVC_PUSH_PREIMAGE) {
            return 0;
        }
        return ((l3_bvrsvc_push_fn)(uintptr_t)ZF_BVRSVC_PUSH_VA)(cmd, len, pkt, cb);
    }
    if (*(const volatile uint32_t *)(uintptr_t)ZF_BVRSVC_ENQUEUE_VA != ZF_BVRSVC_ENQ_PREIMAGE) {
        return 0;
    }
    return ((l3_bvrsvc_enq_fn)(uintptr_t)ZF_BVRSVC_ENQUEUE_VA)(cmd, pkt, len, cb);
}

static inline void l3_dmb_ishst(void) {
    __asm__ volatile("dmb ishst" ::: "memory");
}
#endif

static uint16_t rd_u16_le(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static int16_t rd_s16_le(const uint8_t *p) {
    return (int16_t)rd_u16_le(p);
}

static uint32_t rd_u32_le(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int32_t rd_s32_le(const uint8_t *p) {
    return (int32_t)rd_u32_le(p);
}

static void wr_u32_le(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
    p[2] = (uint8_t)((v >> 16) & 0xffu);
    p[3] = (uint8_t)((v >> 24) & 0xffu);
}

static void wr_u64_le(uint8_t *p, uint64_t v) {
    wr_u32_le(p, (uint32_t)(v & 0xffffffffu));
    wr_u32_le(p + 4, (uint32_t)(v >> 32));
}

static void zero_bytes(uint8_t *p, uint32_t n) {
    for (uint32_t i = 0u; i < n; i++) p[i] = 0u;
}

static int32_t clamp20(int64_t v) {
    if (v < -524288LL) return -524288;
    if (v >  524287LL) return  524287;
    return (int32_t)v;
}

static uint32_t clamp_span(uint32_t s) {
    if (s < 1000u) return 1000u;
    if (s > (uint32_t)MAX_XY) return (uint32_t)MAX_XY;
    return s;
}

/* Strict eligibility predicate: Movie mode == 1, Resolved VR == 2 (Sport), non-VR lens. */
static uint32_t l3_is_movie_sport_nonvr(void) {
    if (l3_movie_mode() != 1u) return 0u;
    if (l3_resolved_vr() != 2u) return 0u;
    if ((l3_ecc0_21() & 0x04u) != 0u) return 0u;
    if ((l3_ecc0_22() & 0x80u) != 0u) return 0u;
    const uint32_t cpu = l3_cpu_lens();
    if (cpu == 0u) return 1u;
    if (cpu == 1u && l3_focal_q124() != 0u) return 1u;
    return 0u;
}

/* Strict EMDM 0x0A2E..0x0A47 calibration validator (rejects zeroed or implausible blocks). */
static int l3_apply_cal_block(volatile L3CaveHdr *hdr, const uint8_t *blk, uint8_t src_bit) {
    const uint16_t ovr   = rd_u16_le(blk + 0x00u);
    const uint16_t cap   = rd_u16_le(blk + 0x0eu); /* 0x0A3C */
    const int16_t  slope = rd_s16_le(blk + 0x10u); /* 0x0A3E */
    const uint16_t bias  = rd_u16_le(blk + 0x12u); /* 0x0A40 */
    if (slope >= 0 || slope < -8192) return 0;
    if (bias < 1000u || bias > 60000u) return 0;
    if (cap < 1000u || cap > 31250u) return 0;
    hdr->cal_override = ovr;
    hdr->cal_cap      = cap;
    hdr->cal_slope    = slope;
    hdr->cal_bias     = bias;
    hdr->cal_source  |= src_bit;
    hdr->state_flags |= L3_FLG_CAL_VALID;
    hdr->fault_mask  &= ~L3_FLT_CAL_INVALID;
    return 1;
}

/* Exact stock BVR9 0x2445D integrator input scaling (Q12 counts / 125 us) -> R6 Q16 / 250 us. */
void l3_scale_384_to_r6(const int32_t g384[3], const uint32_t g516[2],
                        int32_t out_412[3], int32_t out_r6_vel[3]) {
    const int64_t p0 = ((int64_t)g384[0] * (int64_t)(uint64_t)g516[0]) >> 12;
    const int64_t p1 = ((int64_t)g384[1] * (int64_t)(uint64_t)g516[1]) >> 12;
    out_412[0] = clamp20(p0);
    out_412[1] = clamp20(p1);
    out_412[2] = clamp20((int64_t)g384[2]);
    /* 1 R6 tick (250 us) = 2 BVR9 ticks (125 us); Q16 = Q12 * 16 => total * 32. */
    out_r6_vel[0] = out_412[0] * 32;
    out_r6_vel[1] = out_412[1] * 32;
    out_r6_vel[2] = out_412[2] * 32;
}

void l3_c_on_io_done(uint32_t mapped_cmd, const uint32_t *res);

__attribute__((noinline))
static int l3_submit_cmd(volatile L3CaveHdr *hdr, L3State *st, uint32_t cmd,
                         uint32_t addr, uint32_t len, uint32_t ptr_off, uint64_t ptr_val, int from_cb) {
    if (st->io_inflight >= 2u) {
        hdr->io_fail_count++;
        hdr->fault_mask |= L3_FLT_IO_REJECT;
        return 0;
    }
    zero_bytes(st->pkt_scratch, 48u);
    wr_u32_le(st->pkt_scratch + 0x04u, addr);
    wr_u32_le(st->pkt_scratch + 0x08u, len);
    wr_u64_le(st->pkt_scratch + ptr_off, ptr_val);
    const int ok = l3_bvrsvc_enqueue(cmd, st->pkt_scratch, 0x30u, (uint64_t)(uintptr_t)&l3_c_on_io_done, from_cb);
    if (ok) {
        if (cmd == BVRSVC_CMD_F2_READ) { hdr->f2_count++; hdr->queue_state = L3_Q_F2_INFLIGHT; }
        else                           { hdr->f1_count++; hdr->queue_state = L3_Q_F1_INFLIGHT; }
        st->io_submit_tick  = hdr->tick_count;
        st->io_issued_epoch = hdr->focal_epoch;
        st->io_expected_cmd = (uint8_t)cmd;
        st->io_inflight++;
    } else {
        hdr->io_fail_count++;
        hdr->fault_mask |= L3_FLT_IO_REJECT;
        hdr->queue_state = L3_Q_IDLE;
    }
    return ok;
}

__attribute__((noinline))
static void l3_reset_io(volatile L3CaveHdr *hdr, L3State *st) {
    hdr->queue_state    = L3_Q_IDLE;
    st->io_stage        = L3_IO_IDLE;
    st->io_kick_pending = 0u;
}

__attribute__((noinline))
static int l3_submit_f2(volatile L3CaveHdr *hdr, L3State *st, uint16_t addr, uint16_t len, int from_cb) {
    if (len == 0u || len > (uint16_t)sizeof(st->f2_dst_buf)) return 0;
    zero_bytes(st->f2_dst_buf, (uint32_t)sizeof(st->f2_dst_buf));
    /* BVRPRO cmd=5 completion (0x40e81144 & 0x40e8174c) unconditionally calls
     * memcpy(dst=*(u64*)(pkt+0x20), src=0x0a03c9ef94, min(len, 0xff7)). */
    return l3_submit_cmd(hdr, st, BVRSVC_CMD_F2_READ, (uint32_t)addr, (uint32_t)len,
                         0x20u, (uint64_t)(uintptr_t)st->f2_dst_buf, from_cb);
}

__attribute__((noinline))
static int l3_submit_f1_window(volatile L3CaveHdr *hdr, L3State *st, uint32_t bvr9_va, int from_cb) {
    zero_bytes(st->f1_body, (uint32_t)sizeof(st->f1_body));
    st->f1_body[0] = 0x01u;
    st->f1_body[1] = (uint8_t)((bvr9_va >> 24) & 0xffu);
    st->f1_body[2] = (uint8_t)((bvr9_va >> 16) & 0xffu);
    st->f1_body[3] = (uint8_t)((bvr9_va >>  8) & 0xffu);
    st->f1_body[4] = (uint8_t)(bvr9_va & 0xffu);
    /* Verified in EG 0x40E87438..0x40E87490 (cmd=6 -> sel 0x0E F1 00):
     *   pkt+0x04 u16 = full 16-bit addr (0x10F4), pkt+0x08 u32 = len (5), pkt+0x18 u64 = src ptr. */
    return l3_submit_cmd(hdr, st, BVRSVC_CMD_F1_WRITE, BVR9_F1_WIN_ADDR, 5u,
                         0x18u, (uint64_t)(uintptr_t)st->f1_body, from_cb);
}

static void l3_chain_f2(volatile L3CaveHdr *hdr, L3State *st, uint32_t next_stage) {
    st->io_stage = l3_submit_f2(hdr, st, BVR9_F2_WIN_ADDR, 4u, 1) ? next_stage : L3_IO_IDLE;
}

static void l3_chain_f1(volatile L3CaveHdr *hdr, L3State *st, uint32_t va, uint32_t next_stage) {
    st->io_stage = l3_submit_f1_window(hdr, st, va, 1) ? next_stage : L3_IO_IDLE;
}

/* Exact decoded Panasonic S5M2X V2.7 cutoff lookup tables (d = 1000 - I, 1..229).
 * Both stepped (Normal & Boost) and fine (Active, ceiling interpolation) match
 * lut.csv bit-exact (0/229 mismatches, 0 mHz max error). Zero FP/SIMD. */
static const uint8_t L3_LUT_D_BP[34] = {
    0u, 1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u, 9u, 10u, 11u, 12u, 13u, 14u, 15u, 16u,
    17u, 18u, 19u, 20u, 21u, 31u, 41u, 51u, 61u, 71u, 81u, 91u, 101u, 141u, 181u, 221u, 229u
};
static const uint16_t L3_LUT_STEP[33] = {
    0u, 19u, 31u, 41u, 48u, 76u, 95u, 114u, 153u, 191u, 191u, 229u, 229u,
    305u, 305u, 305u, 305u, 381u, 381u, 381u, 381u, 458u, 611u, 763u, 916u,
    1222u, 1529u, 1835u, 2450u, 3065u, 3681u, 4918u, 6160u
};
static const uint16_t L3_LUT_FINE_BP[34] = {
    0u, 19u, 31u, 41u, 48u, 76u, 95u, 114u, 153u, 191u, 210u, 229u, 267u,
    305u, 324u, 343u, 362u, 381u, 401u, 420u, 439u, 458u, 611u, 763u, 916u,
    1222u, 1529u, 1835u, 2450u, 3065u, 3681u, 4981u, 6160u, 6500u
};

static uint32_t l3_lumix_lut(uint32_t d, int fine) {
    if (d == 0u) return 19u;
    if (d >= 229u) return fine ? 6500u : 6160u;
    if (!fine) {
        if (d <= 21u) return L3_LUT_STEP[d];
        for (uint32_t k = 21u; k < 32u; k++) {
            if (d < (uint32_t)L3_LUT_D_BP[k + 1u]) return L3_LUT_STEP[k];
        }
        return L3_LUT_STEP[32];
    }
    if (d <= 21u) return L3_LUT_FINE_BP[d];
    for (uint32_t k = 21u; k < 33u; k++) {
        const uint32_t d0 = (uint32_t)L3_LUT_D_BP[k];
        const uint32_t d1 = (uint32_t)L3_LUT_D_BP[k + 1u];
        if (d <= d1) {
            const uint32_t f0 = (uint32_t)L3_LUT_FINE_BP[k];
            const uint32_t f1 = (uint32_t)L3_LUT_FINE_BP[k + 1u];
            return f0 + ((d - d0) * (f1 - f0) + (d1 - d0) - 1u) / (d1 - d0);
        }
    }
    return 6500u;
}

static uint32_t l3_focal_mm(uint16_t focal_q124) {
    uint32_t mm = (focal_q124 > 0u) ? (uint32_t)((focal_q124 + 8u) >> 4) : 50u;
    if (mm < 14u) mm = 14u;
    if (mm > 240u) mm = 240u;
    return mm;
}

static uint32_t l3_lumix_normal_i(uint32_t mm) {
    if (mm <= 140u) return 970u;
    if (mm >= 200u) return 988u;
    return 970u + ((mm - 140u) * 18u) / 60u;
}

static uint32_t l3_lumix_base_i(int eff_boost, int eff_walk, unsigned axis, uint32_t mm) {
    if (eff_boost) {
        /* Exact S5M2X ordinary Boost curve: interpolates from 999 toward Normal(mm) across 140..240 mm. */
        if (mm <= 140u) return 999u;
        const uint32_t norm = l3_lumix_normal_i(mm);
        return 999u - ((999u - norm) * (mm - 140u)) / 100u;
    }
    if (eff_walk) {
        if (axis == 2u || mm >= 29u) return 989u;
        return 959u + (mm - 14u) * 2u; /* 14mm->959(763mHz), 24mm->979(458mHz), 29mm->989(229/381mHz) */
    }
    return l3_lumix_normal_i(mm);
}

static uint32_t l3_popcount25(uint32_t m) {
    uint32_t c = 0u;
    m &= 0x01ffffffu;
    while (m) { m &= (m - 1u); c++; }
    return c;
}

static void l3_reset_lumix_sup_ex(L3State *st, uint32_t prof, uint16_t focal_q124,
                                  uint16_t init_pow, uint8_t ori) {
    zero_bytes((uint8_t *)st->sup_ma_ring, (uint32_t)sizeof(st->sup_ma_ring));
    const uint32_t mm = l3_focal_mm(focal_q124);
    const int eff_boost = (prof == L3_PROF_BOOST || prof == L3_PROF_BOOST_WALK) ? 1 : 0;
    const int eff_walk  = (prof == L3_PROF_ACTIVE || prof == L3_PROF_BOOST_WALK) ? 1 : 0;
    const uint32_t roll_cap = (eff_boost && !eff_walk) ? 994u : 991u;
    for (unsigned i = 0u; i < 3u; i++) {
        uint32_t base = l3_lumix_base_i(eff_boost, eff_walk, i, mm);
        if (i == 2u && base > roll_cap) base = roll_cap;
        st->sup_ma_sum[i]        = 0;
        st->sup_prev_mean[i]     = 0;
        st->sup_pan_active[i]    = 0u;
        st->sup_fast_pan[i]      = 0u;
        st->sup_pan_cnt_ms[i]    = 0u;
        st->sup_fast_cnt_ms[i]   = 0u;
        st->sup_clip_dwell_ms[i] = 0u;
        st->sup_pan[i]           = 1000u;
        st->sup_clip[i]          = 1000u;
        st->sup_prev_i[i]        = (uint16_t)base;
        const uint32_t f0_init   = l3_lumix_lut(1000u - base, (eff_walk && !eff_boost) ? 1 : 0);
        const uint32_t blate     = (base > 983u) ? 983u : base;
        const uint32_t f12_init  = l3_lumix_lut(1000u - blate, (eff_walk && !eff_boost) ? 1 : 0);
        st->last_fc[i][0]        = f0_init;
        st->last_fc[i][1]        = f12_init;
        st->last_fc[i][2]        = f12_init;
        st->blk_sum[i]           = 0;
        st->blk_min[i]           = 0;
        st->blk_max[i]           = 0;
        st->ref_off[i]           = 0;
    }
    for (unsigned a = 0u; a < 2u; a++) {
        st->walk_x1[a] = 0; st->walk_x2[a] = 0;
        st->walk_y1[a] = 0; st->walk_y2[a] = 0;
        st->walk_rise_ms[a] = 0u;
        st->walk_armed[a]   = 0u;
    }
    st->sup_ma_idx       = 0u;
    st->sup_ma_fill      = 0u;
    st->sup_pow          = (init_pow >= 770u && init_pow <= 1000u) ? init_pow : 1000u;
    st->sup_pow_div      = 0u;
    st->sup_ori          = (ori == 0u) ? 0u : 1u;
    st->sup_g384_ms      = 0u;
    st->cb_us_rem        = 0u;
    st->sup_g384_sum[0]  = 0;
    st->sup_g384_sum[1]  = 0;
    st->sup_g384_sum[2]  = 0;
    st->sup_ms_rem       = 0u;
    st->sup_time_ms      = 0u;
    st->walk_last_ev_ms  = 0u;
    st->walk_events      = 0u;
    st->det_walk         = 0u;
    st->det_tripod       = 0u;
    st->tripod_hist      = 0u;
    st->blk_cnt          = 0u;
    st->tripod_consec    = 0u;
    st->tripod_break_cnt = 0u;
    st->det_eff_mode     = (uint8_t)((eff_boost ? 2u : 0u) | (eff_walk ? 1u : 0u));
}

__attribute__((unused))
static void l3_reset_lumix_sup(L3State *st, uint32_t prof, uint16_t focal_q124) {
    l3_reset_lumix_sup_ex(st, prof, focal_q124, 1000u, 1u);
}

static void l3_reset_shadow_r6(volatile L3CaveHdr *hdr, L3State *st,
                               int seed_x, int seed_y, int seed_r,
                               int span_x, int span_y) {
    zero_bytes((uint8_t *)&st->planner, (uint32_t)sizeof(st->planner));
    st->planner.Lx = span_x;
    st->planner.Ly = span_y;
    st->planner.roll_slope = hdr->cal_slope;
    st->planner.roll_bias  = hdr->cal_bias;
    st->planner.roll_span  = (int)hdr->cal_cap;
    st->planner.roll_enabled = 1;

    int sx = cap_signed(seed_x, span_x);
    int sy = cap_signed(seed_y, span_y);
    int sr = cap_signed(seed_r, safe_roll_bound(sx, sy, hdr->cal_slope, hdr->cal_bias, (int)hdr->cal_cap));
    if (!fits_xy_rx(sx, sy, span_x, span_y) || !actuators_fit(sx, sy, sr)) {
        sx = 0; sy = 0; sr = 0;
    }
    st->planner.m[0].x = sx; st->planner.m[0].previous_position = sx; st->planner.m[0].prior = sx * 65536;
    st->planner.m[1].x = sy; st->planner.m[1].previous_position = sy; st->planner.m[1].prior = sy * 65536;
    st->planner.m[2].x = sr; st->planner.m[2].previous_position = sr; st->planner.m[2].prior = sr * 65536;

    st->sim_rx_pos[0] = sx; st->sim_rx_pos[1] = sy; st->sim_rx_pos[2] = sr;
    st->sim_rx_v[0] = 0;    st->sim_rx_v[1] = 0;    st->sim_rx_v[2] = 0;

    direct_reset(&st->direct);
    st->direct_seq = 0u;
    zero_bytes((uint8_t *)&st->target, (uint32_t)sizeof(st->target));
    st->target.q16[0] = sx * 65536;
    st->target.q16[1] = sy * 65536;
    st->target.q16[2] = sr * 65536;

    /* On camera cold engagement in Auto (Lumix), use genuine 770->1000 PowOn soft start;
     * fixed Normal/Active/Boost keep 1000 for immediate deterministic response & Lumix.npy parity. */
    const uint16_t init_pow = (hdr->profile == L3_PROF_AUTO) ? 770u : 1000u;
    l3_reset_lumix_sup_ex(st, hdr->profile, l3_focal_q124(), init_pow, hdr->orientation);
}

/* Update Lumix 0x1090D8/0x106CDC timed walking detector + 0x474880/0x475CA0 tripod & bias tracker. */
__attribute__((noinline))
static void l3_step_lumix_detectors_8ms(L3State *st, const int32_t g384[3]) {
    const uint32_t now_ms = st->sup_time_ms;
    st->sup_time_ms = now_ms + 8u;

    /* A. Lumix 0x1090D8 0.4 Hz Q=1.33 LPF biquad residual (Q30 integer) + 0x106CDC timed crossing
     *    Window [166, 1062] ms (0.47..3.01 Hz), >=2 strides assert, 1992 ms release timeout. */
    const int64_t B0 = 107700LL;
    const int64_t B1 = 215400LL;
    const int64_t A1 = -2130943475LL;
    const int64_t A2 = 1057632450LL;
    const int64_t WALK_TH     = 1200LL;
    const int64_t WALK_MAX_TH = 18000LL; /* Reject violent whip-pan spikes (>18k) from gait arming */
    /* Block walking entry ONLY during sustained unidirectional pan (>=300 ms, never brief stride crests) */
    const int block_walk_entry = (!st->det_walk &&
                                  (st->sup_pan_cnt_ms[0] >= 300u || st->sup_pan_cnt_ms[1] >= 300u)) ? 1 : 0;

    for (unsigned a = 0u; a < 2u; a++) {
        const int64_t x0 = (int64_t)clamp20((int64_t)g384[a]);
        const int64_t y0 = (B0 * x0 + B1 * st->walk_x1[a] + B0 * st->walk_x2[a]
                            - A1 * st->walk_y1[a] - A2 * st->walk_y2[a]) >> 30;
        st->walk_x2[a] = st->walk_x1[a]; st->walk_x1[a] = x0;
        st->walk_y2[a] = st->walk_y1[a]; st->walk_y1[a] = y0;
        const int64_t res = x0 - y0;
        const int64_t ares = (res < 0) ? -res : res;

        if (ares > WALK_MAX_TH || block_walk_entry) {
            st->walk_armed[a] = 0u;
            continue;
        }
        if (!st->walk_armed[a]) {
            if (res >= WALK_TH) {
                st->walk_armed[a]   = 1u;
                st->walk_rise_ms[a] = now_ms;
            }
        } else {
            const uint32_t dt = now_ms - st->walk_rise_ms[a];
            if (res <= -WALK_TH) {
                if (dt >= 166u && dt <= 1062u) {
                    /* Require >=166 ms temporal separation so simultaneous diagonal XY
                     * crossings on one single swing cannot double-count as 2 strides. */
                    if (st->walk_events == 0u || (uint32_t)(now_ms - st->walk_last_ev_ms) >= 166u) {
                        if (st->walk_events < 255u) st->walk_events++;
                        st->walk_last_ev_ms = now_ms;
                        if (st->walk_events >= 2u) st->det_walk = 1u;
                    }
                }
                st->walk_armed[a] = 0u;
            } else if (dt > 1062u) {
                st->walk_armed[a] = 0u;
            }
        }
    }
    if (st->det_walk && (uint32_t)(now_ms - st->walk_last_ev_ms) >= 1992u) {
        st->det_walk    = 0u;
        st->walk_events = 0u;
    } else if (!st->det_walk && st->walk_events > 0u &&
               (uint32_t)(now_ms - st->walk_last_ev_ms) >= 1992u) {
        st->walk_events = 0u;
    }

    /* B. Lumix 0x474880/0x475CA0 16-sample (128 ms) block stats + 25-block tripod + bias tracker */
    int high_motion = 0;
    for (unsigned i = 0u; i < 3u; i++) {
        const int32_t gx = clamp20((int64_t)g384[i]);
        const int64_t dg = (int64_t)gx - (int64_t)st->ref_off[i];
        const int64_t adg = (dg < 0) ? -dg : dg;
        if (adg > 1500LL) high_motion = 1;
        if (st->blk_cnt == 0u) {
            st->blk_sum[i] = (int64_t)gx;
            st->blk_min[i] = gx;
            st->blk_max[i] = gx;
        } else {
            st->blk_sum[i] += (int64_t)gx;
            if (gx < st->blk_min[i]) st->blk_min[i] = gx;
            if (gx > st->blk_max[i]) st->blk_max[i] = gx;
        }
    }
    /* Instant pickup breakout: 2 consecutive high-motion ticks immediately clear tripod lock */
    if (high_motion) {
        if (st->tripod_break_cnt < 255u) st->tripod_break_cnt++;
        if (st->tripod_break_cnt >= 2u) {
            st->det_tripod    = 0u;
            st->tripod_consec = 0u;
        }
    } else {
        st->tripod_break_cnt = 0u;
    }

    st->blk_cnt++;
    if (st->blk_cnt >= 16u) {
        st->blk_cnt = 0u;
        int still = 1;
        int quiet_spread = 1;
        int32_t bmean[3];
        for (unsigned i = 0u; i < 3u; i++) {
            bmean[i] = (int32_t)(st->blk_sum[i] / 16);
            const int64_t dm = (int64_t)bmean[i] - (int64_t)st->ref_off[i];
            const int64_t adm = (dm < 0) ? -dm : dm;
            const int64_t sp = (int64_t)st->blk_max[i] - (int64_t)st->blk_min[i];
            if (sp >= 600LL) quiet_spread = 0;
            if (adm >= 350LL || sp >= 600LL) still = 0;
        }
        /* Slow adaptive thermal zero-offset bias tracking (0x475220, clamped +-800):
         * track whenever block spread is quiet and mean lies within thermal bias range. */
        if (quiet_spread && !st->det_walk) {
            for (unsigned i = 0u; i < 3u; i++) {
                if (bmean[i] >= -800 && bmean[i] <= 800) {
                    int32_t nxt = st->ref_off[i] + (bmean[i] - st->ref_off[i]) / 8;
                    if (nxt >  800) nxt =  800;
                    if (nxt < -800) nxt = -800;
                    st->ref_off[i] = nxt;
                }
            }
        }
        st->tripod_hist = ((st->tripod_hist << 1) | (still ? 1u : 0u)) & 0x01ffffffu;
        if (still) {
            if (st->tripod_consec < 255u) st->tripod_consec++;
            if (!st->det_walk && st->tripod_consec >= 6u && l3_popcount25(st->tripod_hist) >= 16u) {
                st->det_tripod = 1u;
            }
        } else {
            st->tripod_consec = 0u;
        }
    }
}

/* Step the cohesive Lumix S5M2X supervisory cascade by 8 ms (detectors + dual-gate pan +
 * PowOn + Clip + Cent + Roll cap + stage 1/2 <= 983 cap + exact stepped/fine LUTs). */
__attribute__((noinline))
static void l3_step_lumix_8ms(L3State *st, uint32_t prof, uint16_t focal_q124,
                              const int32_t g384[3], const int32_t pos[3],
                              int span_x, int span_y, uint32_t fc[3][3]) {
    /* 0. Always step Lumix walking + tripod + zero-offset detectors for telemetry & Auto mode */
    l3_step_lumix_detectors_8ms(st, g384);

    /* Resolve effective (boost, walk) branch */
    const uint32_t mm = l3_focal_mm(focal_q124);
    int eff_boost = 0;
    int eff_walk  = 0;
    if (prof == L3_PROF_ACTIVE) {
        eff_walk = 1;
    } else if (prof == L3_PROF_BOOST) {
        eff_boost = 1;
    } else if (prof == L3_PROF_BOOST_WALK) {
        eff_boost = 1;
        eff_walk  = 1;
    } else if (prof == L3_PROF_AUTO) {
        /* Cohesive Auto (Lumix): exact [BIN] 0x485A2C EEP[0x681C]=80 mm walking gate!
         * Walk (<=80 mm) -> Active I.S., Tripod -> Boost Lock, else Video Normal. */
        if (st->det_walk && mm <= 80u) eff_walk  = 1;
        else if (st->det_tripod)       eff_boost = 1;
    }
    st->det_eff_mode = (uint8_t)((eff_boost ? 2u : 0u) | (eff_walk ? 1u : 0u));

    /* PowOn startup ramp (clean.txt:131: 770 -> 1000 at +2 / 16 ms = 1840 ms) */
    if (st->sup_pow < 1000u) {
        st->sup_pow_div ^= 1u;
        if (st->sup_pow_div == 0u) {
            st->sup_pow = (st->sup_pow + 2u < 1000u) ? (uint16_t)(st->sup_pow + 2u) : 1000u;
        }
    }

    const uint8_t idx = st->sup_ma_idx;
    st->sup_ma_idx = (uint8_t)((idx + 1u) & 15u);
    if (st->sup_ma_fill < 16u) st->sup_ma_fill++;
    const int64_t ma_div = (int64_t)st->sup_ma_fill;
    const int fine = (eff_walk && !eff_boost) ? 1 : 0; /* Exact Audit.md predicate: walk && !boost */
    const unsigned vert_ax = (st->sup_ori == 1u) ? 1u : 0u; /* Landscape=Y, Portrait=X */
    /* Exact [BIN] 0x4765A0..CC Roll cap: 994 ONLY for Boost&&!Walk, else 991 */
    const uint32_t roll_cap = (eff_boost && !eff_walk) ? 994u : 991u;
    const int use_ref_off = (prof == L3_PROF_AUTO) ? 1 : 0;

    for (unsigned i = 0u; i < 3u; i++) {
        st->sup_ma_sum[i] -= (int64_t)st->sup_ma_ring[i][idx];
        st->sup_ma_ring[i][idx] = g384[i];
        st->sup_ma_sum[i] += (int64_t)g384[i];
        /* Exact 0x472DF0 divide-by-count during fill, then /16, minus adaptive DC offset in Auto */
        const int64_t mean_g64 = (st->sup_ma_sum[i] / ma_div) - (use_ref_off ? (int64_t)st->ref_off[i] : 0LL);
        const int32_t mean_g   = (mean_g64 > 2147483647LL) ? 2147483647
                               : (mean_g64 < -2147483647LL) ? -2147483647
                               : (int32_t)mean_g64;
        const int64_t amean    = (mean_g64 < 0) ? -mean_g64 : mean_g64;
        const int32_t pmean    = st->sup_prev_mean[i];
        const int crossed_zero = (pmean > 0 && mean_g < 0) || (pmean < 0 && mean_g > 0);
        st->sup_prev_mean[i]   = mean_g;

        /* 1. Lumix 0x474BC0 dual-gate pan detector (BQ1 DC-compensated 812/814):
         *    Ordinary: (2494, 998, 16 ms); Walking: primary (6983, 998, 304 ms) +
         *    secondary walking fast-pan 68FA/C/E (4988, 998, 200 ms). */
        const int64_t enter_th  = eff_walk ? 6983LL : 2494LL;
        const uint16_t need_ms  = eff_walk ? 300u : 10u;
        const uint8_t was_pan   = st->sup_pan_active[i];
        if (crossed_zero) {
            st->sup_pan_cnt_ms[i]  = 0u;
            st->sup_pan_active[i]  = 0u;
            st->sup_fast_cnt_ms[i] = 0u;
            st->sup_fast_pan[i]    = 0u;
        }
        if (amean >= enter_th) {
            if (st->sup_pan_cnt_ms[i] < 60000u) st->sup_pan_cnt_ms[i] = (uint16_t)(st->sup_pan_cnt_ms[i] + 8u);
            if (st->sup_pan_cnt_ms[i] >= need_ms) st->sup_pan_active[i] = 1u;
        } else if (amean < 998LL) {
            st->sup_pan_cnt_ms[i] = 0u;
            st->sup_pan_active[i] = 0u;
        } else if (!st->sup_pan_active[i]) {
            st->sup_pan_cnt_ms[i] = 0u;
        }

        /* Secondary walking fast-pan gate (68FA/C/E = 100/5000/1000 -> 200 ms / 4988 / 998).
         * [BIN] Verified: feeds EIS/telemetry byte3.bit0 ONLY; mechanical IBIS cut.asm
         * strictly uses byte2.bit5 (primary & 7 deg/s gate 1). */
        if (eff_walk) {
            if (amean >= 4988LL) {
                if (st->sup_fast_cnt_ms[i] < 60000u) st->sup_fast_cnt_ms[i] = (uint16_t)(st->sup_fast_cnt_ms[i] + 8u);
                if (st->sup_fast_cnt_ms[i] >= 200u) st->sup_fast_pan[i] = 1u;
            } else if (amean < 998LL) {
                st->sup_fast_cnt_ms[i] = 0u;
                st->sup_fast_pan[i]    = 0u;
            } else if (!st->sup_fast_pan[i]) {
                st->sup_fast_cnt_ms[i] = 0u;
            }
        } else {
            st->sup_fast_cnt_ms[i] = 0u;
            st->sup_fast_pan[i]    = 0u;
        }

        const uint32_t base = l3_lumix_base_i(eff_boost, eff_walk, i, mm);
        const int lim = (i == 0u) ? span_x : (i == 1u) ? span_y : 12000;
        const int64_t ap = (pos[i] < 0) ? -(int64_t)pos[i] : (int64_t)pos[i];
        const int64_t sp64 = (lim > 0) ? (ap * 1000LL) / (int64_t)lim : 0LL;
        const int stroke_pct = (sp64 > 1000LL) ? 1000 : (int)sp64;

        /* 2. Proportional Centering (Cent): [BIN] 0x476890..0x476950 single scalar 60% knee
         *    applied identically to all 3 axes in body-only video (EEP[7660/7666]=60); bypassed on pan. */
        uint32_t cent = base;
        if (!st->sup_pan_active[i] && stroke_pct > 600) {
            uint32_t cent_tgt = 960u;
            if (eff_boost && eff_walk) cent_tgt = 940u;
            else if (eff_walk)         cent_tgt = (i < 2u) ? 930u : 940u;
            if (base > cent_tgt) {
                cent = base - ((base - cent_tgt) * (uint32_t)(stroke_pct - 600)) / 400u;
            }
        }

        /* 3. End-stop Clip: Normal (0,0) only (>70% after 48-56ms dwell), -2/8ms to 940, +1/8ms recovery */
        if (!eff_boost && !eff_walk && !st->sup_pan_active[i]) {
            if (stroke_pct > 700) {
                if (st->sup_clip_dwell_ms[i] < 1000u) {
                    st->sup_clip_dwell_ms[i] = (uint16_t)(st->sup_clip_dwell_ms[i] + 8u);
                }
                if (st->sup_clip_dwell_ms[i] >= 48u) {
                    st->sup_clip[i] = (st->sup_clip[i] > 942u) ? (uint16_t)(st->sup_clip[i] - 2u) : 940u;
                }
            } else {
                st->sup_clip_dwell_ms[i] = 0u;
                st->sup_clip[i] = (st->sup_clip[i] < 1000u) ? (uint16_t)(st->sup_clip[i] + 1u) : 1000u;
            }
        } else {
            st->sup_clip_dwell_ms[i] = 0u;
            st->sup_clip[i] = 1000u;
        }

        /* 4. Pan multiplier (exact 0x476B90 rising-edge preload clamped [770,1000], then -1/-2 slew).
         * Orientation-aware vertical axis pan floor in walking branch: <=50mm->960, 50..70->960..900. */
        uint16_t pan_floor = 900u;
        if (eff_walk && i == vert_ax) {
            if (mm <= 50u) pan_floor = 960u;
            else if (mm < 70u) pan_floor = (uint16_t)(960u - (mm - 50u) * 3u);
        }
        if (st->sup_pan_active[i]) {
            if (!was_pan && base > 0u) {
                uint32_t pre = ((uint32_t)st->sup_prev_i[i] * 1000u) / base;
                if (pre < 770u) pre = 770u;
                if (pre > 1000u) pre = 1000u;
                st->sup_pan[i] = (uint16_t)pre;
            } else {
                const uint16_t step_dn = eff_walk ? 2u : 1u;
                if (st->sup_pan[i] > pan_floor) {
                    st->sup_pan[i] = (st->sup_pan[i] > (uint16_t)(pan_floor + step_dn))
                                         ? (uint16_t)(st->sup_pan[i] - step_dn)
                                         : pan_floor;
                }
            }
        } else {
            st->sup_pan[i] = (st->sup_pan[i] + 2u < 1000u) ? (uint16_t)(st->sup_pan[i] + 2u) : 1000u;
        }

        /* 5. Exact 0x476D28 multiplicative cascade: Pow * Pan * Clip * Cent + Roll cap + <= 983 cap */
        uint32_t iv = ((uint32_t)st->sup_pow * (uint32_t)st->sup_pan[i]) / 1000u;
        iv = (iv * (uint32_t)st->sup_clip[i]) / 1000u;
        iv = (iv * cent) / 1000u;
        if (iv < 770u) iv = 770u;
        if (iv > 1000u) iv = 1000u;
        if (i == 2u && iv > roll_cap) iv = roll_cap;
        st->sup_prev_i[i] = (uint16_t)iv;

        const uint32_t iv_late = (iv > 983u) ? 983u : iv;
        const uint32_t f0   = l3_lumix_lut(1000u - iv, fine);
        const uint32_t f12  = l3_lumix_lut(1000u - iv_late, fine);
        fc[i][0] = f0;
        fc[i][1] = f12;
        fc[i][2] = f12;
    }
}

static void l3_commit_frame(volatile L3CaveHdr *hdr, L3State *st,
                            uint64_t now_us, uint32_t cur_tick, int has_roll) {
    if (st->stg_mask == 0x1fu && st->stg_epoch == hdr->focal_epoch) {
        int32_t v412[3], vr6[3];
        l3_scale_384_to_r6(st->stg_384, st->stg_516, v412, vr6);
        for (unsigned i = 0u; i < 3u; i++) {
            hdr->frame_384[i]  = st->stg_384[i];
            hdr->frame_412[i]  = v412[i];
            hdr->ts_ax_tick[i] = st->stg_tick[i];
            hdr->ts_ax_us[i]   = st->stg_us[i];
        }
        hdr->frame_516[0] = st->stg_516[0];
        hdr->frame_516[1] = st->stg_516[1];
        /* Compute true oldest-to-newest span across all 3 axes (never understate Roll staleness). */
        uint32_t oldest_t = st->stg_tick[0], oldest_u = st->stg_us[0];
        for (unsigned i = 1u; i < 3u; i++) {
            if ((int32_t)(st->stg_tick[i] - oldest_t) < 0) oldest_t = st->stg_tick[i];
            if ((int32_t)(st->stg_us[i]   - oldest_u) < 0) oldest_u = st->stg_us[i];
        }
        const unsigned last_ax = has_roll ? 2u : 1u;
        hdr->inter_axis_skew_ticks = st->stg_tick[last_ax] - oldest_t;
        hdr->inter_axis_skew_us    = st->stg_us[last_ax] - oldest_u;
        if (st->last_frame_us != 0u && now_us >= st->last_frame_us) {
            hdr->frame_period_us = (uint32_t)(now_us - st->last_frame_us);
        }
        st->last_frame_us     = now_us;
        st->frame_pub_tick    = cur_tick;
        st->frame_oldest_tick = oldest_t;
        st->sweep_count++;
        hdr->state_flags     |= L3_FLG_MEAS_VALID;
        hdr->fault_mask      &= ~(L3_FLT_STALE_GYRO | L3_FLT_IO_REJECT | L3_FLT_EPOCH_MISMATCH);
        l3_dmb_ishst(); /* Release ordering before publishing incremented meas_seq */
        hdr->meas_seq++;
    } else {
        hdr->fault_mask |= L3_FLT_EPOCH_MISMATCH;
    }
}

static void l3_start_sweep(volatile L3CaveHdr *hdr, L3State *st, uint32_t mode, int from_cb) {
    if (mode == L3_MODE_SHADOW_R6 && (hdr->state_flags & L3_FLG_CAL_VALID) != 0u) {
        if ((st->stg_mask & 0x18u) != 0x18u) {
            if (l3_submit_f1_window(hdr, st, BVR9_AX0_516_VA, from_cb)) {
                st->io_stage = L3_IO_G516_0_F1_WAIT;
                return;
            }
        } else {
            st->stg_epoch = hdr->focal_epoch;
            st->stg_mask &= (uint8_t)~0x03u; /* refresh X & Y; keep Roll until 4th sweep or zoom */
            if (l3_submit_f1_window(hdr, st, BVR9_AX0_384_VA, from_cb)) {
                st->io_stage = L3_IO_AX0_F1_WAIT;
                return;
            }
        }
    }
    hdr->queue_state = L3_Q_IDLE;
    st->io_stage = L3_IO_IDLE;
}

/* Advance acquisition FSM: strictly <= 1 active BVRSVC command in flight.
 * Driven immediately by BVRSVC completion callback (from_cb=1, lock-safe 0x40E82D64),
 * kicked & watchdog-guarded by the 24 ms D0 callback (from_cb=0, public 0x40E82F4C). */
__attribute__((noinline))
static void l3_step_acquisition(volatile L3CaveHdr *hdr, L3State *st,
                                uint32_t mode, uint64_t now_us, int from_cb) {
    /* 1. Try instant EG DRAM cached calibration (*[0x0A03C9EC50]) */
    if ((hdr->state_flags & L3_FLG_CAL_EG_OK) == 0u) {
        const uint8_t *emdm = l3_emdm_cache();
        if (emdm && l3_apply_cal_block(hdr, emdm + BVR9_EMDM_CAL_ADDR, L3_CAL_SRC_EG)) {
            hdr->state_flags |= L3_FLG_CAL_EG_OK;
        }
    }

    /* 2. Track focal-length zoom epoch; discard partial in-flight frame if focal changed */
    const uint16_t cur_focal = l3_focal_q124();
    if (st->last_focal_q124 == 0u && cur_focal != 0u) {
        st->last_focal_q124 = cur_focal;
        hdr->focal_epoch = 1u;
    } else if (cur_focal != st->last_focal_q124) {
        st->last_focal_q124 = cur_focal;
        hdr->focal_epoch++;
        st->stg_mask = 0u; /* force fresh 516[0..1] and 384[0..2] on any zoom change */
        if (st->io_stage >= L3_IO_G516_0_F1_WAIT) {
            hdr->fault_mask |= L3_FLT_EPOCH_MISMATCH;
        }
    }

    const uint32_t cur_tick = hdr->tick_count;
    if (!from_cb) {
        if (st->io_stage != L3_IO_IDLE) {
            if ((uint32_t)(cur_tick - st->io_submit_tick) >= 4u) {
                /* Stall watchdog: first timeout expects 1 late orphan cb; second consecutive
                 * timeout clears orphan state so genuinely lost callbacks never wedge the FSM. */
                if ((st->io_kick_pending & 0x80u) == 0u) {
                    st->io_orphan_cnt = 1u;
                    st->io_kick_pending = 0x80u; /* mark watchdog retry in progress */
                } else {
                    st->io_orphan_cnt = 0u;
                    st->io_inflight = 0u;
                    st->io_kick_pending = 0u;
                }
                hdr->fault_mask |= L3_FLT_IO_REJECT;
                st->io_stage = L3_IO_IDLE;
                hdr->queue_state = L3_Q_IDLE;
            } else {
                st->io_kick_pending |= 0x01u;
                return;
            }
        }
        if (st->io_inflight >= 2u) {
            return; /* Hard cap: never build up BVRSVC ring if hardware stopped completing */
        }
        /* Bounded exponential backoff on consecutive BVRSVC rejections (avoids 125 Hz F1 storm
         * when peer is offline/stubbed, while still re-probing periodically for recovery). */
        if (st->io_backoff_cnt > 0u) {
            st->io_backoff_cnt--;
            return;
        }
        if (!st->cal_f2_tried) {
            if (l3_submit_f2(hdr, st, BVR9_EMDM_CAL_ADDR, BVR9_EMDM_CAL_LEN, 0)) {
                st->io_stage = L3_IO_CAL_F2_WAIT;
            }
            return;
        }
        st->io_kick_pending &= 0x80u;
        l3_start_sweep(hdr, st, mode, 0);
        return;
    }

    /* If focal_epoch changed while a 516/384 command was in flight, discard stale reply & restart */
    if (st->io_stage != L3_IO_CAL_F2_WAIT && st->io_issued_epoch != hdr->focal_epoch) {
        hdr->fault_mask |= L3_FLT_EPOCH_MISMATCH;
        st->stg_mask = 0u;
        l3_start_sweep(hdr, st, mode, 1);
        return;
    }

    const uint8_t *rep = st->f2_dst_buf;
    const uint32_t now_us32 = (uint32_t)(now_us & 0xffffffffu);

    switch (st->io_stage) {
    case L3_IO_CAL_F2_WAIT:
        hdr->queue_state = L3_Q_IDLE;
        st->cal_f2_tried = 1u;
        if (l3_apply_cal_block(hdr, rep, L3_CAL_SRC_F2)) {
            hdr->state_flags |= L3_FLG_CAL_F2_OK;
        }
        if ((hdr->state_flags & L3_FLG_CAL_VALID) == 0u) {
            hdr->fault_mask |= L3_FLT_CAL_INVALID;
            st->io_stage = L3_IO_IDLE;
            break;
        }
        l3_start_sweep(hdr, st, mode, 1);
        break;

    case L3_IO_G516_0_F1_WAIT:
    case L3_IO_G516_1_F1_WAIT:
    case L3_IO_AX0_F1_WAIT:
    case L3_IO_AX1_F1_WAIT:
    case L3_IO_AX2_F1_WAIT:
        l3_chain_f2(hdr, st, st->io_stage + 1u);
        break;

    case L3_IO_G516_0_F2_WAIT:
        st->stg_516[0] = rd_u32_le(rep);
        st->stg_mask |= 0x08u;
        l3_chain_f1(hdr, st, BVR9_AX1_516_VA, L3_IO_G516_1_F1_WAIT);
        break;

    case L3_IO_G516_1_F2_WAIT:
        st->stg_516[1] = rd_u32_le(rep);
        st->stg_mask |= 0x10u;
        st->stg_epoch = hdr->focal_epoch;
        st->stg_mask &= (uint8_t)~0x07u;
        l3_chain_f1(hdr, st, BVR9_AX0_384_VA, L3_IO_AX0_F1_WAIT);
        break;

    case L3_IO_AX0_F2_WAIT:
        st->stg_384[0] = rd_s32_le(rep);
        st->stg_tick[0] = cur_tick;
        st->stg_us[0] = now_us32;
        st->stg_mask |= 0x01u;
        l3_chain_f1(hdr, st, BVR9_AX1_384_VA, L3_IO_AX1_F1_WAIT);
        break;

    case L3_IO_AX1_F2_WAIT:
        st->stg_384[1] = rd_s32_le(rep);
        st->stg_tick[1] = cur_tick;
        st->stg_us[1] = now_us32;
        st->stg_mask |= 0x02u;
        if ((st->stg_mask & 0x04u) == 0u || ((st->sweep_count & 3u) == 3u)) {
            l3_chain_f1(hdr, st, BVR9_AX2_384_VA, L3_IO_AX2_F1_WAIT);
            break;
        }
        l3_commit_frame(hdr, st, now_us, cur_tick, 0);
        if ((st->io_kick_pending & 0x01u) != 0u) {
            st->io_kick_pending &= 0x80u;
            l3_start_sweep(hdr, st, mode, 1);
        } else {
            l3_reset_io(hdr, st);
        }
        break;

    case L3_IO_AX2_F2_WAIT:
        st->stg_384[2] = rd_s32_le(rep);
        st->stg_tick[2] = cur_tick;
        st->stg_us[2] = now_us32;
        st->stg_mask |= 0x04u;
        l3_commit_frame(hdr, st, now_us, cur_tick, 1);
        if ((st->io_kick_pending & 0x01u) != 0u) {
            st->io_kick_pending &= 0x80u;
            l3_start_sweep(hdr, st, mode, 1);
        } else {
            l3_reset_io(hdr, st);
        }
        break;

    default:
        l3_reset_io(hdr, st);
        break;
    }
}

/* BVRSVC completion callback (0x40E83430 -> 0x40E83C80 -> tail-call cb(mapped_cmd, res)
 * with vrLockObj 0x0A03CA0C48 held!). Any chained submit uses lock-safe 0x40E82D64. */
void l3_c_on_io_done(uint32_t mapped_cmd, const uint32_t *res) {
    volatile L3CaveHdr *hdr = l3_hdr_rw();
    L3State *st = l3_state_rw();
    if (!hdr || !st) return;
    /* Discard late completions in OFF / teardown / Photo standby without chaining or cal latch. */
    if (hdr->magic != L3_MAGIC || hdr->mode == L3_MODE_OFF ||
        hdr->stop_req != 0u || l3_movie_mode() != 1u) {
        if (st->io_orphan_cnt > 0u) st->io_orphan_cnt--;
        if (st->io_inflight > 0u) st->io_inflight--;
        l3_reset_io(hdr, st);
        return;
    }
    /* Discard late completions from watchdog-timed-out commands in FIFO order. */
    if (st->io_orphan_cnt > 0u) {
        st->io_orphan_cnt--;
        if (st->io_inflight > 0u) st->io_inflight--;
        if (st->io_inflight == 0u && st->io_stage == L3_IO_IDLE) {
            hdr->queue_state = L3_Q_IDLE;
        }
        return;
    }
    if (st->io_inflight == 0u) {
        return;
    }
    st->io_inflight--;
    if (st->io_stage == L3_IO_IDLE) {
        if (st->io_inflight == 0u) hdr->queue_state = L3_Q_IDLE;
        return;
    }
    st->io_kick_pending &= 0x01u; /* Normal matched callback received; clear watchdog retry flag */
    /* Stock 0x40E83C80 / 0x40E83194 passes w0 = 0x40E83D04(cmd) = 0x04290023 for cmd 5 & 6. */
    if (mapped_cmd != 0u && mapped_cmd != ZF_BVRSVC_MAPPED_F1F2) {
        hdr->io_fail_count++;
        hdr->fault_mask |= L3_FLT_IO_REJECT;
        l3_reset_io(hdr, st);
        return;
    }
    /* Stock BVRSVC 0x40E81750/0x40E817A8 -> 0x40E80E28 sets res[0]=1 on OK, 0 on error. */
    if (res && res[0] == 0u) {
        if (st->io_stage == L3_IO_CAL_F2_WAIT) {
            if (st->cal_f2_fail_streak < 255u) st->cal_f2_fail_streak++;
            if (st->cal_f2_fail_streak >= 3u) {
                st->cal_f2_tried = 1u;
                if ((hdr->state_flags & L3_FLG_CAL_VALID) == 0u) {
                    hdr->fault_mask |= L3_FLT_CAL_INVALID;
                }
            }
        }
        hdr->io_fail_count++;
        hdr->fault_mask |= L3_FLT_IO_REJECT;
        st->io_backoff_lim = (st->io_backoff_lim == 0u)
                                 ? 1u
                                 : (uint16_t)min2((int)L3_IO_MAX_BACKOFF, (int)st->io_backoff_lim * 2);
        st->io_backoff_cnt = st->io_backoff_lim;
        l3_reset_io(hdr, st);
        return;
    }
    st->cal_f2_fail_streak = 0u;
    st->io_backoff_cnt = 0u;
    st->io_backoff_lim = 0u;
    l3_step_acquisition(hdr, st, hdr->mode, l3_now_us(), 1);
}

/* Trim goal so ad <= (rx_ticks - 1) * spd(ad) under the RECOMPUTED speed:
 * guarantees arrival on tick <= rx_ticks-1 -> final tick v == 0 across ALL intervals (1..32 ms). */
static int l3_trim_rx_end_zero(int cur, int goal, int rx_ticks) {
    if (rx_ticks < 2) return cur;
    const int d = goal - cur;
    int ad = abs(d);
    if (ad == 0) return goal;
    const int hard_max = (rx_ticks - 1) * 127;
    if (ad > hard_max) ad = hard_max;
    while (ad > 0) {
        const int spd = max2(1, min2(127, (ad + rx_ticks - 1) / rx_ticks));
        const int max_d = (rx_ticks - 1) * spd;
        if (ad <= max_d) break;
        ad = max_d;
    }
    return (d > 0) ? (cur + ad) : (cur - ad);
}

/* Verify EVERY intermediate 125 us receiver tick stays strictly inside coupled XY octagon,
 * translation-dependent Roll headroom, and 3-actuator ±19200 limits. */
static int l3_rx_segment_ok(const int cur[3], const int goal[3], int rx_ticks,
                            int span_x, int span_y, int16_t roll_slope, uint16_t roll_bias, uint16_t roll_cap) {
    int p[3] = { cur[0], cur[1], cur[2] };
    int spd[3];
    for (int i = 0; i < 3; i++) {
        const int ad = abs(goal[i] - cur[i]);
        const int ch = (rx_ticks > 0) ? ((ad + rx_ticks - 1) / rx_ticks) : 1;
        spd[i] = max2(1, min2(127, ch));
    }
    for (int t = 0; t < rx_ticks; t++) {
        for (int i = 0; i < 3; i++) {
            const int d = goal[i] - p[i];
            if (d > spd[i])       p[i] += spd[i];
            else if (d < -spd[i]) p[i] -= spd[i];
            else                  p[i]  = goal[i];
        }
        if (!fits_xy_rx(p[0], p[1], span_x, span_y)) return 0;
        const int rlim = safe_roll_bound(p[0], p[1], roll_slope, roll_bias, (int)roll_cap);
        if (abs(p[2]) > rlim) return 0;
        if (!actuators_fit(p[0], p[1], p[2])) return 0;
    }
    return 1;
}

/* Guard receiver endpoint so EVERY intermediate 125 us tick is strictly inside the coupled
 * mechanical envelope and final tick velocity is 0 (0 coupled violations, 0 boundary reversals). */
__attribute__((noinline))
static void l3_guard_rx_segment(const int cur[3], int goal[3], int rx_ticks,
                                int span_x, int span_y, int16_t roll_slope, uint16_t roll_bias, uint16_t roll_cap) {
    for (int i = 0; i < 3; i++) {
        goal[i] = l3_trim_rx_end_zero(cur[i], goal[i], rx_ticks);
    }
    if (l3_rx_segment_ok(cur, goal, rx_ticks, span_x, span_y, roll_slope, roll_bias, roll_cap)) return;

    /* Phase A: cap any outward-moving XY axis speed step-by-step (preserves ~99.9% of stroke!) */
    int cand[3] = { goal[0], goal[1], goal[2] };
    for (int i = 0; i < 2; i++) {
        if (abs(cand[i]) > abs(cur[i])) {
            const int d = cand[i] - cur[i];
            const int ad = abs(d);
            const int spd = max2(1, min2(127, (ad + rx_ticks - 1) / rx_ticks));
            for (int s = spd - 1; s >= 1; s--) {
                const int md = (rx_ticks - 1) * s;
                const int raw = (d > 0) ? (cur[i] + md) : (cur[i] - md);
                cand[i] = l3_trim_rx_end_zero(cur[i], raw, rx_ticks);
                if (l3_rx_segment_ok(cur, cand, rx_ticks, span_x, span_y, roll_slope, roll_bias, roll_cap)) {
                    goal[0] = cand[0]; goal[1] = cand[1]; goal[2] = cand[2];
                    return;
                }
            }
            cand[i] = goal[i]; /* restore before trying other axis or Phase B */
        }
    }

    /* Phase B: exact convex binary search toward cur (alpha=0 is cur, guaranteed legal) */
    int lo = 0, hi = 256;
    int best[3] = { cur[0], cur[1], cur[2] };
    for (int it = 0; it < 9; it++) {
        const int mid = (lo + hi + 1) >> 1;
        for (int i = 0; i < 3; i++) {
            const int raw = cur[i] + ((goal[i] - cur[i]) * mid) / 256;
            cand[i] = l3_trim_rx_end_zero(cur[i], raw, rx_ticks);
        }
        if (l3_rx_segment_ok(cur, cand, rx_ticks, span_x, span_y, roll_slope, roll_bias, roll_cap)) {
            best[0] = cand[0]; best[1] = cand[1]; best[2] = cand[2];
            lo = mid;
        } else {
            hi = mid - 1;
        }
        if (lo >= hi) break;
    }
    goal[0] = best[0]; goal[1] = best[1]; goal[2] = best[2];
}

/* Verifiable direct del_cyc retirement (P0-01):
 * Stock Nikon Zf del_cyc (0x40178150) atomically clears cycsta=0 and dequeues tmevtb under
 * 0x0A04D6AD90 when active. Retaining cycid until E_OK(0) or E_NOEXS(-42) eliminates premature
 * zero-ID acknowledgment AND avoids the stp_cyc-OK/del_cyc-fail wakeup-loss liveness trap. */
static int l3_cyc_retire_step(volatile L3CaveHdr *hdr, L3State *st) {
    const int32_t id = hdr->cycid;
    if (id <= 0) {
        st->active_cadence_ms = 0u;
        hdr->cyc_retire_flags = 0u;
        hdr->cyc_retire_attempts = 0u;
        if (hdr->cyc_state != L3_CYC_IDLE) {
            hdr->cyc_state = L3_CYC_IDLE;
            hdr->cyc_gen++;
            l3_clean_hdr_cyc(hdr);
        }
        return 1;
    }
    if (hdr->cyc_state == L3_CYC_FAILED && (hdr->cyc_retire_flags & 2u) != 0u) {
        return 0; /* Non-retryable E_ID / E_OBJ latched; keep cycid owned */
    }
    if (hdr->cyc_state != L3_CYC_RETIRING) {
        hdr->cyc_state = L3_CYC_RETIRING;
        hdr->cyc_gen++;
        l3_clean_hdr_cyc(hdr);
    }
    const int32_t rc = l3_cyc_del_raw(id);
    hdr->cyc_last_del_err = rc;
    if (rc == 0 || rc == -42) { /* E_OK or E_NOEXS: slot confirmed absent */
        st->active_cadence_ms    = 0u;
        hdr->cycid               = 0;
        hdr->cyc_retire_flags    = 1u; /* del_confirmed */
        hdr->cyc_retire_attempts = 0u;
        hdr->cyc_state           = L3_CYC_IDLE;
        hdr->cyc_gen++;
        l3_clean_hdr_cyc(hdr);
        return 1;
    }
    if (hdr->cyc_retire_attempts < 255u) hdr->cyc_retire_attempts++;
    if (rc == -18 || rc == -41) { /* E_ID / E_OBJ: non-retryable */
        hdr->cyc_retire_flags |= 2u;
        hdr->cyc_state = L3_CYC_FAILED;
    } else if (hdr->cyc_retire_attempts >= L3_CYC_MAX_RETIRE_ATTEMPTS) {
        hdr->cyc_state = L3_CYC_FAILED;
    }
    hdr->cyc_gen++;
    l3_clean_hdr_cyc(hdr);
    return 0;
}

static int32_t l3_cyc_create_and_start(volatile L3CaveHdr *hdr, L3State *st, uint32_t period_ms) {
    const int32_t id = l3_cyc_acre_raw(period_ms);
    if (id <= 0) {
        hdr->cyc_last_sta_err = id;
        hdr->cyc_gen++;
        l3_clean_hdr_cyc(hdr);
        return 0;
    }
    const int32_t rc_sta = l3_cyc_sta_raw(id);
    if (rc_sta != 0) {
        hdr->cyc_last_sta_err = rc_sta;
        hdr->cycid            = id;
        hdr->cyc_retire_flags = 0u;
        hdr->cyc_retire_attempts = 0u;
        hdr->cyc_state        = L3_CYC_RETIRING;
        hdr->cyc_gen++;
        l3_clean_hdr_cyc(hdr);
        (void)l3_cyc_retire_step(hdr, st);
        return 0;
    }
    hdr->cyc_last_sta_err    = 0;
    hdr->cyc_last_del_err    = 0;
    hdr->cyc_retire_flags    = 0u;
    hdr->cyc_retire_attempts = 0u;
    st->active_cadence_ms    = (uint16_t)period_ms;
    hdr->cycid               = id;
    hdr->cyc_state           = L3_CYC_ACTIVE;
    hdr->cyc_gen++;
    l3_clean_hdr_cyc(hdr);
    return id;
}

/* H1 (0x40E829C8): BVRSVC unused event bit-1 fast scheduler (zero locks held!).
 * Strictly restricted to L3_MODE_SHADOW_R6 (zero cyclic D0 load in CAL_PASSIVE or Stock). */
void l3_c_on_bvrsvc_evt(uint32_t flgptn) {
    volatile L3CaveHdr *hdr = l3_hdr_rw();
    L3State *st = l3_state_rw();
    if (!hdr || !st) return;

    const uint32_t mode = hdr->mode;
    const uint32_t in_video = (l3_movie_mode() == 1u) ? 1u : 0u;
    if (hdr->magic == L3_MAGIC) {
        if (in_video) hdr->state_flags |= L3_FLG_VIDEO_MODE;
        else          hdr->state_flags &= ~L3_FLG_VIDEO_MODE;
    }
    uint32_t cad = (uint32_t)hdr->cadence_ms;
    if (cad != 0u && cad != 4u && cad != 8u) cad = 0u;
    /* Timer lifetime stays tied to mode/stop/cadence (NO acre_cyc/del_cyc churn on Photo<->Video
     * lever flicks); actual timer creation and cmd 17 pushes strictly require settled Video mode! */
    const int want_active = (hdr->magic == L3_MAGIC && hdr->stop_req == 0u &&
                             mode == L3_MODE_SHADOW_R6 && cad != 0u);

    /* Finish any pending retirement before touching timer state (never leak or duplicate!) */
    if (hdr->cyc_state == L3_CYC_RETIRING) {
        (void)l3_cyc_retire_step(hdr, st);
        return;
    }
    if (!want_active) {
        if (hdr->cycid > 0) {
            (void)l3_cyc_retire_step(hdr, st);
        } else if (hdr->cyc_state != L3_CYC_IDLE) {
            hdr->cyc_state = L3_CYC_IDLE;
            hdr->cyc_gen++;
            l3_clean_hdr_cyc(hdr);
        }
        return;
    }
    /* Never create a new timer while a prior timer failed to retire */
    if (hdr->cyc_state == L3_CYC_FAILED) {
        if ((hdr->cyc_retire_flags & 2u) == 0u && hdr->cycid > 0) {
            (void)l3_cyc_retire_step(hdr, st);
        }
        return;
    }

    /* Pause cyclic creation & cmd 17 pushes cleanly whenever in Photo mode or mid-switch. */
    if (!in_video || st->video_settled == 0u || hdr->tick_count == 0u) return;

    if (hdr->cycid <= 0 || hdr->cyc_state != L3_CYC_ACTIVE || st->active_cadence_ms != (uint16_t)cad) {
        if (hdr->cycid > 0) {
            if (!l3_cyc_retire_step(hdr, st)) {
                return; /* Do NOT allocate replacement timer until old slot is confirmed deleted */
            }
        }
        (void)l3_cyc_create_and_start(hdr, st, cad);
        return;
    }

    if ((flgptn & 2u) == 0u) return;
    hdr->cyc_ticks++;

    if (st->io_inflight != 0u || !l3_bvrsvc_idle_for_d0()) return;
    const uint64_t now_us = l3_now_us();
    const uint64_t min_gap_us = (uint64_t)cad * 1000u - 1500u;
    if (st->last_cb_us != 0u && now_us >= st->last_cb_us &&
        (now_us - st->last_cb_us) < min_gap_us) {
        return;
    }
    /* Leaf push cmd 17 (D0 00, len=0, pkt=NULL, cb=NULL) reuses cached ECC0 and posts bit 2. */
    if (l3_bvrsvc_enqueue(BVRSVC_CMD_D0_POLL, (const void *)0, 0u, 0u, 1)) {
        hdr->cyc_d0_pushed++;
    }
}

/* H3 (0x40E86A84): V1 pre-TX f8 sleep filter (bypasses 5/20 ms DataFlash sleep STRICTLY for L3's
 * own RAM-window cmd 5/6 transactions in active Video Shadow R6; leaves calibration F2 0x0A2E,
 * Photo mode, teardown, and all stock Nikon NV/Flash commands completely untouched). */
uint32_t l3_c_filter_v1_sleep(uint32_t f8_ms, uint64_t v1_ctx) {
    volatile L3CaveHdr *hdr = l3_hdr_rw();
    if (!hdr || hdr->magic != L3_MAGIC || hdr->stop_req != 0u ||
        hdr->mode != L3_MODE_SHADOW_R6 || l3_movie_mode() != 1u || f8_ms == 0u) {
        return f8_ms;
    }
    if (v1_ctx < L3_DRAM_MIN || v1_ctx + 0x160u > L3_DRAM_MAX) return f8_ms;
    const uint32_t cmd = *(const volatile uint32_t *)(uintptr_t)(v1_ctx + 0x140u);
    if (cmd != BVRSVC_CMD_F2_READ && cmd != BVRSVC_CMD_F1_WRITE) return f8_ms;
    const uint64_t pkt = *(const volatile uint64_t *)(uintptr_t)(v1_ctx + 0x150u);
    if (pkt < L3_DRAM_MIN || pkt + 0x40u > L3_DRAM_MAX) return f8_ms;
    const uint64_t cb = *(const volatile uint64_t *)(uintptr_t)(pkt + 0x38u);
    if (cb != (uint64_t)(uintptr_t)&l3_c_on_io_done) return f8_ms;
    const uint32_t addr = *(const volatile uint32_t *)(uintptr_t)(pkt + 0x04u);
    const uint32_t len  = *(const volatile uint32_t *)(uintptr_t)(pkt + 0x08u);
    const int is_ram_win =
        (cmd == BVRSVC_CMD_F1_WRITE && addr == BVR9_F1_WIN_ADDR && len == 5u) ||
        (cmd == BVRSVC_CMD_F2_READ  && addr == BVR9_F2_WIN_ADDR && len == 4u);
    if (is_ram_win) {
        hdr->f8_bypass_cnt++;
        return 0u; /* TU4111 1000 us F1/F2 guard paces RAM-window turnaround */
    }
    return f8_ms;
}

/* H2 (0x40E86144): Called on every BVRSVC resp=3 (D0) completion (125/250 Hz w/ H1 or ~24 ms stock). */
void l3_c_on_d0_done(const uint8_t *rxslot) {
    volatile L3CaveHdr *hdr = l3_hdr_rw();
    L3State *st = l3_state_rw();
    if (!hdr || !st || hdr->magic != L3_MAGIC || !rxslot) return;

    const uint64_t now_us = l3_now_us();
    const uint32_t in_video = (l3_movie_mode() == 1u) ? 1u : 0u;
    hdr->state_flags |= L3_FLG_OBS_ONLY;
    if (in_video) hdr->state_flags |= L3_FLG_VIDEO_MODE;
    else          hdr->state_flags &= ~L3_FLG_VIDEO_MODE;
    hdr->ownership_state = 0u; /* Strictly stock physical ownership */
    hdr->tick_count++;

    /* 1. Capture live RXslot Hall, pan, dynamic span (0x122DA), and 8 kHz integrated gyro deltas */
    hdr->status_0e    = rxslot[0x0eu];
    hdr->pan_state[0] = (uint8_t)(rxslot[0x10u] & 0x0fu);
    hdr->pan_state[1] = (uint8_t)(rxslot[0x28u] & 0x0fu);
    hdr->pan_state[2] = (uint8_t)(rxslot[0x40u] & 0x0fu);
    const int16_t rx_span_x = rd_s16_le(rxslot + 0x12u);
    const int16_t rx_span_y = rd_s16_le(rxslot + 0x2au);
    hdr->live_span_x  = (rx_span_x > 0) ? (uint16_t)rx_span_x : 0u;
    hdr->live_span_y  = (rx_span_y > 0) ? (uint16_t)rx_span_y : 0u;
    hdr->live_span_xy = (rx_span_x > 0 && rx_span_y > 0)
                            ? (uint16_t)min2((int)rx_span_x, (int)rx_span_y) : 0u;
    hdr->last_hall[0] = rd_s16_le(rxslot + 0x14u);
    hdr->last_hall[1] = rd_s16_le(rxslot + 0x2cu);
    hdr->last_hall[2] = rd_s16_le(rxslot + 0x44u);

    const int16_t d_gyro[3] = {
        rd_s16_le(rxslot + 0x22u),
        rd_s16_le(rxslot + 0x3au),
        rd_s16_le(rxslot + 0x52u)
    };
    const int16_t d_tgt[2] = {
        rd_s16_le(rxslot + 0x24u),
        rd_s16_le(rxslot + 0x3cu)
    };
    if (d_gyro[0] == 0 && d_gyro[1] == 0 && d_gyro[2] == 0 && d_tgt[0] == 0 && d_tgt[1] == 0) {
        if (hdr->zero_delta_streak < 0xffffffffu) hdr->zero_delta_streak++;
    } else {
        hdr->zero_delta_streak = 0u;
    }

    uint8_t hmask = 0u;
    if (hdr->last_hall[0] != -32768) hmask |= 1u;
    if (hdr->last_hall[1] != -32768) hmask |= 2u;
    if (hdr->last_hall[2] != -32768) hmask |= 4u;
    hdr->hall_valid_mask = hmask;
    if (hmask != 7u) hdr->fault_mask |= L3_FLT_HALL_INVALID;
    else             hdr->fault_mask &= ~L3_FLT_HALL_INVALID;

    /* 1b. Lock-free POSTSERV ICM-426xx accel/orientation, MovieRecState, and unified focal length */
    l3_poll_posture(hdr);
    hdr->rec_state = (uint8_t)(l3_rec_state() & 0xffu);
    const uint16_t cur_focal = l3_effective_focal_q124();
    hdr->eff_focal_q124 = cur_focal;

    const uint32_t mode = hdr->mode;
    const uint32_t span = clamp_span(hdr->span);
    const uint32_t elig = l3_is_movie_sport_nonvr();
    if (elig) hdr->state_flags |= L3_FLG_ELIGIBLE;
    else      hdr->state_flags &= ~L3_FLG_ELIGIBLE;

    if (mode == L3_MODE_OFF || hdr->stop_req != 0u) {
        hdr->lifecycle = L3_LC_OFF_STOCK;
        hdr->state_flags &= ~(L3_FLG_SHADOW_RUN | L3_FLG_FAST_D0_GYRO);
        hdr->fault_mask &= ~L3_FLT_R6_ERR;
        hdr->queue_state = L3_Q_IDLE;
        hdr->det_flags = 0u;
        hdr->det_pow = 770u;
        hdr->det_walk_cnt = 0u;
        hdr->det_tripod_cnt = 0u;
        hdr->det_ref_off[0] = 0;
        hdr->det_ref_off[1] = 0;
        hdr->det_ref_off[2] = 0;
        hdr->cb_dt_us = 0u;
        st->last_cb_us = 0u;
        st->cb_us_rem = 0u;
        st->io_stage = L3_IO_IDLE;
        st->io_kick_pending = 0u;
        st->io_backoff_cnt = 0u;
        st->io_backoff_lim = 0u;
        st->shadow_start_tick = 0u;
        st->fast_d0_primed = 0u;
        st->video_settled = 0u;
        st->last_rx_span_ok = 0u;
        st->active_mode = mode;
        return;
    }

    /* 1c. Photo / non-Video standby: zero BVRSVC F1/F2 enqueues, zero stale-gyro/cal latches,
     *     zero dt pollution, and automatic clean Hall reseed when switching back to Video. */
    if (!in_video) {
        if ((hdr->state_flags & L3_FLG_CAL_EG_OK) == 0u) {
            const uint8_t *emdm = l3_emdm_cache();
            if (emdm && l3_apply_cal_block(hdr, emdm + BVR9_EMDM_CAL_ADDR, L3_CAL_SRC_EG)) {
                hdr->state_flags |= L3_FLG_CAL_EG_OK;
            }
        }
        hdr->lifecycle = L3_LC_TELEM_INIT;
        hdr->state_flags &= ~(L3_FLG_SHADOW_RUN | L3_FLG_FAST_D0_GYRO | L3_FLG_MEAS_VALID);
        hdr->fault_mask &= ~(L3_FLT_STALE_GYRO | L3_FLT_EPOCH_MISMATCH);
        hdr->det_flags = 0u;
        hdr->det_pow = 770u;
        hdr->det_walk_cnt = 0u;
        hdr->det_tripod_cnt = 0u;
        hdr->cb_dt_us = 0u;
        st->last_cb_us = 0u;
        st->cb_us_rem = 0u;
        st->shadow_start_tick = 0u;
        st->fast_d0_primed = 0u;
        st->video_settled = 0u;
        st->last_rx_span_ok = 0u;
        st->frame_pub_tick = hdr->tick_count;
        st->frame_oldest_tick = hdr->tick_count;
        return;
    }

    /* 1d. Video timing & rapid Photo->Video re-entry / >100 ms gap reseed hygiene */
    const uint8_t cur_span_ok = (rx_span_x > 0 && rx_span_y > 0) ? 1u : 0u;
    if (st->video_settled == 0u) {
        st->video_settled     = 1u;
        st->last_cb_us        = now_us;
        hdr->cb_dt_us         = 0u;
        st->cb_us_rem         = 0u;
        st->shadow_start_tick = hdr->tick_count;
        st->frame_pub_tick    = hdr->tick_count;
        st->frame_oldest_tick = hdr->tick_count;
        hdr->state_flags     &= ~(L3_FLG_SHADOW_RUN | L3_FLG_MEAS_VALID);
        hdr->fault_mask      &= ~(L3_FLT_STALE_GYRO | L3_FLT_EPOCH_MISMATCH);
    } else if (st->last_cb_us != 0u && now_us >= st->last_cb_us) {
        const uint64_t dt64 = now_us - st->last_cb_us;
        st->last_cb_us = now_us;
        if (dt64 > 100000ULL) {
            /* Brief Video->Photo->Video flick or LV pause with no Photo D0: reseed cleanly! */
            hdr->cb_dt_us = 0u;
            st->cb_us_rem = 0u;
            hdr->state_flags &= ~L3_FLG_SHADOW_RUN;
        } else {
            const uint32_t dt = (uint32_t)dt64;
            hdr->cb_dt_us = dt;
            if (dt < hdr->cb_dt_min_us) hdr->cb_dt_min_us = dt;
            if (dt > hdr->cb_dt_max_us) hdr->cb_dt_max_us = dt;
        }
    } else {
        st->last_cb_us = now_us;
        hdr->cb_dt_us = 0u;
    }
    if (cur_span_ok && st->last_rx_span_ok == 0u) {
        hdr->state_flags &= ~L3_FLG_SHADOW_RUN;
        st->cb_us_rem = 0u;
    }
    st->last_rx_span_ok = cur_span_ok;

    /* 2. Check live zero-F1/F2 8 kHz integrated RXslot gyro path (requires live span > 0 and
     *    unblanked/unclipped s16 deltas from BVR9 [0x14F04]==1; falls back to F1/F2 otherwise). */
    const int fast_d0_ok =
        (rx_span_x > 0 && rx_span_y > 0) &&
        (d_gyro[0] > -32767 && d_gyro[0] < 32767) &&
        (d_gyro[1] > -32767 && d_gyro[1] < 32767) &&
        (d_gyro[2] > -32767 && d_gyro[2] < 32767) &&
        (d_tgt[0]  > -32767 && d_tgt[0]  < 32767) &&
        (d_tgt[1]  > -32767 && d_tgt[1]  < 32767);

    /* Ensure EG DRAM calibration cache is checked even when fast_d0_ok skips F1/F2 polling. */
    if ((hdr->state_flags & L3_FLG_CAL_EG_OK) == 0u) {
        const uint8_t *emdm = l3_emdm_cache();
        if (emdm && l3_apply_cal_block(hdr, emdm + BVR9_EMDM_CAL_ADDR, L3_CAL_SRC_EG)) {
            hdr->state_flags |= L3_FLG_CAL_EG_OK;
        }
    }

    int use_fast_d0 = 0;
    if (fast_d0_ok && (hdr->state_flags & L3_FLG_CAL_VALID) != 0u && mode == L3_MODE_SHADOW_R6) {
        use_fast_d0 = 1;
        hdr->state_flags |= (L3_FLG_FAST_D0_GYRO | L3_FLG_MEAS_VALID);
        hdr->fault_mask  &= ~(L3_FLT_STALE_GYRO | L3_FLT_EPOCH_MISMATCH);
        /* Clear stale IO_REJECT only on fresh non-zero fast-D0 recovery with no in-flight F1/F2 */
        if (st->io_inflight == 0u && hdr->zero_delta_streak == 0u) {
            hdr->fault_mask &= ~L3_FLT_IO_REJECT;
            st->io_backoff_cnt = 0u;
            st->io_backoff_lim = 0u;
        }
        hdr->inter_axis_skew_ticks = 0u;
        hdr->inter_axis_skew_us    = 0u;
        if (hdr->cb_dt_us > 0u) hdr->frame_period_us = hdr->cb_dt_us;
        const uint32_t now_us32 = (uint32_t)(now_us & 0xffffffffu);
        for (unsigned i = 0u; i < 3u; i++) {
            hdr->ts_ax_tick[i] = hdr->tick_count;
            hdr->ts_ax_us[i]   = now_us32;
        }
        st->frame_pub_tick    = hdr->tick_count;
        st->frame_oldest_tick = hdr->tick_count;
        st->last_frame_us     = now_us;
        l3_dmb_ishst();
        hdr->meas_seq++;
    } else {
        hdr->state_flags &= ~L3_FLG_FAST_D0_GYRO;
        /* Fallback: calibration F2 + H3-accelerated timestamped 384/516 acquisition */
        l3_step_acquisition(hdr, st, mode, now_us, 0);
    }

    /* 3. Update measurement age & enforce mandatory stale-gyro timeout (including startup) */
    if (hdr->meas_seq > 0u) {
        const uint32_t age_pub = hdr->tick_count - st->frame_pub_tick;
        hdr->meas_age_ticks = hdr->tick_count - st->frame_oldest_tick;
        if (age_pub > L3_MAX_STALE_TICKS) {
            hdr->state_flags &= ~(L3_FLG_MEAS_VALID | L3_FLG_SHADOW_RUN);
            hdr->fault_mask  |= L3_FLT_STALE_GYRO;
        }
    } else if (mode == L3_MODE_SHADOW_R6 && (hdr->state_flags & L3_FLG_CAL_VALID) != 0u) {
        if (st->shadow_start_tick == 0u) st->shadow_start_tick = hdr->tick_count;
        if ((uint32_t)(hdr->tick_count - st->shadow_start_tick) > L3_MAX_STALE_TICKS) {
            hdr->state_flags &= ~L3_FLG_SHADOW_RUN;
            hdr->fault_mask  |= L3_FLT_STALE_GYRO;
        }
    }

    /* 4. Lifecycle transition evaluation */
    if ((hdr->state_flags & L3_FLG_CAL_VALID) == 0u) {
        hdr->state_flags &= ~L3_FLG_SHADOW_RUN;
        hdr->lifecycle = st->cal_f2_tried ? L3_LC_FAULT_LATCHED : L3_LC_CAL_VALIDATE;
        return;
    }
    if (mode == L3_MODE_CAL_PASSIVE) {
        hdr->state_flags &= ~L3_FLG_SHADOW_RUN;
        hdr->fault_mask &= ~L3_FLT_R6_ERR;
        hdr->lifecycle = L3_LC_TELEM_INIT;
        st->shadow_start_tick = 0u;
        st->active_mode = mode;
        return;
    }
    if ((hdr->fault_mask & L3_FLT_STALE_GYRO) != 0u) {
        hdr->state_flags &= ~L3_FLG_SHADOW_RUN;
        hdr->lifecycle = L3_LC_FAULT_LATCHED;
        return;
    }
    if ((hdr->fault_mask & L3_FLT_R6_ERR) != 0u &&
        st->active_mode == mode && st->active_span == span && st->active_profile == hdr->profile) {
        hdr->state_flags &= ~L3_FLG_SHADOW_RUN;
        hdr->lifecycle = L3_LC_FAULT_LATCHED;
        return;
    }
    if ((hdr->state_flags & L3_FLG_MEAS_VALID) == 0u) {
        hdr->state_flags &= ~L3_FLG_SHADOW_RUN;
        hdr->lifecycle = L3_LC_MEAS_VALIDATE;
        return;
    }

    /* Effective asymmetric XY travel bounds (P1-03): when live fast-D0 is active, strictly enforce
     * min(configured_span, live_rx_span_x/y); keep Roll limit independent (cal_slope/bias/cap). */
    const int span_x = use_fast_d0 ? min2((int)span, (int)rx_span_x) : (int)span;
    const int span_y = use_fast_d0 ? min2((int)span, (int)rx_span_y) : (int)span;

    /* 5. Shadow R6 execution (pure RAM simulation; ZERO physical D7 output!) */
    if ((hdr->state_flags & L3_FLG_SHADOW_RUN) == 0u ||
        st->active_mode != mode || st->active_span != span ||
        st->active_profile != hdr->profile) {
        hdr->fault_mask &= ~L3_FLT_R6_ERR;
        st->io_backoff_cnt = 0u;
        st->io_backoff_lim = 0u;
        const int hx = (hmask & 1u) ? (int)hdr->last_hall[0] : 0;
        const int hy = (hmask & 2u) ? (int)hdr->last_hall[1] : 0;
        const int hr = (hmask & 4u) ? (int)hdr->last_hall[2] : 0;
        l3_reset_shadow_r6(hdr, st, hx, hy, hr, span_x, span_y);
        st->active_mode    = mode;
        st->active_span    = span;
        st->active_profile = hdr->profile;
    } else if (st->planner.Lx != span_x || st->planner.Ly != span_y) {
        /* Dynamic live span change: tighten/relax XY planner limits without resetting supervisory
         * detectors; if existing position exceeds tightened bound, project safely inward. */
        st->planner.Lx = span_x;
        st->planner.Ly = span_y;
        if (!fits_xy_rx(st->planner.m[0].x, st->planner.m[1].x, span_x, span_y)) {
            int px = cap_signed(st->planner.m[0].x, span_x);
            int py = cap_signed(st->planner.m[1].x, span_y);
            if (!fits_xy_rx(px, py, span_x, span_y)) {
                px = (px * 7) / 10;
                py = (py * 7) / 10;
                if (!fits_xy_rx(px, py, span_x, span_y)) { px = 0; py = 0; }
            }
            st->planner.m[0].x = px; st->planner.m[0].v = 0; st->planner.m[0].previous_position = px;
            st->planner.m[1].x = py; st->planner.m[1].v = 0; st->planner.m[1].previous_position = py;
            st->sim_rx_pos[0] = px;  st->sim_rx_v[0] = 0;
            st->sim_rx_pos[1] = py;  st->sim_rx_v[1] = 0;
        }
    }

    /* Exact microsecond-preserving callback accumulator (0 ms drift across arbitrary fractional jitter) */
    const int def_ms = (hdr->cadence_ms >= 4u && hdr->cadence_ms <= 24u) ? (int)hdr->cadence_ms : 24;
    int sub_ms;
    if (hdr->cb_dt_us >= 1000u && hdr->cb_dt_us <= 32000u) {
        const uint32_t tot_us = st->cb_us_rem + hdr->cb_dt_us;
        sub_ms = (int)(tot_us / 1000u);
        st->cb_us_rem = tot_us - (uint32_t)sub_ms * 1000u;
        if (sub_ms < 1) sub_ms = 1;
        if (sub_ms > 33) sub_ms = 33;
    } else {
        sub_ms = def_ms;
        st->cb_us_rem = 0u;
    }
    const int n_4k = sub_ms * 4;
    const int n_8k = sub_ms * 8;

    int32_t g384[3];
    int32_t vr6_base[3];
    int32_t vr6_rem[3] = { 0, 0, 0 };

    if (use_fast_d0) {
        /* Exact 8 kHz integrated pure gyro -> average 384[0..2] over n_8k ticks:
         * d_gyro = (sum(384 * 2147 >> 12)) >> 12 => avg_384 = (d_gyro * 2^24) / (2147 * n_8k). */
        const int64_t denom_g = (int64_t)2147 * (int64_t)n_8k;
        for (unsigned i = 0u; i < 3u; i++) {
            const int64_t num = (int64_t)d_gyro[i] * 16777216LL;
            g384[i] = clamp20(num / denom_g);
            hdr->frame_384[i] = g384[i];
        }
        /* Exact 8 kHz integrated sensor shift (RXslot+0x24/+0x3C Hall counts) -> exact zero-drift
         * Q16 velocity distribution across n_4k 4 kHz ticks: sum(vr6) == (d_tgt * 65536) exactly! */
        for (unsigned i = 0u; i < 2u; i++) {
            const int64_t tot_q16 = (int64_t)d_tgt[i] * 65536LL;
            const int64_t q = tot_q16 / (int64_t)n_4k;
            const int64_t r = tot_q16 - q * (int64_t)n_4k;
            vr6_base[i] = (int32_t)q;
            vr6_rem[i]  = (int32_t)r;
            hdr->frame_412[i] = clamp20(q / 32LL);
        }
        /* Roll: 15625 cnt/deg vs 8190.16 LSB/deg = 4096/2147 exact factor. */
        const int64_t tot_r_q16 = ((int64_t)d_gyro[2] * 268435456LL) / 2147LL;
        const int64_t qr = tot_r_q16 / (int64_t)n_4k;
        vr6_base[2] = (int32_t)qr;
        vr6_rem[2]  = (int32_t)(tot_r_q16 - qr * (int64_t)n_4k);
        hdr->frame_412[2] = clamp20(qr / 32LL);
    } else {
        g384[0] = hdr->frame_384[0];
        g384[1] = hdr->frame_384[1];
        g384[2] = hdr->frame_384[2];
        uint32_t g516[2] = { hdr->frame_516[0], hdr->frame_516[1] };
        int32_t v412[3];
        l3_scale_384_to_r6(g384, g516, v412, vr6_base);
    }

    st->sup_ori = (hdr->orientation == 0u) ? 0u : 1u;
    int ok_plan = 1;
    int32_t rem_acc[3] = { 0, 0, 0 };
    for (int k = 0; k < sub_ms; k++) {
        for (unsigned i = 0u; i < 3u; i++) st->sup_g384_sum[i] += (int64_t)g384[i];
        st->sup_g384_ms++;
        if (st->sup_ms_rem == 0u) {
            int32_t cur_pos[3] = { st->planner.m[0].x, st->planner.m[1].x, st->planner.m[2].x };
            int32_t sup_g[3];
            const int64_t div_ms = (st->sup_g384_ms > 0u) ? (int64_t)st->sup_g384_ms : 1LL;
            for (unsigned i = 0u; i < 3u; i++) {
                sup_g[i] = (int32_t)(st->sup_g384_sum[i] / div_ms);
                st->sup_g384_sum[i] = 0;
            }
            st->sup_g384_ms = 0u;
            l3_step_lumix_8ms(st, hdr->profile, cur_focal, sup_g, cur_pos, span_x, span_y, st->last_fc);
        }
        st->sup_ms_rem = (uint8_t)((st->sup_ms_rem + 1u) & 7u);
        if (st->planner.sample >= 2400) st->planner.sample = 0;
        for (int q = 0; q < 4; q++) {
            int32_t vtick[3];
            for (unsigned i = 0u; i < 3u; i++) {
                int32_t v = vr6_base[i];
                if (vr6_rem[i] != 0) {
                    rem_acc[i] += vr6_rem[i];
                    if (rem_acc[i] >= n_4k)       { v += 1; rem_acc[i] -= n_4k; }
                    else if (rem_acc[i] <= -n_4k) { v -= 1; rem_acc[i] += n_4k; }
                }
                vtick[i] = v;
            }
            if (!direct_tick(&st->direct, st->direct_seq++, vtick, st->last_fc, &st->target)) {
                ok_plan = 0;
                break;
            }
        }
        if (!ok_plan) break;
        if (!move_pair(&st->planner, &st->target)) { ok_plan = 0; break; }
    }

    if (!ok_plan) {
        hdr->fault_mask |= L3_FLT_R6_ERR;
        hdr->state_flags &= ~L3_FLG_SHADOW_RUN;
        hdr->lifecycle = L3_LC_FAULT_LATCHED;
        return;
    }

    /* Guard receiver segment so EVERY intermediate 125 us tick respects coupled XY + Roll + 3-act
     * bounds and ends with v == 0 on the last tick (0 coupled excursions, 0 boundary reversals). */
    const int rx_ticks = sub_ms * 8;
    int rx_cur[3]  = { st->sim_rx_pos[0], st->sim_rx_pos[1], st->sim_rx_pos[2] };
    int rx_goal[3] = { st->planner.m[0].x, st->planner.m[1].x, st->planner.m[2].x };
    l3_guard_rx_segment(rx_cur, rx_goal, rx_ticks, span_x, span_y,
                        hdr->cal_slope, hdr->cal_bias, hdr->cal_cap);

    uint8_t d7_step[3] = { 2u, 2u, 1u };
    for (int i = 0; i < 3; i++) {
        const int goal = rx_goal[i];
        const int dist = abs(goal - st->sim_rx_pos[i]);
        const int chord = (rx_ticks > 0) ? ((dist + rx_ticks - 1) / rx_ticks) : 1;
        const int step = max2(1, min2(127, chord));
        d7_step[i] = (uint8_t)min2(254, step * 2);
        const int signed_v = (goal > st->sim_rx_pos[i]) ? step : ((goal < st->sim_rx_pos[i]) ? -step : 0);
        const int dv = abs(signed_v - st->sim_rx_v[i]);
        if ((uint32_t)dv > (uint32_t)hdr->shadow_rx_max_dv) {
            hdr->shadow_rx_max_dv = (uint16_t)min2(dv, 65535);
        }
        st->sim_rx_v[i] = signed_v;
        for (int t = 0; t < rx_ticks; t++) {
            const int d = goal - st->sim_rx_pos[i];
            if (d > step) st->sim_rx_pos[i] += step;
            else if (d < -step) st->sim_rx_pos[i] -= step;
            else { st->sim_rx_pos[i] = goal; break; }
        }
        const int gap = abs(goal - st->sim_rx_pos[i]);
        if ((uint32_t)gap > (uint32_t)hdr->shadow_rx_max_gap) {
            hdr->shadow_rx_max_gap = (uint16_t)min2(gap, 65535);
        }
        hdr->shadow_cmd[i]    = (int16_t)goal;
        hdr->shadow_rx_pos[i] = (int16_t)st->sim_rx_pos[i];
    }

    /* Populate observation-only preview of velocity-matched D7 wire payload tx[4..11] (0 emitted!) */
    const int16_t d7_x = (int16_t)(-rx_goal[0]);
    const int16_t d7_y = (int16_t)(-rx_goal[1]);
    hdr->shadow_d7_tx[0] = 0x60u; /* bit5 fine XY <<0 + bit6 D2 VCM bank */
    hdr->shadow_d7_tx[1] = (uint8_t)((uint16_t)d7_x & 0xffu);
    hdr->shadow_d7_tx[2] = (uint8_t)(((uint16_t)d7_x >> 8) & 0xffu);
    hdr->shadow_d7_tx[3] = (uint8_t)((uint16_t)d7_y & 0xffu);
    hdr->shadow_d7_tx[4] = (uint8_t)(((uint16_t)d7_y >> 8) & 0xffu);
    hdr->shadow_d7_tx[5] = d7_step[0];
    hdr->shadow_d7_tx[6] = d7_step[1];
    hdr->shadow_d7_tx[7] = (uint8_t)min2(255, ((int)d7_step[2] + 1));

    uint32_t df = ((uint32_t)st->det_eff_mode << 8);
    if (st->det_walk) df |= L3_DET_WALK;
    if (st->det_tripod) df |= L3_DET_TRIPOD;
    if (st->sup_pan_active[0]) df |= L3_DET_PAN_X;
    if (st->sup_pan_active[1]) df |= L3_DET_PAN_Y;
    if (st->sup_pan_active[2]) df |= L3_DET_PAN_R;
    if (st->sup_fast_pan[0] || st->sup_fast_pan[1] || st->sup_fast_pan[2]) df |= L3_DET_FAST_PAN;
    if (st->sup_clip[0] < 1000u || st->sup_clip[1] < 1000u || st->sup_clip[2] < 1000u) df |= L3_DET_CLIP;
    if (st->sup_pow < 1000u) df |= L3_DET_POW_RAMP;
    hdr->det_flags      = df;
    hdr->det_pow        = st->sup_pow;
    hdr->det_walk_cnt   = st->walk_events;
    hdr->det_tripod_cnt = (uint8_t)l3_popcount25(st->tripod_hist);
    hdr->det_ref_off[0] = (int16_t)st->ref_off[0];
    hdr->det_ref_off[1] = (int16_t)st->ref_off[1];
    hdr->det_ref_off[2] = (int16_t)st->ref_off[2];

    hdr->r6_peak_act  = (uint32_t)st->planner.peak_act;
    hdr->r6_turns     = (uint32_t)st->planner.turns;
    hdr->r6_braked    = (uint32_t)st->planner.braked;
    hdr->shadow_ticks++;
    hdr->state_flags |= L3_FLG_SHADOW_RUN;
    hdr->lifecycle    = L3_LC_SHADOW_ACTIVE;
}
