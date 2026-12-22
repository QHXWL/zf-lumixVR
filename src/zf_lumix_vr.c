/* zf_lumix_vr.c - L3.2 Multi-Hook Observation-Only Telemetry & Shadow R6 WLM
 * for Nikon Zf (C 3.01, Fenestra target zf-c301).
 *
 *   - STRICTLY OBSERVATION-ONLY: zero D7 actuator movement; physical IBIS stays 100% stock.
 *   - Owns stock-zeroed DRAM RX cave 0x412D8000..0x412DFFFF (32 KiB, disjoint from zf-keyboard & zf-lumix-color).
 *   - Hooks 3 zero-collision single-instruction sites in BVRSVC:
 *       H1: 0x40E829C8 (orig 0x37100093) - unused BVRSVC event bit-1 + uITRON cyclic timer (125/250 Hz)
 *       H2: 0x40E86144 (orig 0x97FFEB07) - D0 RX zero-lag 8 kHz integrated gyro + POSTSERV accel/ori
 *       H3: 0x40E86A84 (orig 0x97FFFD8B) - V1 cmd 5/6 f8 sleep bypass (L3 RAM-window only)
 *   - Fail-closed default: starts in Mode 0 (Off, zero EL1 patches) until explicitly selected.
 *   - P0-verified restoration: sets stop_req=1 and waits for cycid==0 (stp_cyc+del_cyc complete),
 *     clears & readback-verifies magic==0, restores & readback-verifies all 3 orig words verbatim,
 *     retains ownership on any I/O failure.
 *   - Zero FP/SIMD/x18 in both EL0 and EL1; CJK-font-safe UI strings.
 */
#include "fenestra_sdk.h"
#include "fenestra_machine.h"
#include "fenestra_translation.h"
#include "fenestra_resources.h"
#define ZF_SEL_ONE_FILE 1
#include "zf_sel.h"
#include "zf_lvr_payload.h"

#define ZF_UI_STR(s)            (s)
#define MODE_COUNT              3u
#define SPAN_COUNT              5u
#define PROFILE_COUNT           4u
#define CADENCE_COUNT           3u
#define SETTLE_POLLS            4u
#define UPLOAD_CHUNK_BYTES      512u
#define REQUIRED_IDLE_PASSES    2u
#define MAX_ARM_IDLE_POLLS      8u
#define ARM_RETRY_POLLS         4u
#define SEL_RETRY_LIMIT         5u
#define SEL_RETRY_POLLS         5u
#define DIAG_POLL_PERIOD        10u
#define MAX_RESTORE_RETRIES     3u
#define MAX_CYC_WAIT_POLLS      64u
#define MAX_IDLE_WAIT_POLLS     64u
#define PATCH_COUNT             (uint32_t)(sizeof(zf_l3_text_patches) / sizeof(zf_l3_text_patches[0]))
#define EXTRA_PREIMAGE_COUNT    (uint32_t)(sizeof(zf_l3_extra_preimages) / sizeof(zf_l3_extra_preimages[0]))

#define ZF_DRAM_MIN             UINT64_C(0x0a00000000)
#define ZF_DRAM_MAX             UINT64_C(0x0a40000000)
#define ZF_PAR_PA_MASK          UINT64_C(0x0000fffffffff000)
#define ZF_DATA_RO_GUARD_LO     UINT64_C(0x0a02bc6000)
#define ZF_DATA_RO_GUARD_HI     UINT64_C(0x0a02bc9000)

#define ZF_FW_MOVIE_WORK        UINT64_C(0x0a03308bf0)
#define ZF_FW_MOVIE_OUTSTANDING UINT64_C(0x0a03308ce0)
#define ZF_FW_MOVIE_TASK_STATE  UINT64_C(0x0a03309990)
#define ZF_FW_CAPTURE_WORK      UINT64_C(0x0a0474d52c)

enum {
    UI_PAGE_ID    = 1u,
    UI_MODE_ID    = 2u,
    UI_SPAN_ID    = 3u,
    UI_PROFILE_ID = 4u,
    UI_CADENCE_ID = 5u,
    UI_STATUS_ID  = 6u
};

enum {
    ST_INIT = 0u,
    ST_OPEN_TRANS,
    ST_OPEN_MACH,
    ST_SEL_LOAD,
    ST_UI_QUERY,
    ST_UI_PAGE,
    ST_UI_MODE,
    ST_UI_SPAN,
    ST_UI_PROFILE,
    ST_UI_CADENCE,
    ST_UI_STATUS,
    ST_SETTLE,
    ST_IDLE_MOVIE,
    ST_IDLE_OUTSTANDING,
    ST_IDLE_MTS,
    ST_IDLE_CAPTURE,
    ST_CAVE_XL_R,
    ST_CAVE_XL_W,
    ST_PRE_XL_R,
    ST_PRE_XL_W,
    ST_PRE_RD,
    ST_PRE_EXT_RD,
    ST_DECL_CAVE,
    ST_OPEN_CAVE,
    ST_CHECK_CAVE_CLAIM,
    ST_UPLOAD_CAVE,
    ST_HDR_RWPA,
    ST_HDR_MODE,
    ST_HDR_SPAN,
    ST_HDR_PROFILE,
    ST_HDR_CADENCE,
    ST_CAVE_CLN,
    ST_CAVE_ISYNC,
    ST_PATCH_XL_R,
    ST_PATCH_XL_W,
    ST_PATCH_RD,
    ST_PATCH_WR,
    ST_PATCH_CLN,
    ST_PATCH_ISYNC,
    ST_PATCH_VERIFY,
    ST_PUB_MAGIC,
    ST_PUB_CLN,
    ST_PUB_VERIFY,
    ST_SYNC_MODE,
    ST_SYNC_SPAN,
    ST_SYNC_PROFILE,
    ST_SYNC_CADENCE,
    ST_SYNC_CLN,
    ST_DISARM_CAVE_XL_R,
    ST_DISARM_CAVE_XL_W,
    ST_DISARM_STOP_REQ,
    ST_DISARM_STOP_CLN,
    ST_DISARM_CYC_WAIT,
    ST_DISARM_CYC_STATE,
    ST_DISARM_MAGIC,
    ST_DISARM_MAGIC_CLN,
    ST_DISARM_MAGIC_RD,
    ST_DISARM_IDLE_MW,
    ST_DISARM_IDLE_MO,
    ST_DISARM_IDLE_MTS,
    ST_DISARM_IDLE_CW,
    ST_UNPATCH_WR,
    ST_UNPATCH_CLN,
    ST_UNPATCH_ISYNC,
    ST_UNPATCH_RD,
    ST_RESTORE_FAILED,
    ST_SEL_SAVE,
    ST_SEL_MAINT,
    ST_SEL_RETRY_LOAD,
    ST_DIAG_MAGIC,
    ST_DIAG_FLAGS_FAULT,
    ST_DIAG_LC_TICK,
    ST_DIAG_SEQ,
    ST_DIAG_CAL,
    ST_DIAG_SHAD_GAP,
    ST_DIAG_DET_FLAGS,
    ST_DIAG_CYC_STATS,
    ST_REFRESH_STATUS,
    ST_POLL,
    ST_DONE
};

static const uint32_t SPAN_VALUES[SPAN_COUNT] = { 2000u, 4000u, 8000u, 12000u, 19200u };
static const uint32_t CADENCE_VALUES[CADENCE_COUNT] = { 8u, 4u, 0u };

static const char MODE_LABELS[MODE_COUNT][24] = {
    ZF_UI_STR("Off"),
    ZF_UI_STR("Cal RX Passive"),
    ZF_UI_STR("Full L3.2 Shadow R6")
};

static const char SPAN_LABELS[SPAN_COUNT][16] = {
    ZF_UI_STR("2000 cnt"),
    ZF_UI_STR("4000 cnt"),
    ZF_UI_STR("8000 cnt"),
    ZF_UI_STR("12000 cnt"),
    ZF_UI_STR("19200 full")
};

static const char PROFILE_LABELS[PROFILE_COUNT][16] = {
    ZF_UI_STR("Normal"),
    ZF_UI_STR("Active"),
    ZF_UI_STR("Boost"),
    ZF_UI_STR("Auto (Lumix)")
};

static const char CADENCE_LABELS[CADENCE_COUNT][16] = {
    ZF_UI_STR("8 ms (125Hz)"),
    ZF_UI_STR("4 ms (250Hz)"),
    ZF_UI_STR("Stock (24ms)")
};

static FxSdkClient g_client;
static uint32_t    g_stage;
static uint64_t    g_trans_h;
static uint64_t    g_mach_h;
static uint64_t    g_cave_h;
static uint32_t    g_ui_caps;
static uint32_t    g_ui_ready;

static uint32_t    g_mode        = 0u; /* Fail-closed default: Off */
static uint32_t    g_span_idx    = 1u; /* Default: 4000 cnt */
static uint32_t    g_profile     = 3u; /* Default: Auto (Lumix) cohesive detectors */
static uint32_t    g_cadence_idx = 2u; /* Default: Stock (24 ms) — zero extra cyclic D0 bus load */

static uint32_t    g_cave_up;
static uint32_t    g_armed;
static uint32_t    g_magic_dirty;
static uint32_t    g_in_rollback;
static uint32_t    g_failed;
static uint32_t    g_err_stage;
static uint32_t    g_err_res;
static uint32_t    g_io_retries;
static uint32_t    g_cyc_wait;
static int32_t     g_cyc_id_seen;
static uint32_t    g_cyc_idle_ok;
static uint32_t    g_cyc_idle_gen;
static uint32_t    g_idle_pass;
static uint32_t    g_idle_wait_polls;
static uint32_t    g_cfg_dirty;
static uint32_t    g_sel_dirty;
static uint32_t    g_settle_cnt;
static uint32_t    g_arm_pending;
static uint32_t    g_wait_idle;
static uint32_t    g_pre_stock_ok;
static uint32_t    g_user_touched;
static uint32_t    g_sel_retry_left;
static uint32_t    g_poll_empty_cnt;
static uint32_t    g_diag_bg;
static uint32_t    g_submit_errs;
static uint32_t    g_stop_req;
static char        g_last_status[FX_UI_TEXT];
static ZfSel       g_sel;

static uint32_t    g_sub_idx;
static uint32_t    g_upload_off;
static uint64_t    g_cave_pa;
static uint64_t    g_cave_pages[ZF_L3_CAVE_PAGES];
static uint32_t    g_patched_cnt;
static uint64_t    g_patch_pas[PATCH_COUNT];

/* Live L3.1 diagnostic snapshot */
static uint32_t    g_diag_flags;
static uint32_t    g_diag_fault;
static uint32_t    g_diag_lc;
static uint32_t    g_diag_ticks;
static uint32_t    g_diag_seq;
static int16_t     g_diag_slope;
static uint16_t    g_diag_bias;
static uint16_t    g_diag_gap;
static uint32_t    g_diag_det;
static uint32_t    g_diag_cyc_push;

static int is_disarm_stage(uint32_t st) {
    return (st >= ST_DISARM_CAVE_XL_R && st <= ST_RESTORE_FAILED) || st == ST_DONE;
}

static int valid_dram_pa(uint64_t par, uint64_t va, uint64_t *pa_out) {
    if (par == UINT64_MAX || (par & 1u) != 0u) return 0;
    const uint64_t pa = (par & ZF_PAR_PA_MASK) | (va & UINT64_C(0xfff));
    if (pa < ZF_DRAM_MIN || pa >= ZF_DRAM_MAX - 0x1000u) return 0;
    if (pa >= ZF_DATA_RO_GUARD_LO && pa < ZF_DATA_RO_GUARD_HI) return 0;
    if (pa_out) *pa_out = pa;
    return 1;
}

static int pa_from_reply(const FxServiceReply *rp, uint64_t va, uint64_t *pa_out) {
    if (!rp || rp->result != FX_OK) return 0;
    return valid_dram_pa(rp->value[0], va, pa_out);
}

static FxResult submit_xl_read(const FxServiceModule *api, uint64_t va) {
    const uint64_t a[8] = { va, FX_TRANSLATE_EL1_READ, 0u, 0u, 0u, 0u, 0u, 0u };
    return fx_sdk_platform(&g_client, api, FX_BIND_CALL, g_trans_h, 0u, 0u, a, (uint32_t)sizeof(a));
}

static FxResult submit_xl_write(const FxServiceModule *api, uint64_t pa) {
    const uint64_t a[8] = { pa, FX_TRANSLATE_EL1_WRITE, 0u, 0u, 0u, 0u, 0u, 0u };
    return fx_sdk_platform(&g_client, api, FX_BIND_CALL, g_trans_h, 0u, 0u, a, (uint32_t)sizeof(a));
}

static FxResult submit_mach_read(const FxServiceModule *api, uint64_t addr, uint32_t bytes) {
    const FxMachineRequest r = { .address = addr, .value = 0u, .bytes = bytes, .reserved = 0u };
    return fx_sdk_platform(&g_client, api, FX_BIND_CALL, g_mach_h, FX_MACHINE_READ, 0u, &r, (uint32_t)sizeof(r));
}

static FxResult submit_mach_write(const FxServiceModule *api, uint64_t addr, uint64_t val, uint32_t bytes) {
    if (addr >= ZF_DATA_RO_GUARD_LO && addr < ZF_DATA_RO_GUARD_HI) return FX_BOUNDS;
    const FxMachineRequest r = { .address = addr, .value = val, .bytes = bytes, .reserved = 0u };
    return fx_sdk_platform(&g_client, api, FX_BIND_CALL, g_mach_h, FX_MACHINE_WRITE, 0u, &r, (uint32_t)sizeof(r));
}

static FxResult submit_mach_clean(const FxServiceModule *api, uint64_t pa, uint32_t bytes) {
    const FxMachineRequest r = { .address = pa, .value = 0u, .bytes = bytes, .reserved = 0u };
    return fx_sdk_platform(&g_client, api, FX_BIND_CALL, g_mach_h, FX_MACHINE_CLEAN, 0u, &r, (uint32_t)sizeof(r));
}

static FxResult submit_mach_isync(const FxServiceModule *api, uint64_t va, uint32_t bytes) {
    const FxMachineRequest r = { .address = va, .value = 0u, .bytes = bytes, .reserved = 0u };
    return fx_sdk_platform(&g_client, api, FX_BIND_CALL, g_mach_h, FX_MACHINE_INSTRUCTIONS, 0u, &r, (uint32_t)sizeof(r));
}

static void copy_str(char *dst, uint32_t cap, const char *src) {
    uint32_t i = 0u;
    if (!cap) return;
    while (src && src[i] != '\0' && i + 1u < cap) { dst[i] = src[i]; ++i; }
    dst[i] = '\0';
}

static void append_str(char *dst, uint32_t cap, const char *src) {
    uint32_t i = 0u;
    if (!cap) return;
    while (i + 1u < cap && dst[i] != '\0') ++i;
    while (src && *src != '\0' && i + 1u < cap) dst[i++] = *src++;
    dst[i] = '\0';
}

static void append_u32(char *dst, uint32_t cap, uint32_t v) {
    char d[10];
    uint32_t n = 0u;
    do { d[n++] = (char)('0' + (v % 10u)); v /= 10u; } while (v && n < 10u);
    uint32_t i = 0u;
    while (i + 1u < cap && dst[i] != '\0') ++i;
    while (n && i + 1u < cap) dst[i++] = d[--n];
    if (cap) dst[i] = '\0';
}

static void append_hex2(char *dst, uint32_t cap, uint32_t v) {
    static const char HEX[] = "0123456789ABCDEF";
    char s[3];
    s[0] = HEX[(v >> 4) & 0xfu];
    s[1] = HEX[v & 0xfu];
    s[2] = '\0';
    append_str(dst, cap, s);
}

/* Strictly <= 4 bytes for EVERY uint32_t (0..4,294,967,295): 0..9999, 10k..999k, 1M..999M, 1G..4G. */
static void append_compact_u32(char *dst, uint32_t cap, uint32_t v) {
    if (v <= 9999u) {
        append_u32(dst, cap, v);
    } else if (v < 1000000u) {
        append_u32(dst, cap, v / 1000u);
        append_str(dst, cap, ZF_UI_STR("k"));
    } else if (v < 1000000000u) {
        append_u32(dst, cap, v / 1000000u);
        append_str(dst, cap, ZF_UI_STR("M"));
    } else {
        append_u32(dst, cap, v / 1000000000u);
        append_str(dst, cap, ZF_UI_STR("G"));
    }
}

static int parse_sel_bytes(const uint8_t *b, uint32_t n) {
    static const char k_hdr[] = "zf-lumix-vr";
    const uint32_t hdr_len = (uint32_t)(sizeof(k_hdr) - 1u);
    if (!b || n < hdr_len) return 0;
    for (uint32_t k = 0u; k < hdr_len; ++k) {
        if (b[k] != (uint8_t)k_hdr[k]) return 0;
    }

    uint32_t m = 0u, s = 1u, p = 3u, c = 2u;
    uint32_t seen_m = 0u, seen_s = 0u, seen_p = 0u, seen_c = 0u;
    uint32_t i = hdr_len;

    while (i < n) {
        const uint8_t ch = b[i];
        if (ch == ' ' || ch == '\t') { ++i; continue; }
        if (ch == '\n' || ch == '\r' || ch == '\0') {
            while (i < n && (b[i] == '\n' || b[i] == '\r' || b[i] == '\0')) ++i;
            if (i < n) return 0;
            break;
        }
        if ((n - i) <= 2u || b[i + 1u] != '=') return 0;
        const uint8_t key = ch;
        if (key != 'm' && key != 's' && key != 'p' && key != 'c') return 0;
        i += 2u;

        if (b[i] < '0' || b[i] > '9') return 0;
        uint32_t val = 0u, digits = 0u;
        while (i < n && b[i] >= '0' && b[i] <= '9') {
            if (++digits > 4u) return 0;
            val = val * 10u + (uint32_t)(b[i] - '0');
            ++i;
        }
        if (i < n && b[i] != ' ' && b[i] != '\t' && b[i] != '\n' && b[i] != '\r' && b[i] != '\0') {
            return 0;
        }

        if (key == 'm') {
            if (seen_m || val >= MODE_COUNT) return 0;
            m = val; seen_m = 1u;
        } else if (key == 's') {
            if (seen_s || val >= SPAN_COUNT) return 0;
            s = val; seen_s = 1u;
        } else if (key == 'p') {
            if (seen_p || val >= PROFILE_COUNT) return 0;
            p = val; seen_p = 1u;
        } else {
            if (seen_c || val >= CADENCE_COUNT) return 0;
            c = val; seen_c = 1u;
        }
    }

    if (!seen_m) return 0;
    g_mode        = m;
    g_span_idx    = s;
    g_profile     = p;
    g_cadence_idx = c;
    return 1;
}

static void begin_current_sel_save(void) {
    static char s_buf[ZF_SEL_TEXT_CAP];
    const uint32_t vals[4] = { g_mode, g_span_idx, g_profile, g_cadence_idx };
    const uint32_t len = zf_sel_put_kv(s_buf, (uint32_t)sizeof(s_buf), "zf-lumix-vr", "mspc", vals, 4u);
    zf_sel_begin_save(&g_sel, s_buf, len);
}

/* Front-loaded <= 45-byte status formatter (FX_UI_TEXT=48 -> 47 visible bytes; worst-case 45 B
 * across all uint32_t values; critical L/F/Z/V-P/D badges fit within the first 18 bytes). */
static void fill_status_text(char *dst, uint32_t cap) {
    copy_str(dst, cap, "");
    if (g_failed) {
        append_str(dst, cap, ZF_UI_STR("ERR s"));
        append_u32(dst, cap, g_err_stage & 0xffu);
        append_str(dst, cap, ZF_UI_STR(" r"));
        append_u32(dst, cap, g_err_res & 0xffffu);
        if (g_patched_cnt > 0u || g_magic_dirty) append_str(dst, cap, ZF_UI_STR(" HOLD OK:retry"));
        else append_str(dst, cap, ZF_UI_STR(" OK:retry"));
        return;
    }
    if (!g_armed) {
        if (g_mode == 0u) {
            append_str(dst, cap, ZF_UI_STR("Off stock OK"));
        } else if (g_wait_idle) {
            append_str(dst, cap, ZF_UI_STR("Wait idle..."));
        } else {
            append_str(dst, cap, ZF_UI_STR("Arming..."));
        }
        return;
    }
    append_str(dst, cap, ZF_UI_STR("L"));
    append_u32(dst, cap, (g_diag_lc <= 9u) ? g_diag_lc : 9u);
    append_str(dst, cap, ZF_UI_STR(" F"));
    append_hex2(dst, cap, g_diag_fault & 0xffu);
    if (g_diag_flags & (1u << 8)) {
        append_str(dst, cap, (g_diag_flags & (1u << 7)) ? ZF_UI_STR(" ZV D:") : ZF_UI_STR(" -V D:"));
    } else {
        append_str(dst, cap, (g_diag_flags & (1u << 7)) ? ZF_UI_STR(" ZP D:") : ZF_UI_STR(" -P D:"));
    }
    if (g_diag_det & 0xffu) {
        if (g_diag_det & (1u << 0)) append_str(dst, cap, ZF_UI_STR("W"));
        if (g_diag_det & (1u << 1)) append_str(dst, cap, ZF_UI_STR("T"));
        if (g_diag_det & (7u << 2)) append_str(dst, cap, ZF_UI_STR("P"));
        if (g_diag_det & (1u << 5)) append_str(dst, cap, ZF_UI_STR("F"));
        if (g_diag_det & (1u << 6)) append_str(dst, cap, ZF_UI_STR("C"));
        if (g_diag_det & (1u << 7)) append_str(dst, cap, ZF_UI_STR("R"));
    } else {
        append_str(dst, cap, ZF_UI_STR("-"));
    }
    append_str(dst, cap, ZF_UI_STR(" T"));
    append_compact_u32(dst, cap, g_diag_ticks);
    append_str(dst, cap, ZF_UI_STR(" N"));
    append_compact_u32(dst, cap, g_diag_seq);
    append_str(dst, cap, ZF_UI_STR(" K"));
    append_compact_u32(dst, cap, g_diag_cyc_push);
    append_str(dst, cap, ZF_UI_STR(" G"));
    append_compact_u32(dst, cap, (uint32_t)g_diag_gap);
    append_str(dst, cap, (g_diag_flags & (1u << 2)) ? ZF_UI_STR(" C1") : ZF_UI_STR(" C0"));
}

static int str_equal(const char *a, const char *b) {
    while (*a && *b && *a == *b) { ++a; ++b; }
    return (*a == '\0' && *b == '\0');
}

static FxResult submit_ui(const FxServiceModule *api, uint32_t st) {
    FxUiControl c;
    uint8_t *z = (uint8_t *)&c;
    for (uint32_t i = 0u; i < (uint32_t)sizeof(c); ++i) z[i] = 0u;
    c.abi = FX_PLATFORM_ABI;
    c.bytes = (uint32_t)sizeof(c);
    c.flags = FX_UI_VISIBLE | FX_UI_ENABLED;

    if (st == ST_UI_PAGE) {
        c.id = UI_PAGE_ID;
        c.kind = FX_UI_PAGE;
        if (g_ui_caps & FX_UI_CAP_ROOT) c.flags |= FX_UI_ROOT;
        copy_str(c.label, (uint32_t)sizeof(c.label), ZF_UI_STR("Lumix Video VR"));
        copy_str(c.text, (uint32_t)sizeof(c.text), ZF_UI_STR("Multi-hook 125Hz telemetry and Shadow R6"));
    } else if (st == ST_UI_MODE) {
        c.id = UI_MODE_ID;
        c.parent = UI_PAGE_ID;
        c.kind = FX_UI_CHOICE;
        c.option_count = MODE_COUNT;
        c.value = g_mode < MODE_COUNT ? g_mode : 0u;
        copy_str(c.label, (uint32_t)sizeof(c.label), ZF_UI_STR("Mode"));
        copy_str(c.text, (uint32_t)sizeof(c.text), ZF_UI_STR("Observation only - zero D7 motion"));
        for (uint32_t k = 0u; k < MODE_COUNT; ++k) {
            copy_str(c.options[k], (uint32_t)sizeof(c.options[k]), MODE_LABELS[k]);
        }
    } else if (st == ST_UI_SPAN) {
        c.id = UI_SPAN_ID;
        c.parent = UI_PAGE_ID;
        c.kind = FX_UI_CHOICE;
        c.option_count = SPAN_COUNT;
        c.value = g_span_idx < SPAN_COUNT ? g_span_idx : 1u;
        copy_str(c.label, (uint32_t)sizeof(c.label), ZF_UI_STR("Shadow Span"));
        copy_str(c.text, (uint32_t)sizeof(c.text), ZF_UI_STR("Shadow R6 XY count cap"));
        for (uint32_t k = 0u; k < SPAN_COUNT; ++k) {
            copy_str(c.options[k], (uint32_t)sizeof(c.options[k]), SPAN_LABELS[k]);
        }
    } else if (st == ST_UI_PROFILE) {
        c.id = UI_PROFILE_ID;
        c.parent = UI_PAGE_ID;
        c.kind = FX_UI_CHOICE;
        c.option_count = PROFILE_COUNT;
        c.value = g_profile < PROFILE_COUNT ? g_profile : 0u;
        copy_str(c.label, (uint32_t)sizeof(c.label), ZF_UI_STR("Profile"));
        copy_str(c.text, (uint32_t)sizeof(c.text), ZF_UI_STR("Auto Lumix or fixed pole"));
        for (uint32_t k = 0u; k < PROFILE_COUNT; ++k) {
            copy_str(c.options[k], (uint32_t)sizeof(c.options[k]), PROFILE_LABELS[k]);
        }
    } else if (st == ST_UI_CADENCE) {
        c.id = UI_CADENCE_ID;
        c.parent = UI_PAGE_ID;
        c.kind = FX_UI_CHOICE;
        c.option_count = CADENCE_COUNT;
        c.value = g_cadence_idx < CADENCE_COUNT ? g_cadence_idx : 2u;
        copy_str(c.label, (uint32_t)sizeof(c.label), ZF_UI_STR("Cadence"));
        copy_str(c.text, (uint32_t)sizeof(c.text), ZF_UI_STR("Cyclic D0 poll rate"));
        for (uint32_t k = 0u; k < CADENCE_COUNT; ++k) {
            copy_str(c.options[k], (uint32_t)sizeof(c.options[k]), CADENCE_LABELS[k]);
        }
    } else {
        c.id = UI_STATUS_ID;
        c.parent = UI_PAGE_ID;
        c.kind = FX_UI_ACTION;
        copy_str(c.label, (uint32_t)sizeof(c.label), ZF_UI_STR("Status"));
        fill_status_text(c.text, (uint32_t)sizeof(c.text));
        copy_str(g_last_status, (uint32_t)sizeof(g_last_status), c.text);
    }
    return fx_sdk_ui(&g_client, api, &c);
}

static void start_disarm_sequence(void) {
    g_arm_pending = 0u;
    g_wait_idle = 0u;
    if (!g_armed && !g_magic_dirty && g_patched_cnt == 0u) {
        if (!g_in_rollback) g_failed = 0u;
        g_stage = g_stop_req ? ST_DONE : (g_ui_ready ? ST_REFRESH_STATUS : ST_UI_QUERY);
        return;
    }
    g_io_retries = 0u;
    g_cyc_wait = 0u;
    g_cyc_idle_ok = 0u;
    g_idle_pass = 0u;
    g_idle_wait_polls = 0u;
    g_stage = ST_DISARM_STOP_REQ;
}

static void fail_setup(uint32_t stage_id, uint32_t res_code) {
    g_failed = 1u;
    g_arm_pending = 0u;
    g_wait_idle = 0u;
    g_err_stage = stage_id;
    g_err_res = res_code;
    if (g_armed || g_magic_dirty || g_patched_cnt > 0u) {
        g_in_rollback = 1u;
        g_io_retries = 0u;
        g_cyc_wait = 0u;
        g_cyc_idle_ok = 0u;
        g_idle_pass = 0u;
        g_idle_wait_polls = 0u;
        g_stage = ST_DISARM_STOP_REQ;
    } else if (g_stop_req) {
        g_stage = ST_DONE;
    } else if (!g_ui_ready) {
        g_stage = ST_UI_QUERY;
    } else {
        g_stage = ST_REFRESH_STATUS;
    }
}

static void fail_restore_hard(uint32_t stage_id, uint32_t res_code) {
    g_failed = 1u;
    g_err_stage = stage_id;
    g_err_res = res_code;
    g_in_rollback = 0u;
    if (g_stop_req) g_stage = ST_RESTORE_FAILED;
    else g_stage = g_ui_ready ? ST_REFRESH_STATUS : ST_UI_QUERY;
}

static void restore_step_fail(uint32_t stage_id, uint32_t res_code, uint32_t retry_stage) {
    if (++g_io_retries <= MAX_RESTORE_RETRIES) {
        g_stage = retry_stage;
        return;
    }
    fail_restore_hard(stage_id, res_code);
}

static void finish_verified_disarm(void) {
    g_armed = 0u;
    g_magic_dirty = 0u;
    g_cfg_dirty = 0u;
    g_diag_flags = 0u;
    g_diag_fault = 0u;
    g_diag_lc = 0u;
    g_diag_ticks = 0u;
    g_diag_seq = 0u;
    g_diag_det = 0u;
    g_diag_cyc_push = 0u;
    if (g_in_rollback) {
        g_in_rollback = 0u;
        g_stage = g_stop_req ? ST_DONE : (g_ui_ready ? ST_REFRESH_STATUS : ST_UI_QUERY);
    } else if (g_stop_req) {
        g_failed = 0u;
        g_stage = ST_DONE;
    } else {
        g_failed = 0u;
        g_stage = g_ui_ready ? ST_REFRESH_STATUS : ST_UI_QUERY;
    }
}

static int apply_ui_event(const FxUiEvent *ev) {
    if (ev->event == FX_INPUT_CHANGE && ev->control == UI_MODE_ID) {
        g_user_touched = 1u;
        g_sel_retry_left = 0u;
        if (ev->value < MODE_COUNT && ev->value != g_mode) {
            g_mode = ev->value;
            g_cfg_dirty = 1u;
            g_sel_dirty = 1u;
            g_arm_pending = (g_mode != 0u && !g_armed) ? 1u : 0u;
            if (g_mode == 0u) g_wait_idle = 0u;
            if (!g_armed && g_patched_cnt == 0u && !g_magic_dirty) {
                g_failed = 0u;
                g_err_stage = 0u;
                g_err_res = 0u;
            }
        }
        return 0;
    }
    if (ev->event == FX_INPUT_CHANGE && ev->control == UI_SPAN_ID) {
        g_user_touched = 1u;
        g_sel_retry_left = 0u;
        if (ev->value < SPAN_COUNT && ev->value != g_span_idx) {
            g_span_idx = ev->value;
            g_cfg_dirty = 1u;
            g_sel_dirty = 1u;
            if (g_armed && g_failed && g_mode != 0u) {
                g_failed = 0u;
                g_err_stage = 0u;
                g_err_res = 0u;
            }
        }
        return 0;
    }
    if (ev->event == FX_INPUT_CHANGE && ev->control == UI_PROFILE_ID) {
        g_user_touched = 1u;
        g_sel_retry_left = 0u;
        if (ev->value < PROFILE_COUNT && ev->value != g_profile) {
            g_profile = ev->value;
            g_cfg_dirty = 1u;
            g_sel_dirty = 1u;
            if (g_armed && g_failed && g_mode != 0u) {
                g_failed = 0u;
                g_err_stage = 0u;
                g_err_res = 0u;
            }
        }
        return 0;
    }
    if (ev->event == FX_INPUT_CHANGE && ev->control == UI_CADENCE_ID) {
        g_user_touched = 1u;
        g_sel_retry_left = 0u;
        if (ev->value < CADENCE_COUNT && ev->value != g_cadence_idx) {
            g_cadence_idx = ev->value;
            g_cfg_dirty = 1u;
            g_sel_dirty = 1u;
            if (g_armed && g_failed && g_mode != 0u) {
                g_failed = 0u;
                g_err_stage = 0u;
                g_err_res = 0u;
            }
        }
        return 0;
    }
    if ((ev->event == FX_INPUT_ACTIVATE || ev->event == FX_INPUT_ACCEPT) &&
        ev->control == UI_STATUS_ID) {
        if (g_failed) {
            if (g_mode == 0u && (g_armed || g_patched_cnt > 0u || g_magic_dirty)) {
                start_disarm_sequence();
            } else if (!g_armed && g_patched_cnt == 0u && !g_magic_dirty) {
                g_failed = 0u;
                g_err_stage = 0u;
                g_err_res = 0u;
                g_io_retries = 0u;
                g_wait_idle = 0u;
                if (g_mode != 0u) {
                    g_cfg_dirty = 0u;
                    g_arm_pending = 1u;
                    g_idle_pass = 0u;
                    g_idle_wait_polls = 0u;
                    g_stage = ST_IDLE_MOVIE;
                } else {
                    g_stage = ST_REFRESH_STATUS;
                }
            } else if (g_armed && g_mode != 0u) {
                g_failed = 0u;
                g_err_stage = 0u;
                g_err_res = 0u;
                g_stage = ST_SYNC_MODE;
            } else {
                start_disarm_sequence();
            }
        } else if (g_armed) {
            g_diag_bg = 0u;
            g_stage = ST_DIAG_MAGIC;
        } else if (g_mode != 0u) {
            g_arm_pending = 1u;
            g_wait_idle = 0u;
            g_idle_pass = 0u;
            g_idle_wait_polls = 0u;
            g_stage = ST_IDLE_MOVIE;
        } else {
            g_stage = ST_REFRESH_STATUS;
        }
        return 1;
    }
    if (ev->event == FX_INPUT_FOCUS && ev->control == UI_STATUS_ID) {
        if (g_armed && !g_failed) {
            g_diag_bg = 0u;
            g_stage = ST_DIAG_MAGIC;
        } else {
            g_stage = ST_REFRESH_STATUS;
        }
        return 1;
    }
    return 0;
}

static void handle_reply(const FxServiceReply *rp) {
    const uint32_t st = g_stage;
    switch (st) {
    case ST_OPEN_TRANS:
        if (rp->result == FX_OK && rp->value[0]) { g_trans_h = rp->value[0]; g_stage = ST_OPEN_MACH; }
        else fail_setup(st, (uint32_t)rp->result);
        break;
    case ST_OPEN_MACH:
        if (rp->result == FX_OK && rp->value[0]) {
            g_mach_h = rp->value[0];
            zf_sel_begin_load(&g_sel, "zlvr");
            g_stage = ST_SEL_LOAD;
        } else {
            fail_setup(st, (uint32_t)rp->result);
        }
        break;
    case ST_SEL_LOAD:
        if (!zf_sel_reply(&g_sel, rp)) {
            if (g_sel.rd_n > 0u && parse_sel_bytes(g_sel.rd, g_sel.rd_n)) {
                zf_sel_restored(&g_sel);
                g_sel_retry_left = 0u;
            } else if (g_sel.files_h == 0u) {
                g_sel_retry_left = SEL_RETRY_LIMIT;
            }
            g_stage = ST_UI_QUERY;
        }
        break;
    case ST_SEL_RETRY_LOAD:
        if (!zf_sel_reply(&g_sel, rp)) {
            if (g_sel.files_h != 0u) g_sel_retry_left = 0u;
            if (!g_user_touched && g_sel.rd_n > 0u && parse_sel_bytes(g_sel.rd, g_sel.rd_n)) {
                zf_sel_restored(&g_sel);
                g_arm_pending = (g_mode != 0u) ? 1u : 0u;
                g_stage = ST_UI_MODE;
            } else {
                g_stage = ST_POLL;
            }
        }
        break;
    case ST_UI_QUERY:
        if (rp->result == FX_OK && rp->bytes >= (uint32_t)sizeof(FxUiInfo)) {
            FxUiInfo info;
            uint8_t *dst = (uint8_t *)&info;
            for (uint32_t i = 0u; i < (uint32_t)sizeof(info); ++i) dst[i] = rp->data[i];
            g_ui_caps = info.capabilities;
        }
        g_stage = ST_UI_PAGE;
        break;
    case ST_UI_PAGE:    g_stage = ST_UI_MODE; break;
    case ST_UI_MODE:    g_stage = ST_UI_SPAN; break;
    case ST_UI_SPAN:    g_stage = ST_UI_PROFILE; break;
    case ST_UI_PROFILE: g_stage = ST_UI_CADENCE; break;
    case ST_UI_CADENCE: g_stage = ST_UI_STATUS; break;
    case ST_UI_STATUS:
        g_ui_ready = 1u;
        if (g_failed || g_mode == 0u || g_armed) {
            g_arm_pending = 0u;
            g_stage = ST_POLL;
        } else {
            g_arm_pending = 1u;
            g_settle_cnt = 0u;
            g_stage = ST_SETTLE;
        }
        break;
    case ST_SETTLE:
        if (rp->result == FX_OK && rp->bytes >= (uint32_t)sizeof(FxUiEvent)) {
            FxUiEvent ev;
            for (uint32_t i = 0u; i < (uint32_t)sizeof(ev); ++i) ((uint8_t *)&ev)[i] = rp->data[i];
            if (apply_ui_event(&ev)) break;
            if (g_sel_dirty || g_mode == 0u) {
                g_stage = ST_POLL;
                break;
            }
        }
        if (++g_settle_cnt >= SETTLE_POLLS) {
            if (g_mode != 0u && !g_armed && !g_failed) {
                g_idle_pass = 0u;
                g_idle_wait_polls = 0u;
                g_stage = ST_IDLE_MOVIE;
            } else {
                g_stage = ST_POLL;
            }
        }
        break;

    case ST_IDLE_MOVIE:
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        if ((uint32_t)rp->value[0] == 0u) {
            g_stage = ST_IDLE_OUTSTANDING;
        } else {
            g_idle_pass = 0u;
            if (++g_idle_wait_polls >= MAX_ARM_IDLE_POLLS) {
                g_wait_idle = 1u;
                g_arm_pending = 1u;
                g_poll_empty_cnt = 0u;
                g_stage = ST_REFRESH_STATUS;
            }
        }
        break;
    case ST_IDLE_OUTSTANDING:
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        if ((uint32_t)rp->value[0] == 0u) {
            g_stage = ST_IDLE_MTS;
        } else {
            g_idle_pass = 0u;
            if (++g_idle_wait_polls >= MAX_ARM_IDLE_POLLS) {
                g_wait_idle = 1u;
                g_arm_pending = 1u;
                g_poll_empty_cnt = 0u;
                g_stage = ST_REFRESH_STATUS;
            } else {
                g_stage = ST_IDLE_MOVIE;
            }
        }
        break;
    case ST_IDLE_MTS:
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        if ((uint32_t)rp->value[0] == 0u) {
            g_stage = ST_IDLE_CAPTURE;
        } else {
            g_idle_pass = 0u;
            if (++g_idle_wait_polls >= MAX_ARM_IDLE_POLLS) {
                g_wait_idle = 1u;
                g_arm_pending = 1u;
                g_poll_empty_cnt = 0u;
                g_stage = ST_REFRESH_STATUS;
            } else {
                g_stage = ST_IDLE_MOVIE;
            }
        }
        break;
    case ST_IDLE_CAPTURE:
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        if ((uint32_t)rp->value[0] == 0u) {
            if (++g_idle_pass < REQUIRED_IDLE_PASSES) {
                g_stage = ST_IDLE_MOVIE;
            } else {
                g_wait_idle = 0u;
                g_idle_wait_polls = 0u;
                if (g_cave_up && g_cave_h != 0u) { g_upload_off = 0u; g_stage = ST_UPLOAD_CAVE; }
                else { g_sub_idx = 0u; g_pre_stock_ok = 0u; g_stage = ST_CAVE_XL_R; }
            }
        } else {
            g_idle_pass = 0u;
            if (++g_idle_wait_polls >= MAX_ARM_IDLE_POLLS) {
                g_wait_idle = 1u;
                g_arm_pending = 1u;
                g_poll_empty_cnt = 0u;
                g_stage = ST_REFRESH_STATUS;
            } else {
                g_stage = ST_IDLE_MOVIE;
            }
        }
        break;

    case ST_CAVE_XL_R: {
        const uint64_t va = ZF_L3_CAVE_VA + (uint64_t)g_sub_idx * 0x1000u;
        if (!pa_from_reply(rp, va, &g_cave_pages[g_sub_idx])) { fail_setup(st, (uint32_t)rp->result); break; }
        if (g_sub_idx > 0u && g_cave_pages[g_sub_idx] != g_cave_pages[0] + (uint64_t)g_sub_idx * 0x1000u) {
            fail_setup(st, FX_BOUNDS);
            break;
        }
        g_stage = ST_CAVE_XL_W;
        break;
    }
    case ST_CAVE_XL_W:
        if (!pa_from_reply(rp, g_cave_pages[g_sub_idx], 0)) { fail_setup(st, (uint32_t)rp->result); break; }
        if (++g_sub_idx < ZF_L3_CAVE_PAGES) g_stage = ST_CAVE_XL_R;
        else { g_cave_pa = g_cave_pages[0]; g_sub_idx = 0u; g_stage = ST_PRE_XL_R; }
        break;

    case ST_PRE_XL_R:
        if (!pa_from_reply(rp, zf_l3_text_patches[g_sub_idx].va, &g_patch_pas[g_sub_idx])) {
            fail_setup(st, (uint32_t)rp->result);
            break;
        }
        g_stage = ST_PRE_XL_W;
        break;
    case ST_PRE_XL_W:
        if (!pa_from_reply(rp, g_patch_pas[g_sub_idx], 0)) { fail_setup(st, (uint32_t)rp->result); break; }
        g_stage = ST_PRE_RD;
        break;
    case ST_PRE_RD: {
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        const uint32_t cur = (uint32_t)rp->value[0];
        const int fresh = (!g_cave_up && !g_armed && g_patched_cnt == 0u);
        if (g_sub_idx == 0u) g_pre_stock_ok = fresh ? 1u : 0u;
        if (cur != zf_l3_text_patches[g_sub_idx].orig_w) {
            g_pre_stock_ok = 0u;
            if (fresh || cur != zf_l3_text_patches[g_sub_idx].new_w) {
                fail_setup(st, FX_INTEGRITY);
                break;
            }
        }
        if (++g_sub_idx < PATCH_COUNT) g_stage = ST_PRE_XL_R;
        else { g_sub_idx = 0u; g_stage = ST_PRE_EXT_RD; }
        break;
    }
    case ST_PRE_EXT_RD: {
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        if ((uint32_t)rp->value[0] != zf_l3_extra_preimages[g_sub_idx].orig_w) {
            fail_setup(st, FX_INTEGRITY);
            break;
        }
        if (++g_sub_idx < EXTRA_PREIMAGE_COUNT) g_stage = ST_PRE_EXT_RD;
        else g_stage = ST_DECL_CAVE;
        break;
    }
    case ST_DECL_CAVE:
        g_stage = ST_OPEN_CAVE;
        break;
    case ST_OPEN_CAVE:
        if (rp->result == FX_OK && rp->value[0]) {
            g_cave_h = rp->value[0];
            g_upload_off = 0u;
            g_stage = g_cave_up ? ST_UPLOAD_CAVE : ST_CHECK_CAVE_CLAIM;
        } else {
            fail_setup(st, (uint32_t)rp->result);
        }
        break;
    case ST_CHECK_CAVE_CLAIM: {
        if (rp->result != FX_OK) {
            fail_setup(st, (uint32_t)rp->result);
            break;
        }
        /* Window-3 DRAM past 0x412667A4 is not boot-copied or zeroed on real Zf LPDDR4X silicon,
         * so cold-boot noise (and own stale ZF_L3_MAGIC after warm reboot / truncated shutdown,
         * ONLY when fresh ST_PRE_RD proved all 3 hooks verbatim stock) is safely overwritten by
         * ST_UPLOAD_CAVE. Always reject foreign module magics ('ZLCL'/'ZFVH'). */
        const uint32_t w0 = (uint32_t)rp->value[0];
        const int foreign = (w0 == 0x5a4c434cu || w0 == 0x5a465648u);
        const int own_live = (w0 == ZF_L3_MAGIC) &&
                             !(g_pre_stock_ok && !g_cave_up && !g_armed && g_patched_cnt == 0u);
        if (foreign || own_live) {
            fail_setup(st, FX_INTEGRITY);
            break;
        }
        g_upload_off = 0u;
        g_stage = ST_UPLOAD_CAVE;
        break;
    }
    case ST_UPLOAD_CAVE: {
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        uint32_t step = ZF_L3_PAYLOAD_BYTES - g_upload_off;
        if (step > UPLOAD_CHUNK_BYTES) step = UPLOAD_CHUNK_BYTES;
        g_upload_off += step;
        if (g_upload_off >= ZF_L3_PAYLOAD_BYTES) {
            g_cave_up = 1u;
            g_stage = ST_HDR_RWPA;
        }
        break;
    }
    case ST_HDR_RWPA:
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        g_stage = ST_HDR_MODE;
        break;
    case ST_HDR_MODE:
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        g_stage = ST_HDR_SPAN;
        break;
    case ST_HDR_SPAN:
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        g_stage = ST_HDR_PROFILE;
        break;
    case ST_HDR_PROFILE:
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        g_stage = ST_HDR_CADENCE;
        break;
    case ST_HDR_CADENCE:
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        g_stage = ST_CAVE_CLN;
        break;
    case ST_CAVE_CLN:
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        g_stage = ST_CAVE_ISYNC;
        break;
    case ST_CAVE_ISYNC:
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        g_sub_idx = 0u;
        g_patched_cnt = 0u;
        g_stage = ST_PATCH_XL_R;
        break;

    case ST_PATCH_XL_R:
        if (!pa_from_reply(rp, zf_l3_text_patches[g_sub_idx].va, &g_patch_pas[g_sub_idx])) {
            fail_setup(st, (uint32_t)rp->result);
            break;
        }
        g_stage = ST_PATCH_XL_W;
        break;
    case ST_PATCH_XL_W:
        if (!pa_from_reply(rp, g_patch_pas[g_sub_idx], 0)) { fail_setup(st, (uint32_t)rp->result); break; }
        g_stage = ST_PATCH_RD;
        break;
    case ST_PATCH_RD: {
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        const uint32_t cur = (uint32_t)rp->value[0];
        if (cur == zf_l3_text_patches[g_sub_idx].new_w) {
            g_patched_cnt = g_sub_idx + 1u;
            g_stage = ST_PATCH_CLN;
        } else if (cur == zf_l3_text_patches[g_sub_idx].orig_w) {
            g_stage = ST_PATCH_WR;
        } else {
            fail_setup(st, FX_INTEGRITY);
        }
        break;
    }
    case ST_PATCH_WR:
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        g_patched_cnt = g_sub_idx + 1u;
        g_stage = ST_PATCH_CLN;
        break;
    case ST_PATCH_CLN:
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        g_stage = ST_PATCH_ISYNC;
        break;
    case ST_PATCH_ISYNC:
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        g_stage = ST_PATCH_VERIFY;
        break;
    case ST_PATCH_VERIFY:
        if (rp->result != FX_OK || (uint32_t)rp->value[0] != zf_l3_text_patches[g_sub_idx].new_w) {
            fail_setup(st, (rp->result != FX_OK) ? (uint32_t)rp->result : (uint32_t)FX_INTEGRITY);
            break;
        }
        if (++g_sub_idx < PATCH_COUNT) g_stage = ST_PATCH_XL_R;
        else { g_magic_dirty = 1u; g_stage = ST_PUB_MAGIC; }
        break;

    case ST_PUB_MAGIC:
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        g_stage = ST_PUB_CLN;
        break;
    case ST_PUB_CLN:
        if (rp->result != FX_OK) { g_magic_dirty = 1u; fail_setup(st, (uint32_t)rp->result); break; }
        g_stage = ST_PUB_VERIFY;
        break;
    case ST_PUB_VERIFY:
        if (rp->result != FX_OK || (uint32_t)rp->value[0] != ZF_L3_MAGIC) {
            g_magic_dirty = 1u;
            fail_setup(st, (rp->result != FX_OK) ? (uint32_t)rp->result : (uint32_t)FX_INTEGRITY);
            break;
        }
        g_armed = 1u;
        g_arm_pending = 0u;
        g_wait_idle = 0u;
        g_magic_dirty = 0u;
        g_cfg_dirty = 0u;
        g_poll_empty_cnt = 0u;
        g_diag_bg = 0u;
        g_stage = ST_DIAG_MAGIC;
        break;

    case ST_SYNC_MODE:
        if (rp->result != FX_OK) { g_failed = 1u; g_err_stage = st; g_err_res = (uint32_t)rp->result; g_stage = ST_REFRESH_STATUS; break; }
        g_stage = ST_SYNC_SPAN;
        break;
    case ST_SYNC_SPAN:
        if (rp->result != FX_OK) { g_failed = 1u; g_err_stage = st; g_err_res = (uint32_t)rp->result; g_stage = ST_REFRESH_STATUS; break; }
        g_stage = ST_SYNC_PROFILE;
        break;
    case ST_SYNC_PROFILE:
        if (rp->result != FX_OK) { g_failed = 1u; g_err_stage = st; g_err_res = (uint32_t)rp->result; g_stage = ST_REFRESH_STATUS; break; }
        g_stage = ST_SYNC_CADENCE;
        break;
    case ST_SYNC_CADENCE:
        if (rp->result != FX_OK) { g_failed = 1u; g_err_stage = st; g_err_res = (uint32_t)rp->result; g_stage = ST_REFRESH_STATUS; break; }
        g_stage = ST_SYNC_CLN;
        break;
    case ST_SYNC_CLN:
        if (rp->result != FX_OK) { g_failed = 1u; g_err_stage = st; g_err_res = (uint32_t)rp->result; g_stage = ST_REFRESH_STATUS; break; }
        g_cfg_dirty = 0u;
        g_diag_bg = 0u;
        g_stage = ST_DIAG_MAGIC;
        break;

    case ST_DISARM_CAVE_XL_R:
        if (!pa_from_reply(rp, ZF_L3_CAVE_VA, &g_cave_pa)) {
            restore_step_fail(st, (rp->result != FX_OK) ? (uint32_t)rp->result : (uint32_t)FX_BOUNDS, ST_DISARM_CAVE_XL_R);
            break;
        }
        g_stage = ST_DISARM_CAVE_XL_W;
        break;
    case ST_DISARM_CAVE_XL_W:
        if (!pa_from_reply(rp, g_cave_pa, 0)) {
            restore_step_fail(st, (rp->result != FX_OK) ? (uint32_t)rp->result : (uint32_t)FX_BOUNDS, ST_DISARM_CAVE_XL_R);
            break;
        }
        g_io_retries = 0u;
        g_cyc_wait = 0u;
        g_cyc_idle_ok = 0u;
        g_stage = ST_DISARM_STOP_REQ;
        break;
    case ST_DISARM_STOP_REQ:
        if (rp->result != FX_OK) { restore_step_fail(st, (uint32_t)rp->result, ST_DISARM_STOP_REQ); break; }
        g_stage = ST_DISARM_STOP_CLN;
        break;
    case ST_DISARM_STOP_CLN:
        if (rp->result != FX_OK) { restore_step_fail(st, (uint32_t)rp->result, ST_DISARM_STOP_REQ); break; }
        g_stage = ST_DISARM_CYC_WAIT;
        break;
    case ST_DISARM_CYC_WAIT:
        if (rp->result != FX_OK) { restore_step_fail(st, (uint32_t)rp->result, ST_DISARM_CYC_WAIT); break; }
        g_cyc_id_seen = (int32_t)(uint32_t)rp->value[0];
        g_stage = ST_DISARM_CYC_STATE;
        break;
    case ST_DISARM_CYC_STATE: {
        if (rp->result != FX_OK) { restore_step_fail(st, (uint32_t)rp->result, ST_DISARM_CYC_WAIT); break; }
        const uint64_t v = rp->value[0];
        const uint32_t cyc_state = (uint32_t)(v & 0xffffffffu);
        const uint32_t cyc_gen   = (uint32_t)(v >> 32);
        /* Explicit EL1 retirement failure: fail hard immediately without clearing magic or unpatching */
        if (cyc_state == 3u) {
            fail_restore_hard(st, FX_INTEGRITY);
            break;
        }
        /* Require stable double-read of (cycid == 0 && cyc_state == IDLE && unchanged cyc_gen) */
        if (g_cyc_id_seen == 0 && cyc_state == 0u) {
            if (g_cyc_idle_ok && cyc_gen == g_cyc_idle_gen) {
                g_io_retries = 0u;
                g_cyc_idle_ok = 0u;
                g_stage = ST_DISARM_MAGIC;
            } else {
                g_cyc_idle_ok = 1u;
                g_cyc_idle_gen = cyc_gen;
                g_stage = ST_DISARM_CYC_WAIT;
            }
        } else {
            g_cyc_idle_ok = 0u;
            if (++g_cyc_wait >= MAX_CYC_WAIT_POLLS) {
                fail_restore_hard(ST_DISARM_CYC_WAIT, FX_BUSY);
            } else {
                g_stage = ST_DISARM_CYC_WAIT;
            }
        }
        break;
    }
    case ST_DISARM_MAGIC:
        if (rp->result != FX_OK) { restore_step_fail(st, (uint32_t)rp->result, ST_DISARM_MAGIC); break; }
        g_stage = ST_DISARM_MAGIC_CLN;
        break;
    case ST_DISARM_MAGIC_CLN:
        if (rp->result != FX_OK) { restore_step_fail(st, (uint32_t)rp->result, ST_DISARM_MAGIC); break; }
        g_stage = ST_DISARM_MAGIC_RD;
        break;
    case ST_DISARM_MAGIC_RD:
        if (rp->result != FX_OK || (uint32_t)rp->value[0] != 0u) {
            restore_step_fail(st, (rp->result != FX_OK) ? (uint32_t)rp->result : (uint32_t)FX_INTEGRITY, ST_DISARM_MAGIC);
            break;
        }
        g_magic_dirty = 0u;
        g_io_retries = 0u;
        g_idle_pass = 0u;
        g_idle_wait_polls = 0u;
        if (g_patched_cnt == 0u) finish_verified_disarm();
        else g_stage = ST_DISARM_IDLE_MW; /* Unified bounded quiescence across Off, STOP & rollback */
        break;

    case ST_DISARM_IDLE_MW:
        if (rp->result != FX_OK) { restore_step_fail(st, (uint32_t)rp->result, ST_DISARM_IDLE_MW); break; }
        if ((uint32_t)rp->value[0] == 0u) {
            g_stage = ST_DISARM_IDLE_MO;
        } else {
            g_idle_pass = 0u;
            if (++g_idle_wait_polls >= MAX_IDLE_WAIT_POLLS) fail_restore_hard(st, FX_BUSY);
        }
        break;
    case ST_DISARM_IDLE_MO:
        if (rp->result != FX_OK) { restore_step_fail(st, (uint32_t)rp->result, ST_DISARM_IDLE_MW); break; }
        if ((uint32_t)rp->value[0] == 0u) {
            g_stage = ST_DISARM_IDLE_MTS;
        } else {
            g_idle_pass = 0u;
            if (++g_idle_wait_polls >= MAX_IDLE_WAIT_POLLS) fail_restore_hard(st, FX_BUSY);
            else g_stage = ST_DISARM_IDLE_MW;
        }
        break;
    case ST_DISARM_IDLE_MTS:
        if (rp->result != FX_OK) { restore_step_fail(st, (uint32_t)rp->result, ST_DISARM_IDLE_MW); break; }
        if ((uint32_t)rp->value[0] == 0u) {
            g_stage = ST_DISARM_IDLE_CW;
        } else {
            g_idle_pass = 0u;
            if (++g_idle_wait_polls >= MAX_IDLE_WAIT_POLLS) fail_restore_hard(st, FX_BUSY);
            else g_stage = ST_DISARM_IDLE_MW;
        }
        break;
    case ST_DISARM_IDLE_CW:
        if (rp->result != FX_OK) { restore_step_fail(st, (uint32_t)rp->result, ST_DISARM_IDLE_MW); break; }
        if ((uint32_t)rp->value[0] == 0u) {
            if (++g_idle_pass < REQUIRED_IDLE_PASSES) {
                g_stage = ST_DISARM_IDLE_MW;
            } else {
                g_io_retries = 0u;
                g_idle_wait_polls = 0u;
                if (g_patched_cnt == 0u) finish_verified_disarm();
                else { g_sub_idx = g_patched_cnt - 1u; g_stage = ST_UNPATCH_WR; }
            }
        } else {
            g_idle_pass = 0u;
            if (++g_idle_wait_polls >= MAX_IDLE_WAIT_POLLS) fail_restore_hard(st, FX_BUSY);
            else g_stage = ST_DISARM_IDLE_MW;
        }
        break;

    case ST_UNPATCH_WR:
        if (rp->result != FX_OK) { restore_step_fail(st, (uint32_t)rp->result, ST_UNPATCH_WR); break; }
        g_stage = ST_UNPATCH_CLN;
        break;
    case ST_UNPATCH_CLN:
        if (rp->result != FX_OK) { restore_step_fail(st, (uint32_t)rp->result, ST_UNPATCH_WR); break; }
        g_stage = ST_UNPATCH_ISYNC;
        break;
    case ST_UNPATCH_ISYNC:
        if (rp->result != FX_OK) { restore_step_fail(st, (uint32_t)rp->result, ST_UNPATCH_WR); break; }
        g_stage = ST_UNPATCH_RD;
        break;
    case ST_UNPATCH_RD:
        if (rp->result != FX_OK || (uint32_t)rp->value[0] != zf_l3_text_patches[g_sub_idx].orig_w) {
            restore_step_fail(st, (rp->result != FX_OK) ? (uint32_t)rp->result : (uint32_t)FX_INTEGRITY, ST_UNPATCH_WR);
            break;
        }
        g_io_retries = 0u;
        if (g_sub_idx > 0u) { g_patched_cnt = g_sub_idx; g_sub_idx--; g_stage = ST_UNPATCH_WR; }
        else { g_patched_cnt = 0u; finish_verified_disarm(); }
        break;

    case ST_SEL_SAVE:
        if (!zf_sel_reply(&g_sel, rp)) {
            g_sel_dirty = 0u;
            if (g_stop_req) {
                start_disarm_sequence();
            } else if (g_mode == 0u && (g_armed || g_patched_cnt > 0u || g_magic_dirty)) {
                start_disarm_sequence();
            } else if (g_mode != 0u && !g_armed && !g_failed) {
                g_cfg_dirty = 0u;
                g_arm_pending = 1u;
                g_wait_idle = 0u;
                g_idle_pass = 0u;
                g_idle_wait_polls = 0u;
                g_stage = ST_IDLE_MOVIE;
            } else if (g_armed && !g_failed && g_cfg_dirty) {
                g_stage = ST_SYNC_MODE;
            } else {
                g_cfg_dirty = 0u;
                g_stage = ST_REFRESH_STATUS;
            }
        }
        break;
    case ST_SEL_MAINT:
        if (!zf_sel_reply(&g_sel, rp)) {
            g_stage = ST_REFRESH_STATUS;
        }
        break;

    case ST_DIAG_MAGIC:
        if (rp->result != FX_OK) {
            g_stage = g_diag_bg ? ST_POLL : ST_REFRESH_STATUS;
            break;
        }
        if ((uint32_t)rp->value[0] != ZF_L3_MAGIC) {
            g_diag_flags = 0u;
            g_diag_fault = 0u;
            g_diag_lc = 0u;
            g_diag_ticks = 0u;
            g_diag_seq = 0u;
            g_diag_det = 0u;
            g_diag_cyc_push = 0u;
            fail_setup(st, FX_INTEGRITY);
            break;
        }
        g_stage = ST_DIAG_FLAGS_FAULT;
        break;
    case ST_DIAG_FLAGS_FAULT:
        if (rp->result == FX_OK) {
            const uint64_t v = rp->value[0];
            g_diag_flags = (uint32_t)(v & 0xffffffffu);
            g_diag_fault = (uint32_t)(v >> 32);
        }
        g_stage = ST_DIAG_LC_TICK;
        break;
    case ST_DIAG_LC_TICK:
        if (rp->result == FX_OK) {
            const uint64_t v = rp->value[0];
            g_diag_lc    = (uint32_t)(v & 0xffffffffu);
            g_diag_ticks = (uint32_t)(v >> 32);
        }
        g_stage = ST_DIAG_SEQ;
        break;
    case ST_DIAG_SEQ:
        if (rp->result == FX_OK) g_diag_seq = (uint32_t)rp->value[0];
        g_stage = ST_DIAG_CAL;
        break;
    case ST_DIAG_CAL:
        if (rp->result == FX_OK) {
            const uint32_t v = (uint32_t)rp->value[0];
            g_diag_slope = (int16_t)(v & 0xffffu);
            g_diag_bias  = (uint16_t)(v >> 16);
        }
        g_stage = ST_DIAG_SHAD_GAP;
        break;
    case ST_DIAG_SHAD_GAP:
        if (rp->result == FX_OK) {
            const uint32_t v = (uint32_t)rp->value[0];
            g_diag_gap = (uint16_t)(v >> 16);
        }
        g_stage = ST_DIAG_DET_FLAGS;
        break;
    case ST_DIAG_DET_FLAGS:
        if (rp->result == FX_OK) {
            g_diag_det = (uint32_t)(rp->value[0] & 0xffffffffu);
        }
        g_stage = ST_DIAG_CYC_STATS;
        break;
    case ST_DIAG_CYC_STATS:
        if (rp->result == FX_OK) {
            g_diag_cyc_push = (uint32_t)(rp->value[0] >> 32);
        }
        if (g_diag_bg) {
            char cur_txt[FX_UI_TEXT];
            fill_status_text(cur_txt, (uint32_t)sizeof(cur_txt));
            g_stage = str_equal(cur_txt, g_last_status) ? ST_POLL : ST_REFRESH_STATUS;
        } else {
            g_stage = ST_REFRESH_STATUS;
        }
        break;

    case ST_REFRESH_STATUS:
        g_diag_bg = 0u;
        if (g_stop_req) {
            start_disarm_sequence();
        } else {
            g_stage = ST_POLL;
        }
        break;

    case ST_POLL:
        if (g_stop_req) {
            start_disarm_sequence();
            break;
        }
        if (rp->result == FX_OK && rp->bytes >= (uint32_t)sizeof(FxUiEvent)) {
            FxUiEvent ev;
            for (uint32_t i = 0u; i < (uint32_t)sizeof(ev); ++i) ((uint8_t *)&ev)[i] = rp->data[i];
            g_poll_empty_cnt = 0u;
            (void)apply_ui_event(&ev);
        } else if (zf_sel_maint_pending(&g_sel)) {
            zf_sel_begin_maint(&g_sel);
            g_stage = ST_SEL_MAINT;
        } else {
            g_poll_empty_cnt++;
            if (g_arm_pending && g_mode != 0u && !g_armed && !g_failed &&
                g_poll_empty_cnt >= ARM_RETRY_POLLS) {
                g_poll_empty_cnt = 0u;
                g_idle_pass = 0u;
                g_idle_wait_polls = 0u;
                g_stage = ST_IDLE_MOVIE;
            } else if (!g_user_touched && !g_armed && !g_failed && g_mode == 0u &&
                       g_sel_retry_left > 0u && g_poll_empty_cnt >= SEL_RETRY_POLLS) {
                g_poll_empty_cnt = 0u;
                g_sel_retry_left--;
                zf_sel_begin_load(&g_sel, "zlvr");
                g_stage = ST_SEL_RETRY_LOAD;
            } else if (g_armed && !g_failed && g_cave_pa != 0u &&
                       g_poll_empty_cnt >= DIAG_POLL_PERIOD) {
                g_poll_empty_cnt = 0u;
                g_diag_bg = 1u;
                g_stage = ST_DIAG_MAGIC;
            }
        }
        break;

    default:
        break;
    }
}

static FxResult submit_stage(const FxServiceModule *api) {
    switch (g_stage) {
    case ST_OPEN_TRANS: return fx_sdk_open(&g_client, api, "core.translation", 1u);
    case ST_OPEN_MACH:  return fx_sdk_open(&g_client, api, "core.machine", 1u);
    case ST_SEL_LOAD:
    case ST_SEL_SAVE:
    case ST_SEL_MAINT:
    case ST_SEL_RETRY_LOAD: return zf_sel_submit(&g_sel, &g_client, api);
    case ST_UI_QUERY:   return fx_sdk_ui_query(&g_client, api, 0u);
    case ST_UI_PAGE:
    case ST_UI_MODE:
    case ST_UI_SPAN:
    case ST_UI_PROFILE:
    case ST_UI_CADENCE:
    case ST_UI_STATUS:
    case ST_REFRESH_STATUS: return submit_ui(api, g_stage);
    case ST_SETTLE:
    case ST_POLL: return fx_sdk_events(&g_client, api);
    case ST_IDLE_MOVIE:
    case ST_DISARM_IDLE_MW:  return submit_mach_read(api, ZF_FW_MOVIE_WORK, 4u);
    case ST_IDLE_OUTSTANDING:
    case ST_DISARM_IDLE_MO:  return submit_mach_read(api, ZF_FW_MOVIE_OUTSTANDING, 4u);
    case ST_IDLE_MTS:
    case ST_DISARM_IDLE_MTS: return submit_mach_read(api, ZF_FW_MOVIE_TASK_STATE, 4u);
    case ST_IDLE_CAPTURE:
    case ST_DISARM_IDLE_CW:  return submit_mach_read(api, ZF_FW_CAPTURE_WORK, 4u);
    case ST_CAVE_XL_R:       return submit_xl_read(api, ZF_L3_CAVE_VA + (uint64_t)g_sub_idx * 0x1000u);
    case ST_CAVE_XL_W:       return submit_xl_write(api, g_cave_pages[g_sub_idx]);
    case ST_DISARM_CAVE_XL_R:return submit_xl_read(api, ZF_L3_CAVE_VA);
    case ST_DISARM_CAVE_XL_W:return submit_xl_write(api, g_cave_pa);
    case ST_PUB_VERIFY:
    case ST_DISARM_MAGIC_RD: return submit_mach_read(api, ZF_L3_CAVE_VA + ZF_L3_OFF_MAGIC, 4u);
    case ST_DECL_CAVE: {
        FxBindingInfo b;
        uint8_t *z = (uint8_t *)&b;
        for (uint32_t i = 0u; i < (uint32_t)sizeof(b); ++i) z[i] = 0u;
        b.kind = FX_BIND_TABLE;
        b.abi = FX_CALL_BYTES;
        b.version = 1u;
        b.flags = FX_BIND_READ | FX_BIND_WRITE;
        b.capabilities = FX_SDK_NATIVE;
        b.bytes = ZF_L3_CAVE_BYTES;
        b.address = g_cave_pa;
        copy_str(b.name, (uint32_t)sizeof(b.name), "zf.c301.l3r6.c4");
        return fx_sdk_declare(&g_client, api, &b);
    }
    case ST_OPEN_CAVE: return fx_sdk_open(&g_client, api, "zf.c301.l3r6.c4", 1u);
    case ST_CHECK_CAVE_CLAIM: return submit_mach_read(api, ZF_L3_CAVE_VA, 4u);
    case ST_UPLOAD_CAVE: {
        uint32_t step = ZF_L3_PAYLOAD_BYTES - g_upload_off;
        if (step > UPLOAD_CHUNK_BYTES) step = UPLOAD_CHUNK_BYTES;
        return fx_sdk_platform(&g_client, api, FX_BIND_STORE, g_cave_h, g_upload_off, step,
                               zf_l3_cave_payload + g_upload_off, step);
    }
    case ST_HDR_RWPA:    return submit_mach_write(api, g_cave_pa + ZF_L3_OFF_RW_PA, g_cave_pa, 8u);
    case ST_HDR_MODE:
    case ST_SYNC_MODE:   return submit_mach_write(api, g_cave_pa + ZF_L3_OFF_MODE, g_mode, 4u);
    case ST_HDR_SPAN:
    case ST_SYNC_SPAN:   return submit_mach_write(api, g_cave_pa + ZF_L3_OFF_SPAN, SPAN_VALUES[g_span_idx], 4u);
    case ST_HDR_PROFILE:
    case ST_SYNC_PROFILE:return submit_mach_write(api, g_cave_pa + ZF_L3_OFF_PROFILE, g_profile, 4u);
    case ST_HDR_CADENCE:
    case ST_SYNC_CADENCE:return submit_mach_write(api, g_cave_pa + ZF_L3_OFF_CADENCE_STOP,
                                                  CADENCE_VALUES[g_cadence_idx], 4u);
    case ST_DISARM_STOP_REQ:return submit_mach_write(api, g_cave_pa + ZF_L3_OFF_CADENCE_STOP,
                                                     (1u << 16), 4u);
    case ST_DISARM_CYC_WAIT:return submit_mach_read(api, g_cave_pa + ZF_L3_OFF_CYCID, 4u);
    case ST_DISARM_CYC_STATE:return submit_mach_read(api, g_cave_pa + ZF_L3_OFF_CYC_STATE_GEN, 8u);
    case ST_CAVE_CLN:    return submit_mach_clean(api, g_cave_pa, ZF_L3_PAYLOAD_BYTES);
    case ST_CAVE_ISYNC:  return submit_mach_isync(api, ZF_L3_CAVE_VA, ZF_L3_PAYLOAD_BYTES);
    case ST_PRE_XL_R:
    case ST_PATCH_XL_R:  return submit_xl_read(api, zf_l3_text_patches[g_sub_idx].va);
    case ST_PRE_XL_W:
    case ST_PATCH_XL_W:  return submit_xl_write(api, g_patch_pas[g_sub_idx]);
    case ST_PRE_RD:
    case ST_PATCH_RD:
    case ST_PATCH_VERIFY:
    case ST_UNPATCH_RD:  return submit_mach_read(api, zf_l3_text_patches[g_sub_idx].va, 4u);
    case ST_PRE_EXT_RD:  return submit_mach_read(api, zf_l3_extra_preimages[g_sub_idx].va, 4u);
    case ST_PATCH_WR:    return submit_mach_write(api, g_patch_pas[g_sub_idx], zf_l3_text_patches[g_sub_idx].new_w, 4u);
    case ST_PATCH_CLN:
    case ST_UNPATCH_CLN: return submit_mach_clean(api, g_patch_pas[g_sub_idx], 4u);
    case ST_PATCH_ISYNC:
    case ST_UNPATCH_ISYNC:return submit_mach_isync(api, zf_l3_text_patches[g_sub_idx].va, 4u);
    case ST_PUB_MAGIC:   return submit_mach_write(api, g_cave_pa + ZF_L3_OFF_MAGIC, ZF_L3_MAGIC, 4u);
    case ST_DISARM_MAGIC:return submit_mach_write(api, g_cave_pa + ZF_L3_OFF_MAGIC, 0u, 4u);
    case ST_PUB_CLN:
    case ST_SYNC_CLN:
    case ST_DISARM_STOP_CLN:
    case ST_DISARM_MAGIC_CLN: return submit_mach_clean(api, g_cave_pa, ZF_L3_HDR_BYTES);
    case ST_UNPATCH_WR:  return submit_mach_write(api, g_patch_pas[g_sub_idx], zf_l3_text_patches[g_sub_idx].orig_w, 4u);
    case ST_DIAG_MAGIC:       return g_cave_pa ? submit_mach_read(api, g_cave_pa + ZF_L3_OFF_MAGIC, 4u) : FX_STATE;
    case ST_DIAG_FLAGS_FAULT: return g_cave_pa ? submit_mach_read(api, g_cave_pa + ZF_L3_OFF_FLAGS_FAULT, 8u) : FX_STATE;
    case ST_DIAG_LC_TICK:     return g_cave_pa ? submit_mach_read(api, g_cave_pa + ZF_L3_OFF_LC_TICK, 8u) : FX_STATE;
    case ST_DIAG_SEQ:         return g_cave_pa ? submit_mach_read(api, g_cave_pa + ZF_L3_OFF_SEQ_EPOCH, 4u) : FX_STATE;
    case ST_DIAG_CAL:         return g_cave_pa ? submit_mach_read(api, g_cave_pa + ZF_L3_OFF_CAL_SLOPE_BIAS, 4u) : FX_STATE;
    case ST_DIAG_SHAD_GAP:    return g_cave_pa ? submit_mach_read(api, g_cave_pa + ZF_L3_OFF_SHAD_GAP_DV, 4u) : FX_STATE;
    case ST_DIAG_DET_FLAGS:   return g_cave_pa ? submit_mach_read(api, g_cave_pa + ZF_L3_OFF_DET_FLAGS, 8u) : FX_STATE;
    case ST_DIAG_CYC_STATS:   return g_cave_pa ? submit_mach_read(api, g_cave_pa + ZF_L3_OFF_CYC_STATS, 8u) : FX_STATE;
    default: return FX_OK;
    }
}

static void handle_transport_error(uint32_t st, FxResult err) {
    if (is_disarm_stage(st) && st != ST_DONE && st != ST_RESTORE_FAILED) {
        restore_step_fail(st, (uint32_t)err, st);
    } else if (st == ST_SEL_LOAD) {
        g_sel.op = ZF_SEL_OP_IDLE;
        g_sel_retry_left = SEL_RETRY_LIMIT;
        g_stage = ST_UI_QUERY;
    } else if (st == ST_SEL_RETRY_LOAD || st == ST_SEL_SAVE || st == ST_SEL_MAINT) {
        g_sel.op = ZF_SEL_OP_IDLE;
        g_sel_dirty = 0u;
        g_stage = ST_POLL;
    } else if (st == ST_REFRESH_STATUS || (st >= ST_DIAG_MAGIC && st <= ST_DIAG_CYC_STATS)) {
        g_diag_bg = 0u;
        g_stage = ST_POLL;
    } else if (st == ST_UI_QUERY || (st >= ST_UI_PAGE && st <= ST_UI_STATUS)) {
        if (++g_submit_errs > MAX_RESTORE_RETRIES) {
            g_submit_errs = 0u;
            g_failed = 1u;
            g_err_stage = st;
            g_err_res = (uint32_t)err;
            g_stage = g_stop_req ? ST_DONE : ST_POLL;
        }
    } else if (st == ST_POLL || st == ST_SETTLE) {
        /* Transient poll submit error: stay in POLL/SETTLE cleanly without corrupting state */
    } else {
        fail_setup(st, (uint32_t)err);
    }
}

int fenestra_module_entry(const FxModuleServices *base) {
    if (!base || base->bytes != sizeof(FxServiceModule)) return 1;
    const FxServiceModule *api = (const FxServiceModule *)base;
    if (api->service_abi != FX_SERVICE_ABI) return 2;
    const uint32_t req = FX_SDK_MENU | FX_SDK_BINDING | FX_SDK_NATIVE;
    if ((api->capabilities & req) != req) return 0;

    if (api->event == FX_EVENT_STOP) {
        if (!g_stop_req) {
            g_stop_req = 1u;
            if (!g_client.pending) start_disarm_sequence();
        } else if (g_stage == ST_RESTORE_FAILED && !g_client.pending) {
            start_disarm_sequence();
        }
    }

    if (g_client.pending) {
        FxServiceReply rp;
        const FxResult tr = fx_sdk_take(&g_client, api, &rp);
        if (tr == FX_BUSY) return 0;
        if (tr == FX_OK) {
            g_submit_errs = 0u;
            handle_reply(&rp);
        } else {
            g_client.pending = 0u;
            handle_transport_error(g_stage, tr);
        }
    }

    if (g_stop_req && !g_client.pending && !is_disarm_stage(g_stage)) {
        start_disarm_sequence();
    }

    if (g_stage == ST_INIT) g_stage = ST_OPEN_TRANS;

    if (g_stage == ST_POLL && !g_stop_req && (g_sel_dirty || g_cfg_dirty)) {
        if (g_sel_dirty) {
            begin_current_sel_save();
            g_stage = ST_SEL_SAVE;
        } else if (g_mode == 0u && (g_armed || g_patched_cnt > 0u || g_magic_dirty)) {
            start_disarm_sequence();
        } else if (g_mode != 0u && !g_armed && !g_failed) {
            g_cfg_dirty = 0u;
            g_arm_pending = 1u;
            g_wait_idle = 0u;
            g_idle_pass = 0u;
            g_idle_wait_polls = 0u;
            g_stage = ST_IDLE_MOVIE;
        } else if (g_armed && !g_failed) {
            g_stage = ST_SYNC_MODE;
        } else {
            g_cfg_dirty = 0u;
            g_stage = ST_REFRESH_STATUS;
        }
    }

    if ((g_stage == ST_DISARM_STOP_REQ || g_stage == ST_DISARM_MAGIC) && g_cave_pa == 0u) {
        if (g_trans_h != 0u) g_stage = ST_DISARM_CAVE_XL_R;
        else restore_step_fail(g_stage, FX_STATE, g_stage);
    }

    if (g_stage == ST_DONE || g_stage == ST_RESTORE_FAILED) {
        return 0;
    }

    if (!g_client.pending) {
        const FxResult sr = submit_stage(api);
        if (sr == FX_OK) {
            g_submit_errs = 0u;
        } else if (sr != FX_BUSY && !g_client.pending) {
            handle_transport_error(g_stage, sr);
        }
    }
    return 0;
}
