/* zf_lumix_vr.c - Standalone Non-VR Lens Movie Sport Mechanical Stabilization Module
 * for Nikon Zf (C 3.01, Fenestra target zf-c301).
 *
 *   - 100% self-contained Fenestra module owning DRAM RX cave 0x412D0000..0x412D3FFF (16 KiB).
 *   - Hooks ONLY 4 single-instruction sites in BVRSVC (0x40E81D40, 0x40E8464C, 0x40E85920, 0x40E85220).
 *   - Strictly Non-VR lenses in Movie Sport ONLY: Photo mode, Video Normal/Off, and optical-VR lenses
 *     stay 100% stock.
 *   - Verified atomic arming & readback-verified unpatching: publishes ZLVR magic LAST after all 4
 *     hooks verify, clears & verifies magic == 0 FIRST on rollback/disarm, checks every service reply,
 *     verifies every restored .text word by readback before releasing ownership, and clears V1's outer
 *     command dedup flags (0x0A03CA0E24 / 0x0A03CA0E34) so BVR9 resynchronizes on the next refresh.
 *   - Persistence: /FENESTRA/zlvr.sel (via zf_sel.h, ZF_SEL_ONE_FILE) with strict full-token validation.
 *   - Register & UI hygiene: zero FP/SIMD/x18 instructions in both EL0 and EL1; CJK-font-safe UI strings.
 */
#define ZF_SEL_ONE_FILE 1
#include "fenestra_sdk.h"
#include "fenestra_machine.h"
#include "fenestra_translation.h"
#include "fenestra_resources.h"
#include "zf_sel.h"
#include "zf_lvr_payload.h"

#define ZF_UI_STR(s)            (s)
#define PROFILE_COUNT           4u
#define BACKEND_COUNT           3u
#define UPLOAD_CHUNK_BYTES      512u
#define SETTLE_POLLS            10u
#define REQUIRED_IDLE_PASSES    2u
#define MAX_RESTORE_RETRIES     3u
#define PATCH_COUNT             (uint32_t)(sizeof(zf_lvr_text_patches) / sizeof(zf_lvr_text_patches[0]))

#define ZF_DRAM_MIN             UINT64_C(0x0a00000000)
#define ZF_DRAM_MAX             UINT64_C(0x0a40000000)
#define ZF_PAR_PA_MASK          UINT64_C(0x0000fffffffff000)
#define ZF_DATA_RO_GUARD_LO     UINT64_C(0x0a02bc6000)
#define ZF_DATA_RO_GUARD_HI     UINT64_C(0x0a02bc9000)

#define ZF_FW_MOVIE_WORK        UINT64_C(0x0a03308bf0)
#define ZF_FW_MOVIE_OUTSTANDING UINT64_C(0x0a03308ce0)
#define ZF_FW_MOVIE_TASK_STATE  UINT64_C(0x0a03309990)
#define ZF_FW_CAPTURE_WORK      UINT64_C(0x0a0474d52c)

#define ZF_V1_DEDUP_A_VA        UINT64_C(0x0a03ca0e24)
#define ZF_V1_DEDUP_B_OFF       UINT64_C(0x10)

enum {
    UI_PAGE_ID    = 1u,
    UI_PROFILE_ID = 2u,
    UI_BACKEND_ID = 3u,
    UI_TAPER_ID   = 4u,
    UI_STATUS_ID  = 5u
};

enum {
    ST_INIT = 0u,
    ST_OPEN_TRANS,
    ST_OPEN_MACH,
    ST_SEL_LOAD,
    ST_UI_QUERY,
    ST_UI_PAGE,
    ST_UI_PROFILE,
    ST_UI_BACKEND,
    ST_UI_TAPER,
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
    ST_DECL_CAVE,
    ST_OPEN_CAVE,
    ST_UPLOAD_CAVE,
    ST_HDR_RWPA,
    ST_HDR_PROFILE,
    ST_HDR_BACKEND,
    ST_HDR_FLAGS,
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
    /* Live config sync while armed */
    ST_SYNC_PROFILE,
    ST_SYNC_BACKEND,
    ST_SYNC_FLAGS,
    ST_SYNC_CLN,
    /* Optional best-effort V1 outer dedup cache invalidation (0x0A03CA0E24 / 0x0A03CA0E34) */
    ST_DEDUP_XL_R,
    ST_DEDUP_XL_W,
    ST_DEDUP_CLR_A,
    ST_DEDUP_CLR_B,
    ST_DEDUP_CLN,
    /* Unified verified disarm & rollback pipeline (clears & verifies magic==0 first, then readback-verifies all orig_w) */
    ST_DISARM_CAVE_XL_R,
    ST_DISARM_CAVE_XL_W,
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
    /* Persistence, telemetry & poll */
    ST_SEL_SAVE,
    ST_SEL_MAINT,
    ST_DIAG_READ,
    ST_DIAG_CMD_READ,
    ST_REFRESH_PROFILE,
    ST_REFRESH_BACKEND,
    ST_REFRESH_TAPER,
    ST_REFRESH_STATUS,
    ST_POLL,
    ST_POLL_IDLE_MW,
    ST_POLL_IDLE_MO,
    ST_POLL_IDLE_MTS,
    ST_POLL_IDLE_CW,
    ST_DONE
};

static const char PROFILE_LABELS[PROFILE_COUNT][28] = {
    ZF_UI_STR("Off (Stock Sport)"),
    ZF_UI_STR("Video Normal (BIS Mov)"),
    ZF_UI_STR("Active I.S. (Walk)"),
    ZF_UI_STR("Boost I.S. (Hold Env)")
};

static const char BACKEND_LABELS[BACKEND_COUNT][28] = {
    ZF_UI_STR("Normal 0.60Hz + 42Hz Env"),
    ZF_UI_STR("Active 1.01Hz + 42Hz Env"),
    ZF_UI_STR("Direct 0x0F + 42Hz Env")
};

static const char TAPER_LABELS[2][8] = {
    ZF_UI_STR("Off"),
    ZF_UI_STR("On")
};

static FxSdkClient g_client;
static uint32_t    g_stage = ST_INIT;
static uint64_t    g_trans_h;
static uint64_t    g_mach_h;
static uint64_t    g_cave_h;
static uint32_t    g_ui_caps;
static uint32_t    g_ui_ready;

static uint32_t    g_profile   = 1u; /* Default: Video Normal (BIS Mov) */
static uint32_t    g_backend   = 2u; /* Default: Direct 0x0F + 42Hz Env (focal-adaptive 0.60..0.27 Hz) */
static uint32_t    g_taper_fp  = 1u; /* Default: Taper Focus-Point VR during pans */
static uint32_t    g_cave_up;
static uint32_t    g_armed;
static uint32_t    g_ever_armed;
static uint32_t    g_magic_dirty;
static uint32_t    g_in_rollback;
static uint32_t    g_failed;
static uint32_t    g_err_stage;
static uint32_t    g_err_res;
static uint32_t    g_io_retries;
static uint32_t    g_idle_pass;
static uint32_t    g_cfg_dirty;
static uint32_t    g_sel_dirty;
static uint32_t    g_stop_req;
static uint32_t    g_settle_cnt;
static uint32_t    g_last_diag;
static uint32_t    g_last_cmd;

static uint32_t    g_sub_idx;
static uint32_t    g_upload_off;
static uint64_t    g_cave_pa;
static uint64_t    g_cave_pages[ZF_LVR_CAVE_PAGES];

static uint32_t    g_patched_cnt;
static uint64_t    g_patch_pas[PATCH_COUNT];
static uint32_t    g_poll_next_stage;
static uint64_t    g_dedup_pa;
static uint32_t    g_dedup_next_stage;

static ZfSel       g_sel;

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
    while (src && src[i] != '\0' && i + 1u < cap) {
        dst[i] = src[i];
        ++i;
    }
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

/* Strict full-token .sel parser:
 * Requires exact "zf-lumix-vr " header prefix, full multi-digit decimal parsing,
 * explicit token delimiters, no unknown keys, and all parsed fields within bounds.
 * Rejects malformed inputs (such as "p=30 b=27") atomically without mutating globals.
 */
#if defined(__GNUC__)
#define ZF_NOINLINE __attribute__((noinline))
#else
#define ZF_NOINLINE
#endif

static ZF_NOINLINE int parse_sel_bytes(const uint8_t *b, uint32_t n) {
    static const char k_hdr[] = "zf-lumix-vr ";
    const uint32_t hdr_len = (uint32_t)(sizeof(k_hdr) - 1u);
    if (!b || n <= hdr_len) return 0;
    for (uint32_t k = 0u; k < hdr_len; ++k) {
        if (b[k] != (uint8_t)k_hdr[k]) return 0;
    }

    uint32_t p = 0u, m = 0u, f = g_taper_fp;
    uint32_t seen_p = 0u, seen_b = 0u;
    uint32_t i = hdr_len;

    while (i < n) {
        const uint8_t ch = b[i];
        if (ch == ' ' || ch == '\t') {
            ++i;
            continue;
        }
        if (ch == '\n' || ch == '\r' || ch == '\0') {
            break;
        }
        if (i + 2u >= n || b[i + 1u] != '=') return 0;
        const uint8_t key = ch;
        if (key != 'p' && key != 'b' && key != 'f') return 0;
        i += 2u;

        if (b[i] < '0' || b[i] > '9') return 0;
        uint32_t val = 0u;
        uint32_t digits = 0u;
        while (i < n && b[i] >= '0' && b[i] <= '9') {
            if (++digits > 4u) return 0;
            val = val * 10u + (uint32_t)(b[i] - '0');
            ++i;
        }
        if (i < n && b[i] != ' ' && b[i] != '\t' && b[i] != '\n' && b[i] != '\r' && b[i] != '\0') {
            return 0;
        }

        if (key == 'p') {
            if (seen_p || val >= PROFILE_COUNT) return 0;
            p = val;
            seen_p = 1u;
        } else if (key == 'b') {
            if (seen_b || val >= BACKEND_COUNT) return 0;
            m = val;
            seen_b = 1u;
        } else {
            if (val > 1u) return 0;
            f = val;
        }
    }

    if (!seen_p || !seen_b) return 0;
    g_profile  = p;
    g_backend  = m;
    g_taper_fp = f;
    return 1;
}

static void fill_status_text(char *dst, uint32_t cap) {
    if (g_failed) {
        if (g_patched_cnt > 0u || g_armed) {
            copy_str(dst, cap, ZF_UI_STR("Restore err p"));
            append_u32(dst, cap, g_patched_cnt);
            append_str(dst, cap, ZF_UI_STR(" s"));
            append_u32(dst, cap, g_err_stage);
        } else {
            copy_str(dst, cap, ZF_UI_STR("Err s"));
            append_u32(dst, cap, g_err_stage);
            append_str(dst, cap, ZF_UI_STR(" r"));
            append_u32(dst, cap, g_err_res);
        }
    } else if (g_profile == 0u && !g_armed && g_patched_cnt == 0u) {
        copy_str(dst, cap, g_ever_armed
                               ? ZF_UI_STR("Off (Hooks restored, re-LV)")
                               : ZF_UI_STR("Off (Stock Sport)"));
    } else if (!g_armed) {
        copy_str(dst, cap, (g_stage >= ST_IDLE_MOVIE && g_stage <= ST_IDLE_CAPTURE)
                               ? ZF_UI_STR("Waiting for idle")
                               : ZF_UI_STR("Initializing..."));
    } else if ((g_last_diag & (1u << 31)) != 0u) {
        const uint32_t gain_pct = (g_last_diag >> 8) & 0xffu;
        const uint32_t req_m    = (g_last_diag >> 16) & 0xffu;
        const uint32_t pan_on   = (g_last_diag >> 30) & 1u;
        copy_str(dst, cap, pan_on ? ZF_UI_STR("Pan G") : ZF_UI_STR("Act G"));
        append_u32(dst, cap, gain_pct);
        append_str(dst, cap, ZF_UI_STR("% R"));
        append_u32(dst, cap, req_m);
        if ((g_last_cmd & (1u << 31)) != 0u) {
            const uint32_t tx4 = (g_last_cmd >> 8) & 0x0fu;
            const uint32_t tx5 = g_last_cmd & 0xffu;
            append_str(dst, cap, ZF_UI_STR(" C"));
            append_u32(dst, cap, (tx4 == 0x0fu) ? tx5 : tx4);
        }
    } else {
        copy_str(dst, cap, ZF_UI_STR("Armed (Movie Sport Non-VR)"));
    }
    if (g_sel.save_state == ZF_SEL_SAVED) {
        append_str(dst, cap, ZF_UI_STR(" (saved)"));
    } else if (g_sel.save_state == ZF_SEL_SAVE_ERR) {
        append_str(dst, cap, ZF_UI_STR(" (save err)"));
    }
}

static ZF_NOINLINE void begin_current_sel_save(void) {
    static char s_save_buf[ZF_SEL_TEXT_CAP];
    uint32_t vals[3];
    vals[0] = g_profile;
    vals[1] = g_backend;
    vals[2] = g_taper_fp;
    uint32_t pos = 0u;
    copy_str(s_save_buf, (uint32_t)sizeof(s_save_buf), "zf-lumix-vr p=");
    append_u32(s_save_buf, (uint32_t)sizeof(s_save_buf), vals[0]);
    append_str(s_save_buf, (uint32_t)sizeof(s_save_buf), " b=");
    append_u32(s_save_buf, (uint32_t)sizeof(s_save_buf), vals[1]);
    append_str(s_save_buf, (uint32_t)sizeof(s_save_buf), " f=");
    append_u32(s_save_buf, (uint32_t)sizeof(s_save_buf), vals[2]);
    append_str(s_save_buf, (uint32_t)sizeof(s_save_buf), "\n");
    while (pos < (uint32_t)sizeof(s_save_buf) && s_save_buf[pos] != '\0') ++pos;
    zf_sel_begin_save(&g_sel, s_save_buf, pos);
}

static ZF_NOINLINE FxResult submit_ui(const FxServiceModule *api, uint32_t st) {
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
        copy_str(c.text, (uint32_t)sizeof(c.text), ZF_UI_STR("Non-VR lens Movie Sport IBIS"));
    } else if (st == ST_UI_PROFILE || st == ST_REFRESH_PROFILE) {
        c.id = UI_PROFILE_ID;
        c.parent = UI_PAGE_ID;
        c.kind = FX_UI_CHOICE;
        c.option_count = PROFILE_COUNT;
        c.value = g_profile < PROFILE_COUNT ? g_profile : 0u;
        copy_str(c.label, (uint32_t)sizeof(c.label), ZF_UI_STR("Profile"));
        copy_str(c.text, (uint32_t)sizeof(c.text), ZF_UI_STR("Movie Sport supervisory envelope"));
        for (uint32_t k = 0u; k < PROFILE_COUNT; ++k) {
            copy_str(c.options[k], (uint32_t)sizeof(c.options[k]), PROFILE_LABELS[k]);
        }
    } else if (st == ST_UI_BACKEND || st == ST_REFRESH_BACKEND) {
        c.id = UI_BACKEND_ID;
        c.parent = UI_PAGE_ID;
        c.kind = FX_UI_CHOICE;
        c.option_count = BACKEND_COUNT;
        c.value = g_backend < BACKEND_COUNT ? g_backend : 0u;
        copy_str(c.label, (uint32_t)sizeof(c.label), ZF_UI_STR("Base Mode"));
        copy_str(c.text, (uint32_t)sizeof(c.text), ZF_UI_STR("BVR9 base pole and 42Hz envelope"));
        for (uint32_t k = 0u; k < BACKEND_COUNT; ++k) {
            copy_str(c.options[k], (uint32_t)sizeof(c.options[k]), BACKEND_LABELS[k]);
        }
    } else if (st == ST_UI_TAPER || st == ST_REFRESH_TAPER) {
        c.id = UI_TAPER_ID;
        c.parent = UI_PAGE_ID;
        c.kind = FX_UI_CHOICE;
        c.option_count = 2u;
        c.value = g_taper_fp ? 1u : 0u;
        copy_str(c.label, (uint32_t)sizeof(c.label), ZF_UI_STR("Focus-Pt Pan Taper"));
        copy_str(c.text, (uint32_t)sizeof(c.text), ZF_UI_STR("Taper AF-box VR shift in pans"));
        copy_str(c.options[0], (uint32_t)sizeof(c.options[0]), TAPER_LABELS[0]);
        copy_str(c.options[1], (uint32_t)sizeof(c.options[1]), TAPER_LABELS[1]);
    } else {
        c.id = UI_STATUS_ID;
        c.parent = UI_PAGE_ID;
        c.kind = FX_UI_ACTION;
        copy_str(c.label, (uint32_t)sizeof(c.label), ZF_UI_STR("Status"));
        fill_status_text(c.text, (uint32_t)sizeof(c.text));
    }
    return fx_sdk_ui(&g_client, api, &c);
}

static void enter_dedup_clear_or(uint32_t next_stage) {
    if (g_trans_h != 0u && g_mach_h != 0u) {
        g_dedup_next_stage = next_stage;
        g_stage = ST_DEDUP_XL_R;
    } else {
        g_stage = next_stage;
    }
}

static void start_disarm_sequence(void) {
    if (!g_armed && !g_magic_dirty && g_patched_cnt == 0u) {
        g_stage = g_stop_req ? ST_DONE : (g_ui_ready ? ST_REFRESH_PROFILE : ST_UI_QUERY);
        return;
    }
    g_io_retries = 0u;
    g_stage = ST_DISARM_MAGIC;
}

static void fail_setup(uint32_t stage_id, uint32_t res_code) {
    g_failed = 1u;
    g_err_stage = stage_id;
    g_err_res = res_code;
    if (g_armed || g_magic_dirty || g_patched_cnt > 0u) {
        /* Always clear & verify magic == 0 FIRST before rolling back any patched .text words */
        g_in_rollback = 1u;
        g_io_retries = 0u;
        g_stage = ST_DISARM_MAGIC;
    } else if (g_stop_req) {
        g_stage = ST_DONE;
    } else if (!g_ui_ready) {
        g_stage = ST_UI_QUERY;
    } else {
        g_stage = ST_REFRESH_STATUS;
    }
}

static void restore_step_fail(uint32_t stage_id, uint32_t res_code, uint32_t retry_stage) {
    if (++g_io_retries <= MAX_RESTORE_RETRIES) {
        g_stage = retry_stage;
        return;
    }
    /* Retries exhausted: retain unresolved g_armed / g_patched_cnt ownership and expose failed state! */
    g_failed = 1u;
    g_err_stage = stage_id;
    g_err_res = res_code;
    g_in_rollback = 0u;
    if (g_stop_req) {
        g_stage = ST_RESTORE_FAILED;
    } else {
        g_stage = g_ui_ready ? ST_REFRESH_STATUS : ST_UI_QUERY;
    }
}

static void finish_verified_disarm(void) {
    g_armed = 0u;
    g_magic_dirty = 0u;
    g_last_diag = 0u;
    g_last_cmd = 0u;
    g_cfg_dirty = 0u;
    if (g_in_rollback) {
        g_in_rollback = 0u;
        g_stage = g_stop_req ? ST_DONE : (g_ui_ready ? ST_REFRESH_STATUS : ST_UI_QUERY);
    } else if (g_stop_req) {
        enter_dedup_clear_or(ST_DONE);
    } else {
        enter_dedup_clear_or(g_ui_ready ? ST_REFRESH_PROFILE : ST_UI_QUERY);
    }
}

static ZF_NOINLINE void handle_reply(const FxServiceReply *rp) {
    const uint32_t st = g_stage;
    switch (st) {
    case ST_OPEN_TRANS:
        if (rp->result == FX_OK && rp->value[0]) {
            g_trans_h = rp->value[0];
            g_stage = ST_OPEN_MACH;
        } else {
            fail_setup(st, (uint32_t)rp->result);
        }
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
            }
            g_stage = ST_UI_QUERY;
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

    case ST_UI_PAGE:    g_stage = ST_UI_PROFILE; break;
    case ST_UI_PROFILE: g_stage = ST_UI_BACKEND; break;
    case ST_UI_BACKEND: g_stage = ST_UI_TAPER; break;
    case ST_UI_TAPER:   g_stage = ST_UI_STATUS; break;

    case ST_UI_STATUS:
        g_ui_ready = 1u;
        if (g_failed || g_profile == 0u) {
            g_stage = ST_POLL;
        } else {
            g_settle_cnt = 0u;
            g_stage = ST_SETTLE;
        }
        break;

    case ST_SETTLE:
        if (++g_settle_cnt >= SETTLE_POLLS) {
            g_idle_pass = 0u;
            g_stage = ST_IDLE_MOVIE;
        }
        break;

    case ST_IDLE_MOVIE:
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        if ((uint32_t)rp->value[0] == 0u) g_stage = ST_IDLE_OUTSTANDING;
        else g_idle_pass = 0u;
        break;

    case ST_IDLE_OUTSTANDING:
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        if ((uint32_t)rp->value[0] == 0u) g_stage = ST_IDLE_MTS;
        else { g_idle_pass = 0u; g_stage = ST_IDLE_MOVIE; }
        break;

    case ST_IDLE_MTS:
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        if ((uint32_t)rp->value[0] == 0u) g_stage = ST_IDLE_CAPTURE;
        else { g_idle_pass = 0u; g_stage = ST_IDLE_MOVIE; }
        break;

    case ST_IDLE_CAPTURE:
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        if ((uint32_t)rp->value[0] == 0u) {
            if (++g_idle_pass < REQUIRED_IDLE_PASSES) {
                g_stage = ST_IDLE_MOVIE;
            } else if (g_cave_up && g_cave_h != 0u) {
                /* Re-upload pristine cave image so .hdr and .state are completely reset on re-arm */
                g_upload_off = 0u;
                g_stage = ST_UPLOAD_CAVE;
            } else {
                g_sub_idx = 0u;
                g_stage = ST_CAVE_XL_R;
            }
        } else {
            g_idle_pass = 0u;
            g_stage = ST_IDLE_MOVIE;
        }
        break;

    case ST_CAVE_XL_R: {
        const uint64_t va = ZF_LVR_CAVE_VA + (uint64_t)g_sub_idx * 0x1000u;
        if (!pa_from_reply(rp, va, &g_cave_pages[g_sub_idx])) {
            fail_setup(st, (uint32_t)rp->result);
            break;
        }
        if (g_sub_idx > 0u && g_cave_pages[g_sub_idx] != g_cave_pages[0] + (uint64_t)g_sub_idx * 0x1000u) {
            fail_setup(st, FX_BOUNDS);
            break;
        }
        g_stage = ST_CAVE_XL_W;
        break;
    }

    case ST_CAVE_XL_W:
        if (!pa_from_reply(rp, g_cave_pages[g_sub_idx], 0)) {
            fail_setup(st, (uint32_t)rp->result);
            break;
        }
        if (++g_sub_idx < ZF_LVR_CAVE_PAGES) {
            g_stage = ST_CAVE_XL_R;
        } else {
            g_cave_pa = g_cave_pages[0];
            /* Note: W3 boot-copy stops at 0x412667A4, so 0x412D0000 holds uninitialized cold
             * LPDDR4X DRAM bits on real hardware until ST_UPLOAD_CAVE overwrites all 4,096 B.
             * Preflight all 4 boot-copied .text hook words first before writing cave or .text.
             */
            g_sub_idx = 0u;
            g_stage = ST_PRE_XL_R;
        }
        break;

    case ST_PRE_XL_R:
        if (!pa_from_reply(rp, zf_lvr_text_patches[g_sub_idx].va, &g_patch_pas[g_sub_idx])) {
            fail_setup(st, (uint32_t)rp->result);
            break;
        }
        g_stage = ST_PRE_XL_W;
        break;

    case ST_PRE_XL_W:
        if (!pa_from_reply(rp, g_patch_pas[g_sub_idx], 0)) {
            fail_setup(st, (uint32_t)rp->result);
            break;
        }
        g_stage = ST_PRE_RD;
        break;

    case ST_PRE_RD: {
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        const uint32_t cur = (uint32_t)rp->value[0];
        if (cur != zf_lvr_text_patches[g_sub_idx].orig_w &&
            cur != zf_lvr_text_patches[g_sub_idx].new_w) {
            fail_setup(st, FX_INTEGRITY);
            break;
        }
        if (++g_sub_idx < PATCH_COUNT) g_stage = ST_PRE_XL_R;
        else g_stage = ST_DECL_CAVE;
        break;
    }

    case ST_DECL_CAVE:
        /* Warm reloads may observe an existing immutable binding; ST_OPEN_CAVE verifies the handle. */
        g_stage = ST_OPEN_CAVE;
        break;

    case ST_OPEN_CAVE:
        if (rp->result == FX_OK && rp->value[0]) {
            g_cave_h = rp->value[0];
            g_upload_off = 0u;
            g_stage = ST_UPLOAD_CAVE;
        } else {
            fail_setup(st, (uint32_t)rp->result);
        }
        break;

    case ST_UPLOAD_CAVE:
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        g_upload_off += UPLOAD_CHUNK_BYTES;
        if (g_upload_off >= ZF_LVR_PAYLOAD_BYTES) {
            g_cave_up = 1u;
            g_stage = ST_HDR_RWPA;
        }
        break;

    case ST_HDR_RWPA:
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        g_stage = ST_HDR_PROFILE;
        break;

    case ST_HDR_PROFILE:
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        g_stage = ST_HDR_BACKEND;
        break;

    case ST_HDR_BACKEND:
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        g_stage = ST_HDR_FLAGS;
        break;

    case ST_HDR_FLAGS:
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
        if (!pa_from_reply(rp, zf_lvr_text_patches[g_sub_idx].va, &g_patch_pas[g_sub_idx])) {
            fail_setup(st, (uint32_t)rp->result);
            break;
        }
        g_stage = ST_PATCH_XL_W;
        break;

    case ST_PATCH_XL_W:
        if (!pa_from_reply(rp, g_patch_pas[g_sub_idx], 0)) {
            fail_setup(st, (uint32_t)rp->result);
            break;
        }
        g_stage = ST_PATCH_RD;
        break;

    case ST_PATCH_RD: {
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        const uint32_t cur = (uint32_t)rp->value[0];
        if (cur == zf_lvr_text_patches[g_sub_idx].new_w) {
            g_patched_cnt = g_sub_idx + 1u;
            g_stage = ST_PATCH_CLN;
        } else if (cur == zf_lvr_text_patches[g_sub_idx].orig_w) {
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
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        if ((uint32_t)rp->value[0] != zf_lvr_text_patches[g_sub_idx].new_w) {
            fail_setup(st, FX_INTEGRITY);
            break;
        }
        if (++g_sub_idx < PATCH_COUNT) g_stage = ST_PATCH_XL_R;
        else {
            g_magic_dirty = 1u;
            g_stage = ST_PUB_MAGIC;
        }
        break;

    case ST_PUB_MAGIC:
        if (rp->result != FX_OK) { fail_setup(st, (uint32_t)rp->result); break; }
        g_stage = ST_PUB_CLN;
        break;

    case ST_PUB_CLN:
        if (rp->result != FX_OK) {
            /* Always route through ST_DISARM_MAGIC so magic==0 is cleared & verified before .text rollback */
            g_magic_dirty = 1u;
            fail_setup(st, (uint32_t)rp->result);
            break;
        }
        g_stage = ST_PUB_VERIFY;
        break;

    case ST_PUB_VERIFY:
        if (rp->result != FX_OK || (uint32_t)rp->value[0] != ZF_LVR_MAGIC) {
            g_magic_dirty = 1u;
            fail_setup(st, (rp->result != FX_OK) ? (uint32_t)rp->result : (uint32_t)FX_INTEGRITY);
            break;
        }
        g_armed = 1u;
        g_ever_armed = 1u;
        g_magic_dirty = 0u;
        g_cfg_dirty = 0u;
        enter_dedup_clear_or(ST_REFRESH_PROFILE);
        break;

    /* Live config sync while armed (check every reply) */
    case ST_SYNC_PROFILE:
        if (rp->result != FX_OK) { g_failed = 1u; g_err_stage = st; g_err_res = (uint32_t)rp->result; g_stage = ST_REFRESH_STATUS; break; }
        g_stage = ST_SYNC_BACKEND;
        break;
    case ST_SYNC_BACKEND:
        if (rp->result != FX_OK) { g_failed = 1u; g_err_stage = st; g_err_res = (uint32_t)rp->result; g_stage = ST_REFRESH_STATUS; break; }
        g_stage = ST_SYNC_FLAGS;
        break;
    case ST_SYNC_FLAGS:
        if (rp->result != FX_OK) { g_failed = 1u; g_err_stage = st; g_err_res = (uint32_t)rp->result; g_stage = ST_REFRESH_STATUS; break; }
        g_stage = ST_SYNC_CLN;
        break;
    case ST_SYNC_CLN:
        if (rp->result != FX_OK) { g_failed = 1u; g_err_stage = st; g_err_res = (uint32_t)rp->result; g_stage = ST_REFRESH_STATUS; break; }
        g_cfg_dirty = 0u;
        enter_dedup_clear_or(ST_REFRESH_PROFILE);
        break;

    /* Best-effort V1 outer dedup valid-flag invalidation (0x0A03CA0E24 & 0x0A03CA0E34) */
    case ST_DEDUP_XL_R:
        if (!pa_from_reply(rp, ZF_V1_DEDUP_A_VA, &g_dedup_pa)) {
            g_stage = g_dedup_next_stage;
            break;
        }
        g_stage = ST_DEDUP_XL_W;
        break;
    case ST_DEDUP_XL_W:
        if (!pa_from_reply(rp, g_dedup_pa, 0)) {
            g_stage = g_dedup_next_stage;
            break;
        }
        g_stage = ST_DEDUP_CLR_A;
        break;
    case ST_DEDUP_CLR_A:
        g_stage = (rp->result == FX_OK) ? ST_DEDUP_CLR_B : g_dedup_next_stage;
        break;
    case ST_DEDUP_CLR_B:
        g_stage = (rp->result == FX_OK) ? ST_DEDUP_CLN : g_dedup_next_stage;
        break;
    case ST_DEDUP_CLN:
        g_stage = g_dedup_next_stage;
        break;

    /* Unified verified disarm & rollback pipeline */
    case ST_DISARM_CAVE_XL_R:
        if (!pa_from_reply(rp, ZF_LVR_CAVE_VA, &g_cave_pa)) {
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
        g_stage = ST_DISARM_MAGIC;
        break;

    case ST_DISARM_MAGIC:
        if (rp->result != FX_OK) {
            restore_step_fail(st, (uint32_t)rp->result, ST_DISARM_MAGIC);
            break;
        }
        g_stage = ST_DISARM_MAGIC_CLN;
        break;

    case ST_DISARM_MAGIC_CLN:
        if (rp->result != FX_OK) {
            restore_step_fail(st, (uint32_t)rp->result, ST_DISARM_MAGIC);
            break;
        }
        g_stage = ST_DISARM_MAGIC_RD;
        break;

    case ST_DISARM_MAGIC_RD:
        if (rp->result != FX_OK) {
            restore_step_fail(st, (uint32_t)rp->result, ST_DISARM_MAGIC);
            break;
        }
        if ((uint32_t)rp->value[0] != 0u) {
            restore_step_fail(st, FX_INTEGRITY, ST_DISARM_MAGIC);
            break;
        }
        g_magic_dirty = 0u;
        g_io_retries = 0u;
        if (g_patched_cnt == 0u) {
            finish_verified_disarm();
        } else if (g_stop_req || g_in_rollback) {
            g_sub_idx = g_patched_cnt - 1u;
            g_stage = ST_UNPATCH_WR;
        } else {
            g_idle_pass = 0u;
            g_stage = ST_DISARM_IDLE_MW;
        }
        break;

    case ST_DISARM_IDLE_MW:
        if (rp->result != FX_OK) { restore_step_fail(st, (uint32_t)rp->result, ST_DISARM_IDLE_MW); break; }
        g_io_retries = 0u;
        if ((uint32_t)rp->value[0] == 0u) g_stage = ST_DISARM_IDLE_MO;
        else g_idle_pass = 0u;
        break;
    case ST_DISARM_IDLE_MO:
        if (rp->result != FX_OK) { restore_step_fail(st, (uint32_t)rp->result, ST_DISARM_IDLE_MW); break; }
        g_io_retries = 0u;
        if ((uint32_t)rp->value[0] == 0u) g_stage = ST_DISARM_IDLE_MTS;
        else { g_idle_pass = 0u; g_stage = ST_DISARM_IDLE_MW; }
        break;
    case ST_DISARM_IDLE_MTS:
        if (rp->result != FX_OK) { restore_step_fail(st, (uint32_t)rp->result, ST_DISARM_IDLE_MW); break; }
        g_io_retries = 0u;
        if ((uint32_t)rp->value[0] == 0u) g_stage = ST_DISARM_IDLE_CW;
        else { g_idle_pass = 0u; g_stage = ST_DISARM_IDLE_MW; }
        break;
    case ST_DISARM_IDLE_CW:
        if (rp->result != FX_OK) { restore_step_fail(st, (uint32_t)rp->result, ST_DISARM_IDLE_MW); break; }
        g_io_retries = 0u;
        if ((uint32_t)rp->value[0] == 0u) {
            if (++g_idle_pass < REQUIRED_IDLE_PASSES) {
                g_stage = ST_DISARM_IDLE_MW;
            } else {
                g_sub_idx = g_patched_cnt - 1u;
                g_stage = ST_UNPATCH_WR;
            }
        } else {
            g_idle_pass = 0u;
            g_stage = ST_DISARM_IDLE_MW;
        }
        break;

    case ST_UNPATCH_WR:
        if (rp->result != FX_OK) {
            restore_step_fail(st, (uint32_t)rp->result, ST_UNPATCH_WR);
            break;
        }
        g_stage = ST_UNPATCH_CLN;
        break;

    case ST_UNPATCH_CLN:
        if (rp->result != FX_OK) {
            restore_step_fail(st, (uint32_t)rp->result, ST_UNPATCH_WR);
            break;
        }
        g_stage = ST_UNPATCH_ISYNC;
        break;

    case ST_UNPATCH_ISYNC:
        if (rp->result != FX_OK) {
            restore_step_fail(st, (uint32_t)rp->result, ST_UNPATCH_WR);
            break;
        }
        g_stage = ST_UNPATCH_RD;
        break;

    case ST_UNPATCH_RD:
        if (rp->result != FX_OK) {
            restore_step_fail(st, (uint32_t)rp->result, ST_UNPATCH_WR);
            break;
        }
        if ((uint32_t)rp->value[0] != zf_lvr_text_patches[g_sub_idx].orig_w) {
            restore_step_fail(st, FX_INTEGRITY, ST_UNPATCH_WR);
            break;
        }
        /* Readback verified: ONLY now release ownership of patch g_sub_idx */
        g_io_retries = 0u;
        g_patched_cnt = g_sub_idx;
        if (g_sub_idx > 0u) {
            --g_sub_idx;
            g_stage = ST_UNPATCH_WR;
        } else {
            finish_verified_disarm();
        }
        break;

    case ST_RESTORE_FAILED:
        break;

    case ST_SEL_SAVE:
        if (!zf_sel_reply(&g_sel, rp)) {
            g_sel_dirty = 0u;
            g_stage = ST_REFRESH_PROFILE;
        }
        break;

    case ST_SEL_MAINT:
        if (!zf_sel_reply(&g_sel, rp)) {
            g_stage = ST_POLL;
        }
        break;

    case ST_DIAG_READ:
        if (rp->result == FX_OK) {
            g_last_diag = (uint32_t)rp->value[0];
        }
        g_stage = ST_DIAG_CMD_READ;
        break;

    case ST_DIAG_CMD_READ:
        if (rp->result == FX_OK) {
            g_last_cmd = (uint32_t)rp->value[0];
        }
        g_stage = ST_REFRESH_STATUS;
        break;

    case ST_REFRESH_PROFILE: g_stage = ST_REFRESH_BACKEND; break;
    case ST_REFRESH_BACKEND: g_stage = ST_REFRESH_TAPER; break;
    case ST_REFRESH_TAPER:   g_stage = ST_REFRESH_STATUS; break;
    case ST_REFRESH_STATUS:  g_stage = ST_POLL; break;

    case ST_POLL:
        if (rp->result == FX_OK && rp->bytes == sizeof(FxUiEvent)) {
            FxUiEvent ev;
            for (uint32_t i = 0u; i < (uint32_t)sizeof(ev); ++i) {
                ((uint8_t *)&ev)[i] = rp->data[i];
            }
            if (ev.event == FX_INPUT_CHANGE && ev.control == UI_PROFILE_ID) {
                if (ev.value < PROFILE_COUNT && ev.value != g_profile) {
                    g_profile = ev.value;
                    g_cfg_dirty = 1u;
                    g_sel_dirty = 1u;
                    g_sel.save_state = ZF_SEL_SAVE_NONE;
                }
            } else if (ev.event == FX_INPUT_CHANGE && ev.control == UI_BACKEND_ID) {
                if (ev.value < BACKEND_COUNT && ev.value != g_backend) {
                    g_backend = ev.value;
                    g_cfg_dirty = 1u;
                    g_sel_dirty = 1u;
                    g_sel.save_state = ZF_SEL_SAVE_NONE;
                }
            } else if (ev.event == FX_INPUT_CHANGE && ev.control == UI_TAPER_ID) {
                const uint32_t nf = ev.value ? 1u : 0u;
                if (nf != g_taper_fp) {
                    g_taper_fp = nf;
                    g_cfg_dirty = 1u;
                    g_sel_dirty = 1u;
                    g_sel.save_state = ZF_SEL_SAVE_NONE;
                }
            } else if ((ev.event == FX_INPUT_ACTIVATE || ev.event == FX_INPUT_ACCEPT) &&
                       ev.control == UI_STATUS_ID && g_armed) {
                g_stage = ST_DIAG_READ;
            }
        }
        break;

    case ST_POLL_IDLE_MW:
        g_stage = (rp->result == FX_OK && (uint32_t)rp->value[0] == 0u) ? ST_POLL_IDLE_MO : ST_POLL;
        break;
    case ST_POLL_IDLE_MO:
        g_stage = (rp->result == FX_OK && (uint32_t)rp->value[0] == 0u) ? ST_POLL_IDLE_MTS : ST_POLL;
        break;
    case ST_POLL_IDLE_MTS:
        g_stage = (rp->result == FX_OK && (uint32_t)rp->value[0] == 0u) ? ST_POLL_IDLE_CW : ST_POLL;
        break;
    case ST_POLL_IDLE_CW:
        if (rp->result == FX_OK && (uint32_t)rp->value[0] == 0u) {
            if (g_poll_next_stage == ST_SEL_SAVE) {
                begin_current_sel_save();
            } else if (g_poll_next_stage == ST_SEL_MAINT) {
                zf_sel_begin_maint(&g_sel);
            }
            g_stage = g_poll_next_stage;
        } else {
            g_stage = ST_POLL;
        }
        break;

    default:
        break;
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
            g_failed = 0u;
            start_disarm_sequence();
        }
    }

    if (g_client.pending) {
        FxServiceReply rp;
        const FxResult tr = fx_sdk_take(&g_client, api, &rp);
        if (tr == FX_BUSY) return 0;
        if (tr == FX_OK) handle_reply(&rp);
    }

    /* Pivot to disarm immediately after any pending request completes when STOP was requested */
    if (g_stop_req && !g_client.pending && !is_disarm_stage(g_stage)) {
        start_disarm_sequence();
    }

    if (g_stage == ST_INIT) {
        g_stage = ST_OPEN_TRANS;
    }

    if (g_stage == ST_POLL && !g_stop_req) {
        if (g_cfg_dirty) {
            if (g_profile == 0u && (g_armed || g_patched_cnt > 0u || g_magic_dirty)) {
                start_disarm_sequence();
            } else if (g_profile != 0u && !g_armed && !g_failed) {
                g_cfg_dirty = 0u;
                g_idle_pass = 0u;
                g_stage = ST_IDLE_MOVIE;
            } else if (g_armed && !g_failed) {
                g_stage = ST_SYNC_PROFILE;
            } else {
                g_cfg_dirty = 0u;
                g_stage = ST_REFRESH_PROFILE;
            }
        } else if (g_sel_dirty) {
            g_poll_next_stage = ST_SEL_SAVE;
            g_stage = ST_POLL_IDLE_MW;
        } else if (zf_sel_maint_pending(&g_sel)) {
            g_poll_next_stage = ST_SEL_MAINT;
            g_stage = ST_POLL_IDLE_MW;
        }
    }

    /* Guard against zero cave PA if disarm was entered before initial cave translation completed */
    if (g_stage == ST_DISARM_MAGIC && g_cave_pa == 0u) {
        if (g_trans_h != 0u) {
            g_stage = ST_DISARM_CAVE_XL_R;
        } else {
            restore_step_fail(ST_DISARM_MAGIC, FX_STATE, ST_DISARM_MAGIC);
        }
    }

    switch (g_stage) {
    case ST_OPEN_TRANS:
        (void)fx_sdk_open(&g_client, api, "core.translation", 1u);
        break;
    case ST_OPEN_MACH:
        (void)fx_sdk_open(&g_client, api, "core.machine", 1u);
        break;
    case ST_SEL_LOAD:
    case ST_SEL_SAVE:
    case ST_SEL_MAINT:
        (void)zf_sel_submit(&g_sel, &g_client, api);
        break;
    case ST_UI_QUERY:
        (void)fx_sdk_ui_query(&g_client, api, 0u);
        break;
    case ST_UI_PAGE:
    case ST_UI_PROFILE:
    case ST_UI_BACKEND:
    case ST_UI_TAPER:
    case ST_UI_STATUS:
    case ST_REFRESH_PROFILE:
    case ST_REFRESH_BACKEND:
    case ST_REFRESH_TAPER:
    case ST_REFRESH_STATUS:
        (void)submit_ui(api, g_stage);
        break;
    case ST_SETTLE:
    case ST_POLL:
        (void)fx_sdk_events(&g_client, api);
        break;
    case ST_IDLE_MOVIE:
    case ST_POLL_IDLE_MW:
    case ST_DISARM_IDLE_MW:
        (void)submit_mach_read(api, ZF_FW_MOVIE_WORK, 4u);
        break;
    case ST_IDLE_OUTSTANDING:
    case ST_POLL_IDLE_MO:
    case ST_DISARM_IDLE_MO:
        (void)submit_mach_read(api, ZF_FW_MOVIE_OUTSTANDING, 4u);
        break;
    case ST_IDLE_MTS:
    case ST_POLL_IDLE_MTS:
    case ST_DISARM_IDLE_MTS:
        (void)submit_mach_read(api, ZF_FW_MOVIE_TASK_STATE, 4u);
        break;
    case ST_IDLE_CAPTURE:
    case ST_POLL_IDLE_CW:
    case ST_DISARM_IDLE_CW:
        (void)submit_mach_read(api, ZF_FW_CAPTURE_WORK, 4u);
        break;
    case ST_CAVE_XL_R:
        (void)submit_xl_read(api, ZF_LVR_CAVE_VA + (uint64_t)g_sub_idx * 0x1000u);
        break;
    case ST_CAVE_XL_W:
        (void)submit_xl_write(api, g_cave_pages[g_sub_idx]);
        break;
    case ST_DISARM_CAVE_XL_R:
        (void)submit_xl_read(api, ZF_LVR_CAVE_VA);
        break;
    case ST_DISARM_CAVE_XL_W:
        (void)submit_xl_write(api, g_cave_pa);
        break;
    case ST_PUB_VERIFY:
    case ST_DISARM_MAGIC_RD:
        (void)submit_mach_read(api, ZF_LVR_CAVE_VA + ZF_LVR_OFF_MAGIC, 4u);
        break;
    case ST_DECL_CAVE: {
        FxBindingInfo b;
        uint8_t *z = (uint8_t *)&b;
        for (uint32_t i = 0u; i < (uint32_t)sizeof(b); ++i) z[i] = 0u;
        b.kind = FX_BIND_TABLE;
        b.abi = FX_CALL_BYTES;
        b.version = 1u;
        b.flags = FX_BIND_READ | FX_BIND_WRITE;
        b.capabilities = FX_SDK_NATIVE;
        b.bytes = ZF_LVR_CAVE_BYTES;
        b.address = g_cave_pa;
        copy_str(b.name, (uint32_t)sizeof(b.name), "zf.c301.lvr.c2");
        (void)fx_sdk_declare(&g_client, api, &b);
        break;
    }
    case ST_OPEN_CAVE:
        (void)fx_sdk_open(&g_client, api, "zf.c301.lvr.c2", 1u);
        break;
    case ST_UPLOAD_CAVE: {
        uint32_t step = ZF_LVR_PAYLOAD_BYTES - g_upload_off;
        if (step > UPLOAD_CHUNK_BYTES) step = UPLOAD_CHUNK_BYTES;
        (void)fx_sdk_platform(&g_client, api, FX_BIND_STORE, g_cave_h, g_upload_off, step,
                              zf_lvr_payload + g_upload_off, step);
        break;
    }
    case ST_HDR_RWPA:
        (void)submit_mach_write(api, g_cave_pa + ZF_LVR_OFF_RW_PA, g_cave_pa, 8u);
        break;
    case ST_HDR_PROFILE:
    case ST_SYNC_PROFILE:
        (void)submit_mach_write(api, g_cave_pa + ZF_LVR_OFF_PROFILE, g_profile, 4u);
        break;
    case ST_HDR_BACKEND:
    case ST_SYNC_BACKEND:
        (void)submit_mach_write(api, g_cave_pa + ZF_LVR_OFF_BACKEND, g_backend, 4u);
        break;
    case ST_HDR_FLAGS:
    case ST_SYNC_FLAGS:
        (void)submit_mach_write(api, g_cave_pa + ZF_LVR_OFF_FLAGS, g_taper_fp ? 1u : 0u, 4u);
        break;
    case ST_CAVE_CLN:
        (void)submit_mach_clean(api, g_cave_pa, ZF_LVR_PAYLOAD_BYTES);
        break;
    case ST_CAVE_ISYNC:
        (void)submit_mach_isync(api, ZF_LVR_CAVE_VA, ZF_LVR_PAYLOAD_BYTES);
        break;
    case ST_PRE_XL_R:
    case ST_PATCH_XL_R:
        (void)submit_xl_read(api, zf_lvr_text_patches[g_sub_idx].va);
        break;
    case ST_PRE_XL_W:
    case ST_PATCH_XL_W:
        (void)submit_xl_write(api, g_patch_pas[g_sub_idx]);
        break;
    case ST_PRE_RD:
    case ST_PATCH_RD:
    case ST_PATCH_VERIFY:
    case ST_UNPATCH_RD:
        (void)submit_mach_read(api, zf_lvr_text_patches[g_sub_idx].va, 4u);
        break;
    case ST_PATCH_WR:
        (void)submit_mach_write(api, g_patch_pas[g_sub_idx], zf_lvr_text_patches[g_sub_idx].new_w, 4u);
        break;
    case ST_PATCH_CLN:
    case ST_UNPATCH_CLN:
        (void)submit_mach_clean(api, g_patch_pas[g_sub_idx], 4u);
        break;
    case ST_PATCH_ISYNC:
    case ST_UNPATCH_ISYNC:
        (void)submit_mach_isync(api, zf_lvr_text_patches[g_sub_idx].va, 4u);
        break;
    case ST_PUB_MAGIC:
        (void)submit_mach_write(api, g_cave_pa + ZF_LVR_OFF_MAGIC, ZF_LVR_MAGIC, 4u);
        break;
    case ST_DISARM_MAGIC:
        (void)submit_mach_write(api, g_cave_pa + ZF_LVR_OFF_MAGIC, 0u, 4u);
        break;
    case ST_PUB_CLN:
    case ST_SYNC_CLN:
    case ST_DISARM_MAGIC_CLN:
        (void)submit_mach_clean(api, g_cave_pa, 64u);
        break;
    case ST_DEDUP_XL_R:
        (void)submit_xl_read(api, ZF_V1_DEDUP_A_VA);
        break;
    case ST_DEDUP_XL_W:
        (void)submit_xl_write(api, g_dedup_pa);
        break;
    case ST_DEDUP_CLR_A:
        (void)submit_mach_write(api, g_dedup_pa, 0u, 1u);
        break;
    case ST_DEDUP_CLR_B:
        (void)submit_mach_write(api, g_dedup_pa + ZF_V1_DEDUP_B_OFF, 0u, 1u);
        break;
    case ST_DEDUP_CLN:
        (void)submit_mach_clean(api, g_dedup_pa, 32u);
        break;
    case ST_UNPATCH_WR:
        (void)submit_mach_write(api, g_patch_pas[g_sub_idx], zf_lvr_text_patches[g_sub_idx].orig_w, 4u);
        break;
    case ST_DIAG_READ:
        (void)submit_mach_read(api, ZF_LVR_CAVE_VA + ZF_LVR_OFF_DIAG, 4u);
        break;
    case ST_DIAG_CMD_READ:
        (void)submit_mach_read(api, ZF_LVR_CAVE_VA + ZF_LVR_OFF_LAST_CMD, 4u);
        break;
    default:
        break;
    }
    return 0;
}
