/* zf_sel.h - Persistent .sel selection helper for Nikon Zf C 3.01 Fenestra modules.
 *
 *   - Default mode (numbered): /FENESTRA/<base>nnnn.sel via card.files (FX_FILE_CREATE_EXCLUSIVE),
 *     exponential + binary probe scan (newest wins, up to 0xffff).
 *   - ZF_SEL_ONE_FILE: single file /FENESTRA/<base>.sel rewritten atomically using Zf C 3.01
 *     serialized card remove 0x402E6B78 (verified via 2 preimage reads at 0x402E6B78 & 0x402E6BA0),
 *     plus automatic migration and cleanup of any legacy <base>nnnn.sel files.
 *   - Header-only, freestanding C11, zero relocations, clean under -Wall -Wextra -Wconversion -Wshadow -Werror.
 */
#ifndef ZF_SEL_H
#define ZF_SEL_H

#include "fenestra_sdk.h"
#ifdef ZF_SEL_ONE_FILE
#include "fenestra_machine.h"
#include "fenestra_resources.h"
#define ZF_SEL_RM_ADDR   UINT64_C(0x402e6b78)
#define ZF_SEL_MEM_BYTES 64u
#define ZF_SEL_LEG_OFF   32u
#endif

#define ZF_SEL_MAX_SEQ     0xffffu
#define ZF_SEL_READ_BYTES  32u
#define ZF_SEL_SAVE_TRIES  8u
#define ZF_SEL_TEXT_CAP    32u

enum {
    ZF_SEL_OP_IDLE = 0u,
    ZF_SEL_OP_OPEN_FILES,
    ZF_SEL_OP_PROBE_OPEN,
    ZF_SEL_OP_PROBE_CLOSE,
    ZF_SEL_OP_READ_OPEN,
    ZF_SEL_OP_READ,
    ZF_SEL_OP_READ_CLOSE,
    ZF_SEL_OP_SAVE_OPEN,
    ZF_SEL_OP_SAVE_WRITE,
    ZF_SEL_OP_SAVE_CLOSE
#ifdef ZF_SEL_ONE_FILE
    ,
    ZF_SEL_OP_MACH_OPEN,
    ZF_SEL_OP_RM_CHECK,
    ZF_SEL_OP_MEM_OPEN,
    ZF_SEL_OP_ALLOC,
    ZF_SEL_OP_PATH,
    ZF_SEL_OP_DECL_RM,
    ZF_SEL_OP_OPEN_RM,
    ZF_SEL_OP_MAIN_OPEN,
    ZF_SEL_OP_MAIN_READ,
    ZF_SEL_OP_MAIN_CLOSE,
    ZF_SEL_OP_RM,
    ZF_SEL_OP_LEG_PATH,
    ZF_SEL_OP_LEG_RM
#endif
};

enum { ZF_SEL_SAVE_NONE = 0u, ZF_SEL_SAVED, ZF_SEL_SAVE_ERR };

typedef struct {
    char     base[4];
    uint32_t op;
    uint32_t saving;
    uint32_t k, phase, last1, first_missing;
    uint32_t scanned;
    uint32_t next;
    uint32_t tries, werr;
    uint64_t files_h, file_h;
    uint32_t seq;
    uint32_t save_state;
    uint32_t rd_n;
    uint8_t  rd[ZF_SEL_READ_BYTES];
    uint32_t text_n;
    char     text[ZF_SEL_TEXT_CAP];
#ifdef ZF_SEL_ONE_FILE
    uint64_t mach_h, mem_h, mem_buf, mem_addr, rm_h;
    uint32_t rm_i, setup_done, have_main, migrate, leg_n;
#endif
} ZfSel;

static inline void zf_sel_name(const ZfSel *s, char *name, uint32_t cap, uint32_t seq) {
    static const char hex[] = "0123456789abcdef";
    if (cap < 13u) { if (cap) name[0] = '\0'; return; }
    for (uint32_t i = 0u; i < 4u; ++i) name[i] = s->base[i];
    for (uint32_t i = 0u; i < 4u; ++i) name[4u + i] = hex[(seq >> (12u - 4u * i)) & 0xfu];
    name[8] = '.'; name[9] = 's'; name[10] = 'e'; name[11] = 'l'; name[12] = '\0';
}

static inline int zf_sel_probe_result(ZfSel *s, int exists) {
    if (exists) s->last1 = s->k + 1u; else s->first_missing = s->k;
    if (s->phase == 0u) {
        if (exists) {
            uint32_t nk = s->k ? s->k * 2u : 1u;
            if (nk <= ZF_SEL_MAX_SEQ) { s->k = nk; return 1; }
            s->first_missing = ZF_SEL_MAX_SEQ + 1u;
        }
        s->phase = 1u;
    }
    if (s->last1 == 0u) return 0;
    if (s->first_missing - (s->last1 - 1u) > 1u) { s->k = ((s->last1 - 1u) + s->first_missing) / 2u; return 1; }
    return 0;
}

static inline void zf_sel_scan_reset(ZfSel *s) { s->k = s->phase = s->last1 = s->first_missing = 0u; }

static inline void zf_sel_begin_load(ZfSel *s, const char *base) {
    for (uint32_t i = 0u; i < 4u; ++i) s->base[i] = base[i];
    zf_sel_scan_reset(s);
    s->saving = 0u; s->rd_n = 0u;
    s->op = s->files_h ? ZF_SEL_OP_PROBE_OPEN : ZF_SEL_OP_OPEN_FILES;
}

static inline void zf_sel_begin_save(ZfSel *s, const char *text, uint32_t n) {
    if (n >= ZF_SEL_TEXT_CAP) n = ZF_SEL_TEXT_CAP - 1u;
    for (uint32_t i = 0u; i < n; ++i) s->text[i] = text[i];
    s->text[n] = '\0'; s->text_n = n;
    s->saving = 1u; s->tries = 0u; s->werr = 0u;
#ifdef ZF_SEL_ONE_FILE
    if (!s->files_h) { s->op = ZF_SEL_OP_OPEN_FILES; return; }
    s->op = s->rm_h ? ZF_SEL_OP_RM : ZF_SEL_OP_SAVE_OPEN;
    return;
#else
    if (!s->files_h) { zf_sel_scan_reset(s); s->scanned = 0u; s->op = ZF_SEL_OP_OPEN_FILES; }
    else if (!s->scanned) { zf_sel_scan_reset(s); s->op = ZF_SEL_OP_PROBE_OPEN; }
    else s->op = ZF_SEL_OP_SAVE_OPEN;
#endif
}

#ifdef ZF_SEL_ONE_FILE
static inline void zf_sel_restored(ZfSel *s) {
    s->seq = s->have_main ? 1u : s->last1;
    if (!s->have_main && s->last1) s->migrate = 1u;
}
static inline int zf_sel_maint_pending(const ZfSel *s) {
    return s->op == ZF_SEL_OP_IDLE && s->files_h && (s->migrate || (s->leg_n && s->have_main && s->rm_h));
}
static inline void zf_sel_begin_maint(ZfSel *s) {
    if (s->migrate) {
        uint32_t n = s->rd_n < ZF_SEL_TEXT_CAP - 1u ? s->rd_n : ZF_SEL_TEXT_CAP - 1u;
        for (uint32_t i = 0u; i < n; ++i) s->text[i] = (char)s->rd[i];
        s->text[n] = '\0'; s->text_n = n;
        s->saving = 1u; s->tries = 0u; s->werr = 0u;
        s->op = s->rm_h ? ZF_SEL_OP_RM : ZF_SEL_OP_SAVE_OPEN;
    } else {
        s->saving = 0u;
        s->op = ZF_SEL_OP_LEG_PATH;
    }
}
static inline uint32_t zf_sel_path(const ZfSel *s, char *d, uint32_t cap, uint32_t numbered, uint32_t seq) {
    char nm[16];
    uint32_t p = 0u;
    if (numbered) zf_sel_name(s, nm, (uint32_t)sizeof(nm), seq);
    else {
        for (uint32_t i = 0u; i < 4u; ++i) nm[i] = s->base[i];
        nm[4] = '.'; nm[5] = 's'; nm[6] = 'e'; nm[7] = 'l'; nm[8] = '\0';
    }
    for (const char *t = "A:\\FENESTRA\\"; *t && p + 1u < cap; ++t) d[p++] = *t;
    for (const char *t = nm; *t && p + 1u < cap; ++t) d[p++] = *t;
    d[p] = '\0';
    return p + 1u;
}
static inline void zf_sel_rm_name(const ZfSel *s, char *d) {
    const char pre[] = "zf.sel.rm.";
    uint32_t p = 0u;
    for (; pre[p]; ++p) d[p] = pre[p];
    for (uint32_t i = 0u; i < 4u; ++i) d[p++] = s->base[i];
    d[p] = '\0';
}
static inline void zf_sel_end_setup(ZfSel *s) {
    s->setup_done = 1u;
    if (s->saving) s->op = s->rm_h ? ZF_SEL_OP_RM : ZF_SEL_OP_SAVE_OPEN;
    else s->op = ZF_SEL_OP_MAIN_OPEN;
}
#else
static inline void zf_sel_restored(ZfSel *s) { s->seq = s->last1; }
#endif

static inline FxResult zf_sel_file(ZfSel *s, FxSdkClient *c, const FxServiceModule *api, uint32_t fop, uint32_t mode,
                                   const char *name, uint64_t handle, uint32_t bytes, const char *tail, uint32_t tail_n) {
    uint8_t pkt[sizeof(FxFileRequest) + ZF_SEL_TEXT_CAP];
    FxFileRequest fr;
    uint8_t *z = (uint8_t *)&fr;
    for (uint32_t i = 0u; i < (uint32_t)sizeof(fr); ++i) z[i] = 0u;
    fr.mode = mode; fr.handle = handle; fr.bytes = bytes;
    if (name) { uint32_t i = 0u; while (name[i] && i + 1u < (uint32_t)sizeof(fr.name)) { fr.name[i] = name[i]; ++i; } }
    for (uint32_t i = 0u; i < (uint32_t)sizeof(fr); ++i) pkt[i] = z[i];
    if (tail_n > ZF_SEL_TEXT_CAP) tail_n = ZF_SEL_TEXT_CAP;
    for (uint32_t i = 0u; i < tail_n; ++i) pkt[sizeof(fr) + i] = (uint8_t)tail[i];
    return fx_sdk_platform(c, api, FX_BIND_CALL, s->files_h, fop, 0u, pkt, (uint32_t)sizeof(fr) + tail_n);
}

static inline FxResult zf_sel_submit(ZfSel *s, FxSdkClient *c, const FxServiceModule *api) {
    char nm[16];
    switch (s->op) {
    case ZF_SEL_OP_OPEN_FILES: return fx_sdk_open(c, api, "card.files", 1u);
#ifdef ZF_SEL_ONE_FILE
    case ZF_SEL_OP_MACH_OPEN: return fx_sdk_open(c, api, "core.machine", 1u);
    case ZF_SEL_OP_RM_CHECK: {
        const FxMachineRequest r = { .address = s->rm_i ? UINT64_C(0x402e6ba0) : ZF_SEL_RM_ADDR, .value = 0u, .bytes = 4u, .reserved = 0u };
        return fx_sdk_platform(c, api, FX_BIND_CALL, s->mach_h, FX_MACHINE_READ, 0u, &r, (uint32_t)sizeof(r));
    }
    case ZF_SEL_OP_MEM_OPEN: return fx_sdk_open(c, api, "core.memory", 1u);
    case ZF_SEL_OP_ALLOC: return fx_sdk_memory_allocate(c, api, s->mem_h, ZF_SEL_MEM_BYTES, 1u);
    case ZF_SEL_OP_PATH: case ZF_SEL_OP_LEG_PATH: {
        char t[32];
        const uint32_t leg = s->op == ZF_SEL_OP_LEG_PATH;
        const uint32_t n = zf_sel_path(s, t, (uint32_t)sizeof(t), leg, leg ? s->leg_n - 1u : 0u);
        uint8_t pkt[sizeof(FxMemoryRequest) + 32u];
        const FxMemoryRequest r = { .handle = s->mem_buf, .bytes = n, .offset = leg ? ZF_SEL_LEG_OFF : 0u };
        for (uint32_t i = 0u; i < (uint32_t)sizeof(r); ++i) pkt[i] = ((const uint8_t *)&r)[i];
        for (uint32_t i = 0u; i < n; ++i) pkt[sizeof(r) + i] = (uint8_t)t[i];
        return fx_sdk_platform(c, api, FX_BIND_CALL, s->mem_h, FX_MEMORY_WRITE, 0u, pkt, (uint32_t)sizeof(r) + n);
    }
    case ZF_SEL_OP_DECL_RM: {
        FxBindingInfo b;
        uint8_t *z = (uint8_t *)&b;
        for (uint32_t i = 0u; i < (uint32_t)sizeof(b); ++i) z[i] = 0u;
        b.kind = FX_BIND_FUNCTION; b.abi = FX_CALL_U64_8; b.version = 1u; b.capabilities = FX_SDK_NATIVE; b.address = ZF_SEL_RM_ADDR;
        zf_sel_rm_name(s, b.name);
        return fx_sdk_declare(c, api, &b);
    }
    case ZF_SEL_OP_OPEN_RM: zf_sel_rm_name(s, nm); return fx_sdk_open(c, api, nm, 1u);
    case ZF_SEL_OP_RM: case ZF_SEL_OP_LEG_RM: {
        const uint64_t a[8] = { s->mem_addr + (s->op == ZF_SEL_OP_LEG_RM ? ZF_SEL_LEG_OFF : 0u), 0u, 0u, 0u, 0u, 0u, 0u, 0u };
        return fx_sdk_platform(c, api, FX_BIND_CALL, s->rm_h, 0u, 0u, a, (uint32_t)sizeof(a));
    }
    case ZF_SEL_OP_MAIN_OPEN: case ZF_SEL_OP_SAVE_OPEN:
        for (uint32_t i = 0u; i < 4u; ++i) nm[i] = s->base[i];
        nm[4] = '.'; nm[5] = 's'; nm[6] = 'e'; nm[7] = 'l'; nm[8] = '\0';
        return zf_sel_file(s, c, api, FX_FILE_OPEN, s->op == ZF_SEL_OP_SAVE_OPEN ? FX_FILE_CREATE_EXCLUSIVE : FX_FILE_READ_ONLY,
                           nm, 0u, 0u, 0, 0u);
    case ZF_SEL_OP_MAIN_READ: return zf_sel_file(s, c, api, FX_FILE_READ, 0u, 0, s->file_h, ZF_SEL_READ_BYTES, 0, 0u);
    case ZF_SEL_OP_MAIN_CLOSE: return zf_sel_file(s, c, api, FX_FILE_CLOSE, 0u, 0, s->file_h, 0u, 0, 0u);
#endif
    case ZF_SEL_OP_PROBE_OPEN: case ZF_SEL_OP_READ_OPEN:
#ifndef ZF_SEL_ONE_FILE
    case ZF_SEL_OP_SAVE_OPEN:
#endif
        zf_sel_name(s, nm, (uint32_t)sizeof(nm), s->op == ZF_SEL_OP_PROBE_OPEN ? s->k : s->op == ZF_SEL_OP_READ_OPEN ? s->last1 - 1u : s->next);
        return zf_sel_file(s, c, api, FX_FILE_OPEN, s->op == ZF_SEL_OP_SAVE_OPEN ? FX_FILE_CREATE_EXCLUSIVE : FX_FILE_READ_ONLY,
                           nm, 0u, 0u, 0, 0u);
    case ZF_SEL_OP_READ: return zf_sel_file(s, c, api, FX_FILE_READ, 0u, 0, s->file_h, ZF_SEL_READ_BYTES, 0, 0u);
    case ZF_SEL_OP_SAVE_WRITE: return zf_sel_file(s, c, api, FX_FILE_WRITE, 0u, 0, s->file_h, s->text_n, s->text, s->text_n);
    case ZF_SEL_OP_PROBE_CLOSE: case ZF_SEL_OP_READ_CLOSE: case ZF_SEL_OP_SAVE_CLOSE:
        return zf_sel_file(s, c, api, FX_FILE_CLOSE, 0u, 0, s->file_h, 0u, 0, 0u);
    default: return FX_STATE;
    }
}

static inline int zf_sel_fail_save(ZfSel *s) { s->save_state = ZF_SEL_SAVE_ERR; s->op = ZF_SEL_OP_IDLE; return 0; }

static inline int zf_sel_scan_done(ZfSel *s) {
    s->next = s->last1; s->scanned = 1u;
#ifdef ZF_SEL_ONE_FILE
    s->leg_n = s->rm_h ? s->last1 : 0u;
    s->op = (!s->have_main && s->last1) ? ZF_SEL_OP_READ_OPEN : ZF_SEL_OP_IDLE;
    return s->op != ZF_SEL_OP_IDLE;
#else
    if (s->saving) { s->op = s->next <= ZF_SEL_MAX_SEQ ? ZF_SEL_OP_SAVE_OPEN : ZF_SEL_OP_IDLE; return s->op ? 1 : zf_sel_fail_save(s); }
    s->op = s->last1 ? ZF_SEL_OP_READ_OPEN : ZF_SEL_OP_IDLE;
    return s->op != ZF_SEL_OP_IDLE;
#endif
}

static inline int zf_sel_reply(ZfSel *s, const FxServiceReply *rp) {
    const int ok = rp->result == FX_OK;
    switch (s->op) {
#ifdef ZF_SEL_ONE_FILE
    case ZF_SEL_OP_OPEN_FILES:
        if (ok && rp->value[0]) {
            s->files_h = rp->value[0];
            if (s->setup_done) zf_sel_end_setup(s); else s->op = ZF_SEL_OP_MACH_OPEN;
            return 1;
        }
        if (s->saving) return zf_sel_fail_save(s);
        s->op = ZF_SEL_OP_IDLE; return 0;
    case ZF_SEL_OP_MACH_OPEN:
        if (ok && rp->value[0]) { s->mach_h = rp->value[0]; s->rm_i = 0u; s->op = ZF_SEL_OP_RM_CHECK; } else zf_sel_end_setup(s);
        return 1;
    case ZF_SEL_OP_RM_CHECK:
        if (!ok || (uint32_t)rp->value[0] != (s->rm_i ? 0x941799b8u : 0xf81e0ff4u)) zf_sel_end_setup(s);
        else if (++s->rm_i >= 2u) s->op = ZF_SEL_OP_MEM_OPEN;
        return 1;
    case ZF_SEL_OP_MEM_OPEN:
        if (ok && rp->value[0]) { s->mem_h = rp->value[0]; s->op = ZF_SEL_OP_ALLOC; } else zf_sel_end_setup(s);
        return 1;
    case ZF_SEL_OP_ALLOC:
        if (ok && rp->value[0] && rp->value[1]) { s->mem_buf = rp->value[0]; s->mem_addr = rp->value[1]; s->op = ZF_SEL_OP_PATH; }
        else zf_sel_end_setup(s);
        return 1;
    case ZF_SEL_OP_PATH: if (ok) s->op = ZF_SEL_OP_DECL_RM; else zf_sel_end_setup(s); return 1;
    case ZF_SEL_OP_DECL_RM: s->op = ZF_SEL_OP_OPEN_RM; return 1;
    case ZF_SEL_OP_OPEN_RM: if (ok && rp->value[0]) s->rm_h = rp->value[0]; zf_sel_end_setup(s); return 1;
    case ZF_SEL_OP_MAIN_OPEN:
        if (ok && rp->value[0]) { s->file_h = rp->value[0]; s->op = ZF_SEL_OP_MAIN_READ; return 1; }
        zf_sel_scan_reset(s); s->op = ZF_SEL_OP_PROBE_OPEN; return 1;
    case ZF_SEL_OP_MAIN_READ: {
        uint32_t n = ok ? rp->bytes : 0u;
        if (n > ZF_SEL_READ_BYTES) n = ZF_SEL_READ_BYTES;
        for (uint32_t i = 0u; i < n; ++i) s->rd[i] = rp->data[i];
        s->rd_n = n;
        s->op = ZF_SEL_OP_MAIN_CLOSE; return 1;
    }
    case ZF_SEL_OP_MAIN_CLOSE: s->file_h = 0u; s->have_main = 1u; zf_sel_scan_reset(s); s->op = ZF_SEL_OP_PROBE_OPEN; return 1;
    case ZF_SEL_OP_RM: s->op = ZF_SEL_OP_SAVE_OPEN; return 1;
    case ZF_SEL_OP_LEG_PATH:
        if (ok) { s->op = ZF_SEL_OP_LEG_RM; return 1; }
        s->leg_n = 0u; s->op = ZF_SEL_OP_IDLE; return 0;
    case ZF_SEL_OP_LEG_RM:
        if (s->leg_n) --s->leg_n;
        if (s->leg_n) { s->op = ZF_SEL_OP_LEG_PATH; return 1; }
        s->op = ZF_SEL_OP_IDLE; return 0;
    case ZF_SEL_OP_SAVE_OPEN:
        if (ok && rp->value[0]) { s->file_h = rp->value[0]; s->op = ZF_SEL_OP_SAVE_WRITE; return 1; }
        if (s->rm_h && ++s->tries < 3u) { s->op = ZF_SEL_OP_RM; return 1; }
        return zf_sel_fail_save(s);
    case ZF_SEL_OP_SAVE_WRITE: if (!ok) s->werr = 1u; s->op = ZF_SEL_OP_SAVE_CLOSE; return 1;
    case ZF_SEL_OP_SAVE_CLOSE:
        s->file_h = 0u;
        if (!ok || s->werr) s->save_state = ZF_SEL_SAVE_ERR;
        else { s->save_state = ZF_SEL_SAVED; s->seq = 1u; s->have_main = 1u; s->migrate = 0u; }
        s->op = ZF_SEL_OP_IDLE; return 0;
#else
    case ZF_SEL_OP_OPEN_FILES:
        if (ok && rp->value[0]) { s->files_h = rp->value[0]; s->op = ZF_SEL_OP_PROBE_OPEN; return 1; }
        if (s->saving) return zf_sel_fail_save(s);
        s->op = ZF_SEL_OP_IDLE; return 0;
#endif
    case ZF_SEL_OP_PROBE_OPEN:
        if (ok && rp->value[0]) { s->file_h = rp->value[0]; s->op = ZF_SEL_OP_PROBE_CLOSE; return 1; }
        if (zf_sel_probe_result(s, 0)) return 1;
        return zf_sel_scan_done(s);
    case ZF_SEL_OP_PROBE_CLOSE:
        s->file_h = 0u;
        if (zf_sel_probe_result(s, 1)) { s->op = ZF_SEL_OP_PROBE_OPEN; return 1; }
        return zf_sel_scan_done(s);
    case ZF_SEL_OP_READ_OPEN:
        if (ok && rp->value[0]) { s->file_h = rp->value[0]; s->op = ZF_SEL_OP_READ; return 1; }
        s->op = ZF_SEL_OP_IDLE; return 0;
    case ZF_SEL_OP_READ: {
        uint32_t n = ok ? rp->bytes : 0u;
        if (n > ZF_SEL_READ_BYTES) n = ZF_SEL_READ_BYTES;
        for (uint32_t i = 0u; i < n; ++i) s->rd[i] = rp->data[i];
        s->rd_n = n;
        s->op = ZF_SEL_OP_READ_CLOSE; return 1;
    }
    case ZF_SEL_OP_READ_CLOSE: s->file_h = 0u; s->op = ZF_SEL_OP_IDLE; return 0;
#ifndef ZF_SEL_ONE_FILE
    case ZF_SEL_OP_SAVE_OPEN:
        if (ok && rp->value[0]) { s->file_h = rp->value[0]; s->op = ZF_SEL_OP_SAVE_WRITE; return 1; }
        if (++s->next, ++s->tries < ZF_SEL_SAVE_TRIES && s->next <= ZF_SEL_MAX_SEQ) return 1;
        return zf_sel_fail_save(s);
    case ZF_SEL_OP_SAVE_WRITE: if (!ok) s->werr = 1u; s->op = ZF_SEL_OP_SAVE_CLOSE; return 1;
    case ZF_SEL_OP_SAVE_CLOSE:
        s->file_h = 0u;
        if (!ok || s->werr) s->save_state = ZF_SEL_SAVE_ERR;
        else { s->save_state = ZF_SEL_SAVED; s->seq = s->next + 1u; }
        ++s->next; s->op = ZF_SEL_OP_IDLE; return 0;
#endif
    default: s->op = ZF_SEL_OP_IDLE; return 0;
    }
}

static inline uint32_t zf_sel_put_str(char *o, uint32_t p, uint32_t cap, const char *t) {
    while (*t && p + 1u < cap) o[p++] = *t++;
    if (p < cap) o[p] = '\0';
    return p;
}

static inline uint32_t zf_sel_put_u32(char *o, uint32_t p, uint32_t cap, uint32_t v) {
    char d[10];
    uint32_t n = 0u;
    do { d[n++] = (char)('0' + v % 10u); v /= 10u; } while (v && n < sizeof(d));
    while (n && p + 1u < cap) o[p++] = d[--n];
    if (p < cap) o[p] = '\0';
    return p;
}

static inline uint32_t zf_sel_put_kv(char *o, uint32_t cap, const char *tag, const char *keys, const uint32_t *vals, uint32_t count) {
    uint32_t p = zf_sel_put_str(o, 0u, cap, tag);
    for (uint32_t i = 0u; i < count; ++i) {
        char kbuf[4] = { ' ', keys[i], '=', '\0' };
        p = zf_sel_put_str(o, p, cap, kbuf);
        p = zf_sel_put_u32(o, p, cap, vals[i]);
    }
    return zf_sel_put_str(o, p, cap, "\n");
}

#endif /* ZF_SEL_H */
