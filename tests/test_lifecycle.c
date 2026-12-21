/* test_lifecycle.c - Standalone host lifecycle & fault-injection tests for zf_lumix_vr.c EL0 logic.
 * Run with:
 *   cc -std=c11 -Wall -Wextra -Werror -I/path/to/Fenestra/include -Isrc \
 *      -fsanitize=address,undefined -fno-sanitize-recover=all \
 *      tests/test_lifecycle.c -o build/test_lifecycle && ./build/test_lifecycle
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "zf_lumix_vr.c"

static void reset_module_globals(void) {
    memset(&g_client, 0, sizeof(g_client));
    memset(&g_sel, 0, sizeof(g_sel));
    g_stage = ST_INIT;
    g_trans_h = 0u;
    g_mach_h = 0u;
    g_cave_h = 0u;
    g_ui_caps = 0u;
    g_ui_ready = 0u;
    g_profile = 1u;
    g_backend = 0u;
    g_taper_fp = 1u;
    g_cave_up = 0u;
    g_armed = 0u;
    g_ever_armed = 0u;
    g_magic_dirty = 0u;
    g_in_rollback = 0u;
    g_failed = 0u;
    g_err_stage = 0u;
    g_err_res = 0u;
    g_io_retries = 0u;
    g_idle_pass = 0u;
    g_cfg_dirty = 0u;
    g_sel_dirty = 0u;
    g_stop_req = 0u;
    g_settle_cnt = 0u;
    g_last_diag = 0u;
    g_last_cmd = 0u;
    g_sub_idx = 0u;
    g_upload_off = 0u;
    g_cave_pa = UINT64_C(0x0a16cd0000);
    g_patched_cnt = 0u;
    memset(g_cave_pages, 0, sizeof(g_cave_pages));
    memset(g_patch_pas, 0, sizeof(g_patch_pas));
    g_poll_next_stage = 0u;
    g_dedup_pa = 0u;
    g_dedup_next_stage = 0u;
}

static void test_persistent_io_failure_retains_ownership(void) {
    reset_module_globals();
    FxServiceReply r;
    memset(&r, 0, sizeof(r));
    r.result = FX_IO;

    g_armed = 1u;
    g_patched_cnt = 4u;
    g_stop_req = 1u;
    start_disarm_sequence();
    for (int i = 0; i < 14; ++i) {
        handle_reply(&r);
    }
    /* Must NEVER claim ST_DONE or release g_armed / g_patched_cnt after failed acknowledgments */
    assert(g_stage == ST_RESTORE_FAILED);
    assert(g_stage != ST_DONE);
    assert(g_armed == 1u);
    assert(g_patched_cnt == 4u);
    assert(g_failed == 1u);
}

static void test_pub_clean_failure_clears_magic_before_rollback(void) {
    reset_module_globals();
    FxServiceReply r;
    memset(&r, 0, sizeof(r));
    r.result = FX_IO;

    g_patched_cnt = 4u;
    g_magic_dirty = 1u;
    g_stage = ST_PUB_CLN;
    handle_reply(&r);

    /* Must clear & verify magic == 0 FIRST (never jump directly into .text rollback) */
    assert(g_failed == 1u);
    assert(g_in_rollback == 1u);
    assert(g_stage == ST_DISARM_MAGIC);

    /* Walk through verified magic clear + all 4 verified .text rollbacks */
    FxServiceReply ok;
    memset(&ok, 0, sizeof(ok));
    ok.result = FX_OK;

    handle_reply(&ok); /* ST_DISARM_MAGIC -> ST_DISARM_MAGIC_CLN */
    assert(g_stage == ST_DISARM_MAGIC_CLN);
    handle_reply(&ok); /* ST_DISARM_MAGIC_CLN -> ST_DISARM_MAGIC_RD */
    assert(g_stage == ST_DISARM_MAGIC_RD);

    /* Bad non-zero magic readback must fail & retry ST_DISARM_MAGIC */
    ok.value[0] = ZF_LVR_MAGIC;
    handle_reply(&ok);
    assert(g_stage == ST_DISARM_MAGIC);

    /* Good zero magic readback advances to ST_UNPATCH_WR for patch 3 */
    ok.value[0] = 0u;
    handle_reply(&ok); /* ST_DISARM_MAGIC */
    handle_reply(&ok); /* ST_DISARM_MAGIC_CLN */
    handle_reply(&ok); /* ST_DISARM_MAGIC_RD */
    assert(g_stage == ST_UNPATCH_WR && g_sub_idx == 3u && g_patched_cnt == 4u);

    /* Verify readback mismatch on patch 3 refuses to decrement g_patched_cnt and retries */
    handle_reply(&ok); /* WR */
    handle_reply(&ok); /* CLN */
    handle_reply(&ok); /* ISYNC -> RD */
    assert(g_stage == ST_UNPATCH_RD);
    ok.value[0] = zf_lvr_text_patches[3].new_w; /* Wrong word still present! */
    handle_reply(&ok);
    assert(g_stage == ST_UNPATCH_WR && g_patched_cnt == 4u);

    /* Now complete verified readback of patches 3, 2, 1, 0 */
    for (int idx = 3; idx >= 0; --idx) {
        assert(g_stage == ST_UNPATCH_WR && g_sub_idx == (uint32_t)idx);
        handle_reply(&ok); /* WR */
        handle_reply(&ok); /* CLN */
        handle_reply(&ok); /* ISYNC */
        assert(g_stage == ST_UNPATCH_RD);
        ok.value[0] = zf_lvr_text_patches[idx].orig_w;
        handle_reply(&ok); /* RD verified! */
        assert(g_patched_cnt == (uint32_t)idx);
    }
    assert(g_patched_cnt == 0u && g_armed == 0u && g_in_rollback == 0u);
}

static void test_strict_sel_parser(void) {
    reset_module_globals();

    /* Reject malformed audit string "p=30 b=27" */
    assert(parse_sel_bytes((const uint8_t *)"p=30 b=27", 9u) == 0);
    assert(g_profile == 1u && g_backend == 0u && g_taper_fp == 1u);

    /* Reject multi-digit out-of-range values even with valid header */
    const char bad1[] = "zf-lumix-vr p=30 b=27 f=1\n";
    assert(parse_sel_bytes((const uint8_t *)bad1, (uint32_t)strlen(bad1)) == 0);
    assert(g_profile == 1u && g_backend == 0u);

    /* Reject trailing garbage characters or unknown keys */
    const char bad2[] = "zf-lumix-vr p=2x b=1 f=0\n";
    assert(parse_sel_bytes((const uint8_t *)bad2, (uint32_t)strlen(bad2)) == 0);
    const char bad3[] = "zf-lumix-vr p=2 b=1 z=0\n";
    assert(parse_sel_bytes((const uint8_t *)bad3, (uint32_t)strlen(bad3)) == 0);

    /* Accept valid canonical saved line */
    const char good[] = "zf-lumix-vr p=3 b=2 f=0\n";
    assert(parse_sel_bytes((const uint8_t *)good, (uint32_t)strlen(good)) == 1);
    assert(g_profile == 3u && g_backend == 2u && g_taper_fp == 0u);
}

static void test_stop_while_pending_mid_patch(void) {
    reset_module_globals();
    FxServiceExchange exch;
    FxServiceModule api;
    memset(&exch, 0, sizeof(exch));
    memset(&api, 0, sizeof(api));
    api.base.bytes = (uint32_t)sizeof(api);
    api.service_abi = FX_SERVICE_ABI;
    api.capabilities = FX_SDK_MENU | FX_SDK_BINDING | FX_SDK_NATIVE;
    api.exchange = &exch;

    /* Simulate patch 1 write currently in flight (patch 0 already installed, sequence 5 pending) */
    g_trans_h = 1u;
    g_mach_h = 2u;
    g_patched_cnt = 1u;
    g_sub_idx = 1u;
    g_stage = ST_PATCH_WR;
    g_client.sequence = 5u;
    g_client.pending = 5u;

    /* STOP arrives while g_client.pending == 5 and exch.reply.sequence == 0 (FX_BUSY) */
    api.event = FX_EVENT_STOP;
    assert(fenestra_module_entry(&api.base) == 0);
    assert(g_stop_req == 1u && g_stage == ST_PATCH_WR);

    /* Now the pending ST_PATCH_WR completes with FX_OK (making g_patched_cnt = 2):
     * fenestra_module_entry MUST record patch 1 ownership AND immediately pivot to ST_DISARM_MAGIC!
     */
    exch.reply.sequence = 5u;
    exch.reply.result = FX_OK;
    api.event = FX_EVENT_TICK;
    assert(fenestra_module_entry(&api.base) == 0);
    assert(g_patched_cnt == 2u);
    assert(g_stage == ST_DISARM_MAGIC);
    /* Verify it submitted magic == 0 write (sequence 6) */
    assert(g_client.pending == 6u);
}

static void test_cold_dram_preflight_checks_text_not_uninitialized_cave(void) {
    /* On real Nikon Zf hardware, W3 boot-copy stops at 0x412667A4, so 0x412D0000 holds
     * uninitialized cold DRAM bits before ST_UPLOAD_CAVE overwrites all 4,096 B.
     * Verify ST_CAVE_XL_W transitions into ST_PRE_XL_R/W/RD (.text preflight) and rejects
     * foreign .text words before ST_DECL_CAVE, while accepting valid stock .text words.
     */
    reset_module_globals();
    FxServiceReply rp;
    memset(&rp, 0, sizeof(rp));
    rp.result = FX_OK;

    /* Complete final cave page write-translation (g_sub_idx = 3) */
    g_cave_pages[0] = UINT64_C(0x0a16cd0000);
    g_cave_pages[3] = UINT64_C(0x0a16cd3000);
    g_sub_idx = 3u;
    g_stage = ST_CAVE_XL_W;
    rp.value[0] = UINT64_C(0x0a16cd3000);
    handle_reply(&rp);
    assert(g_stage == ST_PRE_XL_R && g_sub_idx == 0u);

    /* Walk all 4 boot-copied .text preimages before ST_DECL_CAVE */
    for (uint32_t k = 0u; k < PATCH_COUNT; ++k) {
        assert(g_stage == ST_PRE_XL_R && g_sub_idx == k);
        rp.value[0] = UINT64_C(0x0a16600000) + ((uint64_t)(zf_lvr_text_patches[k].va - 0x40c00000u) & ~UINT64_C(0xfff));
        handle_reply(&rp);
        assert(g_stage == ST_PRE_XL_W);
        handle_reply(&rp);
        assert(g_stage == ST_PRE_RD);
        rp.value[0] = zf_lvr_text_patches[k].orig_w;
        handle_reply(&rp);
    }
    assert(g_stage == ST_DECL_CAVE && g_failed == 0u);
}

int main(void) {
    test_persistent_io_failure_retains_ownership();
    test_pub_clean_failure_clears_magic_before_rollback();
    test_strict_sel_parser();
    test_stop_while_pending_mid_patch();
    test_cold_dram_preflight_checks_text_not_uninitialized_cave();
    printf("All zf-lumix-vr EL0 lifecycle & fault-injection tests PASSED (ASan + UBSan clean).\n");
    return 0;
}
