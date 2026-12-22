#!/usr/bin/env python3
"""Unicorn ARM64 binary verification of L3.2 3-hook observation-only EL1 cave @ 0x412D8000
hooked into a user-supplied decrypted Nikon Zf C 3.01 EG payload (--eg):
  - H1 @ 0x40E829C8 (BVRSVC unused event bit-1 scheduler + uITRON acre_cyc/sta_cyc/stp_cyc/del_cyc)
  - H2 @ 0x40E86144 (D0 RX zero-lag 8 kHz integrated gyro + POSTSERV accel/orientation + Non-CPU focal + F1/F2 fallback)
  - H3 @ 0x40E86A84 (V1 cmd 5/6 f8 sleep bypass strictly for L3 RAM-window callbacks)
"""
from __future__ import annotations

import argparse
import re
import struct
import time
from pathlib import Path
from unicorn import Uc, UC_ARCH_ARM64, UC_MODE_ARM, UC_HOOK_CODE
from unicorn.arm64_const import (
    UC_ARM64_REG_SP, UC_ARM64_REG_X0, UC_ARM64_REG_X1, UC_ARM64_REG_X2, UC_ARM64_REG_X3,
    UC_ARM64_REG_X18, UC_ARM64_REG_X19, UC_ARM64_REG_X20,
    UC_ARM64_REG_X21, UC_ARM64_REG_X29, UC_ARM64_REG_X30, UC_ARM64_REG_PC,
)

ROOT = Path(__file__).resolve().parent.parent
PAYLOAD_H = ROOT / "src/zf_lvr_payload.h"

CODE_BASE = 0x40160000
CAVE_VA = 0x412D8000
CAVE_RW_PA = 0x0A12D80000
CAVE_BYTES = 0x8000

H1_VA, H1_RET_VA, H1_BIT2_VA = 0x40E829C8, 0x40E829CC, 0x40E829D8
H2_VA, H2_CONT_VA            = 0x40E86144, 0x40E86148
H3_VA, H3_CONT_VA            = 0x40E86A84, 0x40E86A88

PUSH_FN_VA = 0x40E82D64
ENQ_FN_VA  = 0x40E82F4C
DLY_FN_VA  = 0x40E860B0
ACRE_CYC_VA, DEL_CYC_VA, STA_CYC_VA, STP_CYC_VA = 0x40177EEC, 0x40178150, 0x401782F8, 0x40178618

BVRSVC_TAIL_VA  = 0x0A03CA0C40
BVRSVC_HEAD_VA  = 0x0A03CA0C44
BVRSVC_STATE_VA = 0x0A03CA0C70
V1_CTX_VA       = 0x0A03CA0CB0
RING_PKT_VA     = 0x0A03CA0500
CB_RET_VA       = 0x40E87CE0
RXSLOT_VA       = 0x0A03C98780
EMDM_PTR_VA     = 0x0A03C9EC50
EMDM_BUF_VA     = 0x0A03CA2000
F2_REPLY_VA     = 0x0A03C9EF94
RES_BUF_VA      = 0x0A03CA0C78
MOVIE_VA        = 0x0A03E5C3F8
REC_STATE_VA    = 0x0A03CD061C
RES_VR_VA       = 0x0A03E5C3B0
NONCPU_SLOT_VA  = 0x0A03E500DC
NONCPU_FOC0_VA  = 0x0A03E500E0
POSTURE_RDY_VA  = 0x0A02F69E10
POSTURE_XYZ_VA  = 0x0A02F69E4A
POSTURE_ORI_VA  = 0x0A02F69EB8
POSTURE_LORI_VA = 0x0A0280FDD4
ECC0_CAP21_VA   = 0x0A03C9ECE1
ECC0_CAP22_VA   = 0x0A03C9ECE2
ECC0_FOCAL_VA   = 0x0A03C9ECE6
ECC0_CPU_VA     = 0x0A03C9ED08
STACK_TOP       = 0x0A05008000


def parse_payload_h() -> tuple[bytes, dict[int, tuple[int, int]]]:
    txt = PAYLOAD_H.read_text(encoding="utf-8")
    patches: dict[int, tuple[int, int]] = {}
    for m in re.finditer(r"\{\s*(0x[0-9a-fA-F]+)u,\s*(0x[0-9a-fA-F]+)u,\s*(0x[0-9a-fA-F]+)u", txt):
        patches[int(m.group(1), 16)] = (int(m.group(2), 16), int(m.group(3), 16))
    m_arr = re.search(r"zf_l3_cave_payload\[\d+\]\s*=\s*\{([^}]+)\}", txt, re.S)
    assert m_arr
    payload = bytes(int(x, 16) for x in re.findall(r"0x[0-9a-fA-F]+", m_arr.group(1)))
    return payload, patches


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--eg", type=Path, required=True, help="Path to user-supplied decrypted Zf C 3.01 EG payload")
    args = ap.parse_args()

    payload, patches = parse_payload_h()
    assert set(patches.keys()) == {H1_VA, H2_VA, H3_VA}
    eg = args.eg.read_bytes()
    for va, (orig_w, _) in patches.items():
        assert struct.unpack_from("<I", eg, va - CODE_BASE)[0] == orig_w
    assert struct.unpack_from("<I", eg, ENQ_FN_VA - CODE_BASE)[0] == 0xF81B0FFA
    assert struct.unpack_from("<I", eg, PUSH_FN_VA - CODE_BASE)[0] == 0xF81B0FFA
    assert struct.unpack_from("<I", eg, ACRE_CYC_VA - CODE_BASE)[0] == 0xD10203FF

    mu = Uc(UC_ARCH_ARM64, UC_MODE_ARM)
    mu.mem_map(0x40177000, 0x2000)
    mu.mem_write(0x40177000, eg[0x40177000 - CODE_BASE : 0x40179000 - CODE_BASE])
    mu.mem_map(0x40E80000, 0x8000)
    mu.mem_write(0x40E80000, eg[0x40E80000 - CODE_BASE : 0x40E88000 - CODE_BASE])
    for va, (_, new_w) in patches.items():
        mu.mem_write(va, struct.pack("<I", new_w))

    mu.mem_map(CAVE_VA, CAVE_BYTES)
    mu.mem_write(CAVE_VA, payload)
    mu.mem_map(CAVE_RW_PA, CAVE_BYTES)
    mu.mem_write(CAVE_RW_PA, payload)

    for base, sz in [
        (0x0A0280F000, 0x2000),
        (0x0A02F69000, 0x2000),
        (0x0A03C98000, 0x10000),
        (0x0A03CD0000, 0x1000),
        (0x0A03E50000, 0x1000),
        (0x0A03E5C000, 0x1000),
        (0x0A05000000, 0x10000),
    ]:
        mu.mem_map(base, sz)

    mu.mem_write(EMDM_PTR_VA, struct.pack("<Q", EMDM_BUF_VA))
    mu.mem_write(EMDM_BUF_VA + 0x0A3C, struct.pack("<HhH", 23437, -2000, 37500))
    mu.mem_write(BVRSVC_STATE_VA, struct.pack("<I", 2))
    mu.mem_write(MOVIE_VA, struct.pack("<I", 1))
    mu.mem_write(REC_STATE_VA, struct.pack("<I", 3))
    mu.mem_write(RES_VR_VA, struct.pack("<I", 2))
    mu.mem_write(ECC0_CAP21_VA, b"\x00")
    mu.mem_write(ECC0_CAP22_VA, b"\x00")
    mu.mem_write(ECC0_FOCAL_VA, struct.pack("<H", 800))
    mu.mem_write(ECC0_CPU_VA, struct.pack("<I", 1))
    mu.mem_write(RXSLOT_VA + 0x10, b"\x01")
    mu.mem_write(RXSLOT_VA + 0x28, b"\x01")
    mu.mem_write(RXSLOT_VA + 0x40, b"\x01")

    enq_log: list[int] = []
    push_log: list[int] = []
    dly_log: list[int] = []
    cyc_log: list[tuple[str, int]] = []
    f1_target = [0]
    drop_io = [False]
    sta_ret = [0]
    del_ret = [0]
    next_cycid = [7]
    last_io_cb = [0]
    vr_lock_held = [False]
    pending_cb: list[tuple[int, int]] = []

    def handle_submit(uc: Uc, cmd: int, pkt_ptr: int, plen: int, cb_va: int, is_push: bool) -> None:
        if is_push:
            push_log.append(cmd)
        else:
            assert not vr_lock_held[0], "DEADLOCK: 0x40E82F4C called while vrLockObj held!"
        assert cmd != 9, "L3.2 observation-only must NEVER submit D7!"
        if cmd == 17:
            assert plen == 0 and pkt_ptr == 0 and cb_va == 0
            uc.reg_write(UC_ARM64_REG_X0, 1)
            uc.reg_write(UC_ARM64_REG_PC, uc.reg_read(UC_ARM64_REG_X30))
            return
        assert plen == 0x30
        assert CAVE_VA <= cb_va < CAVE_VA + CAVE_BYTES, f"Bad cb_va {cb_va:#x}"
        last_io_cb[0] = cb_va
        assert len(pending_cb) == 0, "Strictly <= 1 in-flight BVRSVC command!"
        enq_log.append(cmd)
        if drop_io[0]:
            uc.reg_write(UC_ARM64_REG_X0, 0)
            uc.reg_write(UC_ARM64_REG_PC, uc.reg_read(UC_ARM64_REG_X30))
            return
        pkt = bytes(uc.mem_read(pkt_ptr, 0x30))
        if cmd == 6:
            pbody = struct.unpack_from("<Q", pkt, 0x18)[0]
            body = bytes(uc.mem_read(pbody, 5))
            assert body[0] == 1
            f1_target[0] = struct.unpack_from(">I", body, 1)[0]
        elif cmd == 5:
            raddr = struct.unpack_from("<I", pkt, 4)[0]
            rlen = struct.unpack_from("<I", pkt, 8)[0]
            dst_ptr = struct.unpack_from("<Q", pkt, 0x20)[0]
            assert CAVE_RW_PA <= dst_ptr < CAVE_RW_PA + CAVE_BYTES
            if raddr == 0x0A2E:
                assert rlen == 26
                buf = bytearray(26)
                struct.pack_into("<HhH", buf, 0x0E, 23437, -1960, 37100)
                uc.mem_write(F2_REPLY_VA, bytes(buf))
                uc.mem_write(dst_ptr, bytes(buf))
            elif raddr == 0x3000:
                assert rlen == 4
                buf = bytearray(4)
                if f1_target[0] in (0x1423C, 0x144A8):
                    struct.pack_into("<I", buf, 0, 4096)
                elif f1_target[0] == 0x141B8:
                    struct.pack_into("<i", buf, 0, 14000)
                elif f1_target[0] == 0x14424:
                    struct.pack_into("<i", buf, 0, -7000)
                elif f1_target[0] == 0x14690:
                    struct.pack_into("<i", buf, 0, 3000)
                uc.mem_write(F2_REPLY_VA, bytes(buf))
                uc.mem_write(dst_ptr, bytes(buf))
        pending_cb.append((cmd, cb_va))
        uc.reg_write(UC_ARM64_REG_X0, 1)
        uc.reg_write(UC_ARM64_REG_PC, uc.reg_read(UC_ARM64_REG_X30))

    def on_hook_fn(uc: Uc, addr: int, size: int, user_data: object) -> None:
        if addr == ENQ_FN_VA:
            handle_submit(uc, uc.reg_read(UC_ARM64_REG_X0) & 0xFFFFFFFF,
                          uc.reg_read(UC_ARM64_REG_X1),
                          uc.reg_read(UC_ARM64_REG_X2) & 0xFFFFFFFF,
                          uc.reg_read(UC_ARM64_REG_X3), False)
        elif addr == PUSH_FN_VA:
            handle_submit(uc, uc.reg_read(UC_ARM64_REG_X0) & 0xFFFFFFFF,
                          uc.reg_read(UC_ARM64_REG_X2),
                          uc.reg_read(UC_ARM64_REG_X1) & 0xFFFFFFFF,
                          uc.reg_read(UC_ARM64_REG_X3), True)
        elif addr == DLY_FN_VA:
            dly_log.append(uc.reg_read(UC_ARM64_REG_X0) & 0xFFFF)
            uc.reg_write(UC_ARM64_REG_PC, uc.reg_read(UC_ARM64_REG_X30))
        elif addr == ACRE_CYC_VA:
            pk = bytes(uc.mem_read(uc.reg_read(UC_ARM64_REG_X0), 0x20))
            cycatr, _, exinf, cychdr, cyctim, cycphs = struct.unpack("<IIQQII", pk)
            assert cycatr == 0 and CAVE_VA <= cychdr < CAVE_VA + CAVE_BYTES and cyctim == cycphs
            cyc_log.append(("acre", cyctim))
            uc.reg_write(UC_ARM64_REG_X0, next_cycid[0])
            uc.reg_write(UC_ARM64_REG_PC, uc.reg_read(UC_ARM64_REG_X30))
        elif addr == STA_CYC_VA:
            cyc_log.append(("sta", uc.reg_read(UC_ARM64_REG_X0) & 0xFFFFFFFF))
            uc.reg_write(UC_ARM64_REG_X0, sta_ret[0] & 0xFFFFFFFF)
            uc.reg_write(UC_ARM64_REG_PC, uc.reg_read(UC_ARM64_REG_X30))
        elif addr == STP_CYC_VA:
            cyc_log.append(("stp", uc.reg_read(UC_ARM64_REG_X0) & 0xFFFFFFFF))
            uc.reg_write(UC_ARM64_REG_X0, 0)
            uc.reg_write(UC_ARM64_REG_PC, uc.reg_read(UC_ARM64_REG_X30))
        elif addr == DEL_CYC_VA:
            # Verify P0-01: hdr->cycid MUST STILL BE NONZERO when del_cyc is called!
            cur_id = struct.unpack_from("<i", uc.mem_read(CAVE_RW_PA + 0xDC, 4))[0]
            assert cur_id == (uc.reg_read(UC_ARM64_REG_X0) & 0xFFFFFFFF), f"Premature cycid clear before del_cyc: {cur_id}"
            cyc_log.append(("del", uc.reg_read(UC_ARM64_REG_X0) & 0xFFFFFFFF))
            uc.reg_write(UC_ARM64_REG_X0, del_ret[0] & 0xFFFFFFFF)
            uc.reg_write(UC_ARM64_REG_PC, uc.reg_read(UC_ARM64_REG_X30))

    for fn in (ENQ_FN_VA, PUSH_FN_VA, DLY_FN_VA, ACRE_CYC_VA, STA_CYC_VA, STP_CYC_VA, DEL_CYC_VA):
        mu.hook_add(UC_HOOK_CODE, on_hook_fn, begin=fn, end=fn + 4)

    def drain_callbacks() -> int:
        ran = 0
        while pending_cb:
            _, cb_va = pending_cb.pop(0)
            mu.mem_write(CAVE_VA, bytes(mu.mem_read(CAVE_RW_PA, CAVE_BYTES)))
            mu.mem_write(RES_BUF_VA, struct.pack("<II", 1, 0))
            mu.reg_write(UC_ARM64_REG_SP, STACK_TOP)
            mu.reg_write(UC_ARM64_REG_X0, 0x04290023)
            mu.reg_write(UC_ARM64_REG_X1, RES_BUF_VA)
            mu.reg_write(UC_ARM64_REG_X18, 0xDEADBEEFCAFEBABE)
            mu.reg_write(UC_ARM64_REG_X30, CB_RET_VA)
            vr_lock_held[0] = True
            mu.emu_start(cb_va, CB_RET_VA)
            vr_lock_held[0] = False
            assert mu.reg_read(UC_ARM64_REG_X18) == 0xDEADBEEFCAFEBABE
            assert mu.reg_read(UC_ARM64_REG_SP) == STACK_TOP
            ran += 1
            assert ran <= 16
        return ran

    def run_h2() -> None:
        mu.mem_write(CAVE_VA, bytes(mu.mem_read(CAVE_RW_PA, CAVE_BYTES)))
        mu.reg_write(UC_ARM64_REG_SP, STACK_TOP)
        mu.reg_write(UC_ARM64_REG_X18, 0xDEADBEEFCAFEBABE)
        mu.reg_write(UC_ARM64_REG_X19, 0x1111222233334444)
        mu.reg_write(UC_ARM64_REG_X20, 0x5555666677778888)
        mu.reg_write(UC_ARM64_REG_X21, RXSLOT_VA)
        mu.reg_write(UC_ARM64_REG_X29, 0xAABBCCDDEEFF0011)
        mu.reg_write(UC_ARM64_REG_X30, 0x40E861BC)
        mu.emu_start(H2_VA, H2_CONT_VA)
        assert mu.reg_read(UC_ARM64_REG_X18) == 0xDEADBEEFCAFEBABE
        assert mu.reg_read(UC_ARM64_REG_X21) == RXSLOT_VA
        assert mu.reg_read(UC_ARM64_REG_SP) == STACK_TOP
        drain_callbacks()

    def run_h1(flgptn: int) -> int:
        mu.mem_write(CAVE_VA, bytes(mu.mem_read(CAVE_RW_PA, CAVE_BYTES)))
        mu.reg_write(UC_ARM64_REG_SP, STACK_TOP)
        mu.reg_write(UC_ARM64_REG_X18, 0xDEADBEEFCAFEBABE)
        mu.reg_write(UC_ARM64_REG_X19, flgptn)
        mu.reg_write(UC_ARM64_REG_X29, 0xAABBCCDDEEFF0011)
        mu.reg_write(UC_ARM64_REG_X30, 0x40E829D4)
        end_va = H1_BIT2_VA if (flgptn & 4) else H1_RET_VA
        mu.emu_start(H1_VA, end_va)
        assert mu.reg_read(UC_ARM64_REG_X18) == 0xDEADBEEFCAFEBABE
        assert mu.reg_read(UC_ARM64_REG_X19) == flgptn
        assert mu.reg_read(UC_ARM64_REG_SP) == STACK_TOP
        return mu.reg_read(UC_ARM64_REG_PC)

    def run_h3(f8_ms: int, cmd: int, cb_va: int, pkt_addr: int = 0x3000, pkt_len: int = 4) -> int:
        mu.mem_write(CAVE_VA, bytes(mu.mem_read(CAVE_RW_PA, CAVE_BYTES)))
        mu.mem_write(V1_CTX_VA + 0x140, struct.pack("<I", cmd))
        mu.mem_write(V1_CTX_VA + 0x150, struct.pack("<Q", RING_PKT_VA))
        mu.mem_write(RING_PKT_VA + 0x04, struct.pack("<II", pkt_addr, pkt_len))
        mu.mem_write(RING_PKT_VA + 0x38, struct.pack("<Q", cb_va))
        mu.reg_write(UC_ARM64_REG_SP, STACK_TOP)
        mu.reg_write(UC_ARM64_REG_X0, f8_ms)
        mu.reg_write(UC_ARM64_REG_X18, 0xDEADBEEFCAFEBABE)
        mu.reg_write(UC_ARM64_REG_X19, V1_CTX_VA)
        dly_log.clear()
        mu.emu_start(H3_VA, H3_CONT_VA)
        assert mu.reg_read(UC_ARM64_REG_X18) == 0xDEADBEEFCAFEBABE
        assert mu.reg_read(UC_ARM64_REG_X19) == V1_CTX_VA
        assert mu.reg_read(UC_ARM64_REG_SP) == STACK_TOP
        assert len(dly_log) == 1
        return dly_log[0]

    # 1. Unarmed passthrough across H1, H2, H3
    mu.mem_write(0x0A03C9EF80, struct.pack("<I", 99))
    run_h2()
    assert struct.unpack("<I", mu.mem_read(0x0A03C9EF80, 4))[0] == 100
    assert run_h1(4) == H1_BIT2_VA and run_h1(2) == H1_RET_VA
    assert run_h3(20, 5, CAVE_VA + 0x800) == 20
    assert len(enq_log) == 0 and len(cyc_log) == 0
    print("PASS Unicorn unarmed H1+H2+H3: stock paths intact, 0 BVRSVC/cyclic calls")

    # 2. Armed H2 legacy F1/F2 fallback (RXslot+0x12 == 0) + H3 f8 bypass check
    mu.mem_write(CAVE_RW_PA + 0x00, struct.pack("<IIIIQ", 0x5A4C5233, 2, 4000, 0, CAVE_RW_PA))
    mu.mem_write(CAVE_RW_PA + 0xD8, struct.pack("<HBB", 8, 0, 0))
    for _ in range(10):
        run_h2()
    hdr = bytes(mu.mem_read(CAVE_RW_PA, 256))
    flags, fault, lc, ticks, f1c, f2c, iof, seq = struct.unpack_from("<IIIIIIII", hdr, 0x18)
    assert lc == 4 and fault == 0 and seq >= 8 and (flags & 0x80) == 0
    # H3 strict scope: ONLY exact &l3_c_on_io_done + RAM-window (0x3000/4 or 0x10F4/5) in SHADOW_R6!
    io_cb = last_io_cb[0]
    assert io_cb != 0
    assert run_h3(20, 5, io_cb, 0x3000, 4) == 0
    assert run_h3(5, 6, io_cb, 0x10F4, 5) == 0
    assert run_h3(20, 5, io_cb, 0x0A2E, 26) == 20        # cal F2 must NOT be bypassed!
    assert run_h3(20, 5, CAVE_VA + 0x900, 0x3000, 4) == 20  # decoy cave cb must NOT be bypassed!
    assert run_h3(20, 5, 0x40E89900, 0x3000, 4) == 20
    assert run_h3(20, 17, io_cb, 0x3000, 4) == 20
    f8_byp = struct.unpack_from("<I", mu.mem_read(CAVE_RW_PA + 0xE8, 4))[0]
    assert f8_byp == 2
    print(f"PASS Unicorn H2-fallback + strict H3 filter: lc={lc} seq={seq} f8_bypass={f8_byp} (cal 0x0A2E & decoy untouched)")

    # 2b. CAL_PASSIVE (mode=1) must NEVER allocate cyclic timer or bypass H3!
    mu.mem_write(CAVE_RW_PA + 0x04, struct.pack("<I", 1))
    assert run_h1(4) == H1_BIT2_VA
    assert len(cyc_log) == 0
    assert run_h3(20, 5, io_cb, 0x3000, 4) == 20
    mu.mem_write(CAVE_RW_PA + 0x04, struct.pack("<I", 2))

    # 3. H1 cyclic timer create -> anti-double-fire -> 10 ms tick -> cmd 17 push -> direct del_cyc teardown
    assert run_h1(4) == H1_BIT2_VA  # creates & starts 8 ms cyclic timer (cycid=7)
    assert cyc_log == [("acre", 8), ("sta", 7)]
    assert struct.unpack_from("<i", mu.mem_read(CAVE_RW_PA + 0xDC, 4))[0] == 7
    assert struct.unpack_from("<I", mu.mem_read(CAVE_RW_PA + 0x100, 4))[0] == 1  # ACTIVE
    run_h2()  # refresh last_d0_cnt immediately before anti-double-fire check
    push_before = len(push_log)
    assert run_h1(2) == H1_RET_VA
    assert push_log[push_before:] == []
    time.sleep(0.012)
    assert run_h1(2) == H1_RET_VA
    assert push_log[push_before:] == [17]
    cyc_t, cyc_p = struct.unpack_from("<II", mu.mem_read(CAVE_RW_PA + 0xE0, 8))
    assert cyc_t == 2 and cyc_p == 1
    # Request stop -> direct del_cyc(7), cycid==0, cyc_state==IDLE(0)
    mu.mem_write(CAVE_RW_PA + 0xD8, struct.pack("<HBB", 0, 1, 0))
    assert run_h1(2) == H1_RET_VA
    assert cyc_log[-1] == ("del", 7)
    assert struct.unpack_from("<i", mu.mem_read(CAVE_RW_PA + 0xDC, 4))[0] == 0
    assert struct.unpack_from("<I", mu.mem_read(CAVE_RW_PA + 0x100, 4))[0] == 0  # IDLE
    print(f"PASS Unicorn H1 cyclic scheduler: acre(8)->sta(7)->anti-dup->cmd17_push={cyc_p}->stop_req->del(7)->IDLE")

    # 3b. P0-01 Failure Injection: del_cyc returns E_CTX(-25) on cadence switch & teardown!
    mu.mem_write(CAVE_RW_PA + 0xD8, struct.pack("<HBB", 8, 0, 0))
    next_cycid[0] = 9
    assert run_h1(4) == H1_BIT2_VA
    assert struct.unpack_from("<i", mu.mem_read(CAVE_RW_PA + 0xDC, 4))[0] == 9
    # Switch cadence 8 -> 4 while del_cyc fails with -25: MUST NOT clear cycid or allocate replacement!
    del_ret[0] = -25
    cyc_before = len(cyc_log)
    mu.mem_write(CAVE_RW_PA + 0xD8, struct.pack("<HBB", 4, 0, 0))
    assert run_h1(2) == H1_RET_VA
    assert cyc_log[cyc_before:] == [("del", 9)]  # NO acre(4)!
    assert struct.unpack_from("<i", mu.mem_read(CAVE_RW_PA + 0xDC, 4))[0] == 9
    assert struct.unpack_from("<I", mu.mem_read(CAVE_RW_PA + 0x100, 4))[0] == 2  # RETIRING
    assert struct.unpack_from("<i", mu.mem_read(CAVE_RW_PA + 0x114, 4))[0] == -25
    # Exhaust 8 retries -> latches FAILED(3) while STILL preserving cycid==9!
    for _ in range(7):
        assert run_h1(2) == H1_RET_VA
    assert struct.unpack_from("<i", mu.mem_read(CAVE_RW_PA + 0xDC, 4))[0] == 9
    assert struct.unpack_from("<I", mu.mem_read(CAVE_RW_PA + 0x100, 4))[0] == 3  # FAILED
    # Now del_cyc returns E_NOEXS(-42) -> cleanly retires to cycid==0, IDLE(0)!
    del_ret[0] = -42
    assert run_h1(4) == H1_BIT2_VA
    assert struct.unpack_from("<i", mu.mem_read(CAVE_RW_PA + 0xDC, 4))[0] == 0
    assert struct.unpack_from("<I", mu.mem_read(CAVE_RW_PA + 0x100, 4))[0] == 0  # IDLE
    # Test sta_cyc fail + del_cyc fail -> retains cycid in RETIRING (zero silent leak!)
    sta_ret[0] = -25
    del_ret[0] = -25
    next_cycid[0] = 11
    assert run_h1(4) == H1_BIT2_VA
    assert struct.unpack_from("<i", mu.mem_read(CAVE_RW_PA + 0xDC, 4))[0] == 11
    assert struct.unpack_from("<I", mu.mem_read(CAVE_RW_PA + 0x100, 4))[0] == 2  # RETIRING
    del_ret[0] = 0
    sta_ret[0] = 0
    assert run_h1(2) == H1_RET_VA
    assert struct.unpack_from("<i", mu.mem_read(CAVE_RW_PA + 0xDC, 4))[0] == 0
    assert struct.unpack_from("<I", mu.mem_read(CAVE_RW_PA + 0x100, 4))[0] == 0
    print("PASS Unicorn P0-01 fault injection: failed del_cyc keeps cycid+RETIRING->FAILED, blocks dup timer, E_NOEXS & sta_cyc-fail rollback clean")

    # 4. H2 Zero-F1/F2 Live RXslot 8 kHz Integrated Gyro + POSTSERV Accel/Orientation + Non-CPU Focal!
    mu.mem_write(CAVE_RW_PA + 0xD8, struct.pack("<HBB", 8, 0, 0))
    mu.mem_write(ECC0_CPU_VA, struct.pack("<I", 0))         # Non-CPU manual lens!
    mu.mem_write(ECC0_FOCAL_VA, struct.pack("<H", 0))
    mu.mem_write(NONCPU_SLOT_VA, struct.pack("<I", 3))      # Slot 3 = 35.0 mm (350 in 0.1mm)
    mu.mem_write(NONCPU_FOC0_VA + 12, struct.pack("<I", 350))
    mu.mem_write(POSTURE_RDY_VA, b"\x01")                   # POSTSERV ICM-426xx live
    mu.mem_write(POSTURE_XYZ_VA, struct.pack("<h", 1234))
    mu.mem_write(POSTURE_ORI_VA, struct.pack("<I", 1))      # Portrait 90 CCW -> orientation=0
    mu.mem_write(RXSLOT_VA + 0x12, struct.pack("<h", 19200))
    mu.mem_write(RXSLOT_VA + 0x2A, struct.pack("<h", 19200))
    mu.mem_write(RXSLOT_VA + 0x22, struct.pack("<hh", 120, 240))   # d_gyro X=120, d_tgt X=240
    mu.mem_write(RXSLOT_VA + 0x3A, struct.pack("<hh", -60, -120))  # d_gyro Y=-60, d_tgt Y=-120
    mu.mem_write(RXSLOT_VA + 0x52, struct.pack("<hh", 15, 15))     # d_gyro Roll=15
    enq_before = len(enq_log)
    run_h2()
    assert len(enq_log) == enq_before, "Fast D0 gyro path must emit ZERO F1/F2!"
    hdr = bytes(mu.mem_read(CAVE_RW_PA, 256))
    flags = struct.unpack_from("<I", hdr, 0x18)[0]
    skew_t, skew_u = struct.unpack_from("<II", hdr, 0x40)
    ori = hdr[0xD6]
    rec_st = hdr[0xDB]
    eff_f, live_sp, ax_x = struct.unpack_from("<HHh", hdr, 0xEC)
    assert (flags & 0x80) != 0 and (flags & 0x100) != 0 and skew_t == 0 and skew_u == 0
    assert ori == 0 and rec_st == 3 and eff_f == 560 and live_sp == 19200 and ax_x == 1234
    print(f"PASS Unicorn H2 Fast-D0 + POSTSERV + Non-CPU: zero F1/F2, skew=0, ori={ori}(Portrait), rec={rec_st}, focal_q124={eff_f}(35mm), span={live_sp}, accelX={ax_x}")

    # 5. Photo <-> Video rapid switching audit (H1 pause without acre/del churn, H2 standby/reseed, H3 Photo/stop gate, BVRSVC state gate)
    next_cycid[0] = 15
    assert run_h1(4) == H1_BIT2_VA  # allocates cycid=15 in settled Video mode
    assert struct.unpack_from("<i", mu.mem_read(CAVE_RW_PA + 0xDC, 4))[0] == 15
    # Flick to Photo mode (MOVIE_VA = 0)
    mu.mem_write(MOVIE_VA, struct.pack("<I", 0))
    mu.mem_write(RXSLOT_VA + 0x12, struct.pack("<h", 0))
    mu.mem_write(RXSLOT_VA + 0x2A, struct.pack("<h", 0))
    enq_p, push_p, cyc_p_len = len(enq_log), len(push_log), len(cyc_log)
    time.sleep(0.012)
    run_h2()
    assert run_h1(2) == H1_RET_VA
    assert run_h3(20, 5, io_cb, 0x3000, 4) == 20  # H3 must NOT bypass in Photo!
    assert len(enq_log) == enq_p and len(push_log) == push_p and len(cyc_log) == cyc_p_len
    assert struct.unpack_from("<i", mu.mem_read(CAVE_RW_PA + 0xDC, 4))[0] == 15  # kept alive, no churn
    hdr = bytes(mu.mem_read(CAVE_RW_PA, 256))
    fl_p, flt_p, lc_p = struct.unpack_from("<III", hdr, 0x18)
    assert (fl_p & 0x100) == 0 and lc_p == 1 and (flt_p & 2) == 0  # Photo standby L1, no STALE_GYRO
    # Flick back to Video mode with BVRSVC mid-transition state=6 -> zero F1/F2 enqueues!
    mu.mem_write(MOVIE_VA, struct.pack("<I", 1))
    mu.mem_write(BVRSVC_STATE_VA, struct.pack("<I", 6))
    run_h2()
    assert len(enq_log) == enq_p, "BVRSVC state=6 mid-switch must block F1/F2 enqueues!"
    # BVRSVC settles to state=2 + live fast-D0 returns -> clean Video recovery!
    mu.mem_write(BVRSVC_STATE_VA, struct.pack("<I", 2))
    mu.mem_write(RXSLOT_VA + 0x12, struct.pack("<h", 19200))
    mu.mem_write(RXSLOT_VA + 0x2A, struct.pack("<h", 19200))
    mu.mem_write(RXSLOT_VA + 0x14, struct.pack("<h", 640))  # live Hall X=640
    mu.mem_write(RXSLOT_VA + 0x22, struct.pack("<hh", 0, 0))
    run_h2()
    hdr = bytes(mu.mem_read(CAVE_RW_PA, 256))
    fl_v, flt_v, lc_v = struct.unpack_from("<III", hdr, 0x18)
    sh_x = struct.unpack_from("<h", hdr, 0xA2)[0]
    assert (fl_v & 0x100) != 0 and lc_v == 4 and flt_v == 0 and 0 < sh_x < 640
    # H3 must NOT bypass when stop_req == 1 even in Video mode!
    mu.mem_write(CAVE_RW_PA + 0xD8, struct.pack("<HBB", 0, 1, 0))
    assert run_h3(20, 5, io_cb, 0x3000, 4) == 20
    assert run_h1(2) == H1_RET_VA
    assert struct.unpack_from("<i", mu.mem_read(CAVE_RW_PA + 0xDC, 4))[0] == 0
    print(f"PASS Unicorn Photo<->Video switch audit: Photo L1(0 F1/F2/cmd17, H3=20, cycid=15 kept), state=6 gated, Video reseed sh_x={sh_x}, stop_req H3=20+del(15)")
    print("ALL L3.2 3-HOOK UNICORN BINARY CHECKS PASSED")


if __name__ == "__main__":
    main()
