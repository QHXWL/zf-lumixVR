#!/usr/bin/env python3
"""Compile src/cave/{l3_entry.S,l3_cave.c} at 0x412D8000, verify preimages against --eg, and emit src/zf_lvr_payload.h."""
from __future__ import annotations

import argparse
import re
import shutil
import struct
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BASE_VA = 0x40160000
CAVE_VA = 0x412D8000
CAVE_BYTES = 0x8000

FP_REG_RE = re.compile(r"\b([vqdsb]\d{1,2}|h\d{1,2}|fpcr|fpsr|x18|w18)\b")
FP_MNEM_PREFIXES = (
    "fmov", "fadd", "fsub", "fmul", "fdiv", "fcmp", "fcvt",
    "scvtf", "ucvtf", "dup", "movi", "ins", "umov",
)

HOOK_SITES: list[tuple[int, int, str, str]] = [
    (0x40E829C8, 0x37100093, "l3_bvrsvc_evt_stub", "H1 BVRSVC unused event bit-1 fast scheduler"),
    (0x40E86144, 0x97FFEB07, "l3_rx_done_stub",    "H2 BVRSVC resp=3 (D0) RX completion"),
    (0x40E86A84, 0x97FFFD8B, "l3_v1_sleep_stub",   "H3 BVRSVC V1 cmd 5/6 f8 sleep bypass"),
]

EXTRA_PREIMAGES: list[tuple[int, int, str]] = [
    (0x40E82F4C, 0xF81B0FFA, "BVRSVC enqueue 0x40E82F4C"),
    (0x40E82D64, 0xF81B0FFA, "BVRSVC ring-push 0x40E82D64"),
    (0x40177EEC, 0xD10203FF, "uITRON acre_cyc 0x40177EEC"),
    (0x40C002A0, 0x9100E000, "BVRSVC set_flg/iset_flg 0x40C002A0"),
    (0x40178150, 0xD53B4228, "uITRON del_cyc 0x40178150"),
    (0x401782F8, 0xD53B4229, "uITRON sta_cyc 0x401782F8"),
    (0x40178618, 0xD53B4229, "uITRON stp_cyc 0x40178618"),
    (0x40E80D60, 0xD29DF008, "BVRSVC BVR_RX_INC 0x40E80D60"),
    (0x40E860B0, 0x72003C1F, "BVRSVC BVR_DLY_TSK 0x40E860B0"),
]


def enc_branch(src_va: int, dst_va: int, link: bool = False) -> int:
    delta = dst_va - src_va
    if (delta & 3) != 0 or not (-(1 << 27) <= delta < (1 << 27)):
        raise ValueError(f"Branch out of range: {src_va:#x} -> {dst_va:#x}")
    op = 0x94000000 if link else 0x14000000
    return op | ((delta >> 2) & 0x03FFFFFF)


def find_tool(names: tuple[str, ...]) -> str:
    for name in names:
        p = shutil.which(name)
        if p:
            return p
    raise RuntimeError(f"Required AArch64 tool not found in PATH: {names}")


def verify_eg(eg_path: Path) -> None:
    eg = eg_path.read_bytes()
    if any(eg[CAVE_VA - BASE_VA : CAVE_VA + CAVE_BYTES - BASE_VA]):
        raise RuntimeError(f"Cave [{CAVE_VA:#x}, {CAVE_VA + CAVE_BYTES:#x}) is NOT zero in {eg_path}")
    for va, orig_w, _, desc in HOOK_SITES:
        got = struct.unpack_from("<I", eg, va - BASE_VA)[0]
        if got != orig_w:
            raise RuntimeError(f"Preimage mismatch @ {va:#x} ({desc}): {got:#010x} != {orig_w:#010x}")
    for va, orig_w, desc in EXTRA_PREIMAGES:
        got = struct.unpack_from("<I", eg, va - BASE_VA)[0]
        if got != orig_w:
            raise RuntimeError(f"Preimage mismatch @ {va:#x} ({desc}): {got:#010x} != {orig_w:#010x}")


def audit_no_fp_simd_or_x18(text_bytes: bytes, text_va: int) -> int:
    import capstone

    cs = capstone.Cs(capstone.CS_ARCH_ARM64, capstone.CS_MODE_LITTLE_ENDIAN)
    cs.detail = False
    n = 0
    for off in range(0, len(text_bytes), 4):
        insns = list(cs.disasm(text_bytes[off : off + 4], text_va + off))
        if not insns:
            w = struct.unpack_from("<I", text_bytes, off)[0]
            raise RuntimeError(f"Undisassemblable word {w:#010x} at +0x{off:x}")
        ins = insns[0]
        if FP_REG_RE.search(ins.op_str.lower()) or ins.mnemonic.lower().startswith(FP_MNEM_PREFIXES):
            raise RuntimeError(f"Banned FP/SIMD/x18 in EL1 cave @ {ins.address:#x}: {ins.mnemonic} {ins.op_str}")
        n += 1
    return n


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--eg", type=Path, default=None)
    ap.add_argument("--verify-only", action="store_true")
    args = ap.parse_args()

    if args.eg is not None:
        verify_eg(args.eg)
        print(
            f"Verified {len(HOOK_SITES)}/{len(HOOK_SITES)} hook preimages + "
            f"{len(EXTRA_PREIMAGES)} RTOS/BVRSVC preimages + 32 KiB zero cave @ {CAVE_VA:#x}"
        )
        if args.verify_only:
            return

    gcc = find_tool(("aarch64-linux-gnu-gcc", "aarch64-none-elf-gcc", "aarch64-elf-gcc"))
    ld = find_tool(("aarch64-linux-gnu-ld", "aarch64-none-elf-ld", "aarch64-elf-ld"))
    nm = find_tool(("aarch64-linux-gnu-nm", "aarch64-none-elf-nm", "aarch64-elf-nm"))
    objcopy = find_tool(("aarch64-linux-gnu-objcopy", "aarch64-none-elf-objcopy", "aarch64-elf-objcopy"))

    with tempfile.TemporaryDirectory() as td:
        tdir = Path(td)
        obj_s = tdir / "l3_entry.o"
        obj_c = tdir / "l3_cave.o"
        elf = tdir / "l3_cave.elf"
        binf = tdir / "l3_cave.bin"
        text_bin = tdir / "l3_cave.text.bin"

        subprocess.run([gcc, "-c", str(ROOT / "src/cave/l3_entry.S"), "-o", str(obj_s)], check=True)
        subprocess.run([
            gcc, "-std=c11", "-Os", "-ffreestanding", "-fno-builtin",
            "-ffunction-sections", "-fdata-sections",
            "-mgeneral-regs-only", "-mstrict-align", "-ffixed-x18",
            "-Wall", "-Wextra", "-Werror",
            "-fno-asynchronous-unwind-tables", "-fno-unwind-tables",
            "-I", str(ROOT / "src/cave"),
            "-c", str(ROOT / "src/cave/l3_cave.c"), "-o", str(obj_c),
        ], check=True)

        subprocess.run([
            ld, "--gc-sections", "-T", str(ROOT / "src/cave/l3_cave.ld"),
            "--defsym", "EXT_BVR_RX_INC=0x40E80D60",
            "--defsym", "EXT_RX_DONE_CONT=0x40E86148",
            "--defsym", "EXT_BVRSVC_EVT_RET=0x40E829CC",
            "--defsym", "EXT_BVRSVC_EVT_BIT2=0x40E829D8",
            "--defsym", "EXT_BVR_DLY_TSK=0x40E860B0",
            "--defsym", "EXT_V1_SLEEP_CONT=0x40E86A88",
            "--defsym", "EXT_BVR_SET_FLG=0x40C002A0",
            str(obj_s), str(obj_c), "-o", str(elf),
        ], check=True)

        subprocess.run([objcopy, "-O", "binary", str(elf), str(binf)], check=True)
        subprocess.run([objcopy, "-O", "binary", "-j", ".text", str(elf), str(text_bin)], check=True)

        payload = binf.read_bytes()
        text_bytes = text_bin.read_bytes()
        if len(payload) > CAVE_BYTES:
            raise RuntimeError(f"Payload {len(payload)} B exceeds {CAVE_BYTES} B cave limit")

        syms: dict[str, int] = {}
        nm_out = subprocess.check_output([nm, "-n", str(elf)], text=True)
        for line in nm_out.splitlines():
            parts = line.split()
            if len(parts) == 3:
                addr, kind, name = parts
                if kind == "U":
                    raise RuntimeError(f"Undefined symbol in cave ELF: {name}")
                syms[name] = int(addr, 16)

        text_va = syms["l3_rx_done_stub"]
        state_off = text_va - CAVE_VA
        if struct.unpack_from("<I", payload, 0)[0] != 0:
            raise RuntimeError("Payload header word 0 (magic) must start as 0")
        if any(payload[0x140:state_off]):
            raise RuntimeError(f".state slice [0x140:{state_off:#x}) is not zero-filled PROGBITS")
        n_insns = audit_no_fp_simd_or_x18(text_bytes, text_va)

    pad = (-len(payload)) & 7
    payload += b"\x00" * pad

    lines: list[str] = [
        "/* GENERATED by tools/generate_payload.py — DO NOT EDIT.",
        f" * L3.2 Multi-Hook Observation-Only EL1 cave @ 0x{CAVE_VA:08x}: {len(payload)} B ({n_insns} AArch64 insns, 0 FP/SIMD/x18).",
        " */",
        "#ifndef ZF_L3_PAYLOAD_H",
        "#define ZF_L3_PAYLOAD_H",
        "#include <stdint.h>",
        "",
        f"#define ZF_L3_CAVE_VA             UINT64_C(0x{CAVE_VA:08x})",
        f"#define ZF_L3_CAVE_BYTES          0x{CAVE_BYTES:04x}u",
        f"#define ZF_L3_CAVE_PAGES          {CAVE_BYTES // 0x1000}u",
        f"#define ZF_L3_PAYLOAD_BYTES       {len(payload)}u",
        "#define ZF_L3_MAGIC               0x5a4c5233u",
        "#define ZF_L3_OFF_MAGIC           0x00u",
        "#define ZF_L3_OFF_MODE            0x04u",
        "#define ZF_L3_OFF_SPAN            0x08u",
        "#define ZF_L3_OFF_PROFILE         0x0cu",
        "#define ZF_L3_OFF_RW_PA           0x10u",
        "#define ZF_L3_OFF_FLAGS_FAULT     0x18u",
        "#define ZF_L3_OFF_LC_TICK         0x20u",
        "#define ZF_L3_OFF_SEQ_EPOCH       0x34u",
        "#define ZF_L3_OFF_SKEW_PERIOD     0x44u",
        "#define ZF_L3_OFF_CAL_SLOPE_BIAS  0x58u",
        "#define ZF_L3_OFF_384_X           0x64u",
        "#define ZF_L3_OFF_SHAD_GAP_DV     0xb0u",
        "#define ZF_L3_OFF_DET_FLAGS       0xc8u",
        "#define ZF_L3_OFF_CADENCE_STOP    0xd8u",
        "#define ZF_L3_OFF_CYCID           0xdcu",
        "#define ZF_L3_HDR_BYTES           320u",
        "#define ZF_L3_OFF_CYC_STATS       0xe0u",
        "#define ZF_L3_OFF_F8_BYPASS       0xe8u",
        "#define ZF_L3_OFF_CYC_STATE_GEN   0x100u",
        "#define ZF_L3_OFF_CYC_RETIRE_INFO 0x108u",
        "#define ZF_L3_OFF_CYC_ERRS        0x110u",
        "#define ZF_L3_OFF_LIVE_SPANS      0x118u",
        "#define ZF_L3_OFF_ZERO_STREAK     0x11cu",
        "",
        "typedef struct { uint32_t va; uint32_t orig_w; uint32_t new_w; } ZfL3TextPatch;",
        "typedef struct { uint32_t va; uint32_t orig_w; } ZfL3ExtraPreimage;",
        "",
        f"static const ZfL3ExtraPreimage zf_l3_extra_preimages[{len(EXTRA_PREIMAGES)}] = {{",
    ]
    for va, orig_w, desc in EXTRA_PREIMAGES:
        lines.append(f"    {{ 0x{va:08x}u, 0x{orig_w:08x}u }}, /* {desc} */")
    lines += [
        "};",
        "",
        f"static const ZfL3TextPatch zf_l3_text_patches[{len(HOOK_SITES)}] = {{",
    ]
    for va, orig_w, sym, desc in HOOK_SITES:
        new_w = enc_branch(va, syms[sym], False)
        lines.append(f"    {{ 0x{va:08x}u, 0x{orig_w:08x}u, 0x{new_w:08x}u }}, /* {desc} -> {sym} @ 0x{syms[sym]:08x} */")
    lines += [
        "};",
        "",
        f"static const uint8_t zf_l3_cave_payload[{len(payload)}] = {{",
    ]
    for i in range(0, len(payload), 16):
        chunk = ", ".join(f"0x{b:02x}" for b in payload[i : i + 16])
        lines.append(f"    {chunk},")
    lines += ["};", "", "#endif /* ZF_L3_PAYLOAD_H */", ""]

    out_h = ROOT / "src/zf_lvr_payload.h"
    out_h.write_text("\n".join(lines), encoding="utf-8")
    print(f"Generated {out_h} ({len(payload)} B, {n_insns} EL1 insns, 0 FP/SIMD/x18, stub @ 0x{text_va:08x})")


if __name__ == "__main__":
    main()
