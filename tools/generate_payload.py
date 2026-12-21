#!/usr/bin/env python3
"""Compile src/cave/{lvr_entry.S,lvr_cave.c} at 0x412D0000, verify preimages against --eg, and emit src/zf_lvr_payload.h."""
from __future__ import annotations

import argparse
import os
import re
import shutil
import struct
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BASE_VA = 0x40160000
CAVE_VA = 0x412D0000
CAVE_BYTES = 0x4000

FP_REG_RE = re.compile(r"\b([vqdsb]\d{1,2}|h\d{1,2}|fpcr|fpsr|x18|w18)\b")
FP_MNEM_PREFIXES = (
    "fmov", "fadd", "fsub", "fmul", "fdiv", "fcmp", "fcvt",
    "scvtf", "ucvtf", "dup", "movi", "ins", "umov",
)

HOOK_SITES: list[tuple[int, int, str, str]] = [
    (0x40E81D40, 0x3908812D, "lvr_rx_scatter_stub", "BVRSVC RX 125Hz Hall scatter tail"),
    (0x40E8464C, 0x1400034C, "lvr_tx_resp3_stub",   "Builder resp=3 (D0 00 42Hz) tail"),
    (0x40E85920, 0x39401288, "lvr_tx_resp4_stub",   "Builder resp=4 (D2 00 mode) commit tail"),
    (0x40E85220, 0x39001688, "lvr_tx_resp5_stub",   "Builder resp=5 (D3 00 mode) TXslot[5] commit"),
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
    ap.add_argument("--eg", type=Path, default=None, help="Path to decrypted Zf C 3.01 EG payload for preimage verification")
    ap.add_argument("--verify-only", action="store_true", help="Only verify --eg preimages without regenerating header")
    args = ap.parse_args()

    if args.eg is not None:
        verify_eg(args.eg)
        print(f"Verified {len(HOOK_SITES)}/{len(HOOK_SITES)} preimages + 16 KiB zero cave against {args.eg.name}")
        if args.verify_only:
            return

    gcc = find_tool(("aarch64-linux-gnu-gcc", "aarch64-none-elf-gcc", "aarch64-elf-gcc"))
    ld = find_tool(("aarch64-linux-gnu-ld", "aarch64-none-elf-ld", "aarch64-elf-ld"))
    nm = find_tool(("aarch64-linux-gnu-nm", "aarch64-none-elf-nm", "aarch64-elf-nm"))
    objcopy = find_tool(("aarch64-linux-gnu-objcopy", "aarch64-none-elf-objcopy", "aarch64-elf-objcopy"))

    with tempfile.TemporaryDirectory() as td:
        tdir = Path(td)
        obj_s = tdir / "lvr_entry.o"
        obj_c = tdir / "lvr_cave.o"
        elf = tdir / "lvr_cave.elf"
        binf = tdir / "lvr_cave.bin"
        text_bin = tdir / "lvr_cave.text.bin"

        subprocess.run([
            gcc, "-c", str(ROOT / "src/cave/lvr_entry.S"), "-o", str(obj_s),
        ], check=True)

        subprocess.run([
            gcc, "-std=c11", "-Os", "-ffreestanding", "-fno-builtin",
            "-mgeneral-regs-only", "-mstrict-align", "-ffixed-x18",
            "-Wall", "-Wextra", "-Werror", "-Wconversion", "-Wshadow",
            "-fno-asynchronous-unwind-tables", "-fno-unwind-tables",
            "-c", str(ROOT / "src/cave/lvr_cave.c"), "-o", str(obj_c),
        ], check=True)

        subprocess.run([
            ld, "-T", str(ROOT / "src/cave/lvr_cave.ld"),
            "--defsym", "EXT_RESP3_SUBMIT=0x40E8537C",
            "--defsym", "EXT_RESP4_CONT=0x40E85924",
            "--defsym", "EXT_RESP5_CONT=0x40E85224",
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

        n_insns = audit_no_fp_simd_or_x18(text_bytes, CAVE_VA + 64 + 256)

    pad = (-len(payload)) & 7
    payload += b"\x00" * pad

    for _, _, sym, _ in HOOK_SITES:
        if sym not in syms:
            raise RuntimeError(f"Missing required cave symbol: {sym}")

    lines: list[str] = [
        "/* GENERATED by tools/generate_payload.py — DO NOT EDIT.",
        f" * EL1 cave @ 0x{CAVE_VA:08x}: {len(payload)} B ({n_insns} AArch64 insns, 0 FP/SIMD/x18).",
        " */",
        "#ifndef ZF_LVR_PAYLOAD_H",
        "#define ZF_LVR_PAYLOAD_H",
        "#include <stdint.h>",
        "",
        f"#define ZF_LVR_CAVE_VA            UINT64_C(0x{CAVE_VA:08x})",
        f"#define ZF_LVR_CAVE_BYTES         0x{CAVE_BYTES:04x}u",
        f"#define ZF_LVR_CAVE_PAGES         {CAVE_BYTES // 0x1000}u",
        f"#define ZF_LVR_PAYLOAD_BYTES      {len(payload)}u",
        "#define ZF_LVR_MAGIC              0x5a4c5652u",
        "#define ZF_LVR_OFF_MAGIC          0x00u",
        "#define ZF_LVR_OFF_PROFILE        0x04u",
        "#define ZF_LVR_OFF_BACKEND        0x08u",
        "#define ZF_LVR_OFF_FLAGS          0x0cu",
        "#define ZF_LVR_OFF_RW_PA          0x10u",
        "#define ZF_LVR_OFF_DIAG           0x18u",
        "#define ZF_LVR_OFF_RX_COUNT       0x1cu",
        "#define ZF_LVR_OFF_LAST_CMD       0x20u",
        "#define ZF_LVR_OFF_LAST_RX        0x24u",
        "#define ZF_LVR_OFF_STATE          0x40u",
        "#define ZF_LVR_STATE_BYTES        256u",
        "",
        "typedef struct { uint32_t va; uint32_t orig_w; uint32_t new_w; } ZfLvrTextPatch;",
        "",
        f"static const ZfLvrTextPatch zf_lvr_text_patches[{len(HOOK_SITES)}] = {{",
    ]
    for va, orig_w, sym, desc in HOOK_SITES:
        new_w = enc_branch(va, syms[sym], False)
        lines.append(f"    {{ 0x{va:08x}u, 0x{orig_w:08x}u, 0x{new_w:08x}u }}, /* {desc} -> {sym} @ 0x{syms[sym]:08x} */")
    lines.append("};")
    lines.append("")
    lines.append(f"static const uint8_t zf_lvr_payload[{len(payload)}] = {{")
    for off in range(0, len(payload), 16):
        chunk = ", ".join(f"0x{b:02x}u" for b in payload[off : off + 16])
        lines.append(f"    {chunk},")
    lines.append("};")
    lines.append("")
    lines.append("#endif /* ZF_LVR_PAYLOAD_H */")
    lines.append("")

    out_path = ROOT / "src/zf_lvr_payload.h"
    out_path.write_text("\n".join(lines), encoding="utf-8")
    print(f"Generated {out_path.name} ({len(payload)} B, {n_insns} insns, 0 FP/SIMD/x18)")


if __name__ == "__main__":
    main()
