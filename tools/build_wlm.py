#!/usr/bin/env python3
"""Build and audit zf-lumix-vr.wlm using a local WonderLantern/Fenestra checkout."""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import shutil
import struct
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ZF_BANNED_ASCII = set("$&'<=?@\\^_`jq{|}~")
FP_REG_RE = re.compile(r"\b([vqdsb]\d{1,2}|h\d{1,2}|fpcr|fpsr|x18|w18)\b")
FP_MNEM_PREFIXES = (
    "fmov", "fadd", "fsub", "fmul", "fdiv", "fcmp", "fcvt",
    "scvtf", "ucvtf", "dup", "movi", "ins", "umov",
)
RE_UI_STR = re.compile(r'ZF_UI_STR\s*\(\s*"((?:\\.|[^"\\])*)"\s*\)')


def check_ui_strings(src_path: Path) -> int:
    txt = src_path.read_text(encoding="utf-8")
    count = 0
    for m in RE_UI_STR.finditer(txt):
        s = m.group(1)
        for ch in s:
            if ord(ch) < 0x20 or ord(ch) > 0x7E or ch in ZF_BANNED_ASCII:
                raise ValueError(f"Banned Zf UI font char {ch!r} in {s!r}")
        count += 1
    return count


def audit_code_blob(code: bytes, label: str) -> int:
    import capstone

    if not code or (len(code) % 4) != 0:
        raise RuntimeError(f"Invalid AArch64 code section size ({len(code)} B) in {label}")
    cs = capstone.Cs(capstone.CS_ARCH_ARM64, capstone.CS_MODE_LITTLE_ENDIAN)
    cs.detail = False
    for off in range(0, len(code), 4):
        insns = list(cs.disasm(code[off : off + 4], off))
        if not insns:
            w = struct.unpack_from("<I", code, off)[0]
            raise RuntimeError(f"Undisassemblable word {w:#010x} in {label} +0x{off:x}")
        ins = insns[0]
        if FP_REG_RE.search(ins.op_str.lower()) or ins.mnemonic.lower().startswith(FP_MNEM_PREFIXES):
            raise RuntimeError(f"Banned FP/SIMD/x18 in {label} @ +0x{off:x}: {ins.mnemonic} {ins.op_str}")
    return len(code) // 4


def audit_elf_and_wlm(elf_path: Path, wlm_path: Path, path_str: str) -> int:
    objcopy = (
        shutil.which("aarch64-linux-gnu-objcopy", path=path_str)
        or shutil.which("aarch64-none-elf-objcopy", path=path_str)
        or shutil.which("aarch64-elf-objcopy", path=path_str)
    )
    if not objcopy:
        raise RuntimeError("Required AArch64 objcopy not found in PATH for EL0 register audit")
    bin_path = elf_path.with_suffix(".text.bin")
    try:
        subprocess.run([objcopy, "-O", "binary", "-j", ".text", str(elf_path), str(bin_path)], check=True)
        code = bin_path.read_bytes()
    finally:
        bin_path.unlink(missing_ok=True)
    n_insns = audit_code_blob(code, "EL0 .text")
    wlm_bytes = wlm_path.read_bytes()
    if code not in wlm_bytes:
        raise RuntimeError("Audited EL0 .text blob not found verbatim inside generated .wlm image")
    return n_insns


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--fenestra", type=Path, required=True)
    ap.add_argument("--eg", type=Path, default=None)
    ap.add_argument("--output-dir", type=Path, default=ROOT / "build")
    args = ap.parse_args()

    env = os.environ.copy()
    raw_path = env.get("PATH", "")
    if "/opt/homebrew/bin" not in raw_path.split(os.pathsep):
        raw_path = f"/opt/homebrew/bin{os.pathsep}{raw_path}"
    clean_path = os.pathsep.join(
        d for d in raw_path.split(os.pathsep) if d and not (Path(d) / "ld.lld").exists()
    )
    env["PATH"] = clean_path

    cmd_gen = [sys.executable, str(ROOT / "tools/generate_payload.py")]
    if args.eg is not None:
        cmd_gen += ["--eg", str(args.eg)]
    subprocess.run(cmd_gen, env=env, check=True)

    n_ui = check_ui_strings(ROOT / "src/zf_lumix_vr.c")
    fen = args.fenestra.resolve()
    build_sdk = fen / "host/build_sdk_module.py"
    if not build_sdk.exists():
        raise FileNotFoundError(f"Missing {build_sdk}")

    real_gcc = (
        shutil.which("aarch64-linux-gnu-gcc", path=clean_path)
        or shutil.which("aarch64-elf-gcc", path=clean_path)
        or shutil.which("aarch64-none-elf-gcc", path=clean_path)
    )
    real_ld = (
        shutil.which("aarch64-linux-gnu-ld", path=clean_path)
        or shutil.which("aarch64-elf-ld", path=clean_path)
        or shutil.which("aarch64-none-elf-ld", path=clean_path)
    )
    if not real_gcc or not real_ld:
        raise RuntimeError("AArch64 cross gcc/ld not found in PATH")

    stage = fen / "build" / f"_stage_zf_lumix_vr_{os.getpid()}"
    stage_bin = stage / "bin"
    stage_src = stage / "src"
    stage_out = stage / "out"
    try:
        stage_bin.mkdir(parents=True, exist_ok=True)
        for name in ("aarch64-linux-gnu-gcc", "aarch64-elf-gcc", "aarch64-none-elf-gcc"):
            w = stage_bin / name
            w.write_text(
                f'#!/bin/sh\nif [ "$1" = "--version" ]; then exec "{real_gcc}" "$@"; fi\n'
                f'exec "{real_gcc}" -ffixed-x18 "$@"\n',
                encoding="utf-8",
            )
            w.chmod(0o755)
        for name in ("aarch64-linux-gnu-ld", "aarch64-elf-ld", "aarch64-none-elf-ld"):
            w = stage_bin / name
            w.write_text(f'#!/bin/sh\nexec "{real_ld}" "$@"\n', encoding="utf-8")
            w.chmod(0o755)

        env["PATH"] = os.pathsep.join([str(stage_bin), clean_path])
        stage_src.mkdir(parents=True, exist_ok=True)
        for fn in ("zf_lumix_vr.c", "zf_lvr_payload.h", "zf_sel.h"):
            shutil.copy2(ROOT / "src" / fn, stage_src / fn)

        subprocess.run(
            [
                sys.executable, "-B", str(build_sdk),
                str(stage_src / "zf_lumix_vr.c"),
                "--id", "zf-lumix-vr",
                "--target", "zf-c301",
                "--optimize", "s",
                "--output-dir", str(stage_out),
            ],
            cwd=str(fen),
            env=env,
            check=True,
        )

        meta = json.loads((stage_out / "module.json").read_text(encoding="utf-8"))
        pf = meta.get("preflight", meta)
        if pf.get("relocations", -1) != 0 or pf.get("entry_abi", 0) != 1:
            raise RuntimeError(f"Unexpected module metadata: {meta}")

        elf_candidates = sorted(stage_out.glob("*.elf"))
        if not elf_candidates:
            raise RuntimeError(f"Missing intermediate EL0 .elf in {stage_out}")
        n_el0 = audit_elf_and_wlm(elf_candidates[0], stage_out / "zf-lumix-vr.wlm", clean_path)

        args.output_dir.mkdir(parents=True, exist_ok=True)
        wlm_dst = args.output_dir / "zf-lumix-vr.wlm"
        shutil.copy2(stage_out / "zf-lumix-vr.wlm", wlm_dst)
        wlm_sha = hashlib.sha256(wlm_dst.read_bytes()).hexdigest()
        meta["wlm_sha256"] = wlm_sha
        (args.output_dir / "module.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
        print(
            f"Built {wlm_dst} ({wlm_dst.stat().st_size} B, SHA-256={wlm_sha}, "
            f"relocations=0, entry_abi=1, UI strings={n_ui}, EL0 insns={n_el0}, 0 FP/SIMD/x18)"
        )
    finally:
        shutil.rmtree(stage, ignore_errors=True)


if __name__ == "__main__":
    main()
