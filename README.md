<p align="right"><b>English</b> | <a href="README.zh-CN.md">简体中文</a></p>

# zf-lumixVR — Video-Oriented Movie Sport Mechanical IBIS Envelope for Non-VR Lenses on the Nikon Zf

A standalone [Fenestra](https://github.com/WonderLantern/Fenestra) `.wlm` module for the **Nikon Zf, firmware C 3.01** (module file `zf-lumix-vr.wlm`, module id `zf-lumix-vr`) that replaces **Movie Sport** mechanical sensor stabilization on **Non-VR lenses** with a video-oriented supervisory gain envelope and `BVR9` base-mode selector — without modifying `BVR9` MCU flash, hardware clock frequencies, VCM structural notch filters, or inner coil servo loops.

| Profile (menu **Lumix Video VR**) | Behavior in Movie Sport (Non-VR lenses only) |
|---|---|
| `Off (Stock Sport)` | Unpatches all four hooks, clears cave activation magic, and leaves stock Movie Sport (`1.40 Hz` cutoff, `25%` knee) untouched |
| `Video Normal (BIS Mov)` (default) | `240 ms` soft-entry ramp, `60%` proportional stroke-centering knee (`960`), `70%` / `48 ms` anti-snap end-stop cushion (`940`), and bumpless `-1 / 8 ms` slewed pan follow (`900`) |
| `Active I.S. (Walk)` | Stronger `60%` stroke-centering pull (`930`), `2x` faster pan entry slew (`-2 / 8 ms`), and Schmitt-trigger walking-oscillation detection (`960`) |
| `Boost I.S. (Hold Env)` | Suppresses pan breakout below `85%` mechanical stroke for stationary / tripod-like handheld holds (`0.33 Hz` resting pole and `92.2%` knee when paired with `Direct 0x0F + 42Hz Env`) |

| Base Mode | Underlying `BVR9` resting pole & velocity-gain knee |
|---|---|
| `Normal 0.60Hz + 42Hz Env` | Mode `0x01` (`0.602 Hz` X/Y resting cutoff, `75.0%` velocity-gain knee) + `42 Hz` `f_eff(t)` envelope |
| `Active 1.01Hz + 42Hz Env` | Mode `0x02` (`1.011 Hz` X/Y resting cutoff, `50.0%` velocity-gain knee) + `42 Hz` `f_eff(t)` envelope |
| `Direct 0x0F + 42Hz Env` (default) | Mode `0x0F` Direct scalar `168` (`0.758 Hz` cutoff, `65.6%` knee) in Video Normal / Active I.S., or scalar `236` (`0.330 Hz` cutoff, `92.2%` knee) in Boost I.S. |

> [!WARNING]
> Firmware modules run with full privileges inside the camera firmware. A fault can freeze or
> crash the camera, corrupt a memory card, or require removing the battery. You use it at your
> own risk; see [Disclaimer](#disclaimer).

## Features

- **Strictly Non-VR Lens Movie Sport Only**: Every hook enforces the same fail-closed predicate — active **only** when the camera is in **Movie mode**, resolved active VR is **Sport**, both optical-VR capability bits are zero, and a confirmed **Non-VR lens** (populated non-VR Z-mount or FTZ CPU lens, or explicit non-CPU manual/cinema lens) is attached. Photo Normal, Photo Sport, Video Normal, Video VR Off, and any optical-VR Z/FTZ lens remain **100% stock**.
- **Wider Stroke Knee + `42 Hz` Supervisory Gain Envelope**: Reroutes outgoing `D2 00` / `D3 00` Sport mode commands away from stock Sport's `1.40 Hz` resting cutoff and `25%` velocity-gain knee onto a wider `BVR9` base mode (`0x01`, `0x02`, or `0x0F` Direct), while driving a smooth `42 Hz` shared X/Y effective-focal-length envelope (`f_eff(t)`) from validated `125.0 Hz` (`8.000 ms`) Hall displacement telemetry.
- **Three Selectable Supervisory Envelopes**: Switch on-camera between `Video Normal (BIS Mov)`, `Active I.S. (Walk)`, `Boost I.S. (Hold Env)`, and `Off (Stock Sport)` without rebooting.
- **Focus-Point VR Pan Taper**: Optional tapering of off-center Focus-Point VR AF-box offsets during active video pans.
- **Readback-Verified Reversibility**: Selecting `Off (Stock Sport)` or stopping Fenestra clears and readback-verifies the cave activation magic first, restores and readback-verifies all four patched `.text` instructions before releasing ownership, and invalidates `BVRSVC` command deduplication flags so the controller resynchronizes on the next Live View or VR mode refresh.

## Control-System Scope & Limitations

`zf-lumixVR` operates strictly through `BVRSVC`'s existing `SIO inst7` supervisory packet fields and does not reprogram `BVR9` internal servo code:

- **Resting Pole vs. Input-Gain Envelope**: `TXslot+0x42..+0x43` (`f_eff(t)`) scales X/Y input velocity excitation ($g \cdot u[n]$, converging to `1.00x` at rest inside `60%` stroke and tapering down to `0.35x` during pans or end-stop dwell). Free-decay dynamics ($y[n] = (1-k)y[n-1]$) are determined by the selected `BVR9` **Base Mode** (`0.602 Hz`, `1.011 Hz`, `0.758 Hz`, or `0.330 Hz` in `0x0F` Boost — not a `0.019 Hz` native integrator replacement), and Roll retains `BVR9`'s internal `1.400 Hz` resting pole.
- **Shared X/Y Multiplier & Mode Latching**: Because `f_eff(t)` is a single scalar field, panning or high excursion on one translation axis attenuates stabilization gain across both X and Y. `BVR9` latches base-mode changes on `D2 00` / `D3 00` command events; after switching `Base Mode` or returning to `Off`, re-enter Movie Live View or toggle the camera VR setting to guarantee an immediate mode packet.

## Requirements

- Nikon Zf with firmware **C 3.01**.
- Fenestra from [WonderLantern/Fenestra](https://github.com/WonderLantern/Fenestra), version `v0.1.0-2-g67ca45f` (commit `67ca45f`), target `zf-c301`.
- An exFAT memory card with the `FENESTRA` folder Fenestra uses.

Before modifying memory, the module preflight-reads all four `BVRSVC` `.text` hook words and only proceeds if every site matches the expected C 3.01 instruction. On any mismatch, it reports a diagnostic error code on its status row and leaves the camera untouched.

## Install

1. Download `zf-lumix-vr.wlm` from the [Releases](../../releases) page (or build it below).
2. Copy **only** `zf-lumix-vr.wlm` into `FENESTRA/zf-lumix-vr.wlm` on your exFAT memory card (do not copy `module.json`).
   On macOS, copy without extended attributes and remove AppleDouble `._*` sidecar files:
   ```sh
   COPYFILE_DISABLE=1 cp -X zf-lumix-vr.wlm "/Volumes/<CARD>/FENESTRA/zf-lumix-vr.wlm"
   find "/Volumes/<CARD>/FENESTRA" -name '._*' -delete
   ```
3. Enable `zf-lumix-vr` in Fenestra, activate Fenestra, switch the Zf photo/video selector to **Movie**, set **Vibration reduction** to **Sport** with a Non-VR lens mounted, and select your desired profile under **Lumix Video VR**.

To disable the module completely on the card, rename it to `zf-lumix-vr.wlm.disabled` or disable it in Fenestra's module manager.

## Menu

Open the Fenestra menu and select **Lumix Video VR** (all camera menu text is in English and restricted to CJK-font-safe characters):

- **Profile**: `Off (Stock Sport)` / `Video Normal (BIS Mov)` / `Active I.S. (Walk)` / `Boost I.S. (Hold Env)`
- **Base Mode**: `Normal 0.60Hz + 42Hz Env` / `Active 1.01Hz + 42Hz Env` / `Direct 0x0F + 42Hz Env`
- **Focus-Pt Pan Taper**: `Off` / `On`
- **Status**: Shows arming/restoration status (or `Err sN rM` on preflight/service error); when armed, selecting Status refreshes live supervisory gain percentage (`G`), requested mode code (`R`), and last confirmed `D2`/`D3` mode code (`C`).

User selections persist across power cycles in `/FENESTRA/zlvr.sel` (`zf-lumix-vr p=<0..3> b=<0..2> f=<0..1>`).

## How it works

At activation, the module preflight-checks four stock C 3.01 `BVRSVC` instruction words, uploads a freestanding `4,096 B` integer-only EL1 supervisory payload into unused DRAM-backed RX cave `0x412D0000..0x412D3FFF` (`16 KiB`), verifies two consecutive `BVRSVC` idle passes, and installs four single-instruction `B` trampolines (`0x40E81D40`, `0x40E8464C`, `0x40E85920`, `0x40E85220`) with readback verification prior to publishing the cave activation magic. All four hooks run synchronously on the single `BVRSVC` task and have zero address overlap with [zf-topscreen](https://github.com/QHXWL/zf-topscreen), [zf-burst-precapture](https://github.com/QHXWL/zf-burst-precapture), and [zf-crop](https://github.com/QHXWL/zf-crop). See [docs/lumix-video-vr.md](docs/lumix-video-vr.md) for architecture details and address tables.

## Build & Host Tests

1. Verify stock C 3.01 preimages and cave bytes against your own decrypted EG image:
   ```sh
   python3 tools/generate_payload.py --eg /path/to/zf-c301.eg.bin --verify-only
   ```
   `--eg` takes a decrypted Zf C 3.01 EG payload that you extracted from your own firmware; no Nikon firmware is included here.

2. Build `zf-lumix-vr.wlm` against a local `WonderLantern/Fenestra` (`67ca45f`) checkout (compiles with `-ffixed-x18` and enforces mandatory Capstone `0` FP/SIMD/`x18` checks across both EL1 and EL0):
   ```sh
   python3 tools/build_wlm.py --fenestra /path/to/Fenestra --output-dir build
   ```
   Or build directly through Fenestra's SDK builder inside a `Fenestra` checkout (passing `-ffixed-x18` via a compiler wrapper or `tools/build_wlm.py`):
   ```sh
   mkdir -p /path/to/Fenestra/modules/zf-lumix-vr
   cp src/zf_lumix_vr.c src/zf_lvr_payload.h src/zf_sel.h /path/to/Fenestra/modules/zf-lumix-vr/
   python3 /path/to/Fenestra/host/build_sdk_module.py \
     /path/to/Fenestra/modules/zf-lumix-vr/zf_lumix_vr.c \
     --id zf-lumix-vr --target zf-c301 --optimize s --output-dir build
   ```

3. Run standalone host unit, `200,000`-iteration fuzz, and EL0 fault-injection lifecycle tests (no camera or emulator required):
   ```sh
   mkdir -p build
   cc -std=c11 -Wall -Wextra -Werror -DZF_LVR_HOST \
      -fsanitize=address,undefined -fno-sanitize-recover=all \
      src/cave/lvr_cave.c tests/test_lumix_vr.c -o build/test_lumix_vr
   ./build/test_lumix_vr

   cc -std=c11 -Wall -Wextra -Werror -I/path/to/Fenestra/include -Isrc \
      -fsanitize=address,undefined -fno-sanitize-recover=all \
      tests/test_lifecycle.c -o build/test_lifecycle
   ./build/test_lifecycle
   ```

## Test status

| Verification | Status |
|---|---|
| Static C 3.01 preimage & `16 KiB` zero-cave verification (`4/4` sites) | Passed |
| Mandatory Capstone EL1 + EL0 `0` FP/SIMD/`x18` instruction audit | Passed |
| `.wlm` package preflight (`relocations = 0`, `entry_abi = 1`, `simd = false`, CJK-safe UI) | Passed |
| Host EL1 unit, edge-case & `200,000`-iteration fuzz tests (`tests/test_lumix_vr.c`, ASan + UBSan) | Passed |
| Host EL0 fault-injection & readback-restoration lifecycle tests (`tests/test_lifecycle.c`, ASan + UBSan) | Passed |
| `zf-qemu` boot, Fenestra menu UI, live arming, `.sel` persistence & verbatim `Off` restoration | Passed |
| Real Nikon Zf C 3.01 camera hardware (Fenestra activation, cold-DRAM preflight, menu UI & `ZLVR.SEL` persistence) | Tested on real Nikon Zf C 3.01; multi-lens optical-VR exclusion & quantitative footage characterization not yet exhaustively tested |

## Disclaimer

This is an unofficial, independent project. It is **not affiliated with, authorised, or endorsed
by Nikon Corporation** or by the Fenestra / WonderLantern authors. "Nikon" and "Zf" are trademarks
of their owners and are used only to describe compatibility.

This repository contains no Nikon firmware, no decrypted or modified firmware images, and no
Nikon code; it contains only original source code, the minimal instruction words and addresses
needed to verify the bound sites, and documentation. You must supply your own camera and firmware.

The software is provided **as is, without warranty of any kind**. Modifying camera firmware
behaviour can void your warranty, damage data, or make the camera malfunction. You are solely
responsible for any use. Do not use it on a camera you cannot afford to have fail.

## License

Licensed under [CC BY-NC-SA 4.0](LICENSE) with the Fenestra Commercial Photography Permission in
[EXCEPTIONS.md](EXCEPTIONS.md). See [NOTICE.md](NOTICE.md) for attributions and disclosures.
