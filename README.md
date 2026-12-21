<p align="right"><b>English</b> | <a href="README.zh-CN.md">简体中文</a></p>

# zf-lumixVR — Video-Oriented Movie Sport Mechanical IBIS Envelope for Non-VR Lenses on the Nikon Zf

A standalone [Fenestra](https://github.com/WonderLantern/Fenestra) `.wlm` module for the **Nikon Zf, firmware C 3.01** (module file `zf-lumix-vr.wlm`, module id `zf-lumix-vr`) that replaces **Movie Sport** mechanical sensor stabilization on **Non-VR lenses** with a video-oriented supervisory gain envelope and `BVR9` base-mode selector — without modifying `BVR9` MCU flash, hardware clock frequencies, VCM structural notch filters, or inner coil servo loops.

| Profile (menu **Lumix Video VR**) | Behavior in Movie Sport (Non-VR lenses only) |
|---|---|
| `Off (Stock Sport)` | Unpatches all four hooks, clears cave activation magic, resyncs stock `D2`, and leaves stock Movie Sport (`1.40 Hz` cutoff, `25%` knee) untouched |
| `Video Normal (BIS Mov)` (default) | `480 ms` monotonic soft-entry (`85% -> 100%`, zero dip), stepped resting pole (`0.466 -> 0.233 Hz` across `140..200 mm`), `60%` proportional stroke-centering knee (`960`), `70%` / `48 ms` anti-snap end-stop cushion (`-2 / +1` slew to `940`), and bumpless `-1 / 8 ms` slewed pan follow (`900`) |
| `Active I.S. (Walk)` | Fine resting pole (`0.758 -> 0.466 -> 0.233 Hz` across `14..29+ mm`), stronger `60%` stroke-centering pull (`930` X/Y, `940` Roll), `2x` faster pan entry slew (`-2 / 8 ms`), and timed-crossing (`160..1064 ms`, `2.0 s` hold) amplitude-qualified walking detection (`960 -> 900` across `50..70 mm`) |
| `Boost I.S. (Hold Env)` | `0.214 Hz` stock-MCU resting pole floor (`m = 255`, `93.8%` knee, `140..240 mm` telephoto taper to `0.233 Hz`), unified `110`-count slow-pan recognition, early whip-pan cliff prediction, and two-speed (`-1 / 16 ms` gentle, `-1 / 8 ms` strong) pan release |

| Base Mode | Underlying `BVR9` resting pole & velocity-gain knee |
|---|---|
| `Normal 0.60Hz + 42Hz Env` | Mode `0x01` (`0.602 Hz` X/Y resting cutoff, `75.0%` velocity-gain knee) + independent per-axis `D2` weights & `42 Hz` `f_eff(t)` |
| `Active 1.01Hz + 42Hz Env` | Mode `0x02` (`1.011 Hz` X/Y resting cutoff, `50.0%` velocity-gain knee) + independent per-axis `D2` weights & `42 Hz` `f_eff(t)` |
| `Direct 0x0F + 42Hz Env` (default) | Profile-specific focal-adaptive `0x0F` scalar: `m = 215..252` (`0.466 -> 0.233 Hz` across `140..200 mm`) in Video Normal, `m = 168..252` (`0.758 -> 0.466 -> 0.233 Hz` across `14..29+ mm`) in Active I.S., and `m = 255..252` (`0.214 -> 0.233 Hz` across `140..240 mm`) in Boost I.S., with staged anti-cliff `m` slewing & rate-limited `C^0`-continuous `D0`/`D2` per-axis weights |

> [!WARNING]
> Firmware modules run with full privileges inside the camera firmware. A fault can freeze or
> crash the camera, corrupt a memory card, or require removing the battery. You use it at your
> own risk; see [Disclaimer](#disclaimer).

## Features

- **Strictly Non-VR Lens Movie Sport Only**: Every hook enforces the same fail-closed predicate — active **only** when the camera is in **Movie mode**, resolved active VR is **Sport**, both optical-VR capability bits are zero, and a confirmed **Non-VR lens** (populated non-VR Z-mount or FTZ CPU lens, or explicit non-CPU manual/cinema lens) is attached. Photo Normal, Photo Sport, Video Normal, Video VR Off, and any optical-VR Z/FTZ lens remain **100% stock**.
- **Profile-Matched Focal Resting Poles & Slewed Per-Axis `D2` Velocity Weights**: Uses dual clean-room stepped (Video Normal / Boost) and fine (Active I.S.) cutoff curves to invert stock `BVR9`'s `0x0002A366` law (`0.466 -> 0.233 Hz` across `140..200 mm` in Video Normal, `0.758 -> 0.233 Hz` across `14..29+ mm` in Active I.S., `0.214 -> 0.233 Hz` in Boost I.S.), slews independent 8-bit X/Y (`<= 16` counts/update) and 4-bit Roll (`TXslot[10]`, including Roll-only refresh triggers) `D2` weights via hardware-safe `cmd 18` refreshes (`48/72 ms`), and fuses `BVR9`'s live `1 kHz` raw-gyro motion state (`RXslot+0x10/+0x28/+0x40 & 0x0F`) with deconvolved `125.0 Hz` (`8.000 ms`) Hall telemetry.
- **Three Selectable Supervisory Envelopes**: Switch on-camera between `Video Normal (BIS Mov)`, `Active I.S. (Walk)`, `Boost I.S. (Hold Env)`, and `Off (Stock Sport)` without rebooting (zooming adjusts `Base` continuously without resetting controller state).
- **Per-Axis Focus-Point VR Pan Taper & Bidirectional Continuous Slew**: Optional independent `(dx, dy)` tapering of off-center Focus-Point VR AF-box offsets during video pans, with `PowOn`-independent symmetric per-axis slew (`<= 2.29%` per frame both into pans and back to `100%`) synchronized across both `D0` and `D2` frames.
- **Readback-Verified Reversibility**: Selecting `Off (Stock Sport)` or stopping Fenestra clears and readback-verifies the cave activation magic first, restores and readback-verifies all four patched `.text` instructions before releasing ownership, invalidates `BVRSVC` command deduplication flags, and emits a stock `cmd 18` resync when cached.

## Lumix-Inspired Design (Not a 1:1 Port)

> [!NOTE]
> **In short:** `zf-lumixVR` is based on the same video stabilization principles as Lumix — adaptive panning, progressive recentering, end-stop cushioning, and walking compensation — recreated within Nikon's existing IBIS system. Because the underlying hardware and inner control loops are different, it will not behave identically; the goal is to get as close as possible to a Lumix-style video stabilization feel without modifying Nikon's `BVR9` MCU firmware.

Lumix video stabilization uses adaptive control that changes its response depending on camera movement, intentional panning, and how close the sensor is to its mechanical travel limits. `zf-lumixVR` recreates that behavior using an original clean-room supervisory algorithm while retaining Nikon's original mechanical stabilization hardware and inner `8 kHz` VCM control loop. The primary architectural difference is that Lumix adjusts its multi-stage integrator filters directly, whereas `zf-lumixVR` drives Nikon's existing `BVR9` stabilization through base-mode selection (`0x0F` / `0x01` / `0x02`) and dynamic per-axis / effective-focal gain adjustment. Accordingly, this module is a **Lumix-inspired supervisory implementation rather than a 1:1 port**.

## Control-System Scope & Limitations

`zf-lumixVR` operates strictly through `BVRSVC`'s existing `SIO inst7` supervisory packet fields (`D2`/`D3` mode & 5-axis weights, `D0` `f_eff(t)` & Focus-Point offsets, and `RXslot` telemetry) without modifying `BVR9` MCU firmware:

- **Stock-MCU Pole Floor & Filter Order**: Without modifying `BVR9` MCU firmware, `BVR9` runs its native 1-stage (`6 dB/oct`) `8 kHz` leaky integrator (`0x24527`), whose lowest resting X/Y cutoff at maximum `0x0F` scalar `m = 255` is **`0.214 Hz`** (`k = 11`, $\tau = 0.745\text{ s}$ — `6.55x` longer than stock Sport's `1.400 Hz`, though higher than a `0.019 Hz` 3-stage `18 dB/oct` native cascade).
- **Roll Resting Pole**: In stock `BVR9` factory tables, Roll's resting cutoff has zero `m`-slope and remains fixed at `1.400 Hz` (`k = 72`), though Roll pan velocity weight (`TXslot[10]`) is modulated during active Roll pans.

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

At activation, the module preflight-checks four stock C 3.01 `BVRSVC` instruction words, uploads a freestanding `9,128 B` integer-only EL1 supervisory payload into unused DRAM-backed RX cave `0x412D0000..0x412D3FFF` (`16 KiB`), verifies two consecutive `BVRSVC` idle passes, and installs four single-instruction `B` trampolines (`0x40E81D40`, `0x40E8464C`, `0x40E85920`, `0x40E85220`) with readback verification prior to publishing the cave activation magic. All four hooks run synchronously on the single `BVRSVC` task and have zero address overlap with [zf-topscreen](https://github.com/QHXWL/zf-topscreen), [zf-burst-precapture](https://github.com/QHXWL/zf-burst-precapture), and [zf-crop](https://github.com/QHXWL/zf-crop). See [docs/lumix-video-vr.md](docs/lumix-video-vr.md) for architecture details and address tables.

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

3. Run standalone host unit, `200,000`-iteration fuzz, closed-loop `8 kHz` / `1 kHz` mechanical plant, and EL0 fault-injection lifecycle tests (no camera or emulator required):
   ```sh
   mkdir -p build
   cc -std=c11 -Wall -Wextra -Werror -DZF_LVR_HOST \
      -fsanitize=address,undefined -fno-sanitize-recover=all \
      src/cave/lvr_cave.c tests/test_lumix_vr.c -o build/test_lumix_vr
   ./build/test_lumix_vr

   cc -std=c11 -Wall -Wextra -Werror -DZF_LVR_HOST \
      -fsanitize=address,undefined -fno-sanitize-recover=all \
      src/cave/lvr_cave.c tests/test_closed_loop.c -lm -o build/test_closed_loop
   ./build/test_closed_loop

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
| Host closed-loop `8 kHz` / `1 kHz` mechanical IBIS plant & 10-scenario anti-jerk suite (`tests/test_closed_loop.c`, ASan + UBSan) | Passed |
| Host EL0 fault-injection & readback-restoration lifecycle tests (`tests/test_lifecycle.c`, ASan + UBSan) | Passed |
| `zf-qemu` boot, Fenestra menu UI, live arming, `.sel` persistence & verbatim `Off` restoration | Passed |
| Real Nikon Zf C 3.01 camera hardware (Fenestra activation, cold-DRAM preflight, menu UI & `ZLVR.SEL` persistence) | Verified on real Nikon Zf C 3.01 on prior release; `v0.3.0` on-camera video footage, multi-lens optical-VR exclusion & quantitative stability characterization not yet exhaustively tested |

## Disclaimer

This is an unofficial, independent project. It is **not affiliated with, authorised, or endorsed
by Nikon Corporation**, **Panasonic Holdings Corporation**, or by the Fenestra / WonderLantern
authors. "Nikon" and "Zf" are trademarks of their owners and are used only to describe
compatibility. "Panasonic" and "Lumix" are trademarks of their owners and are referenced only to
describe the adaptive video stabilization concepts that inspired this clean-room supervisory
implementation, not to claim functional equivalence or a 1:1 port.

This repository contains no Nikon or Panasonic firmware, no decrypted or modified firmware images,
and no Nikon or Panasonic code; it contains only original source code, the minimal instruction
words and addresses needed to verify the bound sites, and documentation. You must supply your own
camera and firmware.

The software is provided **as is, without warranty of any kind**. Modifying camera firmware
behaviour can void your warranty, damage data, or make the camera malfunction. You are solely
responsible for any use. Do not use it on a camera you cannot afford to have fail.

## License

Licensed under [CC BY-NC-SA 4.0](LICENSE) with the Fenestra Commercial Photography Permission in
[EXCEPTIONS.md](EXCEPTIONS.md). See [NOTICE.md](NOTICE.md) for attributions and disclosures.
