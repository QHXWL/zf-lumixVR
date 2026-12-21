<p align="right"><b>English</b> | <a href="README.zh-CN.md">简体中文</a></p>

# zf-lumixVR (`v0.4.0` — L3.2 Multi-Hook `zf-lumix-vr.wlm`)

Multi-hook, **observation-only** video IBIS telemetry and Lumix-inspired Shadow R6 stabilization module for the **Nikon Zf (firmware C 3.01)** running [WonderLantern/Fenestra](https://github.com/WonderLantern/Fenestra).

> [!WARNING]
> Firmware modules run with full system privileges and patch live firmware code in memory. Bugs or unexpected firmware states can freeze or crash the camera, corrupt a memory card, or require removing the battery to recover. Read the [Disclaimer](#disclaimer) before using this module.

> [!NOTE]
> **Strictly observation-only (`0` live actuator writes) in `v0.4.0` (`zf-lumix-vr.wlm`):** `v0.4.0` runs the 3-stage Lumix-inspired supervisory controller and Nikon-envelope R6 shadow planner purely in parallel with the stock IBIS telemetry stream. It **never** sends live actuator positioning commands (`D7`), so physical sensor stabilization remains 100% stock Nikon behavior. Earlier `v0.1.0–v0.3.0` releases (`D2 0x0F` gain-envelope series) remain available in [Releases](../../releases).

## Features

- **125 Hz / 250 Hz Multi-Hook Telemetry (`H1` + `H2` + `H3`)**: Uses an unused `BVRSVC` event flag bit with a μITRON cyclic timer (`8 ms / 125 Hz` default, `4 ms / 250 Hz` fast, or `Stock 24 ms`) to sample 8 kHz integrated gyroscope deltas, live dynamic travel spans, Hall sensor coordinates, accelerometer/orientation state, recording state, and unified CPU + Non-CPU lens focal length directly from the stock `D0` receive slot — with **zero** steady-state `F1`/`F2` RAM-read stalls.
- **Lumix-Inspired Shadow R6 Controller**: Clean-room 3-stage video IBIS supervisory model implementing Normal IS, Active IS, Boost IS, and **Auto (Lumix)** automatic detection (walking gait, tripod & thermal bias tracking, intentional pan / fast-pan release, portrait/landscape orientation handling, and `<= 80 mm` focal-length gating).
- **Nikon Mechanical Envelope Guard**: Enforces the Nikon Zf coupled octagonal XY travel envelope (`|X| <= L`, `|Y| <= L`, `|X| + |Y| <= 1.414 L`), translation-dependent roll limit, and 3-actuator coordinate clamp with smooth trajectory recovery and zero immediate reversals.
- **Fail-Closed Lifecycle & Verbatim Teardown**: Boots in `Off` (zero EL1 hooks installed) on every camera power cycle. Switching back to `Off` stops and deletes the cyclic timer, waits for drain, clears and readback-verifies cave magic, and restores and readback-verifies all three stock instruction words verbatim.

## How Close Is It to Real Lumix Video Stabilization?

Broadly, the shadow controller reproduces the adaptive stabilization behavior of Lumix video IBIS — changing its response according to handheld shake, walking gait, tripod stillness, intentional panning, and proximity to mechanical travel limits — while respecting Nikon's original coupled mechanical travel envelope and 125 µs receiver dynamics. It is a **Lumix-inspired clean-room implementation**, not a 1:1 firmware port.

Across **5,000 synthetic motion sequences** (`14–200 mm`, 50,000 total causal replays covering **1.2 billion** simulated 125 µs mechanical receiver ticks), `v0.4.0` (`L3.2`) reduces mean XY tracking error relative to the **Real Lumix** line from **18.410%** (Stock Nikon Zf Sport model, `r = 0.163`) and **16.166%** (`zf-lumixVR v0.3.0`, `r = 0.181`) down to **0.566%** at the default `8 ms` (`125 Hz`) cadence (`r = 0.996`, **32.5× closer**) and **0.342%** at `4 ms` (`250 Hz`, `r = 0.998`, **53.8× closer**):

![Causal Tracking Error vs. Real Lumix Line and Focal-Length Scaling](docs/images/rms-progression.png)

### Simulated Sensor Trajectory Overlays (`50 mm`)

The three real corpus waveforms below overlay the **Real Lumix** curve (solid green), **`zf-lumix-vr` v0.4.0 (L3.2 Default `8 ms` causal receiver)** (dashed blue), and **Stock Nikon Zf Sport `m=64` model** (dotted red) across Normal pan, Active walking, and Boost stationary hold:

![Simulated Sensor Trajectory Overlay: Real Lumix vs. zf-lumix-vr vs. Stock Zf Sport](docs/images/trajectory-overlay.png)

### Per-Mode Correlation to Real Lumix & Safety Invariants

![Per-Mode Similarity to Real Lumix and Mechanical Safety Verification](docs/images/mode-and-safety.png)

| Pipeline (100% Causal 125 µs Receiver) | All Mean % | Normal % | Active % | Boost % | Pearson `r` | `14 mm` | `24 mm` | `50 mm` | `135 mm` | `200 mm` | Outside Ticks | Reversals | Live `D7` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **Real Lumix (target baseline)** | **0.000** | **0.000** | **0.000** | **0.000** | **1.0000** | **0.000** | **0.000** | **0.000** | **0.000** | **0.000** | — | — | — |
| Stock Nikon Zf Sport (`m=64` model) | 18.410 | 18.880 | 17.763 | 18.587 | 0.1626 | 8.363 | 11.484 | 16.811 | 25.727 | 29.665 | — | — | — |
| `zf-lumixVR v0.3.0` (`D2 0x0F`) | 16.166 | 16.362 | 15.405 | 16.731 | 0.1810 | 5.803 | 8.344 | 13.225 | 23.586 | 29.871 | — | — | — |
| L3.1.1 Single-Hook (`24 ms`, `F1`/`F2`) | 1.981 | 1.595 | 2.383 | 1.965 | 0.9407 | 0.254 | 0.516 | 1.200 | 3.233 | 4.700 | 0 | 0 | 0 |
| L3.2 Stock Cadence (`24 ms`, live `D0`) | 1.445 | 1.152 | 1.757 | 1.425 | 0.9733 | 0.174 | 0.362 | 0.870 | 2.359 | 3.460 | 0 | 0 | 0 |
| **L3.2 Default (`8 ms / 125 Hz`)** | **0.566** | **0.462** | **0.654** | **0.581** | **0.9955** | **0.079** | **0.153** | **0.348** | **0.910** | **1.340** | **0** | **0** | **0** |
| **L3.2 Fast (`4 ms / 250 Hz`)** | **0.342** | **0.287** | **0.366** | **0.372** | **0.9984** | **0.046** | **0.089** | **0.203** | **0.538** | **0.834** | **0** | **0** | **0** |
| **L3.2 Auto (`8 ms`, 5,000 warm cases)** | **0.532** | — | — | — | **0.9813** | **0.099** | **0.206** | **0.472** | **0.657** | **1.228** | **0** | **0** | **0** |

Full benchmark breakdowns (including 60-run 6.0-second dynamic transition tests, 98,000-segment 3-axis Roll guard verification, and fractional callback timing tests) are documented in [docs/architecture-and-benchmarks.md](docs/architecture-and-benchmarks.md).

## Requirements

- **Nikon Zf** running firmware **C 3.01**.
- **Fenestra** from [WonderLantern/Fenestra](https://github.com/WonderLantern/Fenestra), version `v0.1.0-2-g67ca45f` (commit `67ca45f`), target `zf-c301`.
- An exFAT memory card with the `FENESTRA` folder that Fenestra uses.

## Install

1. Download `zf-lumix-vr.wlm` from the [Releases](../../releases) page.
2. Copy it into the `FENESTRA` folder on your memory card (`FENESTRA/zf-lumix-vr.wlm`).

On macOS, strip extended attributes and remove AppleDouble `._*` sidecar files so Fenestra's module directory scanner does not encounter stray metadata entries:

```sh
COPYFILE_DISABLE=1 cp -X zf-lumix-vr.wlm /Volumes/<CARD>/FENESTRA/zf-lumix-vr.wlm
find /Volumes/<CARD>/FENESTRA -name '._*' -delete
```

## Menu

Open the Fenestra menu on the camera and select **`Lumix Video VR`** (`Multi-hook 125Hz telemetry and Shadow R6`). All on-camera UI strings are ASCII English and verified CJK-font-safe.

| Control | Options | Description |
|---|---|---|
| **Mode** | `Off` (default), `Cal RX Passive`, `Full L3.2 Shadow R6` | Always starts in `Off` (no hooks installed) on every boot; no `.sel` file is persisted so the module remains fail-closed. |
| **Shadow Span** | `2000 cnt`, `4000 cnt`, `8000 cnt`, `12000 cnt`, `19200 full` | Upper XY count cap applied to the shadow R6 planner. |
| **Profile** | `Normal`, `Active`, `Boost`, `Auto (Lumix)` | Selects a fixed Lumix-inspired pole profile or automatic mode switching. |
| **Cadence** | `8 ms (125Hz)` (default), `4 ms (250Hz)`, `Stock (24ms)` | Controls the `H1` μITRON cyclic `D0` poll rate. |
| **Status** | Read-only live readout | Displays `Off stock OK` when disarmed, or live telemetry (`OBS LC`, fault flags, tick/sequence counters, cyclic stats, shadow gap, `Z` zero-`F1`/`F2` indicator, and active detector flags `W`/`T`/`P`/`F`/`C`/`R`). |

## How It Works

When armed in `Cal RX Passive` or `Full L3.2 Shadow R6`, the EL0 module verifies all preflight instruction words and the 32 KiB zeroed RX cave (`0x412D8000–0x412DFFFF`), uploads the freestanding AArch64 EL1 payload (`0` FP/SIMD/`x18` instructions), installs three single-instruction branch hooks (`0x40E829C8`, `0x40E86144`, `0x40E86A84`), and publishes the cave magic word. When switched back to `Off`, the module stops and deletes the cyclic timer, waits for drain, clears magic, and restores all three stock instructions verbatim with readback checks.

See [docs/architecture-and-benchmarks.md](docs/architecture-and-benchmarks.md) for hook sites, memory layout, coexistence details, and full test data.

## Build & Host Tests

### 1. Verify preimages and regenerate the EL1 payload

`--eg` takes a decrypted Zf C 3.01 EG payload that you extracted from your own firmware; no Nikon firmware is included here.

```sh
python3 tools/generate_payload.py --eg /path/to/zf-c301.eg.bin --verify-only
python3 tools/generate_payload.py --eg /path/to/zf-c301.eg.bin
```

### 2. Build `zf-lumix-vr.wlm` against a local Fenestra checkout

```sh
python3 tools/build_wlm.py \
  --fenestra /path/to/Fenestra \
  --eg /path/to/zf-c301.eg.bin
```

Or using Fenestra's SDK builder directly after generating `src/zf_lvr_payload.h`:

```sh
mkdir -p /path/to/Fenestra/modules/zf-lumix-vr
cp src/zf_lumix_vr.c src/zf_lvr_payload.h /path/to/Fenestra/modules/zf-lumix-vr/
cd /path/to/Fenestra
python3 host/build_sdk_module.py modules/zf-lumix-vr/zf_lumix_vr.c \
  --id zf-lumix-vr --target zf-c301 --optimize s --output-dir build/zf-lumix-vr
```

### 3. Run host unit tests (no camera or emulator required)

```sh
cc -std=c11 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all \
  -Isrc/cave tests/test_lumix_vr.c -o /tmp/test_lumix_vr && /tmp/test_lumix_vr
```

### 4. Run optional Unicorn ARM64 3-hook binary verification

```sh
python3 tests/verify_unicorn_lumix_vr.py --eg /path/to/zf-c301.eg.bin
```

## Test Status

| Verification layer | Status | Scope & Notes |
|---|---|---|
| Static pin & preimage check | **PASS** | 3/3 hook preimages + 4 RTOS/`BVRSVC` preimages + 32 KiB zero cave verified against stock C 3.01 EG. |
| `.wlm` package & register audit | **PASS** | `33,460 B`, `relocations = 0`, `entry_abi = 1`, `48` CJK-safe UI strings, `5,202` EL1 + `2,222` EL0 insns, `0` FP/SIMD/`x18`. |
| Host unit tests (ASan + UBSan) | **PASS** | 6/6 suites + 20,000-tick fuzz + 2,000 fast-`D0` replays clean under `-Wall -Wextra -Werror`. |
| Causal 50,000-replay benchmark | **PASS** | `0.566%` (`8 ms`, `r = 0.9955`), `0.342%` (`4 ms`, `r = 0.9984`), `0` outside ticks, `0` reversals, `0` live `D7`. |
| 3-axis Roll & timing edge suites | **PASS** | `98,000 / 98,000` randomized 3-axis segments (`1–25 ms`) clean; `0 ms` drift across jittered fractional callbacks. |
| Unicorn ARM64 3-hook emulation | **PASS** | 4/4 binary suites covering unarmed passthrough, `H1` cyclic lifecycle/teardown, `H2` fast-`D0` + `POSTSERV` + Non-CPU focal, and `H3` `f8` bypass. |
| `zf-qemu` full-system lifecycle | **PASS** | Armed `H1`+`H2`+`H3` (`cycid = 32`, `509` cyclic ticks, `525` `D0` callbacks, `1,052` `f8` bypasses), clean `Off` teardown to `cycid = 0`, `magic = 0`, verbatim restore. |
| Real Nikon Zf C 3.01 hardware | **Not yet tested** | Physical-camera execution, real-world `D0` bus load at `125 Hz`/`250 Hz`, live Hall/gyro scaling, and real optical footage comparison have **not** been tested on hardware yet. |

## Disclaimer

This is an unofficial, independent project. It is **not affiliated with, authorised, or endorsed by Nikon Corporation**, Panasonic Holdings Corporation, or by the Fenestra / WonderLantern authors. "Nikon" and "Zf" are trademarks of their owners and are used only to describe compatibility; "Panasonic" and "Lumix" are used only to describe the adaptive stabilization principles that inspired this clean-room implementation.

This repository contains no Nikon or Panasonic firmware, no decrypted or modified firmware images, and no vendor code; it contains only original source code, the minimal instruction words and addresses needed to verify the bound sites, procedurally generated benchmark graphs under `docs/images/`, and documentation. You must supply your own camera and firmware.

The software is provided **as is, without warranty of any kind**. Modifying camera firmware behaviour can void your warranty, damage data, or make the camera malfunction. You are solely responsible for any use. Do not use it on a camera you cannot afford to have fail.

## License

Licensed under Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International ([LICENSE](LICENSE)), with the Fenestra Commercial Photography Permission ([EXCEPTIONS.md](EXCEPTIONS.md)). See [NOTICE.md](NOTICE.md) for attribution and third-party disclosures.
