<p align="right"><b>English</b> | <a href="README.zh-CN.md">简体中文</a></p>

# zf-lumixVR (`v0.4.4` — L3.2 Multi-Hook `zf-lumix-vr.wlm`)

Multi-hook, **observation-only** video IBIS telemetry and Lumix-inspired Shadow R6 stabilization module for the **Nikon Zf (firmware C 3.01)** running [WonderLantern/Fenestra](https://github.com/WonderLantern/Fenestra).

> [!WARNING]
> Firmware modules run with full system privileges and patch live firmware code in memory. Bugs or unexpected firmware states can freeze or crash the camera, corrupt a memory card, or require removing the battery to recover. Read the [Disclaimer](#disclaimer) before using this module.

> [!NOTE]
> **Strictly observation-only (`0` live actuator writes) in `v0.4.4` (`zf-lumix-vr.wlm`):** `v0.4.4` runs the 3-stage Lumix-inspired supervisory controller and Nikon-envelope R6 shadow planner purely in parallel with the stock IBIS telemetry stream. It **never** sends live actuator positioning commands (`D7`), so physical sensor stabilization remains 100% stock Nikon behavior. Earlier `v0.1.0–v0.3.0` releases (`D2 0x0F` gain-envelope series) remain available in [Releases](../../releases).

## Features

- **Configurable Multi-Hook Telemetry (`H1` + `H2` + `H3`)**: Starts in **`Stock (24ms)`** cadence by default (zero extra cyclic timer bus load) and optionally enables a μITRON cyclic timer (`8 ms / 125 Hz` or `4 ms / 250 Hz` on an unused `BVRSVC` event flag bit) in `Full L3.2 Shadow R6` to sample 8 kHz integrated gyroscope deltas, asymmetric live dynamic travel spans, Hall sensor coordinates, accelerometer/orientation state, recording state, and unified CPU + Non-CPU lens focal length directly from the stock `D0` receive slot.
- **Lumix-Inspired Shadow R6 Controller**: Clean-room 3-stage video IBIS supervisory model implementing Normal IS, Active IS, Boost IS (including the exact `140–240 mm` telephoto taper), and **Auto (Lumix)** automatic detection (walking gait, tripod & thermal bias tracking, intentional pan / fast-pan release, portrait/landscape orientation handling, and `<= 80 mm` focal-length gating).
- **Nikon Mechanical Envelope Guard & Rapid Photo ↔ Video Resilience**: Enforces the Nikon Zf coupled octagonal XY travel envelope with live asymmetric `(span_x, span_y)` support (`|X| <= Lx`, `|Y| <= Ly`, `|X| + |Y| <= 1.414 L`), translation-dependent roll limit, and 3-actuator coordinate clamp with smooth trajectory recovery and zero immediate reversals. During Photo mode or rapid Photo ↔ Video lever flicks, `H1`/`H2`/`H3` pause cleanly (zero `F1`/`F2`/`D0` bus churn) and smoothly reseed Shadow R6 on Video re-entry.
- **Persistent Settings, Reboot Auto-Arm, Error Reset/Retry & Verified Teardown**: Persists `Mode`, `Shadow Span`, `Profile`, and `Cadence` in `/FENESTRA/ZLVR.SEL` (`zf-lumix-vr m=<0..2> s=<0..4> p=<0..3> c=<0..2>`), showing `Arming...` / `Wait idle...` during boot auto-arm, yielding bounded busy-idle polls back to `ST_POLL` with automatic retry, and verifying live cave magic periodically via RW PA. Before arming, verifies all 12 stock preimage words and checks cave word 0 against foreign module magic words before overwriting all `24,648 B` of the cave. On any error, press **`OK`** on **`Status`** (or switch `Mode`) to reset and retry cleanly — including retrying verified teardown if a `HOLD` restore error occurs. On `Off` or module `STOP`, retires the cyclic timer via direct `del_cyc`, waits for bounded quiescence, clears and readback-verifies cave magic, and restores all three stock instruction words verbatim.

## How Close Is It to Lumix Video Stabilization?

Broadly, the shadow controller reproduces the adaptive stabilization behavior of Lumix video IBIS — changing its response according to handheld shake, walking gait, tripod stillness, intentional panning, and proximity to mechanical travel limits — while respecting Nikon's original coupled mechanical travel envelope and 125 µs receiver dynamics. It is a **Lumix-inspired clean-room implementation**, not a 1:1 firmware port.

Across **5,000 synthetic motion sequences** (`14–200 mm`, 50,000 total causal replays at full `19,200`-count span covering **1.2 billion** simulated 125 µs mechanical receiver ticks), `L3.2` reduces mean XY tracking error relative to the firmware-backed **Lumix Reference** baseline from **18.410%** (Stock Nikon Zf Sport model, `r = 0.163`) and **16.166%** (`zf-lumixVR v0.3.0`, `r = 0.181`) down to **1.445%** at `Stock (24 ms)` (`r = 0.973`), **0.566%** at `8 ms` (`125 Hz`, `r = 0.996`, **32.5× lower model error**), and **0.342%** at `4 ms` (`250 Hz`, `r = 0.998`, **53.8× lower model error**):

![Causal Tracking Error vs. Lumix Reference and Focal-Length Scaling](docs/images/rms-progression.png)

### Simulated Sensor Trajectory Overlays (`50 mm`, Full `19,200` Span)

The three corpus waveforms below overlay the firmware-backed **Lumix Reference** curve (solid green), **`zf-lumix-vr` L3.2 (`8 ms` causal receiver)** (dashed blue), and **Stock Nikon Zf Sport `m=64` model** (dotted red) over the full `0.0–3.0 s` window across Normal pan (`#403`, X-axis), Active walking (`#3603`, Y-axis), and Boost handheld drift hold (`#4203`, X-axis):

![Simulated Sensor Trajectory Overlay: Lumix Reference vs. zf-lumix-vr vs. Stock Zf Sport](docs/images/trajectory-overlay.png)

### Per-Mode Correlation to Lumix Reference & Host Safety Invariants

![Per-Mode Similarity to Lumix Reference and Host Safety Verification](docs/images/mode-and-safety.png)

### Closed-Loop Frequency Response (`0.05–10 Hz`, `50 mm`)

Small-signal sinusoidal sweeps through verbatim `src/cave/l3_cave.c` (`v0.4.4`) + the 125 µs causal receiver match the 3-stage **Lumix Stock Reference** magnitude response within **`0.11–0.12 dB` MAE** across `0.1–10 Hz` in Normal (`0.458 Hz`), Active (`0.229 / 0.381 Hz`), and Boost (`0.019 / 0.381 Hz`) — compared to **`2.38–3.04 dB`** for Stock Nikon Zf Sport (`1.40 Hz`):

![Stabilization Frequency Response: Lumix Stock vs. zf-lumix-vr v0.4.4 vs. Stock Nikon Zf](docs/images/frequency-response.png)

### Focal-Length Pole Adaptation (`14–240 mm`) & Coupled Octagonal Envelope

Bit-exact stage-1 resting cutoff parity across `14–240 mm` (including Active's `14–50 mm` wide-angle ramp and Boost's `140–240 mm` telephoto taper) alongside a `135 mm` Boost 2D diagonal whip showing `1:1` Lumix tracking inside the envelope and clean `45°` bevel protection (`|X| + |Y| <= 27,154`, `0` outside ticks):

![Focal-Length Pole Adaptation and 2D Coupled Octagonal Envelope](docs/images/focal-cutoff-and-taper.png)

### Auto (Lumix) 12-Second Multi-Phase Timeline & Photo ↔ Video Switch

Continuous 6-phase execution through `v0.4.4` `Auto (Lumix)` (Tripod Lock → Handheld → `2 Hz` Walking → Pan Release & Stop → Photo `L1` Standby → Video Hall Reseed) showing both sensor trajectory and live supervisory multiplier `I` overlaid on the **Lumix Stock Auto Reference**:

![Auto Lumix Multi-Phase Timeline and Photo-Video Switch](docs/images/auto-mode-timeline.png)

### All 25 Motion Families vs. Lumix Stock Reference

Across every single one of the 25 benchmark motion families (`200` cases/family, `14–200 mm`), `L3.2` collapses tracking error from `2.4–37.7%` (Stock Sport) to `0.05–1.47%` (up to **`92×` closer** to Lumix Reference on Slow Pan and **`88×` closer** on Creep):

![All 25 Real-World Motion Families: Error vs. Lumix Stock Reference](docs/images/family-25-comparison.png)

### 3-Axis Roll Stabilization & Portrait (`90°`) Orientation Adaptation

Under coupled XY motion and Dutch banking (`50 mm` Boost), `zf-lumix-vr` tracks Lumix's `95 mHz` Roll response within **`0.20%` RMS** versus **`5.51%`** for Stock Nikon Zf Roll (`27.5×` closer, respecting Nikon's dynamic Roll bound `<= 11,059 cnt`), while `POSTSERV` gravity orientation automatically swaps the `960‰` walking vertical pan floor from Y to X in portrait (`90° CCW`) shooting:

![3-Axis Roll Stabilization and Portrait Orientation Adaptation](docs/images/roll-and-portrait.png)

### Extreme Dynamic Cases: Whip-Pan, Telephoto Reversals & Tremor-on-Pan

Full `0.0–3.0 s` trajectories across `50 mm` Whip-Pan + Abrupt Stop (`0.22%` vs. `6.17%` Sport — **`28×` closer**), `135 mm` Telephoto Double Reversal S-Turn (`0.93%` vs. `13.1%` Sport — **`14×` closer**, `0` boundary reversals), and `24 mm` `2.6 Hz` Handheld Tremor on Slow Pan (`0.11%` vs. `3.82%` Sport — **`35×` closer**):

![Extreme Dynamic Cases: Whip-Pan, Telephoto Reversals, and Tremor-on-Pan](docs/images/whip-and-reversal.png)

### Polling Cadence Scaling (`24 ms` / `8 ms` / `4 ms`) & Cold-Start / Thermal Bias Parity

Direct comparison of all three menu cadences on a fast shake + pan transient (`Stock 24 ms` `1.45%` → `8 ms` `0.49%` → `4 ms` `0.22%` vs. Stock Sport `5.21%`) alongside `Auto (Lumix)`'s exact `1.84 s` `PowOn` soft-start ramp (`770 → 1000‰`, `0 ms` error) and adaptive `+450 LSB` stationary thermal gyro drift lock (`+439 LSB`, `97.6%`):

![Polling Cadence Scaling and Cold-Start / Thermal Bias Parity](docs/images/cadence-and-span-tradeoff.png)

| Pipeline (100% Causal 125 µs Receiver, `19,200` Full Span) | All Mean % | Normal % | Active % | Boost % | Pearson `r` | `14 mm` | `24 mm` | `50 mm` | `135 mm` | `200 mm` | Outside Ticks | Reversals | Live `D7` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **Lumix Reference (firmware-backed baseline)** | **0.000** | **0.000** | **0.000** | **0.000** | **1.0000** | **0.000** | **0.000** | **0.000** | **0.000** | **0.000** | — | — | — |
| Stock Nikon Zf Sport (`m=64` model) | 18.410 | 18.880 | 17.763 | 18.587 | 0.1626 | 8.363 | 11.484 | 16.811 | 25.727 | 29.665 | — | — | — |
| `zf-lumixVR v0.3.0` (`D2 0x0F`) | 16.166 | 16.362 | 15.405 | 16.731 | 0.1810 | 5.803 | 8.344 | 13.225 | 23.586 | 29.871 | — | — | — |
| L3.1.1 Single-Hook (`24 ms`, `F1`/`F2`) | 1.981 | 1.595 | 2.383 | 1.965 | 0.9407 | 0.254 | 0.516 | 1.200 | 3.234 | 4.700 | 0 | 0 | 0 |
| L3.2 Stock Default (`24 ms`, live `D0`) | 1.445 | 1.152 | 1.757 | 1.425 | 0.9733 | 0.174 | 0.362 | 0.870 | 2.359 | 3.460 | 0 | 0 | 0 |
| **L3.2 `8 ms` (`125 Hz`)** | **0.566** | **0.462** | **0.654** | **0.581** | **0.9955** | **0.079** | **0.153** | **0.348** | **0.910** | **1.340** | **0** | **0** | **0** |
| **L3.2 `4 ms` (`250 Hz`)** | **0.342** | **0.287** | **0.366** | **0.372** | **0.9984** | **0.046** | **0.089** | **0.203** | **0.538** | **0.834** | **0** | **0** | **0** |
| **L3.2 Auto (`8 ms`, warm vs. Normal)** | **0.532** | — | — | — | **0.9813** | **0.099** | **0.206** | **0.472** | **0.657** | **1.228** | **0** | **0** | **0** |

> [!NOTE]
> The table above reflects the full `19,200`-count span benchmark and warmed startup ramp (`PowOn = 1000`). At the conservative menu default span (`4,000 cnt`), warm `8 ms` error is `1.708%` (Normal), `5.191%` (Active), `2.753%` (Boost), and `1.778%` (Auto); cold-start Auto during the initial 3-second ramp scores `4.797%` against a pre-warmed target. See [docs/architecture-and-benchmarks.md](docs/architecture-and-benchmarks.md) for the full sensitivity, gait-detection, and dynamic-transition tables.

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
| **Mode** | `Off` (default), `Cal RX Passive`, `Full L3.2 Shadow R6` | Saved in `/FENESTRA/ZLVR.SEL` (`m=0..2`) along with `s=`, `p=`, `c=`; restores on boot and auto-arms when saved non-Off. |
| **Shadow Span** | `2000 cnt`, `4000 cnt` (default), `8000 cnt`, `12000 cnt`, `19200 full` | Upper XY count cap applied to the shadow R6 planner (combined with live dynamic RX span when available). |
| **Profile** | `Normal`, `Active`, `Boost`, `Auto (Lumix)` (default) | Selects a fixed Lumix-inspired pole profile or automatic mode switching. |
| **Cadence** | `Stock (24ms)` (default), `8 ms (125Hz)`, `4 ms (250Hz)` | Controls the `H1` μITRON cyclic `D0` poll rate (`Stock (24ms)` creates no cyclic timer; `Cal RX Passive` never creates one). |
| **Status** | Interactive live readout / retry action | Shows `Off stock OK` when disarmed, `Arming...` / `Wait idle...` while auto-arming on boot, compact live telemetry `L<lc> F<2hex> <Z\|-><V\|P> D:<det\|-> T<t> N<n> K<k> G<g> C<0\|1>` (`V` = Video active, `P` = Photo standby; auto-refreshes when changed and checks live cave magic), or `ERR s<st> r<res> [HOLD] OK:retry` on error. Press `OK` on `Status` to refresh telemetry or reset and retry after an error. |

## How It Works

When armed in `Cal RX Passive` or `Full L3.2 Shadow R6`, the EL0 module verifies all 12 stock preflight instruction words and checks cave word 0 (`0x412D8000`) against foreign module magic words (safely reclaiming stale own magic on warm reboot only after proving all 3 hooks verbatim stock), uploads the full `24,648 B` freestanding AArch64 EL1 payload (`.hdr` + zeroed `.state` + `.text` + `.rodata`, `0` FP/SIMD/`x18` instructions), installs three single-instruction branch hooks (`0x40E829C8`, `0x40E86144`, `0x40E86A84`), and publishes the cave magic word. During Photo mode (`[0x0A03E5C3F8] == 0`) or rapid Photo ↔ Video lever switches, `H1` pauses `D0` pushes without timer create/delete churn, `H2` pauses `F1`/`F2` acquisition and cleanly reseeds Shadow R6 on Video re-entry, and `H3` passes all sleeps through untouched. When switched back to `Off` (or on module `STOP`), `H1` retires any active cyclic timer via direct `del_cyc`, EL0 confirms `cycid == 0` and idle `cyc_state` (latching an explicit error without dropping ownership if `del_cyc` fails), clears and verifies magic, waits for bounded quiescence, and restores all three stock instructions verbatim with readback checks.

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
cp src/zf_lumix_vr.c src/zf_lvr_payload.h src/zf_sel.h /path/to/Fenestra/modules/zf-lumix-vr/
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
| Static pin & preimage check | **PASS** | 3/3 hook preimages + 9 RTOS/`BVRSVC` preimages (12 total) + 32 KiB zero cave verified against stock C 3.01 EG. |
| `.wlm` package & register audit | **PASS** | `42,820 B`, `relocations = 0`, `entry_abi = 1`, `55` CJK-safe UI strings, `5,618` EL1 + `4,048` EL0 insns, `0` FP/SIMD/`x18`. |
| Host EL1 unit tests (ASan + UBSan) | **PASS** | 8/8 suites (including cold Photo boot, 6× rapid Video ↔ Photo lever flicks, transient cal F2 retry, Boost `144 mm`, asymmetric span, zero-delta streak, fallback backoff & recovery) + 20,000-tick fuzz clean under `-Wall -Wextra -Werror`. |
| Host EL0 lifecycle & fault tests | **PASS** | 7/7 sanitized suites covering warm-reboot stale own-magic reclaim, `Arming...`/`Wait idle...` bounded idle yield & auto-retry, `ST_SETTLE` UI-event honoring, early-boot `card.files` retry, periodic live `ZV`/`-P` diag & magic-loss rollback via RW PA, zero choice-row overwrites, and `OK:retry`/`HOLD` teardown. |
| Causal 50,000-replay benchmark | **PASS** | `1.445%` (`24 ms`), `0.566%` (`8 ms`, `r = 0.9955`), `0.342%` (`4 ms`, `r = 0.9984`), `0` outside ticks, `0` reversals, `0` live `D7`. |
| 3-axis Roll & timing edge suites | **PASS** | `98,000 / 98,000` randomized 3-axis segments (`1–25 ms`) clean; `0 ms` drift across jittered fractional callbacks. |
| Unicorn ARM64 3-hook emulation | **PASS** | 6/6 binary suites covering unarmed passthrough, strict `H3` RAM-window filtering, `CAL_PASSIVE` zero-timer rule, direct `del_cyc` fault injection (`E_CTX`/`E_NOEXS`/`sta_cyc` rollback), `H2` fast-`D0` + `POSTSERV` + Non-CPU focal, and rapid Photo ↔ Video switch gating (`BVRSVC` state `6` + Hall reseed). |
| `zf-qemu` full-system lifecycle | **PASS (lifecycle only)** | Verified Stock `24 ms` default (`cycid = 0`, backoff `io_fail = 7`), live `8 ms` switch (`cycid = 32`, `cyc_ticks = 693`, `cyc_d0 = 610`, live UI `L5 F06 - D:- T289 N0 K0 G0 C1`), and clean `Off` teardown (`cycid = 0`, `cyc_state = 0`, `magic = 0`, verbatim 3-hook restore). Note: the BVR9 MCU peer is absent in `zf-qemu`, so `seq = 0` in emulation. |
| Real Nikon Zf C 3.01 hardware | **Not yet tested** | Physical-camera execution, live BVR9 `D0` telemetry & bus load at `125 Hz`/`250 Hz`, Hall/gyro scaling across lenses, and optical video stabilization performance have **not** been tested on hardware yet. |

## Disclaimer

This is an unofficial, independent project. It is **not affiliated with, authorised, or endorsed by Nikon Corporation**, Panasonic Holdings Corporation, or by the Fenestra / WonderLantern authors. "Nikon" and "Zf" are trademarks of their owners and are used only to describe compatibility; "Panasonic" and "Lumix" are used only to describe the adaptive stabilization principles that inspired this clean-room implementation.

This repository contains no Nikon or Panasonic firmware, no decrypted or modified firmware images, and no vendor code; it contains only original source code, the minimal instruction words and addresses needed to verify the bound sites, procedurally generated benchmark graphs under `docs/images/`, and documentation. You must supply your own camera and firmware.

The software is provided **as is, without warranty of any kind**. Modifying camera firmware behaviour can void your warranty, damage data, or make the camera malfunction. You are solely responsible for any use. Do not use it on a camera you cannot afford to have fail.

## License

Licensed under Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International ([LICENSE](LICENSE)), with the Fenestra Commercial Photography Permission ([EXCEPTIONS.md](EXCEPTIONS.md)). See [NOTICE.md](NOTICE.md) for attribution and third-party disclosures.
