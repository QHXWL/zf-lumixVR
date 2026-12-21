<p align="right"><b>English</b> | <a href="architecture-and-benchmarks.zh-CN.md">简体中文</a></p>

# Architecture & Benchmark Verification

Technical overview and verified simulation/emulation data for **`zf-lumix-vr` v0.4.0 (L3.2 Multi-Hook)** on **Nikon Zf C 3.01** (`zf-c301`).

## 1. Hook Sites & Memory Map

`zf-lumix-vr` (`v0.4.0`) occupies the 32 KiB stock-zeroed DRAM RX cave **`0x412D8000–0x412DFFFF`** (`8` pages; `22,920 B` payload, `5,202` AArch64 instructions, `0` FP/SIMD/`x18` instructions) and installs three single-instruction branch hooks in `BVRSVC`:

| Hook | VA | Stock Preimage | Role | Lock State |
|---|---:|---:|---|---|
| **H1** | `0x40E829C8` | `0x37100093` (`tbnz w19, #2, ...`) | Unused `BVRSVC` event flag bit `1` dispatcher + μITRON cyclic timer (`acre_cyc`/`sta_cyc`/`stp_cyc`/`del_cyc`) pushing idle `D0 00` polls (`8 ms` / `4 ms` / `Stock`). | Unlocked (before `vrLockObj`) |
| **H2** | `0x40E86144` | `0x97FFEB07` (`bl 0x40E80D60`) | `D0 00` RX completion hook consuming 8 kHz integrated gyro deltas (`RXslot+0x22/+0x24/+0x3A/+0x3C/+0x52`), dynamic span (`+0x12/+0x2A`), Hall (`+0x14/+0x2C/+0x44`), `POSTSERV` accelerometer/orientation, recording state, and CPU + Non-CPU focal length. | Unlocked (SIO7 completion task) |
| **H3** | `0x40E86A84` | `0x97FFFD8B` (`bl 0x40E860B0`) | `V1` `f8` sleep filter (`5/20 ms -> 0 ms`) restricted strictly to L3's own RAM-window fallback callbacks; stock sleeps pass through untouched. | Unlocked |

Additional verified stock RTOS/`BVRSVC` entry preimages checked before arming: `0x40E82F4C` (`0xF81B0FFA`), `0x40E82D64` (`0xF81B0FFA`), `0x40177EEC` (`0xD10203FF`), and `0x40C002A0` (`0x9100E000`).

### Lock-Free Context Inputs (`H2`)

| Input | Firmware Address | Purpose |
|---|---|---|
| `POSTSERV` accelerometer + orientation | `0x0A02F69E10` / `+0x3A` / `+0xA8`, `0x0A0280FDD4` | Lock-free walking/orientation gating (0°/90°/180°/270°). |
| Movie mode & recording state | `0x0A03E5C3F8`, `0x0A03CD061C` | Active movie & recording state telemetry. |
| CPU + Non-CPU manual lens focal length | `0x0A03C9ECD8`, `0x0A03E500DC`/`0x0A03E500E0` | Unified Q12.4 focal length (`<= 80 mm` Auto walk gate and focal-dependent cutoffs). |

## 2. Safety, Restoration & Coexistence

- **Observation-only guarantee**: Zero live `D7` positioning commands are constructed or enqueued. Physical camera stabilization remains 100% stock Nikon.
- **P0 cyclic teardown**: On `Off`, EL0 sets `stop_req = 1`, waits for `H1` to execute `stp_cyc` + `del_cyc` and clear `cycid == 0`, zeroes and readback-verifies `magic == 0`, waits for idle passes, and restores and readback-verifies all three stock preimage words verbatim. Any service I/O failure retains ownership and reports an explicit error rather than falsely reporting restoration.
- **Public module coexistence**: The cave (`0x412D8000–0x412DFFFF`) and all three hook VAs are disjoint from published `@QHXWL` Zf C 3.01 modules (`QHXWL/zf-topscreen`, `QHXWL/zf-burst-precapture`, `QHXWL/zf-keyboard`, `QHXWL/zf-lumix-color`, `QHXWL/zf-afmodels`, `QHXWL/zf-battery`, `QHXWL/zf-overheat`).

## 3. Complete Simulation & Emulation Test Data

### 3.1 50,000-Replay Causal Benchmark (`1.2 Billion` Simulated 125 µs Receiver Ticks)

All 5,000 synthetic motion sequences (`14, 24, 50, 135, 200 mm`, 1,000 cases per focal length) were driven through the exact BVR9 8 kHz front-end biquad + integrator accumulator, verbatim `src/cave/l3_cave.c`, and an independent 125 µs causal BVR9 mechanical receiver model (`0x205BA`):

| Configuration | Mode | Mean % | Median % | P95 % | Worst % | Pearson `r` | `14 mm` | `24 mm` | `50 mm` | `135 mm` | `200 mm` | Outside | Reversals | Peak Axis |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Stock Sport (`m=64`) | All | 18.410 | 15.433 | 44.105 | 73.939 | 0.1626 | 8.363 | 11.484 | 16.811 | 25.727 | 29.665 | — | — | — |
| L3.1.1 (`24 ms`, `F1`/`F2`) | All | 1.981 | 0.863 | 7.318 | 20.512 | 0.9407 | 0.254 | 0.516 | 1.200 | 3.233 | 4.700 | 0 | 0 | 19,200 |
| L3.2 `24 ms` (`D0` Int) | Normal | 1.152 | 0.469 | 4.417 | 12.881 | 0.9672 | 0.149 | 0.270 | 0.589 | 1.674 | 3.076 | 0 | 0 | 19,200 |
| L3.2 `24 ms` (`D0` Int) | Active | 1.757 | 0.762 | 6.143 | 14.991 | 0.9775 | 0.155 | 0.423 | 1.165 | 2.998 | 4.045 | 0 | 0 | 17,637 |
| L3.2 `24 ms` (`D0` Int) | Boost | 1.425 | 0.653 | 5.121 | 14.069 | 0.9752 | 0.217 | 0.393 | 0.855 | 2.403 | 3.258 | 0 | 0 | 19,200 |
| **L3.2 `8 ms` (Default)** | **Normal** | **0.462** | **0.192** | **1.742** | **10.766** | **0.9944** | **0.070** | **0.118** | **0.242** | **0.655** | **1.226** | **0** | **0** | **19,200** |
| **L3.2 `8 ms` (Default)** | **Active** | **0.654** | **0.282** | **2.245** | **10.533** | **0.9964** | **0.066** | **0.168** | **0.445** | **1.107** | **1.482** | **0** | **0** | **18,385** |
| **L3.2 `8 ms` (Default)** | **Boost** | **0.581** | **0.269** | **2.121** | **12.091** | **0.9958** | **0.100** | **0.173** | **0.356** | **0.966** | **1.311** | **0** | **0** | **19,200** |
| **L3.2 `8 ms` (Default)** | **Auto** | **0.532** | **0.215** | **2.023** | **11.056** | **0.9813** | **0.099** | **0.206** | **0.472** | **0.657** | **1.228** | **0** | **0** | **19,200** |
| **L3.2 `4 ms` (Fast)** | **Normal** | **0.287** | **0.107** | **1.122** | **10.532** | **0.9980** | **0.042** | **0.070** | **0.142** | **0.390** | **0.793** | **0** | **0** | **19,200** |
| **L3.2 `4 ms` (Fast)** | **Active** | **0.366** | **0.136** | **1.278** | **9.486** | **0.9988** | **0.035** | **0.091** | **0.247** | **0.615** | **0.845** | **0** | **0** | **18,417** |
| **L3.2 `4 ms` (Fast)** | **Boost** | **0.372** | **0.158** | **1.369** | **11.870** | **0.9985** | **0.062** | **0.106** | **0.219** | **0.607** | **0.863** | **0** | **0** | **19,200** |

Steady-state `F1`/`F2` RAM reads = `0`, live `D7` actuation attempts = `0` across all 50,000 replays.

### 3.2 Dynamic Transition & Edge-Case Verification

- **60-run 6.0-second dynamic scenarios** (12 multi-phase scenarios × 5 focals `14–135 mm` straddling the `80 mm` walking gate): `Auto` tracking error `1.090%` vs. Stock Sport `11.917%` (`14–50 mm` fixed `0.522%` vs. `8.583%`), `0%` false walking on high-frequency vibration (`5.5–7.2 Hz`) and multi-whip stops, thermal bias rejection (`+450` DC tracked to `+443`).
- **3-axis Roll & short-interval receiver guard**: `98,000 / 98,000` randomized 3-axis segments across `1 ms–25 ms` durations passed with `0` coupled envelope violations and `0` nonzero terminal velocities.
- **Fractional callback clock**: Sub-millisecond remainder accumulator (`cb_us_rem`) achieved `0 ms` cumulative drift across 1,000 callbacks each of `23/25 ms`, `24.4 ms`, and `23.5/24.5 ms` jittered cadences.
- **Unicorn ARM64 & `zf-qemu` full-system lifecycle**: All 4 Unicorn binary tests and full `zf-qemu` arm/run/disarm verification passed (`cycid = 32`, `509` cyclic ticks, `451` idle `D0` polls pushed, `525` `D0` completions, `1,052` `f8` bypasses, clean `Off` teardown to `cycid = 0`, `magic = 0`, and verbatim 3-hook restoration).

### 3.3 Remaining Hardware Unknowns

All metrics above come from host simulation, Unicorn ARM64 emulation, and `zf-qemu` full-system emulation. Real Nikon Zf C 3.01 hardware testing is still required to confirm real-world `D0` bus timing at `125 Hz`/`250 Hz`, physical Hall/gyro scaling across lenses, and optical video stabilization performance.
