<p align="right"><b>English</b> | <a href="architecture-and-benchmarks.zh-CN.md">简体中文</a></p>

# Architecture & Benchmark Verification

Technical overview and verified simulation/emulation data for **`zf-lumix-vr` v0.4.4 (L3.2 Multi-Hook)** on **Nikon Zf C 3.01** (`zf-c301`).

## 1. Hook Sites & Memory Map

`zf-lumix-vr` (`v0.4.4`) occupies the 32 KiB stock-zeroed DRAM RX cave **`0x412D8000–0x412DFFFF`** (`8` pages; `24,648 B` payload, `5,618` EL1 + `4,048` EL0 AArch64 instructions, `0` FP/SIMD/`x18` instructions, `320 B` header) and installs three single-instruction branch hooks in `BVRSVC`:

| Hook | VA | Stock Preimage | Role | Lock State |
|---|---:|---:|---|---|
| **H1** | `0x40E829C8` | `0x37100093` (`tbnz w19, #2, ...`) | Unused `BVRSVC` event flag bit `1` dispatcher + μITRON cyclic timer (`acre_cyc`/`sta_cyc`/`del_cyc`) pushing idle `D0 00` polls in `Full L3.2 Shadow R6` (`Stock 24 ms` default creates no timer; `8 ms` / `4 ms` optional). | Unlocked (before `vrLockObj`) |
| **H2** | `0x40E86144` | `0x97FFEB07` (`bl 0x40E80D60`) | `D0 00` RX completion hook consuming 8 kHz integrated gyro deltas (`RXslot+0x22/+0x24/+0x3A/+0x3C/+0x52`), asymmetric dynamic span (`+0x12/+0x2A`), Hall (`+0x14/+0x2C/+0x44`), `POSTSERV` accelerometer/orientation, recording state, and CPU + Non-CPU focal length. | Unlocked (SIO7 completion task) |
| **H3** | `0x40E86A84` | `0x97FFFD8B` (`bl 0x40E860B0`) | `V1` `f8` sleep filter (`5/20 ms -> 0 ms`) restricted strictly to `Full L3.2 Shadow R6`, exact `l3_c_on_io_done` callback, and L3's fallback RAM windows (`0x3000` 4 B / `0x10F4` 5 B); stock sleeps and calibration `F2` (`0x0A2E`) pass through untouched. | Unlocked |

Before arming, EL0 verifies all **12** stock preimage words — the 3 hook VAs plus 9 RTOS/`BVRSVC` helper & displaced targets (`0x40E82F4C`, `0x40E82D64`, `0x40177EEC`, `0x401782F8`, `0x40178618`, `0x40178150`, `0x40C002A0`, `0x40E80D60`, `0x40E860B0`) — and checks cave word 0 (`0x412D8000`) against foreign module magic words (`0x5A4C434C`, `0x5A465648`), safely reclaiming stale own magic (`0x5A4C5233`) on warm reboot only when fresh preflight proved all 3 hooks verbatim stock, before uploading the full `24,648 B` payload (`.hdr` + zeroed `PROGBITS` `.state` + `.text` + `.rodata`). Stock Window-3 boot DMA copies through `0x412667A4` without zeroing DRAM past `0x412667A4`, so real cold-boot LPDDR4X bytes in `0x412D8000–0x412DFFFF` are safely overwritten by upload (the offline 32 KiB zero-cave assertion remains in `tools/generate_payload.py`).

### Lock-Free Context Inputs (`H2`)

| Input | Firmware Address | Purpose |
|---|---|---|
| `POSTSERV` accelerometer + orientation | `0x0A02F69E10` / `+0x3A` / `+0xA8`, `0x0A0280FDD4` | Lock-free walking/orientation gating (0°/90°/180°/270°). |
| Movie mode & recording state | `0x0A03E5C3F8`, `0x0A03CD061C` | Active movie & recording state telemetry. |
| CPU + Non-CPU manual lens focal length | `0x0A03C9ECE6`, `0x0A03E500DC`/`0x0A03E500E0` | Unified Q12.4 focal length (`<= 80 mm` Auto walk gate and focal-dependent cutoffs). |

## 2. Safety, Restoration & Coexistence

- **Observation-only guarantee**: Zero live `D7` positioning commands are constructed or enqueued. Physical camera stabilization remains 100% stock Nikon. `Cal RX Passive` never creates a cyclic timer and never bypasses `H3` sleeps.
- **Direct `del_cyc` retirement & bounded quiescence**: On `Off` or `STOP`, EL0 sets `stop_req = 1` and waits for `H1` to call `del_cyc(cycid)` directly (which atomically deactivates and dequeues the cyclic timer under kernel lock). `H1` retains `cycid` until `E_OK (0)` or `E_NOEXS (-42)`, retries transient errors up to 8×, and latches `cyc_state = FAILED (3)` on persistent failure. EL0 verifies a stable double-read of `cycid == 0 && cyc_state == IDLE` with unchanged `cyc_gen` before clearing magic, waiting for bounded idle passes, and restoring and readback-verifying all 3 stock hook words. Any retirement, busy-quiescence, or service I/O failure retains patch ownership and latches an explicit error instead of reporting restoration.
- **Fallback backoff**: When fast `D0` deltas are unavailable (such as in `zf-qemu` without a BVR9 peer), `H2` applies exponential backoff (`1 -> 2 -> 4 -> ... -> 64` callbacks) to fallback `F1`/`F2` reads and clears the `IO_REJECT` fault bit once fresh non-zero fast `D0` telemetry resumes.
- **Public module coexistence**: The cave (`0x412D8000–0x412DFFFF`) and all three hook VAs are disjoint from published `@QHXWL` Zf C 3.01 modules (`QHXWL/zf-topscreen`, `QHXWL/zf-burst-precapture`, `QHXWL/zf-keyboard`, `QHXWL/zf-lumix-color`, `QHXWL/zf-afmodels`, `QHXWL/zf-battery`, `QHXWL/zf-overheat`).

## 3. Complete Simulation & Emulation Test Data

### 3.1 50,000-Replay Causal Benchmark (`1.2 Billion` Simulated 125 µs Receiver Ticks)

All 5,000 synthetic motion sequences (`14, 24, 50, 135, 200 mm`, 1,000 cases per focal length) were driven at full `19,200`-count span through the BVR9 8 kHz front-end biquad + integrator accumulator, verbatim `src/cave/l3_cave.c`, and an independent 125 µs causal BVR9 mechanical receiver model (`0x205BA`) against the firmware-backed Lumix reference model (note: the exact `140–240 mm` Boost interpolation fix in `v0.4.1` is invariant at all five benchmark focals `14/24/50/135/200 mm`):

| Configuration | Mode | Mean % | Median % | P95 % | Worst % | Pearson `r` | `14 mm` | `24 mm` | `50 mm` | `135 mm` | `200 mm` | Outside | Reversals | Peak Axis |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Stock Sport (`m=64`) | All | 18.410 | 15.433 | 44.105 | 73.939 | 0.1626 | 8.363 | 11.484 | 16.811 | 25.727 | 29.665 | — | — | — |
| L3.1.1 (`24 ms`, `F1`/`F2`) | All | 1.981 | 0.863 | 7.319 | 20.513 | 0.9407 | 0.254 | 0.516 | 1.200 | 3.234 | 4.700 | 0 | 0 | 19,200 |
| L3.2 `24 ms` (Default) | Normal | 1.152 | 0.469 | 4.417 | 12.881 | 0.9672 | 0.149 | 0.270 | 0.589 | 1.674 | 3.076 | 0 | 0 | 19,200 |
| L3.2 `24 ms` (Default) | Active | 1.757 | 0.762 | 6.143 | 14.991 | 0.9775 | 0.155 | 0.423 | 1.165 | 2.998 | 4.045 | 0 | 0 | 17,637 |
| L3.2 `24 ms` (Default) | Boost | 1.425 | 0.653 | 5.121 | 14.069 | 0.9752 | 0.217 | 0.393 | 0.855 | 2.403 | 3.258 | 0 | 0 | 19,200 |
| **L3.2 `8 ms` (`125 Hz`)** | **Normal** | **0.462** | **0.192** | **1.742** | **10.766** | **0.9944** | **0.070** | **0.118** | **0.242** | **0.655** | **1.226** | **0** | **0** | **19,200** |
| **L3.2 `8 ms` (`125 Hz`)** | **Active** | **0.654** | **0.282** | **2.245** | **10.533** | **0.9964** | **0.066** | **0.168** | **0.445** | **1.107** | **1.482** | **0** | **0** | **18,385** |
| **L3.2 `8 ms` (`125 Hz`)** | **Boost** | **0.581** | **0.269** | **2.121** | **12.091** | **0.9958** | **0.100** | **0.173** | **0.356** | **0.966** | **1.311** | **0** | **0** | **19,200** |
| **L3.2 `8 ms` (`125 Hz`)** | **Auto (warm)** | **0.532** | **0.215** | **2.023** | **11.056** | **0.9813** | **0.099** | **0.206** | **0.472** | **0.657** | **1.228** | **0** | **0** | **19,200** |
| **L3.2 `4 ms` (`250 Hz`)** | **Normal** | **0.287** | **0.107** | **1.122** | **10.532** | **0.9980** | **0.042** | **0.070** | **0.142** | **0.390** | **0.793** | **0** | **0** | **19,200** |
| **L3.2 `4 ms` (`250 Hz`)** | **Active** | **0.366** | **0.136** | **1.278** | **9.486** | **0.9988** | **0.035** | **0.091** | **0.247** | **0.615** | **0.845** | **0** | **0** | **18,417** |
| **L3.2 `4 ms` (`250 Hz`)** | **Boost** | **0.372** | **0.158** | **1.369** | **11.870** | **0.9985** | **0.062** | **0.106** | **0.219** | **0.607** | **0.863** | **0** | **0** | **19,200** |

Steady-state `F1`/`F2` RAM reads = `0`, live `D7` actuation attempts = `0` across all 50,000 host replays.

### 3.2 Operating-Point Sensitivity (`4,000` Default Span & Cold-Start Ramp)

| `8 ms` Sensitivity Case | Mean % | Median % | P95 % | Pearson `r` | Peak Axis | Notes |
|---|---:|---:|---:|---:|---:|---|
| Normal (`4,000 cnt` default UI span, warm) | 1.708 | 0.194 | 9.962 | 0.9827 | 4,000 | Clamped to menu default span while scored against `19,200`-span target. |
| Active (`4,000 cnt` default UI span, warm) | 5.191 | 0.299 | 23.563 | 0.9560 | 4,000 | Higher excursions at `135/200 mm` clip at `4,000 cnt`. |
| Boost (`4,000 cnt` default UI span, warm) | 2.753 | 0.271 | 14.042 | 0.9768 | 4,000 | Matches `19,200` within `0.10–0.27%` at `14–24 mm`. |
| Auto (`4,000 cnt`, warm vs. Normal) | 1.778 | 0.217 | 9.962 | 0.9696 | 4,000 | Matches Normal at `14–50 mm`, clips high-tele excursions. |
| Auto (`19,200` / `4,000`, cold startup ramp) | 4.797 / 4.799 | 2.001 | 18.345 | 0.1107 | 10,093 / 4,000 | Includes initial `PowOn` startup ramp scored against already-warm target. |

### 3.3 Dynamic Transition, Gait Detection & Edge-Case Verification

- **Walking/running classification (`8 ms`, `<= 80 mm` eligible clips)**: `119/120` Walking (`99.2%`) and `74/120` Running (`61.7%`; combined `193/240 = 80.4%`) with `197/2,760` (`7.14%`) non-gait activations across the 25-family corpus. Lower `Running` recall at `8 ms` compared to `24 ms` (`223/240`) reflects faithful sampling of fast `> 3.0 Hz` running reversals against the `[166, 1062] ms` (`0.94–3.01 Hz`) half-period walking gate rather than `24 ms` aliasing.
- **60-run 6.0-second dynamic scenarios** (legacy acquisition fixture, 12 multi-phase scenarios × 5 focals `14–135 mm` straddling the `80 mm` walking gate): `Auto` policy tracking error `1.109%` vs. Stock Sport `11.917%` (`14–50 mm` fixed `0.531%` vs. `8.583%`), `0%` false walking on high-frequency vibration (`5.5–7.2 Hz`) and multi-whip stops, thermal bias tracking `+444` vs. `+450` DC.
- **3-axis Roll & short-interval receiver guard**: `98,000 / 98,000` randomized 3-axis segments across `1 ms–25 ms` durations passed with `0` coupled envelope violations and `0` nonzero terminal velocities.
- **Fractional callback clock**: Sub-millisecond remainder accumulator (`cb_us_rem`) achieved `0 ms` cumulative drift across 1,000 callbacks each of `23/25 ms`, `24.4 ms`, and `23.5/24.5 ms` jittered cadences.
- **Photo ↔ Video rapid-switch & reboot resilience (`v0.4.4`)**: `H1` pauses cyclic `D0` pushes in Photo mode (`[0x0A03E5C3F8] == 0`) or mid-switch without `acre_cyc`/`del_cyc` churn; `H2` enters standby (`L1`, zero `F1`/`F2` SIO7 traffic, zero stale-gyro/cal latches, drain-only late callbacks, `BVRSVC` state `2..4` gate on public enqueue) and cleanly reseeds Shadow R6 from live Hall upon Video re-entry or `> 100 ms` gaps; `H3` bypasses sleeps strictly when `stop_req == 0 && movie_mode == 1`. On reboot, EL0 shows `Arming...`/`Wait idle...` instead of `Off stock OK`, yields bounded busy-idle polls back to `ST_POLL` with automatic retry, honors UI events during settle, retries early-boot `card.files` opens, handles `fx_sdk_take`/submit transport errors without wedging, and periodically refreshes live `ZV`/`-P` status while verifying cave magic via RW PA.
- **Unicorn ARM64 & `zf-qemu` full-system lifecycle**: All 6 Unicorn binary suites (including direct `del_cyc` fault injection `E_CTX`/`E_NOEXS`/`sta_cyc` rollback, strict `H3` calibration isolation, and rapid Photo ↔ Video switch gating) and `zf-qemu` full-system testing passed (`Stock 24 ms` default `cycid = 0`, `io_fail = 7`; live `8 ms` switch `cycid = 32`, `cyc_state = 1`, `cyc_ticks = 693`, `cyc_d0 = 610`, non-truncated UI status `L5 F06 - D:- T289 N0 K0 G0 C1`; clean `Off` teardown to `cycid = 0`, `cyc_state = 0`, `magic = 0`, verbatim 3-hook restore). Because the BVR9 MCU peer is absent in `zf-qemu`, `seq` remains `0` in emulation.

### 3.4 Extended Comparison Visuals (`v0.4.4` Verbatim Controller)

- [Frequency Response (`0.05–10 Hz`, `0.12 dB` MAE vs. Lumix Stock)](images/frequency-response.png)
- [Focal-Length Pole Adaptation (`14–240 mm`) & 2D Coupled Octagon (`135 mm` Boost)](images/focal-cutoff-and-taper.png)
- [Auto (Lumix) 12-Second 6-Phase Timeline & Photo ↔ Video Switch](images/auto-mode-timeline.png)
- [All 25 Motion Families vs. Lumix Reference (`0.05–1.47%` vs. `2.4–37.7%` Stock Sport)](images/family-25-comparison.png)
- [3-Axis Roll Stabilization (`0.20%` vs. `5.51%` Sport) & Portrait (`90°`) Walking Floor Swap](images/roll-and-portrait.png)
- [Extreme Dynamic Cases: `50 mm` Whip-Stop, `135 mm` S-Reversal & `24 mm` Tremor-on-Pan (`14×–35×` closer)](images/whip-and-reversal.png)
- [Polling Cadence Scaling (`24 ms` / `8 ms` / `4 ms`) & Cold-Start `PowOn` / Thermal Bias Parity](images/cadence-and-span-tradeoff.png)

### 3.5 Remaining Hardware Unknowns

All metrics above come from host simulation, Unicorn ARM64 emulation, and `zf-qemu` full-system emulation. Real Nikon Zf C 3.01 hardware testing is still required to confirm live BVR9 `D0` telemetry validity, real-world bus load at `125 Hz`/`250 Hz`, physical Hall/gyro scaling across lenses, and optical video stabilization performance.
