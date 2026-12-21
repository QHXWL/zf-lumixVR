<p align="right"><b>English</b> | <a href="lumix-video-vr.zh-CN.md">简体中文</a></p>

# `zf-lumixVR` Technical Architecture (Nikon Zf C 3.01)

> [!NOTE]
> **Architectural Scope:** `zf-lumixVR` is a **Lumix-inspired clean-room supervisory implementation, not a 1:1 port**. It recreates adaptive pan following, progressive recentering, end-stop cushioning, and walking compensation on top of Nikon's stock mechanical IBIS hardware and inner `8 kHz` `BVR9` control loop via `SIO inst7` mode selection and dynamic per-axis / effective-focal gain modulation, rather than directly modifying multi-stage integrator filters inside MCU firmware.

## 1. Memory Map & Coexistence

`zf-lumixVR` (`zf-lumix-vr.wlm`, module id `zf-lumix-vr`) owns a dedicated `16 KiB` DRAM-remapped RX cave at `0x412D0000..0x412D3FFF` (`4` contiguous `4 KiB` pages, verified all-zero in stock C 3.01):

| Cave Offset | Virtual Address | Size | Role |
|---|---|---|---|
| `+0x0000` | `0x412D0000` | `64 B` | `LvrCaveHdr` (`magic = 0x5A4C5652`, `profile`, `backend`, `flags`, `rw_pa`, `diag_telemetry`, `rx_pkt_count`, `last_cmd_mode`, `last_rx_info`) |
| `+0x0040` | `0x412D0040` | `256 B` | `LvrState` (`PowOn`, `Base[3]`, `Cent[3]`, `Clip[3]`, `Pan[3]`, `Integ[3]`, `integ_steady[3]`, `gain_axis_q16[3]`, `sent_wx/wy/m`, `d2_synced`) |
| `+0x0140` | `0x412D0140` | `~6.6 KiB` | Freestanding EL1 trampolines (`lvr_entry.S`) + integer supervisory filter (`lvr_cave.c`, `0` FP/SIMD/`x18`) |

EL1 code reads configuration via `0x412D0000` and writes runtime filter state through the linear RW DRAM physical address stored in `hdr->rw_pa`. Neither the cave range (`0x412D0000..0x412D3FFF`) nor any of the four `BVRSVC` hook addresses overlaps `QHXWL/zf-topscreen`, `QHXWL/zf-burst-precapture`, or `QHXWL/zf-crop`.

## 2. Fail-Closed Activation Predicate

All four hooks (`RXslot`, `D0 00`, `D2 00`, and `D3 00`) evaluate the exact same `lvr_is_active()` predicate directly from RAM without locks:

1. `hdr->magic == 0x5A4C5652`, `hdr->profile in {1, 2, 3}`, and `hdr->backend in {0, 1, 2}`
2. Movie mode selector `*(uint32_t *)0x0A03E5C3F8 == 1` (`prop 0x1F8C`)
3. Resolved active VR mode `*(uint32_t *)0x0A03E5C3B0 == 2` (`prop 0x1F7B` = Sport)
4. Fail-closed Non-VR lens check on `ECC0` (`0x0A03C9ECC0`):
   - Both optical-VR capability bits **must** be zero: `(*(uint8_t *)0x0A03C9ECE1 & 0x04) == 0 && (*(uint8_t *)0x0A03C9ECE2 & 0x80) == 0`.
   - AND either explicit non-CPU manual lens (`*(uint32_t *)0x0A03C9ED08 == 0`) or attached CPU lens with populated capability snapshot (`*(uint32_t *)0x0A03C9ED08 == 1 && *(uint16_t *)0x0A03C9ECE6 != 0`).

When any condition is false, all hooks execute their displaced instruction unaltered, clear active controller state, and invalidate `BVRSVC`'s outer command deduplication flags (`0x0A03CA0E24` and `0x0A03CA0E34`) on active-to-inactive transitions.

## 3. Bound Hook Sites (`BVRSVC` Single-Task Context)

All four hooks execute on the single serialized `BVRSVC` RTOS task (`SIO inst7` Body-VR service):

| Hook | Target VA | Stock Word | Displaced Instruction | Continuation | Function |
|---|---|---|---|---|---|
| 1 | `0x40E81D40` | `0x3908812D` | `strb w13, [x9, #0x220]` | `ret` | Validates contiguous non-`-32768` `125.0 Hz` (`8.000 ms`) Hall triples (`RXslot+0x14/+0x2C/+0x44`), fuses `BVR9` `1 kHz` raw-gyro state (`RXslot+0x10/+0x28/+0x40 & 0x0F`) with deconvolved Hall velocity, and updates per-axis `gain_axis_q16[0..2]` & dynamic `0x0F` scalar `mode_byte_u8` |
| 2 | `0x40E8464C` | `0x1400034C` | `b #0x40e8537c` | `0x40E8537C` | Scales `TXslot+0x42..+0x43` (`Q12.4` effective focal length, floored at `8.0 mm`) by residual `min(gain_x/sent_wx, gain_y/sent_wy)`, tapers Focus-Point VR `(dx, dy)` (`+0x62..+0x65`) independently per axis, and emits rate-limited `cmd 18` (`0x40E7FBF0`) `D2` resyncs |
| 3 | `0x40E85920` | `0x39401288` | `ldrb w8, [x20, #4]` | `0x40E85924` | Preserves `w0 = 5`; when `lvr_is_active()` holds and `(TXslot[4] & 0x0F) == 0x04`, rewrites `D2 00` mode nibble to `0x01`, `0x02`, or `0x0F` (`+ TXslot[5]` focal/dynamic scalar `64..255`) and writes independent 8-bit X/Y & 4-bit Roll weights in `TXslot[6..12]` (`TXslot[6]=0x80`) |
| 4 | `0x40E85220` | `0x39001688` | `strb w8, [x20, #5]` | `0x40E85224` | Preserves upper flags `TXslot[4] & 0xF0` and exposure-timing bytes `TXslot[6..12]` in `D3 00` (where `NZCV` is dead) under the full `lvr_is_active()` predicate |

## 4. Supervisory Cascade, Per-Axis Decoupling & Preflight/Restoration Lifecycle

- **Monotonic Soft-Entry & 24-Anchor Supervisory Cascade**: Across verified `8.000 ms` Hall subticks, steady per-axis `integ_steady[i] = clamp(((Pan[i] * Clip[i]) / 1000) * Cent[i] / 1000, 770, hi_cap)` (`hi_cap = 994` Boost / `991` Std for Roll) maps through a 24-anchor clean-room curve (`0..6500 mHz`) referenced to `max(fc_base, fc_mcu)` with `g_474` anti-double-attenuation compensation, multiplied by a strictly monotonic `PowOn` envelope (`85.0% -> 100.0%`, `+2` per `16 ms`, zero startup U-dip). `Clip` slews `-2 / +1` per `8 ms` (`48 ms` dwell above `70%` stroke), `Active I.S.` walking `PanTarget` interpolates `960 -> 900` across `50..70 mm`, and `Boost I.S.` tapers `Base` `999 -> norm_base` across `140..240 mm` with `80 ms` sustained-velocity pan confirmation.
- **Focal-Adaptive Pole & Independent Per-Axis `D2` Factoring**: In `Direct 0x0F`, inverting `BVR9` `0x0002A366` maps resting X/Y cutoff to `m = 192..245` (`0.602 -> 0.272 Hz` across `14..20+ mm`) and `m = 255..245` (`0.214 -> 0.272 Hz`, stock-MCU floor) in `Boost I.S.`, pulling `m` dynamically during two-axis pans while capping single-axis pan pull at `m >= 192` (`75.0%` orthogonal knee preserved). Factoring per-axis `gain_axis_q16[0..1]` across bumpless `D2` 8-bit direct weights (`TXslot[8,11]` X, `TXslot[9,12]` Y, `TXslot[10]` Roll nibble) and `D0` `f_eff(t)` preserves `100%` stabilization on a stationary axis during an orthogonal pan. Roll's resting pole remains `BVR9`'s fixed `1.400 Hz`.
- **Read-Only `.text` Preflight & Readback-Verified Arming/Disarm**: Both EL1 and EL0 builds enforce `0` FP/SIMD/`x18` instructions. Because `0x412D0000` sits above the boot-copied `.text` end (`0x412667A4`) and holds uninitialized DRAM bytes on cold hardware power-on, EL0 preflight verifies all four boot-copied `.text` hook sites first (`ST_PRE_XL_R/W/RD`), then declares `0x412D0000..0x412D3FFF` and uploads the full `6,960 B` cave image. After two consecutive idle passes across `0x0A03308BF0`, `0x0A03308CE0`, `0x0A03309990`, and `0x0A0474D52C`, EL0 patches and readback-verifies every `.text` word before publishing `magic = 0x5A4C5652`. On rollback, `Off`, or `FX_EVENT_STOP`, EL0 clears and readback-verifies `magic == 0` first before restoring and readback-verifying each stock `.text` instruction word.
