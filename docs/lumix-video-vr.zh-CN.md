<p align="right"><a href="lumix-video-vr.md">English</a> | <b>简体中文</b></p>

# `zf-lumixVR` 技术架构说明（尼康 Zf C 3.01）

## 1. 内存布局与模块共存

`zf-lumixVR`（`zf-lumix-vr.wlm`，模块 ID `zf-lumix-vr`）独占使用 `0x412D0000..0x412D3FFF` 处的 `16 KiB` DRAM 重映射 RX 空洞（连续 `4` 个 `4 KiB` 页，在原厂 C 3.01 镜像中全为零）：

| 空洞偏移 | 虚拟地址 | 大小 | 用途 |
|---|---|---|---|
| `+0x0000` | `0x412D0000` | `64 B` | `LvrCaveHdr`（`magic = 0x5A4C5652`、`profile`、`backend`、`flags`、`rw_pa`、`diag_telemetry`、`rx_pkt_count`、`last_cmd_mode`、`last_rx_info`） |
| `+0x0040` | `0x412D0040` | `256 B` | `LvrState`（`PowOn`、`Base[3]`、`Cent[3]`、`Clip[3]`、`Pan[3]`、`Integ[3]`、`gain_q16`、`valid_rx_seen`、`cfg_sig`、`mode_byte_u8`） |
| `+0x0140` | `0x412D0140` | `~3.8 KiB` | 独立 EL1 汇编跳板（`lvr_entry.S`）与纯整数上层反馈滤波器（`lvr_cave.c`，`0` 浮点/SIMD/`x18`） |

EL1 代码通过 `0x412D0000` 只读读取配置，并通过 `hdr->rw_pa` 保存的线性可写 DRAM 物理地址更新滤波器状态。空洞地址段与 4 处 `BVRSVC` 钩子均与 `QHXWL/zf-topscreen`、`QHXWL/zf-burst-precapture` 和 `QHXWL/zf-crop` 完全无重叠。

## 2. 默认安全关闭的激活判定条件

全部 4 处钩子（`RXslot`、`D0 00`、`D2 00` 与 `D3 00`）无锁直接读取 RAM，并执行完全一致的 `lvr_is_active()` 判定：

1. `hdr->magic == 0x5A4C5652`、`hdr->profile in {1, 2, 3}` 且 `hdr->backend in {0, 1, 2}`
2. 视频模式标志 `*(uint32_t *)0x0A03E5C3F8 == 1`（属性 `0x1F8C`）
3. 当前生效防抖模式 `*(uint32_t *)0x0A03E5C3B0 == 2`（属性 `0x1F7B` = Sport）
4. `ECC0`（`0x0A03C9ECC0`）无镜头光学防抖判定（默认安全关闭）：
   - 两项光学 VR 能力位**必须同时为零**：`(*(uint8_t *)0x0A03C9ECE1 & 0x04) == 0 && (*(uint8_t *)0x0A03C9ECE2 & 0x80) == 0`。
   - 且满足以下其一：明确为非 CPU 手动镜头（`*(uint32_t *)0x0A03C9ED08 == 0`），或为已完成能力快照填充的自动镜头（`*(uint32_t *)0x0A03C9ED08 == 1 && *(uint16_t *)0x0A03C9ECE6 != 0`）。

任一条件不满足时，所有钩子仅执行原厂指令并立即返回、清空控制器历史状态，并在退出激活态时清零 `BVRSVC` 外层命令去重标志位（`0x0A03CA0E24` 与 `0x0A03CA0E34`）。

## 3. 绑定钩子位置（`BVRSVC` 单任务上下文）

4 处钩子全部运行在串行化的单一 `BVRSVC` 任务（`SIO inst7` 机身防抖服务）上：

| 序号 | 目标虚拟地址 | 原厂指令字 | 原厂指令 | 返回地址 | 作用 |
|---|---|---|---|---|---|
| 1 | `0x40E81D40` | `0x3908812D` | `strb w13, [x9, #0x220]` | `ret` | 校验连续非 `-32768` 的 `125.0 Hz`（`8.000 ms`）三轴霍尔采样（`RXslot+0x14/+0x2C/+0x44`），忽略 `dt == 0` 重复轮询，在 `dt > 5` 丢包间隔时重置速度基线并更新 `gain_q16` |
| 2 | `0x40E8464C` | `0x1400034C` | `b #0x40e8537c` | `0x40E8537C` | 要求当前 `(profile, backend, lens)` 签名已建立有效遥测（`valid_rx_seen == 1`）；以 `~42 Hz` 按 `gain_q16` 缩放 `TXslot+0x42..+0x43` 等效焦距（下限保护 `8.0 mm`）及可选对焦点 VR 偏移（`+0x62..+0x65`） |
| 3 | `0x40E85920` | `0x39401288` | `ldrb w8, [x20, #4]` | `0x40E85924` | 保留 `w0 = 5`；在 `lvr_is_active()` 成立且 `(TXslot[4] & 0x0F) == 0x04` 时，将 `D2 00` 模式低半字节改写为 `0x01`、`0x02` 或 `0x0F`（同时写入 `TXslot[5]` 标量 `168`/`236`）并记录 `hdr->last_cmd_mode` |
| 4 | `0x40E85220` | `0x39001688` | `strb w8, [x20, #5]` | `0x40E85224` | 在 `NZCV` 已失效的位置按完整 `lvr_is_active()` 条件保留 `D3 00` 高半字节标志 `TXslot[4] & 0xF0`，同步改写模式低半字节并记录 `hdr->last_cmd_mode` |

## 4. 级联反馈包络、控制边界与预检/回读恢复生命周期

- **乘法级联控制包络**：在有效 `8.000 ms` 霍尔采样步进上计算 `Integ[i] = clamp(((Pan[i] * PowOn / 1000) * Clip[i] / 1000) * Cent[i] / 1000, 770, 1000)`，将 `min(Integ[X], Integ[Y])` 经 13 锚点分段线性曲线（`0..6500 mHz`）映射为包速率平滑后的 `gain_q16`（`22938..65536`，即 `0.35x..1.00x`）。`PowOn` 以每 `16 ms` `+4` 从 `940` 柔和爬升至 `1000`（`240 ms`），`Active I.S.` 下按单轴每 `512 ms` `2..4` 次施密特迟滞反向（`1.5..3.9 Hz`）识别步行摆动。
- **控制理论边界**：`gain_q16` 通过 `TXslot+0x42..+0x43` 缩放 X/Y 共享输入速度激励，而 `BVR9` 内部 `8 kHz` 静止衰减极点由所选 `Base Mode` 决定（`0x01` $\approx 0.602\text{ Hz}$、`0x02` $\approx 1.011\text{ Hz}$、`0x0F` 标量 `168` $\approx 0.758\text{ Hz}$、`0x0F` 标量 `236` $\approx 0.330\text{ Hz}$），横滚轴保持 `BVR9` 固定 `1.400 Hz` 静止极点。
- **只读 `.text` 预检与回读校验的挂载/卸载**：EL1 与 EL0 构建均强制校验 `0` 浮点/SIMD/`x18` 指令。由于 `0x412D0000` 位于冷启动拷贝尾端（`0x412667A4`）之上、真机上电时可能包含未初始化 DRAM 数据，EL0 先只读预检全部 4 处已拷贝的 `.text` 原厂指令字（`ST_PRE_XL_R/W/RD`），随后声明 `0x412D0000..0x412D3FFF` 并完整写入 `4,096 B` 空洞镜像（在首次挂载与重挂载时均重置干净 `.hdr`/`.state`）。在连续两轮确认 `0x0A03308BF0`、`0x0A03308CE0`、`0x0A03309990` 与 `0x0A0474D52C` 空闲后，EL0 逐一打补丁并回读确认 4 处 `.text` 字，最后发布 `magic = 0x5A4C5652`；回滚、切回 `Off` 或收到 `FX_EVENT_STOP` 时，先清零并回读确认 `magic == 0`，再逐一恢复并回读确认全部 4 处原厂 `.text` 指令字后才释放所有权；若底层服务返回错误则保留未完成补丁计数并显式报告错误状态。
