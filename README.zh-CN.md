<p align="right"><a href="README.md">English</a> | <b>简体中文</b></p>

# zf-lumixVR（`v0.4.4` — L3.2 多钩子 `zf-lumix-vr.wlm`）

面向 **尼康 Zf（固件 C 3.01）** 与 [WonderLantern/Fenestra](https://github.com/WonderLantern/Fenestra) 的多钩子、**纯观测模式**视频机身防抖（IBIS）遥测与类松下（Lumix 风格）Shadow R6 防抖模块。

> [!WARNING]
> 固件模块以最高系统权限运行，并会在内存中修补运行中的固件代码。任何缺陷或未预料的固件状态都可能导致相机死机、崩溃、存储卡数据损坏，或需要拔出电池恢复。使用前请先阅读[免责声明](#免责声明)。

> [!NOTE]
> **`v0.4.4`（`zf-lumix-vr.wlm`）为严格纯观测模式（`0` 次实时致动器写入）：** `v0.4.4` 仅在与原厂 IBIS 遥测流并行的影子路径中运行三阶类 Lumix 监管控制器及尼康行程包络 R6 规划器，**不会**向防抖微控制器下发任何实时位置控制命令（`D7`），相机的物理传感器防抖行为保持 100% 原厂状态。早期的 `v0.1.0–v0.3.0` 版本（`D2 0x0F` 增益包络系列）仍保留在 [Releases](../../releases) 中。

## 功能特性

- **可配置多钩子遥测（`H1` + `H2` + `H3`）**：默认以 **`Stock (24ms)`** 原厂周期启动（零额外周期定时器总线负载），在 `Full L3.2 Shadow R6` 模式下可按需切换至 `8 ms / 125 Hz` 或 `4 ms / 250 Hz` μITRON 周期轮询（使用 `BVRSVC` 未占用事件位），直接从原厂 `D0` 接收槽读取 8 kHz 积分陀螺增量、非对称实时动态行程上限、霍尔传感器坐标、加速度计与机身朝向、录像状态以及统一的 CPU / 非 CPU 手动镜头焦距。
- **类 Lumix Shadow R6 控制器**：净室实现的三阶视频防抖监管算法，提供 Normal IS、Active IS、Boost IS（含精确 `140–240 mm` 长焦斜坡）与 **Auto (Lumix)** 自动模式识别（步行步态识别、三脚架与温漂偏置跟踪、主动摇摄/快速摇摄释放、横竖拍方向切换及 `<= 80 mm` 焦距门限）。
- **尼康机械行程包络守卫与快速拍照 ↔ 视频切换**：在影子轨迹规划中支持实时非对称 `(span_x, span_y)` 行程并严格约束尼康 Zf 的耦合八边形 XY 机械行程包络（`|X| <= Lx`、`|Y| <= Ly`、`|X| + |Y| <= 1.414 L`）、平移相关的滚转限幅及三致动器坐标限幅，实现零瞬时反向碰撞的平滑恢复。拍照模式及快速拍照 ↔ 视频拨杆切换期间，`H1`/`H2`/`H3` 干净暂停（零 `F1`/`F2`/`D0` 总线抖动）并在回到视频后平滑重播。
- **设置持久化、重启自动武装、错误重置重试与已验证拆卸**：将 `Mode`、`Shadow Span`、`Profile` 与 `Cadence` 持久化至 `/FENESTRA/ZLVR.SEL`（`zf-lumix-vr m=<0..2> s=<0..4> p=<0..3> c=<0..2>`），开机自动武装期间显示 `Arming...` / `Wait idle...`，忙等待有界让回 `ST_POLL` 并自动重试，同时经 RW PA 周期核验实时魔数。武装前校验全部 12 处原厂前置指令及洞穴首字，随后完整覆盖上传 `24,648 B` 载荷。任意报错时，可在 **`Status`** 行按 **`OK`**（或切换 `Mode`）安全重置并重试——含 `HOLD` 卸载错误后的受控重试拆卸。切回 `Off` 或模块 `STOP` 时通过直接 `del_cyc` 回收周期定时器、有界排空并逐字恢复校验全部 3 条原厂指令。

## 与 Lumix 视频防抖有多接近？

从控制原理上看，本影子控制器复现了 Lumix 视频防抖的自适应策略——根据手持抖动、步行步态、三脚架静止、主动摇摄以及接近机械行程边界的程度动态调整响应，同时严格遵守尼康原厂的耦合机械行程包络与 125 µs 接收器动态特性。这是一个**受 Lumix 原理启发的净室实现**，而非 1:1 固件移植。

在 **5,000 组合成运动测试序列**（`14–200 mm`，满行程 `19,200` 计数下共 50,000 次因果重放、覆盖 **12 亿**个仿真 125 µs 机械接收器周期）中，相较于基于固件模型的 **Lumix 参考基线**，`L3.2` 将平均 XY 跟踪误差从 **18.410%**（原厂尼康 Zf Sport 模型，`r = 0.163`）与 **16.166%**（`zf-lumixVR v0.3.0`，`r = 0.181`）降低至 `Stock (24 ms)` 下的 **1.445%**（`r = 0.973`）、`8 ms`（`125 Hz`）下的 **0.566%**（`r = 0.996`，**模型误差缩小 32.5 倍**）以及 `4 ms`（`250 Hz`）下的 **0.342%**（`r = 0.998`，**模型误差缩小 53.8 倍**）：

![因果跟踪误差对比 Lumix 参考基线与焦距分布图](docs/images/rms-progression.png)

### 仿真传感器轨迹叠加对比（`50 mm`，满行程 `19,200`）

下方三组测试库波形在完整 `0.0–3.0 s` 窗口内叠加展示了基于固件模型的 **Lumix 参考曲线**（绿色实线）、**`zf-lumix-vr` L3.2（`8 ms` 因果接收器）**（蓝色虚线）与 **原厂尼康 Zf Sport `m=64` 模型**（红色点线），分别对应 Normal 摇摄（`#403` X 轴）、Active 步行（`#3603` Y 轴）与 Boost 手持漂移保持（`#4203` X 轴）：

![仿真传感器轨迹叠加：Lumix 参考曲线 vs. zf-lumix-vr vs. 原厂 Zf Sport](docs/images/trajectory-overlay.png)

### 分模式 Lumix 参考相关性与主机安全不变量

![分模式 Lumix 参考相关性与主机安全验证总览](docs/images/mode-and-safety.png)

### 闭环频率响应对比（`0.05–10 Hz`，`50 mm`）

通过逐字 `src/cave/l3_cave.c`（`v0.4.4`）与 125 µs 因果接收器执行的小信号正弦扫频显示，在 `0.1–10 Hz` 频段内 `L3.2` 与三阶 **Lumix 原厂参考曲线** 的幅频误差仅为 **`0.11–0.12 dB` MAE**（Normal `0.458 Hz`、Active `0.229 / 0.381 Hz`、Boost `0.019 / 0.381 Hz`），而原厂尼康 Zf Sport（`1.40 Hz`）误差达 **`2.38–3.04 dB`**：

![闭环频率响应：Lumix 原厂 vs. zf-lumix-vr v0.4.4 vs. 原厂尼康 Zf](docs/images/frequency-response.png)

### 焦距极点自适应（`14–240 mm`）与耦合八边形行程包络

`14–240 mm` 全焦段一阶静止截止频率逐点精确一致（含 Active `14–50 mm` 广角斜坡与 Boost `140–240 mm` 长焦衰减），右侧 `135 mm` Boost 二维斜向甩镜展示包络内与 Lumix 1:1 贴合、边界处沿尼康 `45°` 斜边平滑滑行（`|X| + |Y| <= 27,154`，`0` 越界周期）：

![焦距极点自适应与二维耦合八边形包络轨迹](docs/images/focal-cutoff-and-taper.png)

### Auto (Lumix) 12 秒多阶段自动切换与拍照 ↔ 视频切换时间轴

通过 `v0.4.4` `Auto (Lumix)` 连续运行 6 个真实拍摄阶段（三脚架锁定 → 手持 → `2 Hz` 步行 → 主动摇摄释放与停镜 → 拍照 `L1` 待机 → 视频霍尔重播），同时叠加传感器轨迹与实时监管积分系数 `I` 对比 **Lumix 原厂 Auto 参考曲线**：

![Auto Lumix 多阶段自动模式与拍照视频切换时间轴](docs/images/auto-mode-timeline.png)

### 全部 25 种运动工况对比 Lumix 原厂参考基线

在全部 25 个真实运动家族（每家族 `200` 组、`14–200 mm`）中，`L3.2` 将跟踪误差从原厂 Sport 的 `2.4–37.7%` 压低至 `0.05–1.47%`（慢速摇摄缩小 **`92×`**、缓慢蠕动缩小 **`88×`**）：

![全部 25 种运动工况误差对比 Lumix 原厂参考基线](docs/images/family-25-comparison.png)

### 三轴滚转防抖与竖拍（`90°`）朝向自适应

在耦合 XY 运动叠加侧倾滚转（`50 mm` Boost）工况下，`zf-lumix-vr` 以 **`0.20%` RMS** 贴合 Lumix `95 mHz` 滚转响应（原厂尼康 Zf 滚转为 **`5.51%`**，缩小 **`27.5×`**，且严格遵守动态滚转上限 `<= 11,059 cnt`）；右侧展示 `POSTSERV` 重力朝向自动在竖拍（逆时针 `90°`）时将 `960‰` 步行竖直摇摄下限从 Y 轴切换至 X 轴：

![三轴滚转防抖与竖拍朝向自适应对比 Lumix 原厂](docs/images/roll-and-portrait.png)

### 极限动态场景：甩镜急停、长焦连续反向与慢摇叠手抖

覆盖 `0.0–3.0 s` 完整轨迹：`50 mm` 甩镜急停（`0.22%` 对比原厂 Sport `6.17%`，缩小 **`28×`**）、`135 mm` 长焦 S 形三连反向（`0.93%` 对比 `13.1%`，缩小 **`14×`**，`0` 边界反转）以及 `24 mm` 广角慢摇叠加 `2.6 Hz` 手持抖动（`0.11%` 对比 `3.82%`，缩小 **`35×`**）：

![极限动态场景：甩镜急停、长焦连续反向与慢摇叠手抖](docs/images/whip-and-reversal.png)

### 轮询周期对比（`24 ms` / `8 ms` / `4 ms`）与冷启动 / 温漂偏置一致性

左侧直接对比三种菜单轮询周期在快速抖动+摇摄瞬态下的相位跟踪（原厂 `24 ms` `1.45%` → `8 ms` `0.49%` → `4 ms` `0.22%`，对比原厂 Sport `5.21%`）；右侧展示 `Auto (Lumix)` 逐点精确复现 `1.84 s` `PowOn` 软启动斜坡（`770 → 1000‰`，`0 ms` 误差）与 `+450 LSB` 静止陀螺温漂偏置自适应收敛（`+439 LSB`，`97.6%` 锁定）：

![轮询周期缩放与冷启动/温漂偏置一致性对比](docs/images/cadence-and-span-tradeoff.png)

| 管线（100% 因果 125 µs 接收器模型，满行程 `19,200`） | 总均值 % | Normal % | Active % | Boost % | 相关系数 `r` | `14 mm` | `24 mm` | `50 mm` | `135 mm` | `200 mm` | 越界周期 | 瞬时反转 | 实时 `D7` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **Lumix 参考基线（固件仿真模型）** | **0.000** | **0.000** | **0.000** | **0.000** | **1.0000** | **0.000** | **0.000** | **0.000** | **0.000** | **0.000** | — | — | — |
| 原厂尼康 Zf Sport（`m=64` 模型） | 18.410 | 18.880 | 17.763 | 18.587 | 0.1626 | 8.363 | 11.484 | 16.811 | 25.727 | 29.665 | — | — | — |
| `zf-lumixVR v0.3.0`（`D2 0x0F`） | 16.166 | 16.362 | 15.405 | 16.731 | 0.1810 | 5.803 | 8.344 | 13.225 | 23.586 | 29.871 | — | — | — |
| L3.1.1 单钩子（`24 ms`, `F1`/`F2`） | 1.981 | 1.595 | 2.383 | 1.965 | 0.9407 | 0.254 | 0.516 | 1.200 | 3.234 | 4.700 | 0 | 0 | 0 |
| L3.2 原厂默认周期（`24 ms`, 实时 `D0`） | 1.445 | 1.152 | 1.757 | 1.425 | 0.9733 | 0.174 | 0.362 | 0.870 | 2.359 | 3.460 | 0 | 0 | 0 |
| **L3.2 `8 ms`（`125 Hz`）** | **0.566** | **0.462** | **0.654** | **0.581** | **0.9955** | **0.079** | **0.153** | **0.348** | **0.910** | **1.340** | **0** | **0** | **0** |
| **L3.2 `4 ms`（`250 Hz`）** | **0.342** | **0.287** | **0.366** | **0.372** | **0.9984** | **0.046** | **0.089** | **0.203** | **0.538** | **0.834** | **0** | **0** | **0** |
| **L3.2 Auto（`8 ms`，热启动对比 Normal）** | **0.532** | — | — | — | **0.9813** | **0.099** | **0.206** | **0.472** | **0.657** | **1.228** | **0** | **0** | **0** |

> [!NOTE]
> 上表为满行程 `19,200` 计数与预热斜坡（`PowOn = 1000`）下的基准结果。在保守的默认菜单行程上限（`4,000 cnt`）下，预热 `8 ms` 误差为 Normal `1.708%`、Active `5.191%`、Boost `2.753%`、Auto `1.778%`；冷启动斜坡期间（前 3 秒）Auto 相对已预热目标的误差为 `4.797%`。完整敏感性分析、步态检出率与动态切换表请参阅 [docs/architecture-and-benchmarks.zh-CN.md](docs/architecture-and-benchmarks.zh-CN.md)。

## 运行要求

- 运行 **C 3.01** 固件的 **尼康 Zf**。
- 来自 [WonderLantern/Fenestra](https://github.com/WonderLantern/Fenestra) 的 Fenestra，版本 `v0.1.0-2-g67ca45f`（提交 `67ca45f`），目标 `zf-c301`。
- 包含 Fenestra 所需 `FENESTRA` 目录的 exFAT 存储卡。

## 安装

1. 从 [Releases](../../releases) 页面下载 `zf-lumix-vr.wlm`。
2. 将其复制到存储卡的 `FENESTRA` 目录（`FENESTRA/zf-lumix-vr.wlm`）。

在 macOS 上请去除扩展属性并删除 AppleDouble `._*` 附带文件，以避免 Fenestra 扫描模块目录时遇到异常元数据条目：

```sh
COPYFILE_DISABLE=1 cp -X zf-lumix-vr.wlm /Volumes/<CARD>/FENESTRA/zf-lumix-vr.wlm
find /Volumes/<CARD>/FENESTRA -name '._*' -delete
```

## 相机菜单

在相机上打开 Fenestra 菜单并进入 **`Lumix Video VR`**（`Multi-hook 125Hz telemetry and Shadow R6`）。机身菜单文字均为英文 ASCII 且已校验 CJK 字体安全。

| 选项 | 可选值 | 说明 |
|---|---|---|
| **Mode** | `Off`（默认）、`Cal RX Passive`、`Full L3.2 Shadow R6` | 连同 `s=`、`p=`、`c=` 持久化至 `/FENESTRA/ZLVR.SEL`；开机自动恢复并在非 `Off` 时自动武装。 |
| **Shadow Span** | `2000 cnt`、`4000 cnt`（默认）、`8000 cnt`、`12000 cnt`、`19200 full` | 影子 R6 规划器的 XY 行程计数上限（与实时 RX 动态行程取最小值）。 |
| **Profile** | `Normal`、`Active`、`Boost`、`Auto (Lumix)`（默认） | 选择固定类 Lumix 极点配置或自动模式切换。 |
| **Cadence** | `Stock (24ms)`（默认）、`8 ms (125Hz)`、`4 ms (250Hz)` | 设置 `H1` μITRON 周期 `D0` 轮询频率（`Stock (24ms)` 与 `Cal RX Passive` 不创建周期定时器）。 |
| **Status** | 交互式状态行 / 错误重试按钮 | 未启用时显示 `Off stock OK`；开机自动武装期间显示 `Arming...` / `Wait idle...`；武装后自动刷新紧凑遥测 `L<lc> F<2hex> <Z\|-><V\|P> D:<det\|-> T<t> N<n> K<k> G<g> C<0\|1>`（`V` = 视频运行、`P` = 拍照待机，并周期核验实时魔数）；报错时显示 `ERR s<st> r<res> [HOLD] OK:retry`，按 `OK` 即可刷新或重置重试。 |

## 工作原理

切换至 `Cal RX Passive` 或 `Full L3.2 Shadow R6` 后，EL0 模块先校验全部 12 处前置原厂指令字及 `0x412D8000` 首字魔数占用状态（热重启残留自身魔数且 3 处钩子均为原厂指令时安全回收），随后完整上传 `24,648 B` 独立 AArch64 EL1 载荷（`.hdr` + 零填充 `.state` + `.text` + `.rodata`，`0` 条 FP/SIMD/`x18` 指令），安装 3 处单指令分支钩子（`0x40E829C8`、`0x40E86144`、`0x40E86A84`）并发布魔数。在拍照模式（`[0x0A03E5C3F8] == 0`）或快速拍照 ↔ 视频拨杆切换期间，`H1` 仅暂停推送 `D0` 而不反复删建定时器，`H2` 暂停 `F1`/`F2` 采集并在回到视频模式后按当前霍尔平滑重播，`H3` 完全直通原厂休眠。切回 `Off`（或模块 `STOP`）时，`H1` 通过直接 `del_cyc` 回收周期定时器，EL0 确认 `cycid == 0` 且 `cyc_state` 空闲（若失败则锁存报错并保留所有权），再清除并验证魔数、等待有界排空，最后逐字恢复且回读校验全部 3 条原厂指令。

钩子地址表、内存布局、共存说明与完整测试数据详见 [docs/architecture-and-benchmarks.zh-CN.md](docs/architecture-and-benchmarks.zh-CN.md)。

## 构建与主机测试

### 1. 校验原厂前置指令并重新生成 EL1 载荷

`--eg` 接收你从自有固件中提取并解密的 Zf C 3.01 EG 载荷；本仓库不包含任何尼康固件。

```sh
python3 tools/generate_payload.py --eg /path/to/zf-c301.eg.bin --verify-only
python3 tools/generate_payload.py --eg /path/to/zf-c301.eg.bin
```

### 2. 使用本地 Fenestra 仓库构建 `zf-lumix-vr.wlm`

```sh
python3 tools/build_wlm.py \
  --fenestra /path/to/Fenestra \
  --eg /path/to/zf-c301.eg.bin
```

或在生成 `src/zf_lvr_payload.h` 后直接调用 Fenestra SDK 构建脚本：

```sh
mkdir -p /path/to/Fenestra/modules/zf-lumix-vr
cp src/zf_lumix_vr.c src/zf_lvr_payload.h src/zf_sel.h /path/to/Fenestra/modules/zf-lumix-vr/
cd /path/to/Fenestra
python3 host/build_sdk_module.py modules/zf-lumix-vr/zf_lumix_vr.c \
  --id zf-lumix-vr --target zf-c301 --optimize s --output-dir build/zf-lumix-vr
```

### 3. 运行主机单元测试（无需相机或模拟器）

```sh
cc -std=c11 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all \
  -Isrc/cave tests/test_lumix_vr.c -o /tmp/test_lumix_vr && /tmp/test_lumix_vr
```

### 4. 运行可选的 Unicorn ARM64 三钩子二进制验证

```sh
python3 tests/verify_unicorn_lumix_vr.py --eg /path/to/zf-c301.eg.bin
```

## 测试状态

| 验证层级 | 状态 | 覆盖范围与说明 |
|---|---|---|
| 静态锚点与前置指令校验 | **通过** | 3/3 钩子指令 + 9 处 RTOS/`BVRSVC` 指令（共 12 字）+ 32 KiB 零填充洞穴均已对照原厂 C 3.01 EG 校验。 |
| `.wlm` 封装与寄存器审计 | **通过** | `42,820 B`，`relocations = 0`，`entry_abi = 1`，`55` 条 CJK 安全 UI 字符串，`5,618` 条 EL1 + `4,048` 条 EL0 指令，`0` 条 FP/SIMD/`x18`。 |
| 主机 EL1 单元测试（ASan + UBSan） | **通过** | 8/8 测试套件（含冷启动拍照模式、6 次快速视频 ↔ 拍照拨杆切换、瞬态校准 F2 重试、Boost `144 mm`、非对称行程、零增量计数、回退退避与恢复）+ 20,000 周期模糊测试在 `-Wall -Wextra -Werror` 下全部通过。 |
| 主机 EL0 生命周期与故障注入 | **通过** | 7/7 消毒测试套件覆盖热重启残留自身魔数安全回收、`Arming...`/`Wait idle...` 有界空闲让出与自动重试、`ST_SETTLE` 按键响应、开机 `card.files` 忙重试、经 RW PA 周期核验魔数并实时更新 `ZV`/`-P` 状态行、零菜单行回写覆盖及 `OK:retry`/`HOLD` 卸载。 |
| 50,000 次因果基准测试 | **通过** | `1.445%`（`24 ms`）、`0.566%`（`8 ms`, `r = 0.9955`）、`0.342%`（`4 ms`, `r = 0.9984`），`0` 越界周期、`0` 瞬时反转、`0` 实时 `D7`。 |
| 三轴滚转与时钟边界测试 | **通过** | `98,000 / 98,000` 段随机三轴轨迹（`1–25 ms`）零越界、零非零末速度；小数周期抖动时钟漂移 `0 ms`。 |
| Unicorn ARM64 三钩子仿真 | **通过** | 6/6 二进制用例覆盖未启用直通、严格 `H3` RAM 窗口过滤、`CAL_PASSIVE` 零定时器规则、直接 `del_cyc` 故障注入（`E_CTX`/`E_NOEXS`/`sta_cyc` 回滚）、`H2` 快速 `D0` + `POSTSERV` + 非 CPU 焦距以及快速拍照 ↔ 视频切换门控（`BVRSVC state=6` 阻断与平滑重播）。 |
| `zf-qemu` 全系统生命周期测试 | **通过（仅生命周期）** | 已验证默认 `Stock (24ms)`（`cycid = 0`、退避后 `io_fail = 7`）、在线切换 `8 ms`（`cycid = 32`、`cyc_ticks = 693`、`cyc_d0 = 610`、机身状态行 `L5 F06 - D:- T289 N0 K0 G0 C1`）及干净 `Off` 拆卸（`cycid = 0`、`cyc_state = 0`、`magic = 0`、3 处钩子逐字恢复）。注：`zf-qemu` 中无实体 BVR9 防抖微控制器对端，因此模拟环境内 `seq = 0`。 |
| 尼康 Zf C 3.01 真机实测 | **尚未测试** | 真机运行、实体 BVR9 `D0` 遥测与 `125 Hz`/`250 Hz` 总线负载、各镜头实时霍尔/陀螺标定以及实拍视频防抖画质**尚未在实体相机上验证**。 |

## 免责声明

这是一个非官方的独立项目，**与尼康公司（Nikon Corporation）、松下控股公司（Panasonic Holdings Corporation）及 Fenestra / WonderLantern 的作者均无关联，也未获得其授权或认可**。"Nikon" 和 "Zf" 是其各自所有者的商标，此处仅用于说明兼容性；"Panasonic" 和 "Lumix" 仅用于说明启发本净室实现的自适应防抖原理。

本仓库不包含尼康或松下固件、解密或修改过的固件镜像，也不包含厂商代码；只包含原创源代码、校验绑定位置所需的最小指令字和地址、位于 `docs/images/` 下的程序化生成基准图表，以及文档。相机和固件需由你自行提供。

本软件**按"原样"提供，不附带任何形式的担保**。改变相机固件的行为可能使保修失效、损坏数据或导致相机故障。任何使用后果由你自行负责。请不要在无法承受故障风险的相机上使用。

## 许可证

本仓库采用知识共享 署名-非商业性使用-相同方式共享 4.0 国际许可协议（[LICENSE](LICENSE)），并附带 Fenestra 商业摄影附加许可（[EXCEPTIONS.md](EXCEPTIONS.md)）。署名与第三方声明请参阅 [NOTICE.md](NOTICE.md)。
