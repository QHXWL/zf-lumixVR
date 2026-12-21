<p align="right"><a href="README.md">English</a> | <b>简体中文</b></p>

# zf-lumixVR（`v0.4.0` — L3.2 多钩子 `zf-lumix-vr.wlm`）

面向 **尼康 Zf（固件 C 3.01）** 与 [WonderLantern/Fenestra](https://github.com/WonderLantern/Fenestra) 的多钩子、**纯观测模式**视频机身防抖（IBIS）遥测与类松下（Lumix 风格）Shadow R6 防抖模块。

> [!WARNING]
> 固件模块以最高系统权限运行，并会在内存中修补运行中的固件代码。任何缺陷或未预料的固件状态都可能导致相机死机、崩溃、存储卡数据损坏，或需要拔出电池恢复。使用前请先阅读[免责声明](#免责声明)。

> [!NOTE]
> **`v0.4.0`（`zf-lumix-vr.wlm`）为严格纯观测模式（`0` 次实时致动器写入）：** `v0.4.0` 仅在与原厂 IBIS 遥测流并行的影子路径中运行三阶类 Lumix 监管控制器及尼康行程包络 R6 规划器，**不会**向防抖微控制器下发任何实时位置控制命令（`D7`），相机的物理传感器防抖行为保持 100% 原厂状态。早期的 `v0.1.0–v0.3.0` 版本（`D2 0x0F` 增益包络系列）仍保留在 [Releases](../../releases) 中。

## 功能特性

- **125 Hz / 250 Hz 多钩子遥测（`H1` + `H2` + `H3`）**：利用 `BVRSVC` 中未使用的事件标志位配合 μITRON 周期定时器（默认 `8 ms / 125 Hz`，高速 `4 ms / 250 Hz`，或 `Stock 24 ms`），直接从原厂 `D0` 接收槽读取 8 kHz 积分陀螺增量、实时动态行程上限、霍尔传感器坐标、加速度计与机身朝向、录像状态以及统一的 CPU / 非 CPU 手动镜头焦距，稳态下**零** `F1`/`F2` RAM 读取开销。
- **类 Lumix Shadow R6 控制器**：净室实现的三阶视频防抖监管算法，提供 Normal IS、Active IS、Boost IS 与 **Auto (Lumix)** 自动模式识别（步行步态识别、三脚架与温漂偏置跟踪、主动摇摄/快速摇摄释放、横竖拍方向切换及 `<= 80 mm` 焦距门限）。
- **尼康机械行程包络守卫**：在影子轨迹规划中严格约束尼康 Zf 的耦合八边形 XY 机械行程包络（`|X| <= L`、`|Y| <= L`、`|X| + |Y| <= 1.414 L`）、平移相关的滚转限幅及三致动器坐标限幅，实现零瞬时反向碰撞的平滑恢复。
- **安全关闭默认与逐字恢复**：每次开机均默认处于 `Off`（不安装任何 EL1 钩子）。切换回 `Off` 时自动停止并删除周期定时器、等待排空、清除并回读验证魔数，最后逐字恢复并回读校验全部 3 条原厂指令。

## 与真实 Lumix 视频防抖有多接近？

从控制原理上看，本影子控制器复现了 Lumix 视频防抖的自适应策略——根据手持抖动、步行步态、三脚架静止、主动摇摄以及接近机械行程边界的程度动态调整响应，同时严格遵守尼康原厂的耦合机械行程包络与 125 µs 接收器动态特性。这是一个**受 Lumix 原理启发的净室实现**，而非 1:1 固件移植。

在 **5,000 组运动测试序列**（`14–200 mm`，共 50,000 次因果重放、覆盖 **12 亿**个仿真 125 µs 机械接收器周期）中，相较于 **Real Lumix** 参考线，`v0.4.0`（`L3.2`）将平均 XY 跟踪误差从 **18.410%**（原厂尼康 Zf Sport 模型，`r = 0.163`）与 **16.166%**（`zf-lumixVR v0.3.0`，`r = 0.181`）降低至默认 `8 ms`（`125 Hz`）周期下的 **0.566%**（`r = 0.996`，**误差缩小 32.5 倍**），以及 `4 ms`（`250 Hz`）周期下的 **0.342%**（`r = 0.998`，**误差缩小 53.8 倍**）：

![因果跟踪误差对比 Real Lumix 基线与焦距分布图](docs/images/rms-progression.png)

### 仿真传感器轨迹叠加对比（`50 mm`）

下方三组真实测试库波形叠加展示了 **Real Lumix**（绿色实线）、**`zf-lumix-vr` v0.4.0（L3.2 默认 `8 ms` 因果接收器）**（蓝色虚线）与 **原厂尼康 Zf Sport `m=64` 模型**（红色点线）在普通摇摄、步行与静止锁定场景下的传感器位置轨迹：

![仿真传感器轨迹叠加：Real Lumix vs. zf-lumix-vr vs. 原厂 Zf Sport](docs/images/trajectory-overlay.png)

### 分模式 Real Lumix 相关性与机械安全不变量

![分模式 Real Lumix 相关性与机械安全验证总览](docs/images/mode-and-safety.png)

| 管线（100% 因果 125 µs 接收器模型） | 总均值 % | Normal % | Active % | Boost % | 相关系数 `r` | `14 mm` | `24 mm` | `50 mm` | `135 mm` | `200 mm` | 越界周期 | 瞬时反转 | 实时 `D7` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **Real Lumix（目标参考基线）** | **0.000** | **0.000** | **0.000** | **0.000** | **1.0000** | **0.000** | **0.000** | **0.000** | **0.000** | **0.000** | — | — | — |
| 原厂尼康 Zf Sport（`m=64` 模型） | 18.410 | 18.880 | 17.763 | 18.587 | 0.1626 | 8.363 | 11.484 | 16.811 | 25.727 | 29.665 | — | — | — |
| `zf-lumixVR v0.3.0`（`D2 0x0F`） | 16.166 | 16.362 | 15.405 | 16.731 | 0.1810 | 5.803 | 8.344 | 13.225 | 23.586 | 29.871 | — | — | — |
| L3.1.1 单钩子（`24 ms`, `F1`/`F2`） | 1.981 | 1.595 | 2.383 | 1.965 | 0.9407 | 0.254 | 0.516 | 1.200 | 3.233 | 4.700 | 0 | 0 | 0 |
| L3.2 原厂周期（`24 ms`, 实时 `D0`） | 1.445 | 1.152 | 1.757 | 1.425 | 0.9733 | 0.174 | 0.362 | 0.870 | 2.359 | 3.460 | 0 | 0 | 0 |
| **L3.2 默认（`8 ms / 125 Hz`）** | **0.566** | **0.462** | **0.654** | **0.581** | **0.9955** | **0.079** | **0.153** | **0.348** | **0.910** | **1.340** | **0** | **0** | **0** |
| **L3.2 高速（`4 ms / 250 Hz`）** | **0.342** | **0.287** | **0.366** | **0.372** | **0.9984** | **0.046** | **0.089** | **0.203** | **0.538** | **0.834** | **0** | **0** | **0** |
| **L3.2 Auto（`8 ms`, 5,000 组热启动）** | **0.532** | — | — | — | **0.9813** | **0.099** | **0.206** | **0.472** | **0.657** | **1.228** | **0** | **0** | **0** |

完整测试数据（含 60 组 6.0 秒动态切换测试、98,000 段三轴滚转守卫遍历与小数周期时钟漂移测试）请参阅 [docs/architecture-and-benchmarks.zh-CN.md](docs/architecture-and-benchmarks.zh-CN.md)。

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
| **Mode** | `Off`（默认）、`Cal RX Passive`、`Full L3.2 Shadow R6` | 每次开机默认处于 `Off`（不写入任何钩子），且不写 `.sel` 持久化文件以保持安全关闭。 |
| **Shadow Span** | `2000 cnt`、`4000 cnt`、`8000 cnt`、`12000 cnt`、`19200 full` | 影子 R6 规划器的 XY 行程计数上限。 |
| **Profile** | `Normal`、`Active`、`Boost`、`Auto (Lumix)` | 选择固定类 Lumix 极点配置或自动模式切换。 |
| **Cadence** | `8 ms (125Hz)`（默认）、`4 ms (250Hz)`、`Stock (24ms)` | 设置 `H1` μITRON 周期 `D0` 轮询频率。 |
| **Status** | 只读实时状态行 | 未启用时显示 `Off stock OK`；启用后显示遥测计数、故障位、周期统计、影子间隙、`Z`（零 `F1`/`F2` 标志）及实时检测标志（`W`/`T`/`P`/`F`/`C`/`R`）。 |

## 工作原理

切换至 `Cal RX Passive` 或 `Full L3.2 Shadow R6` 后，EL0 模块先校验全部前置原厂指令字以及 32 KiB 零填充 RX 代码洞穴（`0x412D8000–0x412DFFFF`），随后上传独立的 AArch64 EL1 载荷（`0` 条 FP/SIMD/`x18` 指令），安装 3 处单指令分支钩子（`0x40E829C8`、`0x40E86144`、`0x40E86A84`）并发布魔数。切回 `Off` 时，模块停止并删除周期定时器、等待排空、清除魔数，并逐字恢复且回读校验全部 3 条原厂指令。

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
cp src/zf_lumix_vr.c src/zf_lvr_payload.h /path/to/Fenestra/modules/zf-lumix-vr/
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
| 静态锚点与前置指令校验 | **通过** | 3/3 钩子指令 + 4 处 RTOS/`BVRSVC` 指令 + 32 KiB 零填充洞穴均已对照原厂 C 3.01 EG 校验。 |
| `.wlm` 封装与寄存器审计 | **通过** | `33,460 B`，`relocations = 0`，`entry_abi = 1`，`48` 条 CJK 安全 UI 字符串，`5,202` 条 EL1 + `2,222` 条 EL0 指令，`0` 条 FP/SIMD/`x18`。 |
| 主机单元测试（ASan + UBSan） | **通过** | 6/6 测试套件 + 20,000 周期模糊测试 + 2,000 组快速 `D0` 重放在 `-Wall -Wextra -Werror` 下全部通过。 |
| 50,000 次因果基准测试 | **通过** | `0.566%`（`8 ms`, `r = 0.9955`）、`0.342%`（`4 ms`, `r = 0.9984`），`0` 越界周期、`0` 瞬时反转、`0` 实时 `D7`。 |
| 三轴滚转与时钟边界测试 | **通过** | `98,000 / 98,000` 段随机三轴轨迹（`1–25 ms`）零越界、零非零末速度；小数周期抖动时钟漂移 `0 ms`。 |
| Unicorn ARM64 三钩子仿真 | **通过** | 4/4 二进制用例覆盖未启用直通、`H1` 周期调度启停、`H2` 快速 `D0` + `POSTSERV` + 非 CPU 焦距，以及 `H3` `f8` 旁路。 |
| `zf-qemu` 全系统生命周期测试 | **通过** | 成功武装 `H1`+`H2`+`H3`（`cycid = 32`、`509` 次周期中断、`525` 次 `D0` 回调、`1,052` 次 `f8` 旁路），切回 `Off` 后干净清理至 `cycid = 0`、`magic = 0` 并逐字恢复原厂指令。 |
| 尼康 Zf C 3.01 真机实测 | **尚未测试** | 真机运行、`125 Hz`/`250 Hz` 下的真实 `D0` 总线负载、实时霍尔/陀螺标定以及实拍视频画质对比**尚未在实体相机上验证**。 |

## 免责声明

这是一个非官方的独立项目，**与尼康公司（Nikon Corporation）、松下控股公司（Panasonic Holdings Corporation）及 Fenestra / WonderLantern 的作者均无关联，也未获得其授权或认可**。"Nikon" 和 "Zf" 是其各自所有者的商标，此处仅用于说明兼容性；"Panasonic" 和 "Lumix" 仅用于说明启发本净室实现的自适应防抖原理。

本仓库不包含尼康或松下固件、解密或修改过的固件镜像，也不包含厂商代码；只包含原创源代码、校验绑定位置所需的最小指令字和地址、位于 `docs/images/` 下的程序化生成基准图表，以及文档。相机和固件需由你自行提供。

本软件**按"原样"提供，不附带任何形式的担保**。改变相机固件的行为可能使保修失效、损坏数据或导致相机故障。任何使用后果由你自行负责。请不要在无法承受故障风险的相机上使用。

## 许可证

本仓库采用知识共享 署名-非商业性使用-相同方式共享 4.0 国际许可协议（[LICENSE](LICENSE)），并附带 Fenestra 商业摄影附加许可（[EXCEPTIONS.md](EXCEPTIONS.md)）。署名与第三方声明请参阅 [NOTICE.md](NOTICE.md)。
