<p align="right"><a href="README.md">English</a> | <b>简体中文</b></p>

# zf-lumixVR — 尼康 Zf 无防抖镜头视频运动模式机身防抖包络模块

适用于 **尼康 Zf（固件版本 C 3.01）** 的独立 [Fenestra](https://github.com/WonderLantern/Fenestra) `.wlm` 模块（模块文件 `zf-lumix-vr.wlm`，模块 ID `zf-lumix-vr`）：在挂载 **无光学防抖（Non-VR）镜头** 且处于 **视频运动防抖（Movie Sport）** 模式时，通过上层等效焦距增益包络（`f_eff(t)`）与 `BVR9` 基线模式选择替代原厂偏硬的视频运动防抖响应，**完全不修改 `BVR9` 协处理器闪存、硬件时钟频率、音圈结构陷波器或底层线圈伺服环路**。

| Profile（菜单 **Lumix Video VR**） | 视频 Sport 模式行为（仅限无光学防抖镜头） |
|---|---|
| `Off (Stock Sport)` | 恢复全部 4 处原厂指令、清零激活魔数并重同步原厂 `D2`，保留 100% 原厂视频 Sport（`1.40 Hz` 截止，`25%` 拐点） |
| `Video Normal (BIS Mov)`（默认） | `480 ms` 单调柔和启动（`85% -> 100%` 无下陷）、阶梯静止极点（`140..200 mm` 对应 `0.466 -> 0.233 Hz`）、`60%` 比例回中拐点（`960`）、`70%` / `48 ms` 软限位缓冲（`-2 / +1` 斜率至 `940`）及无跳变 `-1 / 8 ms` 摇镜跟随（`900`） |
| `Active I.S. (Walk)` | 精细静止极点（`14..29+ mm` 对应 `0.758 -> 0.466 -> 0.233 Hz`）、更积极的 `60%` 行程回中牵引（X/Y `930`，Roll `940`）、`2x` 摇镜切入斜率（`-2 / 8 ms`）与定时过零幅值门限步行识别（`160..1064 ms` 半周期、`2.0 s` 保持，`50..70 mm` 焦段插值 `960 -> 900`） |
| `Boost I.S. (Hold Env)` | 原厂 MCU 最低静止极点 `0.214 Hz`（`m = 255`、`93.8%` 拐点、`140..240 mm` 长焦柔化至 `0.233 Hz`），统一 `110` 慢摇识别阈值、前置甩镜防突变预测与双速（慢摇 `-1 / 16 ms`、快摇 `-1 / 8 ms`）平滑释放 |

| Base Mode | 底层 `BVR9` 静止极点与速度增益拐点 |
|---|---|
| `Normal 0.60Hz + 42Hz Env` | 模式 `0x01`（X/Y `0.602 Hz` 静止截止、`75.0%` 速度增益拐点）+ 独立分轴 `D2` 权重与 `42 Hz` `f_eff(t)` |
| `Active 1.01Hz + 42Hz Env` | 模式 `0x02`（X/Y `1.011 Hz` 静止截止、`50.0%` 速度增益拐点）+ 独立分轴 `D2` 权重与 `42 Hz` `f_eff(t)` |
| `Direct 0x0F + 42Hz Env`（默认） | 按档位独立匹配焦距自适应 `0x0F` 标量：Video Normal 下 `m = 215..252`（`140..200 mm` 对应 `0.466 -> 0.233 Hz`）；Active I.S. 下 `m = 168..252`（`14..29+ mm` 对应 `0.758 -> 0.466 -> 0.233 Hz`）；Boost I.S. 下 `m = 255..252`（`140..240 mm` 对应 `0.214 -> 0.233 Hz`），配合五阶段防突变 `m` 斜率保护与限速 `D0`/`D2` `C^0` 连续分轴权重 |

> [!WARNING]
> 固件模块在相机固件内部以完整权限运行。一旦发生错误，可能导致死机、崩溃、存储卡损坏，
> 或需要拔出电池恢复。使用风险自负；请先阅读 [免责声明](#免责声明)。

## 功能特性

- **严格限定无防抖镜头的视频 Sport 模式（默认安全关闭）**：全部 4 处钩子统一校验完整条件——仅在 **视频模式**、当前生效防抖为 **Sport**、两项镜头光学 VR 标志位均为零，且确认为 **无光学防抖镜头**（已完成快照填充的无 VR Z 卡口/FTZ 自动镜头，或纯手动/电影镜头）时激活。拍照模式（Normal/Sport）、视频 Normal/Off 以及任何带光学防抖的 Z/FTZ 镜头均保持 **100% 原厂行为**。
- **分档焦距静止极点 + 限斜率独立分轴 `D2` 速度权重**：内置净室双曲线截止表（Video Normal / Boost 阶梯表与 Active I.S. 精细表）精确反演原厂 `BVR9` `0x0002A366` 多项式（Video Normal `140..200 mm` 跟踪 `0.466 -> 0.233 Hz`、Active I.S. `14..29+ mm` 跟踪 `0.758 -> 0.233 Hz`、Boost I.S. `0.214 -> 0.233 Hz`），通过硬件安全限频 `cmd 18`（`48/72 ms`）以每次 `<= 16` 步进平滑刷新独立 8 位 X/Y 与 4 位 Roll 权重（含纯横滚触发刷新），并融合 `BVR9` 实时 `1 kHz` 原生陀螺仪状态与解卷积 `125.0 Hz` 霍尔遥测。
- **三种机内实时切换的视频包络**：无需重启即可在 `Video Normal (BIS Mov)`、`Active I.S. (Walk)`、`Boost I.S. (Hold Env)` 与 `Off (Stock Sport)` 之间切换（变焦时平滑更新基线，不重置滤波器状态）。
- **独立分轴对焦点防抖摇镜柔化与双向连续限斜率（Focus-Pt Pan Taper）**：在视频摇镜期间按 X/Y 分轴独立柔化偏心对焦点 VR 偏移量 `(dx, dy)`，与 `PowOn` 解耦并在切入与恢复两个方向均按每帧 `<= 2.29%` 对称限斜率在 `D0` 与 `D2` 帧间同步过渡。
- **带回读校验的可逆卸载**：在菜单中选择 `Off (Stock Sport)` 或停止 Fenestra 时，模块先清零并回读校验激活魔数，再逐一恢复并回读校验全部 4 处 `.text` 原厂指令字后才释放补丁所有权，清空 `BVRSVC` 外层命令去重标志位并在缓存有效时自动触发原厂 `cmd 18` 恢复。

## 设计理念说明（受 Lumix 启发，而非 1:1 移植）

> [!NOTE]
> **简而言之：** `zf-lumixVR` 基于与 Lumix 相同的视频防抖理念——自适应摇镜跟随、渐进式比例回中、软限位缓冲与步行摆动补偿——并在尼康现有的机身防抖（IBIS）架构内重新实现这些行为。由于底层硬件与内环伺服控制回路不同，它的表现不会与 Lumix 完全一致；本项目的目标是在**不修改尼康 `BVR9` 协处理器固件**的前提下，尽可能接近 Lumix 风格的视频防抖手感。

Lumix 的视频防抖采用自适应控制策略，会根据机身运动状态、主动摇镜意图以及传感器距离机械行程极限的远近动态调整防抖响应。`zf-lumixVR` 在完整保留尼康原厂机械防抖硬件与 `8 kHz` 内环音圈控制回路的基础上，通过原创净室（clean-room）上层监督算法重现了这一套行为逻辑。两者的核心架构差异在于：Lumix 直接在底层动态调节多级积分滤波器的极点参数，而 `zf-lumixVR` 则是通过基线模式选择（`0x0F` / `0x01` / `0x02`）与动态分轴/等效焦距增益调节来驱动尼康现有的 `BVR9` 防抖系统。因此，本模块是**受 Lumix 启发的上层算法实现，而非 1:1 移植**。

## 控制系统边界与已知限制

`zf-lumixVR` 仅通过 `BVRSVC` 现有的 `SIO inst7` 上层协议字段（`D2`/`D3` 模式与 5 轴权重、`D0` `f_eff(t)` 与对焦点偏移及 `RXslot` 遥测）工作，完全不修改 `BVR9` 协处理器固件：

- **原厂 MCU 极点下限与滤波器阶数**：在不修改 `BVR9` MCU 固件的前提下，`BVR9` 运行原生 1 阶（`6 dB/oct`）`8 kHz` 漏积分器（`0x24527`），在 `0x0F` 最大标量 `m = 255` 下 X/Y 最低静止截止频率为 **`0.214 Hz`**（`k = 11`，$\tau = 0.745\text{ s}$，时间常数为原厂 Sport `1.400 Hz` 的 `6.55` 倍，但仍高于原生 3 阶 `18 dB/oct` 的 `0.019 Hz` 极点）。
- **横滚轴静止极点**：在原厂 `BVR9` 参数表中，横滚轴（Roll）静止截止对 `m` 斜率为零，固定为 `1.400 Hz`（`k = 72`），但主动横滚旋转期间可通过 `TXslot[10]` 柔化横滚速度增益。

## 环境要求

- 运行 **C 3.01** 固件的尼康 Zf。
- [WonderLantern/Fenestra](https://github.com/WonderLantern/Fenestra)，版本 `v0.1.0-2-g67ca45f`（提交 `67ca45f`），目标 `zf-c301`。
- 已包含 Fenestra 所用 `FENESTRA` 目录的 exFAT 存储卡。

模块在修改内存前会预检全部 4 处 `BVRSVC` `.text` 指令字，仅在每处指令均与 C 3.01 原厂指令一致时才继续挂载；若任一校验不匹配，状态栏会显示错误码并保持原厂固件原封不动。

## 安装方法

1. 从 [Releases](../../releases) 页面下载 `zf-lumix-vr.wlm`（或按下方说明自行构建）。
2. **仅**将 `zf-lumix-vr.wlm` 复制到 exFAT 存储卡的 `FENESTRA/zf-lumix-vr.wlm`（不要复制 `module.json`）。
   在 macOS 上复制时请禁用扩展属性并清理 AppleDouble `._*` 隐藏文件：
   ```sh
   COPYFILE_DISABLE=1 cp -X zf-lumix-vr.wlm "/Volumes/<CARD>/FENESTRA/zf-lumix-vr.wlm"
   find "/Volumes/<CARD>/FENESTRA" -name '._*' -delete
   ```
3. 在 Fenestra 中启用 `zf-lumix-vr` 并激活 Fenestra，将相机拨盘切至 **视频模式**，挂载无 VR 镜头并将机身防抖设为 **Sport**，即可在 **Lumix Video VR** 菜单中选择防抖包络。

如需停用模块，可将文件重命名为 `zf-lumix-vr.wlm.disabled` 或在 Fenestra 模块管理器中关闭。

## 菜单说明

在 Fenestra 菜单中打开 **Lumix Video VR**（相机菜单文本均为英文且仅使用兼容中日韩字库的字符）：

- **Profile**：`Off (Stock Sport)` / `Video Normal (BIS Mov)` / `Active I.S. (Walk)` / `Boost I.S. (Hold Env)`
- **Base Mode**：`Normal 0.60Hz + 42Hz Env` / `Active 1.01Hz + 42Hz Env` / `Direct 0x0F + 42Hz Env`
- **Focus-Pt Pan Taper**：`Off` / `On`
- **Status**：显示挂载/恢复状态（预检或服务错误时显示 `Err sN rM`）；激活状态下点击可刷新实时增益百分比（`G`）、请求模式码（`R`）及最近一次确认发出的 `D2`/`D3` 模式码（`C`）。

用户设置持久保存在 `/FENESTRA/zlvr.sel`（格式 `zf-lumix-vr p=<0..3> b=<0..2> f=<0..1>`）。

## 工作原理

激活时，模块先只读校验 4 处原厂 C 3.01 `BVRSVC` 指令字，将 `9,128 B` 纯整数 EL1 上层反馈载荷写入未使用的 DRAM RX 空洞 `0x412D0000..0x412D3FFF`（`16 KiB`），连续两轮确认 `BVRSVC` 空闲后安装 4 处单指令 `B` 跳板（`0x40E81D40`、`0x40E8464C`、`0x40E85920`、`0x40E85220`），并在逐一回读校验通过后最后发布激活魔数。全部钩子同步运行在单一 `BVRSVC` 任务上，地址段与 [zf-topscreen](https://github.com/QHXWL/zf-topscreen)、[zf-burst-precapture](https://github.com/QHXWL/zf-burst-precapture) 和 [zf-crop](https://github.com/QHXWL/zf-crop) 无任何重叠。详细技术架构与地址表见 [docs/lumix-video-vr.zh-CN.md](docs/lumix-video-vr.zh-CN.md)。

## 构建与主机测试

1. 使用自行提取解密的 Zf C 3.01 EG 载荷校验指令原像与空洞字节：
   ```sh
   python3 tools/generate_payload.py --eg /path/to/zf-c301.eg.bin --verify-only
   ```
   `--eg` 接收你从自有固件中提取解密的 Zf C 3.01 EG 载荷；本仓库不包含任何尼康固件。

2. 基于本地 `WonderLantern/Fenestra`（`67ca45f`）检出目录构建 `zf-lumix-vr.wlm`（自动注入 `-ffixed-x18` 并对 EL1 与 EL0 执行强制 Capstone `0` 浮点/SIMD/`x18` 指令审计）：
   ```sh
   python3 tools/build_wlm.py --fenestra /path/to/Fenestra --output-dir build
   ```
   或直接在 `Fenestra` 目录中调用 SDK 构建脚本（需配合 `-ffixed-x18` 编译器包装或使用 `tools/build_wlm.py`）：
   ```sh
   mkdir -p /path/to/Fenestra/modules/zf-lumix-vr
   cp src/zf_lumix_vr.c src/zf_lvr_payload.h src/zf_sel.h /path/to/Fenestra/modules/zf-lumix-vr/
   python3 /path/to/Fenestra/host/build_sdk_module.py \
     /path/to/Fenestra/modules/zf-lumix-vr/zf_lumix_vr.c \
     --id zf-lumix-vr --target zf-c301 --optimize s --output-dir build
   ```

3. 运行独立主机单元测试、`200,000` 次随机模糊测试、`8 kHz` / `1 kHz` 闭环机械防抖被控对象仿真与 EL0 故障注入生命周期测试（无需相机或模拟器）：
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

## 测试状态

| 检查项 | 状态 |
|---|---|
| 原厂 C 3.01 指令原像与 `16 KiB` 全零空洞校验（`4/4` 处） | 已通过 |
| Capstone EL1 + EL0 强制 `0` 浮点/SIMD/`x18` 指令审计 | 已通过 |
| `.wlm` 打包预检（`relocations = 0`、`entry_abi = 1`、`simd = false`、CJK 字库安全） | 已通过 |
| 主机 EL1 单元测试、边界用例与 `200,000` 次随机模糊测试（`tests/test_lumix_vr.c`，ASan + UBSan） | 已通过 |
| 主机 `8 kHz` / `1 kHz` 闭环机械 IBIS 被控对象与 10 场景抗顿挫测试（`tests/test_closed_loop.c`，ASan + UBSan） | 已通过 |
| 主机 EL0 故障注入与回读卸载生命周期测试（`tests/test_lifecycle.c`，ASan + UBSan） | 已通过 |
| `zf-qemu` 启动、Fenestra 菜单交互、实时挂载、`.sel` 持久化与 `Off` 原样卸载恢复 | 已通过 |
| 尼康 Zf C 3.01 真机硬件测试（Fenestra 激活、冷启动 DRAM 预检、菜单交互与 `ZLVR.SEL` 持久化） | 前置版本已在尼康 Zf C 3.01 真机验证通过；`v0.3.0` 实拍视频表现、多镜头光学 VR 排除矩阵与定量防抖曲线尚未在真机完整测试 |

## 免责声明

这是一个非官方的独立项目，**与尼康公司（Nikon Corporation）、松下控股株式会社（Panasonic
Holdings Corporation）及 Fenestra / WonderLantern 的作者均无关联，也未获得其授权或认可**。
"Nikon" 和 "Zf" 是其各自所有者的商标，此处仅用于说明兼容性。"Panasonic" 和 "Lumix" 是其各自所有者的商标，此处仅用于说明启发本净室上层控制实现的自适应视频防抖设计理念，并不代表功能完全等同或 1:1 移植。

本仓库不包含尼康或松下固件、解密或修改过的固件镜像，也不包含尼康或松下代码；只包含原创源代码、
校验绑定位置所需的最小指令字和地址，以及文档。相机和固件需由你自行提供。

本软件**按"原样"提供，不附带任何形式的担保**。改变相机固件的行为可能使保修失效、损坏数据
或导致相机故障。任何使用后果由你自行负责。请不要在无法承受故障风险的相机上使用。

## 许可证

基于 [CC BY-NC-SA 4.0](LICENSE) 许可发布，并附带 [EXCEPTIONS.md](EXCEPTIONS.md) 中的 Fenestra 商业摄影豁免许可。署名与披露说明见 [NOTICE.md](NOTICE.md)。
