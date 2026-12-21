<p align="right"><a href="README.md">English</a> | <b>简体中文</b></p>

# zf-lumixVR — 尼康 Zf 无防抖镜头视频运动模式机身防抖包络模块

适用于 **尼康 Zf（固件版本 C 3.01）** 的独立 [Fenestra](https://github.com/WonderLantern/Fenestra) `.wlm` 模块（模块文件 `zf-lumix-vr.wlm`，模块 ID `zf-lumix-vr`）：在挂载 **无光学防抖（Non-VR）镜头** 且处于 **视频运动防抖（Movie Sport）** 模式时，通过上层等效焦距增益包络（`f_eff(t)`）与 `BVR9` 基线模式选择替代原厂偏硬的视频运动防抖响应，**完全不修改 `BVR9` 协处理器闪存、硬件时钟频率、音圈结构陷波器或底层线圈伺服环路**。

| Profile（菜单 **Lumix Video VR**） | 视频 Sport 模式行为（仅限无光学防抖镜头） |
|---|---|
| `Off (Stock Sport)` | 恢复全部 4 处原厂指令并清零激活魔数，保留 100% 原厂视频 Sport（`1.40 Hz` 截止，`25%` 拐点） |
| `Video Normal (BIS Mov)`（默认） | `240 ms` 柔和启动斜坡、`60%` 比例回中拐点（`960`）、`70%` / `48 ms` 软限位缓冲（`940`）及无跳变 `-1 / 8 ms` 摇镜跟随（`900`） |
| `Active I.S. (Walk)` | 更积极的 `60%` 行程回中牵引（`930`）、`2x` 摇镜切入斜率（`-2 / 8 ms`）与施密特迟滞步行摆动识别（`960`） |
| `Boost I.S. (Hold Env)` | 在机械行程低于 `85%` 时抑制摇镜脱离，适合定点手持机位（配合 `Direct 0x0F + 42Hz Env` 时静止极点约 `0.33 Hz`、拐点 `92.2%`） |

| Base Mode | 底层 `BVR9` 静止极点与速度增益拐点 |
|---|---|
| `Normal 0.60Hz + 42Hz Env` | 模式 `0x01`（X/Y `0.602 Hz` 静止截止、`75.0%` 速度增益拐点）+ `42 Hz` `f_eff(t)` 包络 |
| `Active 1.01Hz + 42Hz Env` | 模式 `0x02`（X/Y `1.011 Hz` 静止截止、`50.0%` 速度增益拐点）+ `42 Hz` `f_eff(t)` 包络 |
| `Direct 0x0F + 42Hz Env`（默认） | 模式 `0x0F`：在 Video Normal / Active I.S. 下使用标量 `168`（`0.758 Hz` 截止，`65.6%` 拐点），在 Boost I.S. 下使用标量 `236`（`0.330 Hz` 截止，`92.2%` 拐点） |

> [!WARNING]
> 固件模块在相机固件内部以完整权限运行。一旦发生错误，可能导致死机、崩溃、存储卡损坏，
> 或需要拔出电池恢复。使用风险自负；请先阅读 [免责声明](#免责声明)。

## 功能特性

- **严格限定无防抖镜头的视频 Sport 模式（默认安全关闭）**：全部 4 处钩子统一校验完整条件——仅在 **视频模式**、当前生效防抖为 **Sport**、两项镜头光学 VR 标志位均为零，且确认为 **无光学防抖镜头**（已完成快照填充的无 VR Z 卡口/FTZ 自动镜头，或纯手动/电影镜头）时激活。拍照模式（Normal/Sport）、视频 Normal/Off 以及任何带光学防抖的 Z/FTZ 镜头均保持 **100% 原厂行为**。
- **宽行程速度拐点 + `42 Hz` 上层增益包络**：将 `D2 00` / `D3 00` 的 Sport 模式命令从原厂 `1.40 Hz` 静止截止与 `25%` 速度增益衰减拐点重映射至更宽的 `BVR9` 基线模式（`0x01`、`0x02` 或 `0x0F` Direct），同时基于经校验的 `125.0 Hz`（`8.000 ms`）霍尔位移遥测实时驱动平滑的 `42 Hz` X/Y 共享等效焦距增益包络 `f_eff(t)`。
- **三种机内实时切换的视频包络**：无需重启即可在 `Video Normal (BIS Mov)`、`Active I.S. (Walk)`、`Boost I.S. (Hold Env)` 与 `Off (Stock Sport)` 之间切换。
- **对焦点防抖摇镜柔化（Focus-Pt Pan Taper）**：在视频摇镜期间可选自动柔化偏心对焦点 VR 偏移量。
- **带回读校验的可逆卸载**：在菜单中选择 `Off (Stock Sport)` 或停止 Fenestra 时，模块先清零并回读校验激活魔数，再逐一恢复并回读校验全部 4 处 `.text` 原厂指令字后才释放补丁所有权，并清空 `BVRSVC` 外层命令去重标志位，使下次取景或防抖刷新立即重新同步控制器模式。

## 控制系统边界与已知限制

`zf-lumixVR` 仅通过 `BVRSVC` 现有的 `SIO inst7` 上层数据包字段工作，不改写 `BVR9` 内部伺服固件：

- **静止极点与输入增益包络的区别**：`TXslot+0x42..+0x43`（`f_eff(t)`）缩放 X/Y 输入速度激励（$g \cdot u[n]$，在 `60%` 行程内静止时收敛至 `1.00x`，在摇镜或限位驻留时平滑衰减至最低 `0.35x`）。零输入自由衰减特性（$y[n] = (1-k)y[n-1]$）由所选 `BVR9` **Base Mode** 决定（`0.602 Hz`、`1.011 Hz`、`0.758 Hz`，或 `0x0F` Boost 下的 `0.330 Hz`，并非原生 `0.019 Hz` 极点替换），且横滚轴（Roll）保持 `BVR9` 内部 `1.400 Hz` 静止极点。
- **X/Y 共享增益与模式锁存时序**：由于 `f_eff(t)` 为单一标量字段，单轴大幅摇镜或接近限位时会同时降低 X 与 Y 两轴增益。`BVR9` 在收到 `D2 00` / `D3 00` 事件时锁存基线模式；切换 `Base Mode` 或切回 `Off` 后，重新进入视频实时取景或切换一次机身防抖选项即可确保立即下发新模式包。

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

激活时，模块先只读校验 4 处原厂 C 3.01 `BVRSVC` 指令字，将 `4,096 B` 纯整数 EL1 上层反馈载荷写入未使用的 DRAM RX 空洞 `0x412D0000..0x412D3FFF`（`16 KiB`），连续两轮确认 `BVRSVC` 空闲后安装 4 处单指令 `B` 跳板（`0x40E81D40`、`0x40E8464C`、`0x40E85920`、`0x40E85220`），并在逐一回读校验通过后最后发布激活魔数。全部钩子同步运行在单一 `BVRSVC` 任务上，地址段与 [zf-topscreen](https://github.com/QHXWL/zf-topscreen)、[zf-burst-precapture](https://github.com/QHXWL/zf-burst-precapture) 和 [zf-crop](https://github.com/QHXWL/zf-crop) 无任何重叠。详细技术架构与地址表见 [docs/lumix-video-vr.zh-CN.md](docs/lumix-video-vr.zh-CN.md)。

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

3. 运行独立主机单元测试、`200,000` 次随机模糊测试与 EL0 故障注入生命周期测试（无需相机或模拟器）：
   ```sh
   mkdir -p build
   cc -std=c11 -Wall -Wextra -Werror -DZF_LVR_HOST \
      -fsanitize=address,undefined -fno-sanitize-recover=all \
      src/cave/lvr_cave.c tests/test_lumix_vr.c -o build/test_lumix_vr
   ./build/test_lumix_vr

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
| 主机 EL0 故障注入与回读卸载生命周期测试（`tests/test_lifecycle.c`，ASan + UBSan） | 已通过 |
| `zf-qemu` 启动、Fenestra 菜单交互、实时挂载、`.sel` 持久化与 `Off` 原样卸载恢复 | 已通过 |
| 尼康 Zf C 3.01 真机硬件测试（Fenestra 激活、冷启动 DRAM 预检、菜单交互与 `ZLVR.SEL` 持久化） | 已在尼康 Zf C 3.01 真机验证通过；多镜头光学 VR 排除矩阵与定量实拍曲线尚未完整测试 |

## 免责声明

这是一个非官方的独立项目，**与尼康公司（Nikon Corporation）及 Fenestra / WonderLantern
的作者均无关联，也未获得其授权或认可**。"Nikon" 和 "Zf" 是其各自所有者的商标，此处仅用于说明兼容性。

本仓库不包含尼康固件、解密或修改过的固件镜像，也不包含尼康代码；只包含原创源代码、
校验绑定位置所需的最小指令字和地址，以及文档。相机和固件需由你自行提供。

本软件**按"原样"提供，不附带任何形式的担保**。改变相机固件的行为可能使保修失效、损坏数据
或导致相机故障。任何使用后果由你自行负责。请不要在无法承受故障风险的相机上使用。

## 许可证

基于 [CC BY-NC-SA 4.0](LICENSE) 许可发布，并附带 [EXCEPTIONS.md](EXCEPTIONS.md) 中的 Fenestra 商业摄影豁免许可。署名与披露说明见 [NOTICE.md](NOTICE.md)。
