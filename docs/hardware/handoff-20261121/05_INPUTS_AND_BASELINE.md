# 输入来源、基线与开发工具

## Devin 提到的三个输入

| 项目 | 包内路径与核验结果 |
| --- | --- |
| TopFace 板端目录 | `08_inputs/topface/tfp1116/` 为本地 SD 副本的 73 个文件，保留 `model/topface.kmodel`、模型身份、输出契约和服务代码。KModel SHA-256 为 `f9bb4021ec0ca812e2dca333953ba72ca775b1c8a18fccf0f9ac0ec87f241f88`，与模型身份和历史读回清单一致。历史源码清单的 70 项中有 69 项逐字节相同，`run_topface_service.py` 保留 SD 副本的实际版本。 |
| R37 浮点 ONNX | `08_inputs/r37/models/field_heatmap.onnx`，SHA-256 为 `adc397fb5e96472a6750c9dbf2928c0a455bcb4d27a01559383d9794ae7a73c2`，与 R37 `onnx-export.json` 相同。附 uint8 ONNX、KModel、导出与验证记录。浮点 ONNX 输入 RGB float32 [0,1] NCHW，`1×3×96×160`；输出 `1×12×24×40`。从 640×360 缩到 160×90 后上下各补 3 行，具体见 R37 说明。KModel SHA-256 为 `2a3825cc6059cc7ce676497923f6253b30a8f7b94c5fb6abc6a866c02d27d26e`。 |
| 雷达原始资料 | `08_inputs/radar/rador.zip` 为原包，另解出 `fzq/path_plan.c`、`radar_startup.c`、`radar_v6.c`。原包缺这三个同名模块的 `.h` 文件。`08_inputs/radar/r40_f407_side/Radar.h` 和 `Radar.c` 来自 R40 接收端，源码要求以雷达对端固件或实抓包确认版本和命令值。当前缺雷达对端 `radar_v6.h`、`radar_startup.h`、`path_plan.h` 和可核验的实车线抓包。 |

历史 TopFace 源码清单与输出配置供接入时比对。R37 原始大包里的训练数据及完整轨迹帧保留在本地发布件。附件收录推理需要的模型、数据定义、结果和导出记录。两个模型继续冻结，当前缺口由实拍和实机数据评估。

## 新旧工程定位

- **Devin 的接续主线**为对话中所述 Mac 新仓库 `~/Desktop/other/k230-f407-transport-car`，上一轮报告无远端，本地提交 `a7eb178`。Windows 的项目主入口是聚合目录。已在本地 `k230-continuous-sim`、`k230worker`、`k230-vision-optimized` 检查，未发现该对象。Devin 原工作区的计划、v2 契约、RB-1/RB-2 与 M0/M1 证据优先。原工作区确认后再继续。
- **旧工程克隆**。本机 `repos/k230-continuous-sim` 的 `main` 为 `cd4f8bf0d558b902c2d4ad9d4b99531f88fbcaf6`，origin 为 `https://github.com/smartlotus/k230-continuous-sim.git`。R40 工作树为 `59cb5a966179660b4243c0b34df8e80e7af15f31`。原始 `repos/k230worker` 在 `fbb26f6`，带当前用户自己的工作改动。Devin 已固定的具体导入来源应查新仓库 `evidence/m0/m0-2.json`。
- **离线工程**。`07_legacy_reference/` 提供原始电控 `Transport_car.zip` 和带源码、历史验证及比赛资料的 R40 ZIP，R40 和 R37 原发布包的 SHA-256 已与旧回执核对。`07_legacy_reference/r41_display/` 中的显示模块、独立预览、测试与交接来自 `ce25367286b2257558478101b850ae077456744f` 的 R41 分支。R41 当前提供独立显示实现和测试，板端运行时与实屏验收见原交接的待办。
- **M0/M1 状态**。据 Devin 上轮报告，M0-1/2/5/6、M0 硬件准备、M1-2 主机部分和 M1-4 已做，M1-3 的亚博串口板级接线待定。未做的是 M1-1、M1-5、M1-6、M1-7。`python -B tools/run.py test` 的 Mac/Linux 结果由 Devin 原证据复核，其中依赖 NumPy/OpenCV 的扩展项尚未在含依赖的环境用新用例全跑。本交接验证的是文件和工具可用性。

## 本次环境确认

| 项目 | 确认值 |
| --- | --- |
| Windows Python | 3.11.5，通过 Anaconda 路径。当前环境有 NumPy、OpenCV、ONNX Runtime。`py` 还能定位到 3.12 和 3.13 |
| Git | 2.51.0.windows.2，当前 Git 已配身份，名称 `smartlotus`。Devin 按其原工作区或机器的身份配置提交 |
| 本机 C 工具链 | MinGW GCC 15.2.0；Ubuntu 24.04 WSL 的 Python 3.12.3、GCC 13.3.0 可执行 |
| F407 ARM | WSL 下已执行版本检查，Arm GNU 13.2.1，CMake 3.28.3，Ninja 1.11.1 |
| Blender | Windows Blender 5.3.0，用于打开现有三维工程 |
| OPS | 新仓库使用其本地 `.ops/tools/ops.py`。旧仓库亦随仓库保留同路径。整理机器的技能副本是 `C:/Users/28389/.agents/skills/pipeline-ops/scripts/ops.py` |

Windows 整理机的 ARM/CMake/Ninja 在项目 `worktrees/stm32-f407-opt/.ops/local/f407-toolchain/root/usr/bin`。WSL 直接运行 CMake 需加同根的 `usr/lib/x86_64-linux-gnu` 到 `LD_LIBRARY_PATH`。在 Ubuntu 24.04 WSL 的 Bash 中可复核：

```bash
toolroot=/mnt/c/Users/28389/Desktop/k230-project/worktrees/stm32-f407-opt/.ops/local/f407-toolchain/root/usr
export PATH="$toolroot/bin:$PATH"
export LD_LIBRARY_PATH="$toolroot/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
arm-none-eabi-gcc --version
cmake --version
ninja --version
```

R40 有历史 Release 构建回执。新工程的 ARM 构建需在可访问 `a7eb178` 的工作区执行。若 Devin 运行在 Mac，需检查 Mac 或 Linux 容器自己的可用工具链，以上路径供此台 Windows 主机使用。
