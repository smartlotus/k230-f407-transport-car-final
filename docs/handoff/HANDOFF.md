# 交接文档：K230 + F407 搬运车 v2

写给接手这个仓库的人或 agent。读完这一篇再按第 9 节的顺序读其他文档。

> 2026-11-25 续接。后续统一在 `smartlotus/k230-f407-transport-car-final` 开发。M5-2 从旧仓库 `ops/m5-close-confirmation@c8d4d32` 验收快照迁入。两个起点、两套任务码的四轮都在 180 秒以内完整返程，三个故障对照按预期停车。七份遥测逐周期精确重放。[整轮复现步骤](../runbooks/RB-Blender-workcell.md#整轮闭环矩阵) · [验收记录](../../evidence/m5/blender-round.json)
>
> 仿真使用冻结的 R37、TopFace、K230 任务码追踪器和 F407 `Car_Step`。二维码侧视使用仿真假设，雷达回执和执行器回读使用主机夹具。以下各节保留 M4-3 交接快照，第 10 节为当前接续步骤。[仓库关系及资料索引](REPOSITORIES.md)
>
> 2026-11-26 m1-8-prep 合入：固件里增加横移比例和陀螺比例两个标定量，`calib_odometry` 从演练记录和卷尺读数拟合里程计参数，在运动学仿真里验证过。[RB-3](../runbooks/RB-3-chassis-calibration.md) · [验收记录](../../evidence/m1/m1-8-prep.json)
>
> 2026-11-26 m5-2b 合入：Blender 渲染改为无状态并带种子，加工区取回增加高度梯，整轮验收改用带种子的矩阵。M5-2 的四轮通过在这台 Mac 上不能复现；不调门限的 12 轮矩阵里 7 轮通过，余量薄在夹持偏心、用时和黑色物料识别三处，都要实车才能定。[稳健性记录](../../evidence/m5/blender-robustness.json) · [修订第 19 节](../plan/07-revisions.md)
>
> 2026-11-26 hw-ports 合入：轮电机总线驱动、按配置绑定的 STM32 端口层、轮电机和 IMU 台架工具。固件默认仍然不向轮电机发任何指令（`board.wheel_output` 为 0）。需要人到场的步骤按顺序列在 [人工事项清单](HUMAN-TODO.md)。[总线契约](../contracts/zdt-bus.md) · [验收记录](../../evidence/m1/hw-ports.json) · [修订第 18 节](../plan/07-revisions.md)
>
> 2026-11-25 M3-1 主机部分合入。核心雷达客户端改用 v6 真实协议，按下启动键时重扫并重建路线，出发后雷达不再影响任务。雷达作者的原始客户端原样在主机上编译作参照。设备怎样应答是反推的假设，实车步骤在 RB-H8，第一步只需要雷达板和一个 USB 转串口。M5-2 没有在这次改动后重跑；按键重扫会让出发多等一次扫描的时间，代价见修订第 17.1 节。[协议契约](../contracts/radar-v6.md) · [验收记录](../../evidence/m3/m3-1.json) · [RB-H8](../runbooks/RB-H8-radar.md) · [修订第 17 节](../plan/07-revisions.md)

## 1 仓库和当前状态

| 项 | 值 |
| --- | --- |
| GitHub | https://github.com/smartlotus/k230-f407-transport-car （私有，账号 `smartlotus`） |
| 主分支 | `main`，本地和远端一致；每个任务另有一个 `ops/<任务号>` 分支，都已推送 |
| 交接时的代码提交 | `43f30d3`（M4-3 合入）。本文档和 `docs/handoff/` 在它之后的一个提交里 |
| `config_id` | `a602c499`，182 个配置值，其中 21 个是 `UNKNOWN` |
| ARM 固件 | Release 构建通过，FLASH 98712 B，RAM 44592 B。**只编译过，从未烧录** |
| 测试（M4-3 时） | firmware 252、host 150（2 项缺依赖跳过）、k230 107（2 项跳过）、firmware-legacy 12；macOS 和 Linux 容器都通过 |
| 旧仓库 | `smartlotus/k230-continuous-sim`，只读，不要改。导入的文件登记在 `IMPORT_MANIFEST.json` |
| 本机路径 | `~/Desktop/other/k230-f407-transport-car` |

**一句话现状**：不依赖硬件的部分做完了大半，全部有主机测试和仿真证据；依赖实车的部分一项都没有开始，没有任何实车数据。

## 2 项目目标和硬约束

K230 CanMV + STM32F407ZGT6 搬运车，比赛流程：一键启动 → 扫码并显示任务码 → 雷达避障 → 两批物料抓放（原料区、粗加工区、暂存区）→ 第二批在暂存区同色码垛 → 回到抽中的启停区。限时 180 s，停止 15 s 即结束。规则摘要在 `docs/plan/06-rules-digest.md`。

不能违反的约束（`AGENTS.md` 里也有）：

- 赛场不能增设定位标识。模型冻结，不重训（除非决策门 D4 且用户批准）。
- K230 只输出像素，不持有任务状态，不下发运动指令。位姿、路线、任务状态都在 F407。
- 只有一个臂上俯视相机，分时使用：行驶时看地面做定位，到工位后看物料和圆环。
- 现场未知的量写进 `config/` 并标 `UNKNOWN`，不要猜；仿真用的假设值标 `ASSUMED`。
- 让电机转动的操作必须有人在场，按 `docs/runbooks/` 执行。
- `firmware/legacy/` 和 `firmware/port/stm32/cube/` 逐字节冻结，不要改。

## 3 进度

状态说明：“主机完成”指代码、主机测试、仿真证据都有，实车部分没做。

| 任务 | 内容 | 状态 | 证据 |
| --- | --- | --- | --- |
| M0-1、M0-2、m0-7 | 建仓、导入旧模块和归档资料 | 完成 | `evidence/m0/` |
| M0-5 | 协议 v2（HELLO、DRIVE、K 帧、M 帧） | 主机完成 | `evidence/m0/m0-5.json`，`docs/contracts/protocol-v2.md` |
| M0-6 | 配置链和 `config_id` | 完成 | `evidence/m0/m0-6.json` |
| M0-3、M0-4 | 硬件事实表、双板实线握手 | **未开始，要实车** | 步骤在 `docs/runbooks/RB-1`、`RB-2` |
| M1-1、M1-2、M1-4 | 核心骨架、电机帧和麦轮解算、里程计和定位预测 | 主机完成 | `evidence/m1/` |
| M1-3 | IMU 驱动 | 解析器在核心里；串口接线未做，要硬件事实 | — |
| M1-5、5b、5c | 路径跟随、末段精停、延迟鲁棒性 | 主机完成 | `evidence/m1/m1-5*.json` |
| M1-6、6b | 运动学闭环仿真、包络裁判、蒙特卡洛 | 完成 | `evidence/m1/m1-6*.json` |
| M1-9 | 路线节点挪到车道中线、行驶中保持航向 | 完成 | `evidence/m1/m1-9.json` |
| M1-7、7b、7c | 遥测格式、记录器、重放比对 | 主机完成；STM32 遥测串口未绑定 | `evidence/m1/m1-7*.json`，`docs/contracts/telemetry.md` |
| M1-8 | 底盘标定和漂移辨识 | **未开始，要实车** | `docs/runbooks/RB-3` |
| M2-1 | K230 场地特征服务、模型坐标换算 | 主机完成；板端未验证 | `evidence/m2/m2-1.json` |
| M2-2 | 相机模型、外参和内参标定工具 | 主机完成 | `evidence/m2/m2-2.json`，`docs/contracts/camera-model.md` |
| M2-3 | 定位器的视觉更新（角点）、保持和重定位 | 主机完成 | `evidence/m2/m2-3.json`，`docs/contracts/localizer-update.md` |
| M2-4a、4b、4c | 带噪声的特征合成、蒙特卡洛、延迟标定工具、错接受的修正 | 运动学仿真部分完成；Blender 闭环未开始 | `evidence/m2/m2-4*.json` |
| M2-6a | 灰道边缘观测（F407 和仿真） | 主机完成；K230 上的边缘检测算法未做 | `evidence/m2/m2-6a.json` |
| M2-5、M2-7 | 关键点模型实拍评估、实车定位验收 | **未开始，要实车** | — |
| M3-1 | 雷达实协议 | 主机完成：v6 客户端、按键重扫、原始客户端参照测试、抓包解码和台架工具。STM32 雷达串口未绑定；H8 未做 | `evidence/m3/m3-1.json`，`docs/contracts/radar-v6.md` |
| M3-2 | 扫码搜索、原料区停靠偏移、转盘中心拟合 | 主机完成；原料区在线自校并入 M4-6 | `evidence/m3/m3-2.json` |
| M3-3 | 抓放计数、自检原因、屏幕显示逻辑 | 主机完成；实屏未验证 | `evidence/m3/m3-3.json` |
| M3-4 | 启动流程（展开、等第一次视觉修正） | 主机完成 | `evidence/m3/m3-4.json` |
| M3-5 | 出发到扫码实车验收 | **未开始，要实车** | — |
| M4-2 | 机构运动学、夹持中心的图像投影、示教工具 | 主机完成 | `evidence/m4/m4-2.json`，`docs/contracts/arm-kinematics.md` |
| M4-3 | 对准器 | 模块和合成观测测试完成；**还没接进任务流程** | `evidence/m4/m4-3.json`，`docs/contracts/aligner.md` |
| M4-1、M4-4 到 M4-7 | 机构驱动、任务视觉接入、持料证据、转盘取料、工位验收 | 未开始 | — |
| M5、M6 | 任务状态机 v2、整轮、比赛化 | 未开始 | — |

对计划书的全部修订记在 `docs/plan/07-revisions.md`（16 节），和 01–05 冲突时以它和 `06-rules-digest.md` 为准。

## 4 仿真得出的结论

以下都来自主机运动学仿真，相机、底盘、噪声参数全部是假设值，不是实车结论。

- **名义参数**：六组场景（两个启停区 × 三种障碍）都跑完，24 取 24 放，用时 70–86 s，车体离车道边最近约 51 mm。
- **没有视觉修正**：加上假设的未标定误差后 200 轮里 186 轮越界。
- **有视觉修正**（角点，带像素噪声、漏检、假点、相机标定误差、地图误差，K 帧 10 Hz、帧龄约 90 ms）：200 轮都跑完，无越界。
- **“不确定度超限就停车”这条保护现在用不了**：按假设的漂移参数（`k_cross` 0.03、`k_strafe` 0.10），车道门限打开后 200 轮全部中途停车；换成“已标定”的假设参数并启用四类地标后约 175–179 轮跑完。阈值和过程噪声要等 M1-8 的实测再定。主机默认 `ignore_lane_clearance` 为真，板级默认为假。
- **取帧延迟标错影响最大**：真实延迟比配置多 80 ms 时 30 轮里 22 轮越界。上车后必须用 `host/tools/calib_latency.py` 标定。
- **只启用黄区和蓝区角点时**约 28% 的行驶时间视野里没有地标，最长约 1.36 m。圆环中心和场地角点（`enabled_landmark_kinds` 里没有）要等实拍评估（决策门 D2）才能启用。
- **只有灰道边缘、没有角点不行**：边只约束法向和航向，沿车道方向会漂。
- **遥测**：级别 2 平均每步 331 字节，需要不低于 921600 波特；级别 1 在 460800 下够用。

途中查出并修掉的三类“把位姿改错”的情况，下次遇到类似现象先看这三处：重定位时一个真点加两个假点凑出自洽解（现在要连续两帧一致）；横移时过程噪声过小导致真地标被拒（加了 `k_strafe`）；协方差大时单个假点被当成单点更新接受（修正量超过 30 mm 要第二帧确认）。

## 5 还没做的事

**主机上还能做的**

1. **M5-1 任务状态机 v2**：把对准器、重新瞄准、底盘微移、故障策略接进任务。这是最后一块大的。各工位的目标平面高度、下爪高度、车载仓位置在硬件事实表里，没有它们只能用假设值。现在整轮仿真里的抓放是理想模型（`firmware/host/host_workcell.c`）。
2. **M2-4 的 Blender 闭环**：真实渲染图经 K230 感知代码到主机核心。要装 Blender、numpy、OpenCV、onnxruntime。
3. **M2-6 的 K230 部分**：用经典算法从图像里检出灰道和黄区的分界线段。端点顺序的约定已经定了（`docs/contracts/protocol-v2.md` 第 6 节）。
4. M4-4（任务视觉接进新运行时）、M4-5（持料证据、放置确认）的主机部分。
5. STM32 端口层：遥测串口、电机、IMU、机构、按键的绑定。代码可以先写，但引脚和串口分配要硬件事实表。

**必须有实车才能做的**：M0-3、M0-4、M1-8、M2-5、M2-7、M3-5、M4-1、M4-6、M4-7、M5-3、M6 全部。

## 6 缺的输入（按优先级）

1. **硬件事实表**（`docs/runbooks/RB-1-hardware-facts.md`）：串口和引脚、电机回读方式、机构执行器类型、各工位的高度。用户说暂时给不了。
2. **双板实线握手的抓包**（`docs/runbooks/RB-2-board-handshake.md`）：只要两块板和两根线。
3. **雷达实测（RB-H8）**。A 步只要雷达板、一个 USB 转串口和电脑：`radar_probe` 用车上那份客户端直接和真雷达对话，给出固件版本、两个区域位姿、扫描时长和方格结果。另要确认雷达接 F407 的哪一路串口，以及摆车方式是否和雷达标定一致。[雷达接续](../hardware/radar/README.md) · [RB-H8](../runbooks/RB-H8-radar.md)
4. **一次带车的标定**：底盘（轮径、横移比例、漂移）和相机（内参、安装、延迟）。工具都已做好。
5. **向裁判确认两件事**：“出发之后才可展开”指按下启动键之后还是驶出启停区之后（现在按前者做，见 `07-revisions.md` 第 13 节）；抓取分按 12 件还是 6 件算。

## 7 没有验证过的东西

接手后不要把这些当成已经成立：

- 固件从未上板。STM32 端口层只绑定了感知串口，轮、机构、IMU、雷达、按键、遥测端口都没有绑定。
- K230 板端代码都没有上板：KPU 模型加载和推理、相机设备映射、显示入口（`k230/bench/mission_service.py`）。
- 关键点模型的 F1（约 0.95）是在“从场地预览图取景”的合成图上量的，不是实拍。
- 容差模式的遥测重放、板级配置的重放只在主机记录上验证过。
- Linux 容器测试和 ARM 构建的结果来自执行 agent 的报告，我审的是代码和证据，没有每次自己重跑容器。
- 执行 agent 报告本机 `/usr/bin/cc` 因 Xcode 许可失效，测试时用了指向 CommandLineTools 的临时路径；我只确认过 `cc --version` 能运行。测试如果报许可错误，要重新接受 Xcode 许可。
- 雷达设备的行为（契约 `radar-v6.md` 第 5 节的 11 条假设）没有一条经过实测。雷达障碍方格到车道的对应关系、雷达存的启停区位姿是否与本车的摆车方式一致，也没有核对过。
- Blender 整轮在仿真里不稳健：同一份代码换一个渲染噪声样本就可能不过。M5-2 记录的四轮通过只是一条确定性轨迹。

## 8 怎么继续干

**环境**

- Python 3.11：本机在 `~/.local/share/uv/python/cpython-3.11-macos-aarch64-none/bin/python3.11`。系统自带的 `python3` 是 3.9，只用来跑 `.ops/tools/ops.py`。
- 本机 Python 没有 numpy、OpenCV、onnxruntime；需要时用 `uv run --with numpy --with opencv-python-headless --with onnxruntime`。
- 运行仿真脚本要 `PYTHONPATH=".:k230"`。
- ARM 构建和 Linux 测试走 Docker（ARM 镜像名 `k230-f407-arm-build`；Linux 测试镜像 `k230-f407-host-gcc`，由 `tools/docker/host-gcc.Dockerfile` 构建，用法写在文件头）。本机的 Docker 是 OrbStack，没启动时先 `open -ga OrbStack`。

**常用命令**（完整列表在 `AGENTS.md`）

```text
python3.11 -B tools/run.py test [--suite firmware|firmware-legacy|k230|host]
python3.11 -B tools/run.py gen-config --check
python3.11 -B tools/import_legacy.py --verify
python3.11 -B host/tools/lane_audit.py --check
python3.11 -B host/tools/edge_audit.py --check
python3.11 -B tools/run.py sim kin --zone 1 --grids 3 [--vision] [--record 文件.tlm]
python3.11 -B tools/run.py build arm
```

**OPS 流程**（协议在 `.ops/PROTOCOL.md`）

- `python3 .ops/tools/ops.py status` 看状态，交接时是 healthy，没有认领中的任务。
- `task-add` 和 `finish` 只有 `--agent coordinator` 能做。实现方认领任务、在 `ops/<任务号>` 分支上做、checkpoint、release。
- 协调方收尾：`git checkout main && git merge --no-ff ops/<任务号>`，然后 `ops.py finish --task … --agent coordinator --source-commit <分支头> --evidence evidence/…json`，提交 `.ops/tasks/<任务号>.json`，推送 `main` 和任务分支。
- checkpoint 的 `--files` 里不要放 `.ops/tasks/<任务号>.json`，否则 release 的指纹对不上。任务改了登记范围外的文件，要先补登范围。
- `.ops/local/` 被忽略，不进 Git。里面的蒙特卡洛驱动脚本和证据汇总脚本已复制到 `docs/handoff/mc-drivers/`。

**我用的工作方式**（供参考）

- 每个任务先写契约（公式、步骤、门限）和实现说明，用一份独立的原型脚本核对公式和手算自检点，再交给执行方。说明都在 `docs/handoff/briefs/`。
- C 实现和独立写的 Python 参照做差分；我再用自己的原型和 Python 参照对一遍，三份实现一致才算数。
- 审阅时不只看报告：重录、重跑证据里最坏的那一轮（核对 `trace_sha256` 相同），逐帧看原因。脚本在 `docs/handoff/review-scripts/`，运行方式 `PYTHONPATH=".:k230" python3.11 -B docs/handoff/review-scripts/<脚本>`。其中 `run73*.py`、`run6a.py` 会加载蒙特卡洛驱动脚本，路径指向 `.ops/local/`，换机器后改成 `docs/handoff/mc-drivers/`。`indep.py`、`tamper*.py`、`trunc.py` 读写 `/tmp/m17review/` 下的遥测记录，先用 `sim kin --record /tmp/m17review/z1g3.tlm` 录一份。这些脚本是审阅时一次性写的，没有测试，按需改着用。
- 每个任务都做变异测试（故意改坏一处，确认有测试失败）。
- 加了遥测 S 帧字段之后，旧的 `.tlm` 记录不能用新固件逐字节重放；要重放就用产生它的那个提交。
- 执行方上下文有限，大任务按“可以单独提交的几步”来交办。

## 9 阅读顺序

1. `AGENTS.md`：命令、目录结构、约束。
2. `docs/plan/00-README.md` → `01`（目标）→ `02`（架构）→ `04`（任务表）→ `06`（规则摘要）→ `07`（修订记录，最重要）。
3. `docs/contracts/`：`protocol-v2.md`（双板协议）、`telemetry.md`、`camera-model.md`、`localizer-update.md`（含第 7 节边缘观测）、`arm-kinematics.md`、`aligner.md`。
4. `docs/runbooks/`：RB-1 硬件事实、RB-2 握手、RB-3 底盘标定。
5. `evidence/<里程碑>/<任务>.json`：每个任务的验收数字、偏差、限制。
6. `docs/handoff/briefs/`：每个任务当时的实现说明，写明了为什么这么做。

代码入口：

| 位置 | 内容 |
| --- | --- |
| `firmware/core/app/car.c` | 10 ms 控制周期 `Car_Step`，全部模块在这里接起来 |
| `firmware/core/ports.h` | 硬件接缝 `CarPorts` |
| `firmware/core/est/` | 里程计、定位器、视觉更新（`loc_update.c`） |
| `firmware/core/motion/`、`nav/` | 跟随器、路线、站点 |
| `firmware/core/mission/`、`manip/` | 任务状态机、计数、夹爪状态机、机构运动学、对准器 |
| `firmware/core/geom/camera.c` | 相机模型 |
| `firmware/host/` | 主机适配层和理想抓放模型 |
| `firmware/port/stm32/` | STM32 端口层（只绑定了感知串口） |
| `k230/app/` | CanMV 应用：运行时、协议、感知、显示 |
| `host/sim/kin/` | 运动学仿真：植物模型、rig、场景、蒙特卡洛、特征合成器 |
| `host/ref/` | 各算法的 Python 参照实现 |
| `host/tools/` | 配置生成、标定、遥测、重放、审计工具 |
| `config/` | 全部参数（带来源标记） |

## 10 建议的下一步

- 先核对现有尺寸图、实车照片、车体与场地模型，回填实际串口、执行器回读、车轮与机构尺寸和单相机扫码姿态。镜头至夹持中心的竖直距离已确认 100 mm。[硬件事实表](../hardware/FACTS.md) · [RB-1](../runbooks/RB-1-hardware-facts.md)
- 按顺序做双板握手和底盘标定，取得实车两路抓包、轮速回读和无明显打滑的运行速度，再配置板端。仿真的最小停车余量约 2.24 mm，最长一轮仅剩 1.75 秒，这两项需在实车复测。[RB-2](../runbooks/RB-2-board-handshake.md) · [RB-3](../runbooks/RB-3-chassis-calibration.md)
- 雷达：先做 RB-H8 的 A 步（不依赖 F407）。拿到扫描时长后决定 `launch.radar_rescan` 保留还是关掉；拿到串口后绑定 STM32 的雷达端口并做 B、C 步。[RB-H8](../runbooks/RB-H8-radar.md)
- Blender 整轮已在当前代码上重跑：12 轮带种子的矩阵里 7 轮通过，没有调门限。三个故障对照轮里两个符合预期，一个没走到对照点；带 1.4 s 雷达扫描的三轮各多用 1.1–1.2 s，其中一轮超时。[矩阵的复现步骤](../runbooks/RB-Blender-workcell.md#带种子的整轮矩阵)
- 取得硬件基线后，按 M5-3 先空跑，再单批、双批，最后连续跑十轮并保存录像、遥测和计分记录。[工作计划](../plan/04-work-plan.md#m5-整轮)
