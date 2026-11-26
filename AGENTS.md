# K230 + F407 搬运车

当前唯一开发远端为 `smartlotus/k230-f407-transport-car-final`。先读 `docs/handoff/HANDOFF.md` 和 `docs/handoff/REPOSITORIES.md`。

规划在 `docs/plan/`，从 `00-README.md` 进入。任务编号、依赖和验收以 `04-work-plan.md` 为准。

## 命令

- 环境自检：`python -B tools/run.py doctor`
- 全部主机测试：`python -B tools/run.py test`（`--suite firmware|firmware-legacy|k230|host` 只跑一组）
- 主机核心库：`python -B tools/run.py build host`；ARM 固件：`python -B tools/run.py build arm`
- Blender 整轮矩阵：`python -B -m host.sim.blender.round_matrix --blender BLENDER --out 目录 [--seeds 0,1,2] [--jobs 2]`（需 `requirements-host.txt` 的依赖；`--summarise 目录` 只汇总已有结果），步骤见 `docs/runbooks/RB-Blender-workcell.md`
- 运动学仿真：`python -B tools/run.py sim kin`（闭环量测：`sim kin` 单场景、`sim audit` 六组名义审计、`sim sweep` 单因素扫描、`sim mc` 蒙特卡洛，均支持 `--json`；`sim kin --record 文件.tlm` 录遥测；`sim kin --vision` 打开理想 K 帧视觉更新，场景里也可用 `vision` 参数，`vision.edges`/`vision.points` 控制边与点通道）
- 地图审计：`python -B host/tools/lane_audit.py --check`（路径净空）、`python -B host/tools/edge_audit.py --check`（地图边端点顺序，启用类别 ≥95%）
- 雷达协议 v6：`python -B -m host.tools.gen_radar_vectors --check`（黄金向量）；`python -B -m host.tools.radar_decode --f407 f.bin --radar r.bin | --log 捕获.txt | --tlm run.tlm [--json]` 解码雷达串口捕获，契约在 `docs/contracts/radar-v6.md`；台架工具（均需 pyserial）：`python -B -m host.tools.radar_capture --f407 串口A --radar 串口B --out 捕获.txt` 只监听录线，`python -B -m host.tools.radar_sim --port 串口 [--grids 3,7] [--scan-ms 1400]` 让 PC 扮演雷达，`python -B -m host.tools.radar_probe --port 串口 --zone 1` 在 PC 上跑真实 C 客户端对接真雷达（电机不动、激光头会转、每次扫描写入雷达自身 flash）
- 轮电机总线（ZDT，契约 `docs/contracts/zdt-bus.md`）：`python -B tools/run.py sim audit --wheel-bus` 量测驱动在环六组审计；台架工具（需 pyserial，jog/drive 会让电机转）：`python -B -m host.tools.zdt_probe --port 串口 scan|info|watch|jog|drive`，`python -B -m host.tools.imu_probe --port 串口 [--scan-baud] [--turn] [--replay 文件]`
- 遥测：契约在 `docs/contracts/telemetry.md`；`python -B -m host.tools.telemetry decode 文件.tlm` 解码，`python -B -m host.tools.replay 文件.tlm [--tolerance]` 重放比对，`python -B -m host.tools.telemetry_recorder --port 串口 --baud 460800 --out 文件.tlm` 实车录制（需 pyserial）
- 里程计标定：`python -B -m host.tools.calib_odometry runs.json --output patch.json`（标准库）由演练遥测和卷尺读数拟合轮径、横移、陀螺比例，步骤见 `docs/runbooks/RB-3-chassis-calibration.md`；`python -B tools/run.py sim kin --drill N --record 文件.tlm` 在仿真里录一条演练
- 相机标定：契约在 `docs/contracts/camera-model.md`；`python -B -m host.tools.calib_extrinsic 视位对应点.json [--solve-pivot]`（标准库）解臂上相机外参，`python -B -m host.tools.calib_camera --images 棋盘图目录 --pattern 9x6 --square-mm 25`（需 numpy、OpenCV）解内参，输出都是配置补丁 JSON
- 机构示教：契约在 `docs/contracts/arm-kinematics.md`；`python -B -m host.tools.teach_arm 落点量测.json [--solve-pivot]`（标准库）由夹持中心落点解 `tcp_out`/`tcp_lat`（可选 pivot），输出配置补丁 JSON
- Python 用 3.11。测试只依赖标准库和本机 C 编译器；需要 numpy、OpenCV 的用例在缺依赖时跳过。
- 可选依赖在 `requirements-host.txt`。主机 C 夹具一律经 `tools/hostcc.py` 编译，GCC 和 clang 同一套警告。

## 结构

- `firmware/core`：可移植 C11，不含 HAL 头文件，不用动态内存。硬件只经 `firmware/core/ports.h`。
- `firmware/port/stm32`：HAL、FreeRTOS 和外设；`firmware/host`：主机适配。
- `firmware/legacy/Transport_car`：R40 固件和它的 12 项回归，逐字节冻结，只作对照，不要修改。
- `k230/app`：CanMV 应用，包根是 `k230/`，导入写成 `from app.link.protocol import ...`。
- `host/`：仿真、工具、Python 参照实现。`config/`：全部尺寸、标定、地图和策略参数。
- `evidence/<里程碑>/<任务>.json`：验收证据，格式见 `docs/plan/05-verification-and-runbooks.md` 第 3 节。

## 约束

- 旧仓库 `smartlotus/k230-continuous-sim` 只读。导入的文件登记在 `IMPORT_MANIFEST.json`，由 `tools/import_legacy.py` 生成。
- 模型冻结，不重训。赛场不能增设定位标识；实验室量真值的标记不能进入算法输入。
- 让电机转动的操作必须有人在场，按 `docs/runbooks/` 执行。
- 现场未知的参数写进 `config/` 并标 `UNKNOWN`，不要猜。
- K230 的输出一律是像素，不持有任务状态，不下发运动指令。
- 评分和现场规则摘要在 `docs/plan/06-rules-digest.md`，它与 01–05 冲突时以它为准。

<!-- ops-pipeline -->
## OPS Pipeline 开发交接

开发前读 `.ops/PROJECT.md`、`.ops/PROTOCOL.md`，运行 `python .ops/tools/ops.py status`。
写入前按协议认领任务；接手核验最新交接；模块结束/暂停/换 Agent 时写 checkpoint 并按已授权配置同步。
保留项目原有协议与运行状态；配置不能覆盖宿主权限和明确项目限制。
<!-- /ops-pipeline -->
