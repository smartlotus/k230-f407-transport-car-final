# 01 目标与基线

## 1 目标和验收

| 编号 | 目标 | 验收（带“初值”的等评分细则或实测后修订） |
| --- | --- | --- |
| G1 全流程 | 一键启动后无人干预跑完初赛流程 | 出发并展开 → 扫码并显示任务码 → 第一批：原料区取 3、粗加工区放 3、取回 3、暂存区放 3 → 第二批同流程，暂存区同色码垛 → 回到抽中的启停区。场地抓取 12 次、场地放置 12 次，车载仓清空 |
| G2 合规 | 不触发结束比赛或取消资格的条款 | 车体投影全程在灰道内（启停区除外）；出发前投影 ≤300×300 mm、高 ≤400 mm；物料进了车载仓才跨区；显示装置亮光显示任务码和正确抓放次数，字高 ≥12 mm |
| G3 放置质量 | 平面放置拿到环分，码垛稳定 | 初值：平面放置中位数落在 3 环内，90% 落在 5 环内；3 组码垛全部稳定 |
| G4 稳定性 | 可重复 | 同一场地连续 10 轮，至少 8 轮完成 G1，0 轮违反 G2。覆盖两个启停区、两套任务码（`123+123+213+321`、`156+123+516+231`）和随机障碍 |
| G5 用时 | 在现场限时内 | 限时待确认。每轮记录分阶段用时；限时拿到后写入 `config/mission.json`，目标为整轮用时 ≤ 限时的 80% |
| G6 可交接 | 换人换机器能复现 | 一条命令完成构建、主机测试、仿真回归和打包；每个里程碑有证据文件 |

G1 和 G2 是底线。G3 到 G5 在 G1、G2 达成之后迭代。

## 2 规则对设计的约束

来源是任务书第 1–9 页。编号供任务和测试引用。

| 编号 | 规则 | 设计要求 |
| --- | --- | --- |
| R-01 | 场地 2400×2400 mm，离开启停区后只能走灰道，进入其他颜色区域结束比赛 | 定位不确定度要和车道净空比较，超限先减速再停车；路径规划可以给窄道加权 |
| R-02 | 中央十字灰道宽 400 mm，四块淡黄区 450×450 mm | 车宽 280 mm 时中央道单侧净空约 60 mm，外环道约 135 mm；工位区如果不是灰色，它占去外环道 150 mm，那两段的净空也只有约 60 mm（都按图纸推算，待实测） |
| R-03 | 启停区两处，抽签决定，结束回到同一处 | 起点由开关选择；雷达选区和路线起终点跟随 |
| R-04 | 障碍 φ50×100 mm 黑色圆柱，数量和位置抽签 | 出发前雷达扫描一次，封锁被占的边后规划全部 8 段路线 |
| R-05 | 原料区是 φ300 电动转盘，6–10 秒一圈，转向随机，停留次数和时间以现场为准；位置在 1100–1300 mm 范围内随机 | 到站后先观测再对准；取料只在停留窗口内下爪；转盘中心要现场估计 |
| R-06 | 二维码板 A4 横放，二维码 80×80 mm，位置在 1100–1300 mm 范围内随机 | 扫码位带横向搜索，读到稳定结果才继续 |
| R-07 | 任务码四组三位数，颜色 1–6，槽位 1–3；第二批在暂存区只能叠在同色物料上 | 沿用现有任务码校验和货位账本 |
| R-08 | 每次抓 1 个，放到车上后才能抓下一个；物料不在车上不能去下一区 | 车载仓 3 位；跨区前检查账本和夹爪状态 |
| R-09 | 粗加工区、暂存区 580×150 mm，三环间距 150 mm；环分 15/10/7/5/3/1/0 | 底盘粗停后由臂上相机对圆环做像素闭环 |
| R-10 | 物料 ≤80 mm、≤100 g；现有物块底径 50、顶径 30、高 60 mm | 夹爪张口 60 mm；码垛允许偏心待实测，仿真里 14 mm 以内稳定 |
| R-11 | 一键式启动，只有一次机会 | 启动键只触发一次；启动前自检结果显示在屏上 |
| R-12 | 必须有亮光显示装置，显示任务码和完成情况，字高 ≥12 mm | K230 的 LCD 显示；F407 提供任务码和计数 |
| R-13 | 允许与笔记本通讯，运行中不能触碰，不能遥控 | 遥测只出不进；笔记本只记录 |
| R-14 | 只允许垂直向下补光 | 补光灯装在臂端相机旁，方向固定向下 |
| R-15 | 出发前投影 ≤300×300 mm，高 ≤400 mm，出发后可展开 | 启动后才展开云台臂 |

任务书文本里没有“禁止增设定位标识”的明文条款，这一条按项目约束执行。

## 3 硬件事实

状态含义：**已确认**有用户确认或板端回执；**代码值**只在旧代码里出现；**假设**是仿真用的设定；**待实测**没有可信值。完整采集步骤见 `05` 的 RB-1，结果写入新仓库 `docs/hardware/FACTS.md` 和 `config/vehicle.json`。

| 项 | 值 | 状态 | 来源（旧仓库路径） |
| --- | --- | --- | --- |
| 主控 | STM32F407ZGT6，168 MHz | 代码值 | `firmware/stm32/Transport_car/Transport_car.ioc` |
| 视觉板 | 立创庐山派 LCKFB-LSPI-K230-1G，CanMV v1.8-36，nncase 2.11.0 | 已确认 | `docs/r40-board-integration/native-witness.json` |
| 屏 | ST7701，800×480 | 代码值 | `K230/k230_transport_mvp/k230/topface_service.py` |
| 臂上相机 | 竖直向下，光心高 100–400 mm，行驶时 400 mm，绕云台轴半径 180 mm | 已确认 | `research/car_sim/vehicle_dimensions.json` 的 `confirmed` |
| 臂上相机型号和接口 | UVC 设备 `openaicam#openaicam`，1280×720 MJPEG；标称对角视场 96° | 待实测（设备名在台架识别过，是否就是臂上相机、视场和畸变都没量） | `docs/r40-board-integration/README.md` |
| 扫码相机 | 前视，代码里是 CSI1 | 待实测（安装位姿、视场） | `K230/k230_transport_mvp/k230/camera_roles.py` |
| 底盘 | 麦克纳姆四轮，295×280×79 mm | 图纸值 | `research/car_sim/vehicle_dimensions.json` |
| 轮径、轮距、轴距 | 仿真取半径 34、轮距 244、轴距 198；旧固件写 30、300、300 | 待实测（两处不一致） | 同上；`Application/src/Chassis.c` |
| 轮电机 | ZDT 闭环步进，地址 1–4，USART1，速度帧 `addr F6 dir rpm_hi rpm_lo 00 00 6B` | 代码值；没有回读代码 | `Bsp/Source/bsp_usart.c` |
| 云台、升降电机 | ZDT，地址 5、6，USART2 位置帧 `FD`；CAN1 定时回传位置 | 代码值 | `Bsp/Source/bsp_usart.c`、`bsp_can.c` |
| 每圈脉冲 | `Gimbal.c` 用 3200，`bsp_can.h` 用 51200 | 待实测（两处不一致） | `Application/src/Gimbal.c`、`Bsp/Include/bsp_can.h` |
| 导轨、夹爪 | 行程 −25 到 35 mm，张口 60 mm，夹持中心低于镜头约 80 mm | 假设和用户估计；执行器类型和反馈待确认 | `research/car_sim/gripper_dimensions.json` |
| 车载仓 | 3 位，仿真假设在车体左侧 | 待实测 | `research/car_sim/README.md` |
| 雷达 | 自带单片机，COBS 加 CRC-16 的 `LR` 帧，25 个障碍格，分区 1/2 | 已取得 v6 客户端协议常量，实际安装固件待确认 | `COMMUNICATION_PROTOCOL.md` 第 3 节 |
| 雷达串口 | 候选 USART6（PC6/PC7），原注释写 UART5 | 待实测 | 同上 |
| IMU | 亚博十轴 AHRS，TTL 串口；需设成 115200、100 Hz | 待实测（实物接口版本、F407 侧用哪个串口） | `research/field_keypoints/YAHBOOM_IMU.md` |
| 双板串口 | F407 USART3（PB10 TX、PB11 RX），115200 8N1 | 代码值；K230 侧引脚和电平待实测 | `Core/Src/usart.c` |
| 启动键、起点选择、急停 | 无 | 待确认 | — |
| K230 可写存储 | R39 记录 `/sdcard` 只读、`/data` 报 EIO、`/tmp` 可写 | 待实测（需要解决持久安装） | `research/field_keypoints/native/README.md` |

## 4 旧仓库评估

### 4.1 可以信的结果

| 结果 | 证据 | 规划时复核了什么 |
| --- | --- | --- |
| 文本协议编解码、会话、任务状态机、夹爪状态机、雷达启动适配、A* 路线在主机上通过 12 项回归 | `docs/r40-board-integration/verification.json` | 在 macOS 上复跑通过；Apple clang 需要关掉一条警告 |
| 任务码校验和两批货位账本符合规则 R-07、R-08 | `Link/vision_link.c`、`Application/src/TransportMission.c` | 对照任务书逐条核过 |
| R37 关键点模型在 Blender 留出集 F1 88.0%，KModel 模拟器 87.4% | `research/field_keypoints/evidence/r37-results.json` | 只读证据 |
| K230 上 UVC 取帧、AI2D、KPU 推理、解码能跑，资源能回收 | `docs/r40-board-integration/native-witness.json` | 13 个板端文件哈希与提交一致 |
| 亚博 IMU 串口解析 7 项夹具 | `research/field_keypoints/test_yahboom.c` | 复跑通过 |
| Blender 里抓取、载仓、平面放置、码垛的工位逻辑 | `research/car_sim/workcell/`、R34 证据 | 只读证据 |

### 4.2 必须改的结构问题

| 问题 | 证据 | v2 的处理 |
| --- | --- | --- |
| 导航位姿是 IMU 加速度积分加视觉位姿，600 ms 没有视觉就失效 | `Application/src/PoseFusion.c` 的 `PoseFusion_Get`；R37 回放在东侧长灰道 17.47 s 无校正 | 里程计加陀螺为主干，按协方差判有效（`02` 第 5.5 节） |
| 轮速续推只在主机候选里，整轮仿真靠它跑完 | `research/car_sim/r38_pose_host.c`、`r38_nav.py` | 轮速进固件核心，仿真跑固件核心 |
| 固件假设定位相机和抓放相机互相独立 | 非行驶状态仍要求位姿有效：`TransportMission.c` 的 `Mission_Tick`；实车只有一个臂上相机 | 单相机分时，停车期间不依赖视觉（`02` ADR-03） |
| P 是开环里程计，K230 门限固定 220 mm | `Application/src/TransportBoard.c`、`k230/keypoint_pose.py` | 关联放到 F407，用当前估计和协方差做门限，取消 P |
| 板端匹配器只在两点合成夹具里跑过，和仿真用的不是同一实现 | `tests/verify_keypoint_bridge.py`、`research/field_keypoints/match.py` | 只保留一份 C 实现，旧 Python 实现当差分测试的参照 |
| 调度层没有在主机执行过 | `tests/verify_model_mission.py` 的编译清单不含 `TransportBoard.c`、`Vision.c` | 核心与端口分离，调度进核心 |
| 发 P 依赖雷达就绪；发车要求位姿离名义起点 15 mm、3° 以内 | `TransportBoard.c` 的 `run_mission` | 定位与雷达解耦；起步用带协方差的初值加首次视觉修正 |
| 工位坐标写死，原料区和二维码板位置是随机的 | `Application/src/path_plan.c` 的 `initialize_graph` | 站点坐标进配置，到站后搜索和自校 |
| 没有车载显示、没有轮速回读、没有导轨夹爪驱动、IMU 驱动不在固件里 | `README.md` 的“实机绑定状态” | 分别在 M1、M3、M4 实现 |
| 两端序号到 65535 后停发 | `Link/vision_link.c`、`k230/uart_adapter.py` | 协议 v2 允许回绕 |
| 板端一圈约 123 ms，纯 Python 解码和匹配占大头 | `native-witness.json`：95 次推理用 11.81 s | 匹配移走，解码向量化，目标 ≥10 Hz |

## 5 复用清单

导入时在新仓库写 `IMPORT_MANIFEST.json`，每个文件记录旧提交、旧路径、SHA-256 和处理方式。旧路径省略前缀 `firmware/stm32/Transport_car/`（记作 `FW/`）和 `FW/K230/k230_transport_mvp/`（记作 `KM/`）。

| 旧路径 | 新路径 | 处理 |
| --- | --- | --- |
| `FW/Link/protocol.c`、`protocol.h` | `firmware/core/link/` | 原样导入，字段上限从 43 提到 72，序号规则改为回绕 |
| `FW/Link/vision_link.c`、`.h` | `firmware/core/link/` | 保留会话和 V 帧处理；去掉 P、L；加 HELLO、K、M |
| `FW/Link/material_receiver.*` | 不导入 | S 帧在 v2 废弃 |
| `FW/Application/src/TransportMission.c`、`inc/TransportMission.h` | `firmware/core/mission/` | 保留阶段和货位逻辑；加计数、故障策略、时间预算；修掉 clang 警告 |
| `FW/Application/src/Gripper.c`、`inc/Gripper.h` | `firmware/core/manip/` | 原样导入 |
| `FW/Application/src/Navigation.c`、`path_plan.c` 及头文件 | `firmware/core/nav/` | 保留图和 A*；节点坐标改为从配置读取；加边权 |
| `FW/Application/src/Radar.c`、`inc/Radar.h` | `firmware/core/radar/` | 原样导入，常量等对端确认 |
| `FW/Application/src/PoseFusion.c` | 不导入 | 由新定位器取代；历史回写的做法保留 |
| `FW/Application/src/IMU.c` 的 `IMU_Convert` | `firmware/core/est/imu_convert.c` | 保留标定矩阵和零偏处理 |
| `FW/Application/src/TransportBoard.c`、`Vision.c` | 拆分 | 逻辑进 `firmware/core/app/`，HAL 相关进 `firmware/port/stm32/` |
| `FW/Application/src/Chassis.c`、`Gimbal.c`、`Moto.c`、`FW/Bsp/` | 只作参考 | 帧格式和地址写进新驱动的测试向量，代码重写 |
| `FW/Core`、`Drivers`、`Middlewares`、`cmake`、`.ioc`、链接脚本 | `firmware/port/stm32/cube/` | 原样导入，新增外设后同步 `.ioc` |
| `FW/tests/*` | `firmware/tests/` | 全部导入并保持通过，再按新结构扩展 |
| `research/field_keypoints/yahboom_imu.c`、`.h`、`test_yahboom.c` | `firmware/core/drivers/`、`firmware/tests/` | 原样导入，进固件构建 |
| `KM/ports/protocol.py` | `k230/app/link/protocol.py` | 加 HELLO、K、M 编解码 |
| `KM/k230/uart_adapter.py`、`uart_adapter_optimized.py` | `k230/app/link/` | 用环形缓冲版；去掉 P 相关 |
| `KM/k230/camera_manager.py`、`uvc_field.py`、`camera_roles.py` | `k230/app/cameras/` | 改成按角色 `ARM_CAM`、`QR_CAM` 配置 |
| `KM/k230/field_keypoints.py` 的 `decode` 和 KPU 装载 | `k230/app/perception/field_features.py` | 保留推理和解码，去掉位姿匹配，解码向量化 |
| `KM/k230/keypoint_pose.py`、`research/field_keypoints/match.py` | `host/ref/` | 不上板，只作 C 关联器的差分参照 |
| `KM/k230/topface_adapter.py`、`KM/vision/topface_decode.py` | `k230/app/perception/topface.py` | 原样使用，模型冻结 |
| `KM/k230/vision_adapter.py`、`KM/vision/{qr,ring,ring_native,color,common,tracker}.py` | `k230/app/perception/` | 保留 QR、圆环、色块和稳定跟踪；按服务接口拆开 |
| `KM/k230/main.py` 的 `run_loop` | `k230/app/runtime.py` | 改成模式调度循环 |
| `KM/models/field_heatmap.kmodel` | `k230/models/` | 原样，SHA-256 `2a3825cc6059cc7ce676497923f6253b30a8f7b94c5fb6abc6a866c02d27d26e` |
| R41 的 `k230_transport_mvp/ports/display_port.py`、`run_mission_display.py`、`tests/test_mission_display.py` | `k230/app/display/`、`k230/tests/` | 导入 `MissionLCD`，数据源换成 M 帧 |
| `KM/tools/calibrate_homography.py`、`check_canmv_connection.py`、`deploy_native_trial.py` | `host/tools/` | 按需改造 |
| `KM/tests/` 中协议、相机、QR、圆环、顶面相关用例 | `k230/tests/` | 随对应模块导入 |
| `research/car_sim/`（场景、车模、工位台架、裁判、运行器） | `host/sim/blender/` | 原样导入；估计器换成固件核心（M2-4、M5-2） |
| `research/field_keypoints/{data,export_onnx,compile_kmodel}.py` | `research/field_keypoints/` | 原样留档，不重训 |
| `assets/r2/rules`、`field`、`material`、`models`、`SHA256.json` | `assets/` | 原样导入并复核哈希；`replay/` 按需 |
| `docs/r40-board-integration/native_bench.py` | `k230/bench/` | 改成 v2 运行时的板端台架 |
| `.ops/PROTOCOL.md`、`.ops/tools/ops.py` | 新仓库重新 `init` | 不带旧任务和交接 |

## 6 不做的事

- 不重训任何模型，除非 `04` 的决策门 D4 触发并得到用户批准。
- 不做决赛任务。决赛的物料、区域和编码现场公布，等初赛流程稳定后另立计划。
- 不在赛场或算法输入里使用任何人工定位标识。
- 不改旧仓库，不沿用旧仓库的任务分支和 campaign 账本。
- K230 不下发任何运动指令，不持有任务状态。
