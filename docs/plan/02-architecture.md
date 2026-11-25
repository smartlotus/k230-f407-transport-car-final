# 02 架构设计

带“初值”的数字都要在对应里程碑用实测替换，并写回 `config/`。

## 1 设计原则

1. **F407 是唯一的状态持有者。** 位姿、机构姿态、任务进度、货位账本都在 F407。K230 是无状态的感知服务，外加显示。
2. **航位推算是主干，视觉是有界修正。** 任何一个传感器缺失都先降级（减速、保持），到不确定度超过车道净空才停车。
3. **仿真跑的就是上车的代码。** 控制、估计、任务逻辑是一份可移植 C 核心，ARM 和主机各有一个薄端口层。
4. **几何只在一处。** 相机模型、机构运动学、地图和站点都在 F407 的配置里。K230 的输出一律是像素。
5. **模型冻结。** TopFace 和 R37 关键点模型原样使用，是否补训由实拍数据决定。
6. **实车演示收口。** 每个里程碑以实车上的可演示能力结束；主机测试和仿真是上车前的门槛。

## 2 关键决策

| 编号 | 决定 | 理由 | 否决的方案 |
| --- | --- | --- | --- |
| ADR-01 | 位姿估计用三状态 EKF：轮式里程计给平移，陀螺给航向，视觉特征做修正。加速度计只用于静止判定 | 闭环步进的轮速连续可靠；加速度二次积分在 R36 回放里 P95 漂到 0.69 m；中央车道单侧净空约 60 mm，不能依赖断续的视觉 | R40 的加速度积分；纯视觉绝对定位（R35 中位误差约 1 m） |
| ADR-02 | K230 发特征观测（K 帧），F407 做地图关联和滤波更新 | 关联需要当前位姿和协方差，它们在 F407；单个地标也能更新；少一次往返和两道新鲜度门；K230 上纯 Python 匹配慢 | K230 解位姿发 L、F407 发 P 做先验（R40） |
| ADR-03 | 一个臂上相机分时使用，F407 用 MODE 指定 K230 当前做哪种感知 | 实车只有一个俯视相机；工位上机构姿态变化，场地特征的投影不成立 | 行驶定位和任务视觉同时运行（R40 的假设） |
| ADR-04 | K230 输出 640×360 源图像素；内参、畸变、机构运动学、工作面高度都在 F407 | 相机随云台和升降运动，只有 F407 知道曝光时刻的机构状态；标定集中在一处 | 每个视位一张单应矩阵放在 K230 |
| ADR-05 | 固件分成可移植核心（无 HAL）和端口层，接缝是 `CarPorts` | 主机仿真和实车共用核心；调度逻辑可测 | 沿用弱符号 `TransportBoard_GetBindings`，由板级实现 `sample` 和 `apply` |
| ADR-06 | 工位二级对准：底盘按全局位姿粗停，末段用步进位置模式做相对移动；机构按像素闭环精对 | 环分要求毫米级，全局定位做不到；步进相对移动重复性好 | 只靠全局位姿停到位 |
| ADR-07 | 任务状态机沿用旧实现，增加故障策略表、时间预算和显示计数 | 货位逻辑已验证；比赛里停车等于后续零分，需要有界重试和返航 | 重写任务层 |
| ADR-08 | 协议 v2 保留文本外壳，新增 HELLO、DRIVE 模式、K、M；序号允许回绕；废弃 P、L、S | 兼容现有解析器和测试；解决序号耗尽 | 换二进制协议 |
| ADR-09 | 尺寸、标定、地图、站点、策略参数都是 `config/` 下的数据文件，由生成链产出 C 头文件和 K230 配置，握手核对 `config_id` | 两端参数不一致是最常见的联调故障；现场参数要能不改代码就换 | 参数散在源码常量里 |
| ADR-10 | 每次实车运行录遥测，可在主机用同一核心重放 | 规则允许运行中通讯；实车问题能离线复现 | 只看现场现象 |
| ADR-11 | 关键点模型的去留由实拍数据决定，降级方案不需要训练 | R37 模型只见过渲染图，实拍表现未知 | 先补训再联调 |
| ADR-12 | 协作沿用 OPS Pipeline，在新仓库重新初始化 | 用户既有流程 | — |

## 3 坐标系和单位

长度 mm，角度在接口上用度或毫度，内部计算用弧度，时间 ms。所有模块只用下面三套坐标系，换算集中在 `geom/`。

**场地系 N。** 原点在场地右上角（启停区 1 的外角）。+X 向左，+Y 向下，+Z 向上。航向 ψ 逆时针为正；ψ=0 时车体 +X、+Y 与场地 +X、+Y 同向，即车头朝下、车右朝左。这是旧 `path_plan.c` 的约定，原样保留。

**车体系 B。** 原点是底盘中心在地面的投影。+X 向车右，+Y 向车头，+Z 向上。沿用 `vehicle_dimensions.json`。

```text
N 系中的点 = [x, y] + R(ψ)·B 系中的点      R(ψ) = [[cosψ, −sinψ], [sinψ, cosψ]]
```

**机构。** 云台角 θ 绕 +Z，θ=0 时臂指向车头，逆时针为正，臂方向单位向量 u(θ) = (−sinθ, cosθ)。行驶视位 θ=−90°（臂指向车右），收拢 θ=+90°。升降量 h 是光心离地高度。导轨伸出量 s 沿 u(θ)。夹爪开度 g。零位以实测为准。

```text
光心    c_B(θ)       = pivot + r_cam·u(θ)                       高度 h
夹持中心 tcp_B(θ,s)   = pivot + (r_cam + tcp_out + s)·u(θ)       高度 h − tcp_below
初值：pivot = (79, 33)，r_cam = 180，tcp_out = 15，tcp_below = 80
```

**图像。** 640×360 源图，原点左上，u 向右，v 向下。像素到车体平面：

```text
(u, v) ──内参与畸变──► 归一化坐标 (xn, yn)
p_B = c_B(θ) + (h − z_plane) · R(θ) · M · [xn, yn]ᵀ
M 是 2×2 矩阵，含安装偏角和俯视镜像，由标定得到；实测倾斜超过 1° 时再加倾斜项
```

**R37 地标表换算。** 训练定义是场地中心原点、x 向右、y 向上、单位米（记作 F 系）。换到 N 系：

```text
X_N = 1200 − 1000·x_F        Y_N = 1200 − 1000·y_F
自检：启停区 1 中心 F(1.05, 1.05) → N(150, 150)；暂存区中环 F(−1.125, 0) → N(2325, 1200)
```

## 4 硬件拓扑

| 链路 | F407 外设 | 对端 | 状态 |
| --- | --- | --- | --- |
| 感知 | USART3，PB10/PB11，115200（是否升到 460800 待实测） | K230 | K230 引脚和电平待实测 |
| 轮电机 ×4 | 现状 USART1；也可并入 CAN1 | ZDT 地址 1–4 | 回读通道待确认 |
| 云台、升降 | 现状 USART2 发指令、CAN1 回传位置 | ZDT 地址 5、6 | 待确认 |
| 导轨、夹爪 | 待定 | 待确认 | 执行器类型待确认 |
| 雷达 | USART6 或 UART5 | 雷达板 | 待确认 |
| IMU | UART4 或 UART5 中空闲的一个 | 亚博 AHRS | 待分配 |
| 遥测 | 剩余串口 | 笔记本（USB 转串口或无线透传） | 待分配 |
| 启动键、起点开关、急停 | GPIO | — | 待确认 |

F407ZGT6 只有 6 个串口，上表已经用满。导轨或夹爪如果需要串口，轮电机和云台电机要合并到 CAN。这是 RB-1 里要电控先定的事。

## 5 F407 软件

### 5.1 分层

```text
firmware/core      可移植 C11，不含 HAL 头文件，不用动态内存
  app/      car.c  supervisor.c  telemetry.c
  mission/  mission.c  policy.c  status.c
  nav/      path_plan.c  navigation.c  site.c
  motion/   follower.c  profile.c  mecanum.c
  manip/    gripper.c  aligner.c  arm_kin.c  carrier.c
  est/      localizer.c  odometry.c  landmark_map.c  imu_convert.c
  geom/     camera_model.c  frames.c
  link/     protocol.c  vision_link.c
  radar/    radar.c
  drivers/  zdt_frame.c  yahboom_imu.c        只做帧编解码，不碰外设
  ports.h   唯一接缝
firmware/port/stm32   HAL、FreeRTOS、DMA、CAN、GPIO；实现 CarPorts
firmware/host         主机适配：把 CarPorts 接到仿真，提供命令行和共享库两种入口
firmware/board        引脚表、由 config 生成的头文件
```

### 5.2 接缝

```c
/* core/ports.h —— 实车和仿真各实现一份。全部非阻塞。 */
typedef struct {
    uint32_t (*now_ms)(void);
    /* 底盘 */
    bool   (*wheels_set_rpm)(const float rpm[4]);
    bool   (*wheels_move_rel)(const int32_t pulses[4], uint32_t move_id);  /* 末段精停 */
    bool   (*wheels_read)(WheelSample *out);        /* 四轮累计脉冲、是否到位、采样时刻 */
    void   (*motors_enable)(bool on);               /* 硬件级使能 */
    /* 机构 */
    bool   (*arm_command)(const ArmCommand *cmd);   /* θ、h、s、g 的目标和速度 */
    bool   (*arm_read)(ArmFeedback *out);           /* 实测量、运动中、限位、夹持反馈（若有） */
    /* 传感器和链路 */
    bool   (*imu_take)(ImuSample *out);             /* 每个样本只交付一次 */
    size_t (*vision_read)(uint8_t *buf, size_t cap);
    bool   (*vision_write)(const uint8_t *buf, size_t n);
    size_t (*radar_read)(uint8_t *buf, size_t cap);
    bool   (*radar_write)(const uint8_t *buf, size_t n);
    /* 人机 */
    bool    (*start_pressed)(void);
    bool    (*estop_active)(void);
    uint8_t (*start_zone)(void);                    /* 1 或 2 */
    void    (*telemetry)(const uint8_t *buf, size_t n);
} CarPorts;

void Car_Init(const CarConfig *config, const CarPorts *ports);
void Car_Step(void);                    /* 固定 10 ms 调用一次，内部不阻塞 */
void Car_GetStatus(CarStatus *out);
```

核心单线程：端口层的中断和任务只往环形缓冲写字节或样本，`Car_Step` 在一个任务里读取并推进全部逻辑。这样主机重放和实车在同样的输入下给出同样的输出。

### 5.3 一个周期内的顺序

```text
Car_Step()
 1 读端口：轮脉冲、IMU、机构反馈、视觉字节、雷达字节、按键
 2 link 解析 A/V/K；radar 推进启动状态机
 3 est：里程计预测 → 特征更新（有新 K 帧且机构在行驶视位时）→ 有效性状态
 4 supervisor：急停、链路、限位、车道净空、时间预算 → 速度上限或停车
 5 mission：推进阶段；给 nav/motion/manip 下目标；向 link 请求感知模式
 6 motion：跟随器 → 麦轮逆解 → 轮速；manip：机构指令
 7 写端口：电机、机构、视觉（C 帧、M 帧）、雷达、遥测
```

### 5.4 模块表

| 模块 | 职责 | 对外接口（调用者要知道的全部） | 来源 |
| --- | --- | --- | --- |
| `est/odometry` | 四轮脉冲增量 → 车体位移增量 | `Odom_Delta(prev, cur, &dx_b, &dy_b, &dyaw_w)` | 新写 |
| `est/localizer` | 位姿、协方差、历史、特征关联和更新、有效性 | `Loc_Reset`、`Loc_Predict`、`Loc_UpdateFeatures`、`Loc_Get` | 新写；历史回写思路取自 `PoseFusion.c` |
| `est/landmark_map` | 地标点和地图边的只读表、按类别和范围查询 | `Map_PointsNear`、`Map_EdgesInView` | 新写；数据由 config 生成 |
| `geom/camera_model` | 像素 ↔ 车体平面，含畸变和机构姿态 | `Cam_PixelToBody(arm, z_plane, u, v, &p_b)`、`Cam_BodyToPixel` | 新写 |
| `motion/follower` | 路径 + 位姿估计 → 车体速度；末段精停 | `Follow_Begin(path)`、`Follow_Step(est, limits, &twist)`、`Follow_State` | 新写；参照 `route_control.py` |
| `motion/mecanum` | 车体速度 ↔ 四轮转速 | `Mecanum_Inverse`、`Mecanum_Forward` | 新写；轮序参照 `Chassis.c` |
| `nav/*` | 9 节点图、A*、8 段路线、站点停靠位姿 | `Navigation_Build`、`Site_DockPose(station, slot)` | 复用并参数化 |
| `radar/radar` | 雷达启动握手和障碍格 | 原接口 | 复用 |
| `manip/arm_kin` | 机构正逆解、可达性 | `Arm_Tcp`、`Arm_Solve(target_b, &θ, &s, &reach)` | 新写 |
| `manip/aligner` | 观测 → 目标点 → 机构或底盘修正 → 像素闭环 | `Align_Begin(kind, plane)`、`Align_Step(obs, arm, &cmd)`、`Align_State` | 新写；逻辑移植自 `car_sim/workcell/` |
| `manip/gripper` | 升、对准、开、降、夹、试提、放、确认、收的状态机 | 原接口 | 复用 |
| `manip/carrier` | 车载仓示教位和占用 | `Carrier_Pose(slot)`、账本读写 | 新写 |
| `mission/*` | 阶段推进、货位账本、计数、故障策略、时间预算 | `Mission_Start`、`Mission_Tick`、`Mission_Status` | 复用并扩展 |
| `link/*` | 帧编解码、会话、感知模式请求、K 帧和 V 帧缓存 | `VisionLink_*`，新增 `VisionLink_TakeFeatures`、`VisionLink_SetStatus` | 复用并扩展 |
| `app/supervisor` | 安全条件汇总 | `Supervisor_Step(inputs, &limits)` | 新写 |
| `app/telemetry` | 状态和输入的遥测帧 | `Telemetry_Step` | 新写 |

### 5.5 定位器

**状态。** x = (x, y, ψ)，N 系；协方差 P 为 3×3。陀螺零偏 b 在静止时低通估计，不进状态。

**预测。** 每个轮速样本做一次（不低于 50 Hz）。

```text
(Δx_B, Δy_B)  由四轮脉冲增量经麦轮正解
Δψ           = (ω_z − b)·dt        陀螺积分
x, y        += R(ψ + Δψ/2)·(Δx_B, Δy_B)；ψ += Δψ
过程噪声      沿行进方向 σ = k_d·|Δ| + q0，垂直方向 σ = k_c·|Δ| + q0，航向 σ = k_g·|Δψ| + k_t·dt
初值         k_d = 0.02，k_c = 0.03，k_g = 0.01，q0 = 0.2 mm，k_t = 0.0005 rad/s
```

轮式推出的 Δψ 只作监视。它和陀螺的差超过阈值时置打滑标志，本步过程噪声乘 4（初值）。轮速为零且角速度低于阈值持续 200 ms 时判静止：位姿冻结，P 不增长，更新零偏。静止期间位姿一直有效，不需要视觉。

**更新。** 输入是一帧特征（K 帧）。

1. 帧时刻 t_f = 收包时刻 − `age_ms` − `camera_latency_ms`（配置，RB-6 标定）。从历史环取 x(t_f)。历史环不少于 64 项，覆盖不少于 640 ms。
2. 机构在 t_f 前后 100 ms 内必须停在已标定的行驶视位，否则整帧丢弃。
3. 每个点经 `Cam_PixelToBody` 投到地面。落在车体遮挡掩膜内或距离超过可信半径的点丢弃。
4. 关联。候选是同类别且马氏距离在门限内的地标。
   - 两个及以上的点：对候选做成对几何一致性求解，得到三自由度位姿量测。算法移植自旧 `keypoint_pose.py`：基线不小于 85 mm，成对残差不大于 35 mm，内点不大于 28 mm，有两个差异明显的解时拒绝。
   - 只有一个点：最近候选和次近候选的马氏距离比超过阈值（初值 3）时，做二自由度点更新。
   - 边缘（M2-6 启用后）：和视野内同类、方向差小于 15° 的地图边关联，量测是法向偏移和方向。
5. 在 x(t_f) 处算创新量和增益。创新量过门（χ² 99%）才接受。修正量按位姿复合施加到当前状态和历史环。
6. 被拒计数。连续被拒且自上次修正已行驶超过设定距离时，进入重定位。

**有效性。** 用沿当前路段法向的 3σ 和该路段的单侧净空比较。

| 状态 | 条件（初值） | 行为 |
| --- | --- | --- |
| INIT | 启动后还没有初始位姿 | 不允许行驶 |
| OK | 3σ ≤ 净空的 50% | 正常速度 |
| DEGRADED | 3σ ≤ 净空的 85% | 限速 0.10 m/s |
| LOST | 3σ 更大，或 IMU 断流超过 100 ms，或轮速回读失效 | 停车，尝试重定位 |

净空 =（车道宽 − 车体包络宽）/ 2，由 `config/field.json` 的路段表给出。

**起步和重定位。** 起步时用名义起点加较大的初始协方差（初值 σ = 30 mm、5°）。启动并展开到行驶视位后，蓝区角点应在视野内，第一次被接受的修正把位姿拉到实测值，之后才驶出启停区。超时没有修正时，按配置选择“只靠里程计低速出发”或“不出发”。重定位时停车，把门限放宽到 σ = 150 mm、15°，只接受两点以上且无歧义的解。

### 5.6 运动

- **跟随器。** 路径是带航向的节点序列。平移段保持航向不变，转向在节点处原地完成。沿段方向按梯形速度曲线走，横向偏差和航向偏差用 PD 修正，输出车体速度。速度上限取“路段配置”和“有效性状态”里较小的那个。初值：巡航 0.25 m/s，加速度 0.5 m/s²，原地转 60°/s。
- **到点判据。** 途经节点 20 mm、3°；停靠节点先到 8 mm、1.5°，再做末段精停。
- **末段精停。** 根据当前估计算出剩余位移，换成四轮同步的相对位置移动下发一次，等到位信号。之后的残差交给机构的像素闭环。
- **麦轮。** 轮序、转向符号、轮径、轮距在 `config/vehicle.json`，RB-3 标定。

### 5.7 导航和站点

- 图结构沿用 9 节点 12 条边。节点坐标、边权、起点配置从 `config/field.json` 读。边权默认等于路程，中央十字道可以乘系数（初值 1.3）让规划偏向外环。
- 停靠位姿 = 工位特征的地图位置 + 名义偏移。工位特征位置来自 `config/site.json`，可以被现场测量或运行中自校覆盖。
- **扫码搜索。** 到名义扫码位后请求 QR 模式。超时没有稳定结果时，沿车道方向在 ±120 mm 内低速往返平移，直到连续确认。
- **原料区自校。** 到名义位后把机构放到观察位，用 TopFace 连续观测转盘一圈以上，对全部物块中心的轨迹拟合圆得到转盘中心，底盘沿边平移补偿，并记下停留相位。

### 5.8 机构和抓放

取料流程，放料对称：

```text
观察位 → 等到稳定的 V 观测 → 像素投到目标平面得 p_B → Arm_Solve 给出 θ、s
  ├─ 可达：移动 θ、s → 重新观测 → 像素误差 ≤ 容差（初值 2.5 px，连续 3 帧）
  └─ 不可达：底盘相对移动把目标带回行程中段 → 重新观测
→ 下降 → 闭合 → 试提 → 持料确认 → 升到行驶高度 → 车载仓示教位 → 松开 → 确认
```

- **像素误差**是目标像素减去夹持中心在目标平面上的投影像素。投影由 `camera_model` 和 `arm_kin` 算出，再加 RB-8 示教得到的修正量。
- **目标来源。** 取料用 COLOR 或 TOP 模式的顶面中心；平面放置用 RING 模式的环心；码垛用 TOP 模式的底层顶面中心。
- **持料证据**可配置。有夹爪反馈就用反馈；没有就用视觉：试提后在夹持中心的参考像素附近仍然看到目标颜色的顶面。
- **放置确认。** 松开并撤回后重新观测一次，记录落点偏差；码垛后确认两层同色。
- **转盘取料。** 只在观测稳定（K230 的 `stable` 标志）且新鲜度不超过 175 ms 时下爪。下爪到夹住的用时和停留窗口的比较在 M4-6 实测。
- `gripper.c` 的输入由这里合成：`aligned` 来自对准器，`contact` 和 `holding` 来自持料证据，`placement_confirmed` 来自放置确认。

### 5.9 任务

阶段沿用旧实现：0 去扫码，1–3 第一批（原料区、粗加工区、暂存区），4–6 第二批，7 回启停区。新增三件事。

**计数。** 按 R41 的口径：场地取料在对应的入仓成功后计一次抓取；目的地放置确认后计一次放置；车载仓内部的取放不计。整轮应为 12 和 12。

**故障策略。** 每种故障一行，按顺序尝试。

| 故障 | 第一步 | 第二步 | 最后 |
| --- | --- | --- | --- |
| 目标观测超时 | 换观察位重观测，最多 3 次 | 底盘微移后重停 | 按 `allow_skip` 跳过或停车 |
| 夹空、滑落 | 重抓，最多 2 次 | 同上 | 同上 |
| 位姿 LOST | 停车重定位，最多 10 s | — | 停车保持 |
| 感知链路中断 | 停车等待恢复，最多 5 s | 按配置只靠里程计低速返航 | 停车保持 |
| 剩余时间不足 | 放弃剩余抓放，直接返航 | — | — |

`allow_skip` 默认关闭，评分细则确认后再定。

**时间预算。** 从启动起计时。剩余时间小于“返航所需时间加余量”时触发返航。限时在 `config/mission.json`。

### 5.10 安全监督

以下任一条件成立就撤销运动授权，电机减速停止，夹爪保持：急停；启动前；位姿 LOST；感知链路在需要观测的阶段中断；机构限位或反馈超时；车体包络加 3σ 越过车道边界；雷达未就绪或路线无解。电机硬件使能只在启动键按下且自检通过后打开。

### 5.11 遥测

遥测口只发不收，文本帧，和感知链路同样的外壳。

| 级别 | 内容 | 速率 |
| --- | --- | --- |
| L1 状态 | 位姿、协方差对角、有效性、车体速度、任务阶段、机构姿态、故障、修正接受和拒绝计数 | 20 Hz |
| L2 输入 | 轮脉冲、IMU 样本、收到的 K 帧和 V 帧原文及收包时刻 | 全速，调试时打开，波特率 460800 |

主机 `host/tools/replay.py` 把 L2 记录喂给主机核心，逐周期比对 L1。

### 5.12 任务和周期

| RTOS 任务 | 周期 | 内容 |
| --- | --- | --- |
| ControlTask | 10 ms | `Car_Step` |
| 串口收发（中断和 DMA） | 事件 | 感知、雷达、IMU、电机回读 → 环形缓冲 |
| MotorBus | 20 ms | 四轮指令和回读轮询；用 CAN 定时回传时改为事件驱动 |
| Telemetry | 50 ms | 把核心产出的遥测帧写串口 |

## 6 K230 软件

### 6.1 运行时

单线程循环：收控制帧并应答 → 按当前模式选相机和服务 → 取帧、推理、发观测 → 按 M 帧刷新显示 → 定期回收内存。K230 不保存任务状态；模式、目标、工位都来自 F407 的 MODE 命令。

```python
class Service:                      # 所有感知服务同一接口
    camera = "ARM"                  # 或 "QR"
    def start(self): ...            # 装载模型、申请缓冲
    def observe(self, frame, request): ...   # 返回一条 V 或 K 的字段字典，或 None
    def close(self): ...
```

### 6.2 模式和服务

| 模式 | 相机 | 服务 | 输出 | 来源 |
| --- | --- | --- | --- | --- |
| DRIVE | 臂上 | 场地特征：R37 KPU 关键点；M2-6 后加边缘 | K | `field_keypoints.py` 的装载和 `decode` |
| QR | 前视 | 二维码，连续确认 | V | `vision/qr.py` |
| COLOR | 臂上 | TopFace 取指定颜色的顶面中心；经典色块作回退 | V | `topface_adapter.py`、`vision_adapter.py` |
| RING | 臂上 | 圆环和环号 | V | `vision/ring.py`、`ring_native.py` |
| TOP | 臂上 | TopFace 取底层顶面中心 | V | `topface_adapter.py` |
| IDLE | — | 不取帧 | 心跳 | — |

两个 KModel（TopFace 320×192、场地特征 160×96）常驻。内存余量在 M2-1 和 M4-4 各测一次。

### 6.3 相机

配置里只有两个角色：`ARM_CAM` 和 `QR_CAM`，各自映射到实际设备（UVC 或某个 CSI 口）、分辨率和图像方向。臂上相机统一输出 640×360。两个 KPU 服务都需要平面排列的 RGB。臂上相机如果走 UVC，现在的做法是先转 RGB888 再转置拷贝（R40 的场地特征服务就是这样），这一步的耗时在 M2-1 实测并优化。

### 6.4 性能预算

| 模式 | 目标 | 现状 |
| --- | --- | --- |
| DRIVE | ≥10 Hz，取帧到发出 ≤80 ms | 约 8 Hz，一圈约 123 ms（含匹配） |
| COLOR、TOP | ≥10 帧/秒 | 历史台架有记录，接入新运行时后重测 |
| QR | ≥5 帧/秒 | 待测 |

DRIVE 的优化点：匹配移到 F407；解码只遍历过阈值的格点；不做整帧转置拷贝。

### 6.5 显示

导入 R41 的 `MissionLCD`（800×480，任务码分两行，抓取和放置计数同屏）。数据源是 F407 的 M 帧。启动前显示自检结果和起点。相机和 LCD 共用一个媒体生命周期。字高和安装位置在 RB-9 实测。

### 6.6 存储和自启

R39 记录这块板 `/sdcard` 只读、`/data` 报 EIO。M0-4 先解决一个可写的持久目录和上电自启（`main.py`）。应用启动时核对自身文件清单的哈希和 `config_id`，结果显示在屏上。

## 7 主机：仿真和工具

| 层 | 位置 | 内容 | 用时量级 | 证明什么 |
| --- | --- | --- | --- | --- |
| 单元 | `firmware/tests`、`k230/tests` | 纯函数和状态机；C 与 Python 参照实现的差分 | 秒 | 实现符合契约 |
| 运动学闭环 | `host/sim/kin` | 麦轮植物模型（比例误差、打滑、陀螺零偏、延迟）+ 由地图和相机模型合成的特征（漏检、误检、像素噪声）→ 协议字节流 → 主机核心；裁判用 `field_mask.png` 查车体包络 | 每轮几秒，可蒙特卡洛 | 估计、控制、任务逻辑在参数不确定时的行为 |
| Blender 闭环 | `host/sim/blender` | 旧 `car_sim` 渲染臂上相机画面；K230 感知代码在主机垫片上运行（ONNX 代替 KModel）→ 字节流 → 主机核心；抓放用旧工位台架和 MuJoCo；裁判沿用 `mission_judge.py` | 每轮几十分钟 | 真实渲染图像下的整轮联动 |
| 重放 | `host/tools/replay.py` | 实车 L2 遥测 → 主机核心 | 秒 | 实车问题可离线复现 |

工具：`gen_config.py`（配置生成）、`calib_camera.py`（内参和畸变）、`calib_extrinsic.py`（机构外参和 M 矩阵）、`calib_latency.py`、`calib_odometry.py`、`telemetry_recorder.py`、`wire_decode.py`（串口旁听解码）、`doctor.py`（环境自检）。

## 8 配置和标定数据流

```text
config/vehicle.json   尺寸、轮参数、机构零位和行程、车体遮挡掩膜
config/camera_arm.json、camera_qr.json   内参、畸变、分辨率、延迟
config/field.json     地图：节点、边、路段净空、地标点、地图边（N 系）
config/site.json      本场地：转盘中心、二维码板位置、光照相关阈值
config/mission.json   限时、故障策略、速度档
config/board.json     引脚、串口分配、电机地址
        │  host/tools/gen_config.py（校验模式、算 config_id）
        ├─► firmware/board/config_gen.h
        └─► k230/app/config_gen.py
```

每个值带来源标记：`MEASURED`、`CALIBRATED`、`DATASHEET`、`ASSUMED`、`UNKNOWN`。生成器遇到上车构建里还有 `UNKNOWN` 的必需项就报错。`config_id` 是全部配置规范化后的哈希前 8 位，握手时两端核对。

## 9 仓库结构

```text
AGENTS.md  README.md  .ops/
docs/plan/            本规划
docs/contracts/       协议、配置模式、遥测格式
docs/hardware/        FACTS.md、照片、接线图
docs/runbooks/        标定和联调步骤
config/               数据文件和 JSON 模式
firmware/core  firmware/port/stm32  firmware/host  firmware/board  firmware/tests
k230/app  k230/models  k230/bench  k230/tests
host/sim/kin  host/sim/blender  host/tools  host/ref
research/field_keypoints   冻结留档
assets/               规则、场地、物料、模型
evidence/             每个里程碑的验收证据（小文件进 Git，大文件留本地并记哈希）
IMPORT_MANIFEST.json
```

## 10 时序预算

| 环节 | 预算 | 依据 |
| --- | --- | --- |
| 控制周期 | 10 ms | 5.12 |
| 轮速回读周期 | ≤20 ms | 5.5 |
| IMU 样本间隔 | 10 ms，超过 100 ms 判断流 | 亚博设成 100 Hz |
| DRIVE 取帧到 K 帧发出 | ≤80 ms | 6.4 |
| K 帧在线上 | 最长 280 字节，115200 下约 24 ms | `03` |
| 特征量测总延迟 | ≤200 ms，靠历史环补偿 | 5.5 |
| V 观测新鲜度 | ≤175 ms | 沿用旧值 |
| 机构反馈新鲜度 | ≤150 ms | 沿用旧值 |
