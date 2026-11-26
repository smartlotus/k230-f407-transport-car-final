# ZDT 轮电机总线契约

适用于 `firmware/core/drivers/zdt_bus.{h,c}`、主机上的电机模型 `firmware/host/zdt_sim.c` 和台架工具 `host/tools/zdt_probe.py`。

电机型号和固件版本还没有核实（硬件事实表第 1 节）。本文每条帧格式都标了来源：

- `LEGACY`：旧固件 `firmware/legacy/Transport_car/Bsp/Source/bsp_usart.c` 实际发送过的字节。实车曾用它驱动。
- `RECALLED`：按 ZDT Emm_V5 手册的常见版本写出，仓库里没有这份手册，没有在实车上核对。`zdt_probe` 第一次接上电机时核对它们，并把不认识的应答原样打印出来。

## 1 物理层

一路异步串口，115200 8N1（`LEGACY`：USART1）。四个轮电机地址 1–4，顺序为左前、右前、左后、右后（`LEGACY`：`Chassis.c`）。每帧以地址字节开头，以固定校验字节 `0x6B` 结尾。主机发一帧，被寻址的电机应答；地址 0 是广播，不应答。

是否每条写命令都有应答，取决于驱动器的“应答”设置，未知。驱动按配置 `ack` 处理：为 1 时每条写命令等应答，为 0 时不等、收到的应答丢弃。

## 2 帧

| 名称 | 主机发送 | 电机应答 | 来源 |
| --- | --- | --- | --- |
| 速度 | `addr F6 dir rpm_hi rpm_lo acc sync 6B` | `addr F6 02 6B` | 发送 `LEGACY`，应答 `RECALLED` |
| 位置 | `addr FD dir rpm_hi rpm_lo acc p3 p2 p1 p0 abs sync 6B` | `addr FD 02 6B` | 发送 `LEGACY`，应答 `RECALLED` |
| 使能 | `addr F3 AB en sync 6B` | `addr F3 02 6B` | `RECALLED` |
| 立即停止 | `addr FE 98 sync 6B` | `addr FE 02 6B` | `RECALLED` |
| 同步触发 | `00 FF 66 6B` | 无 | `RECALLED` |
| 读实时位置 | `addr 36 6B` | `addr 36 sign p3 p2 p1 p0 6B` | `RECALLED`；除地址外的 7 字节与旧 CAN 接收代码一致 |
| 读状态标志 | `addr 3A 6B` | `addr 3A flags 6B` | `RECALLED` |
| 读版本 | `addr 1F 6B` | `addr 1F fw_hi fw_lo hw_hi hw_lo 6B` | `RECALLED` |
| 读驱动参数 | `addr 42 6C 6B` | 长度随固件而变 | `RECALLED` |

- `dir`：1 表示正方向（`LEGACY`：转速为正时发 1）。`rpm`：无符号整数转每分，旧固件限幅 3000。`acc`：0 表示不加减速直接到目标；其余值是加速度档位。`sync`：1 表示先缓存，收到同步触发后一起执行。
- 位置帧的 `p` 是细分脉冲数，`abs` 为 1 表示绝对位置，为 0 表示相对当前位置。
- 读实时位置的 `p` 是编码器计数，一圈 65536（`RECALLED`），`sign` 为 1 表示负。
- 错误应答（`RECALLED`）：`addr cmd E2 6B` 表示条件不满足，`addr 00 EE 6B` 表示命令错误。
- 状态标志（`RECALLED`）：位 0 已使能，位 1 到位，位 2 堵转，位 3 堵转保护。

## 3 驱动 `ZdtBus`

可移植 C11，不碰外设，不用动态内存。调用方每 1 ms 调一次 `ZdtBus_Step`，把线上收到的字节喂进去，把它给出的帧发出去。接口见 `zdt_bus.h`。

驱动工作在电机坐标系：收到的目标转速和相对移动量、交出的计数，都是电机自己的正方向。电机正方向和车轮向前的对应关系（`vehicle.wheels.sign`）由核心的麦轮解算处理，驱动里没有符号表。

- **周期**。每 `period_ms`（默认 10）开始一轮：先发四条速度帧（`sync` 为 1），再发一条同步触发，然后依次读四个轮的实时位置。一轮没做完时下一轮顺延并计一次超限，不丢读位置。
- **一问一答**。一条帧发出后，在应答到齐、等待超时（`reply_timeout_ms`，默认 3）或者这条帧不需要应答之前，不发下一条。不需要应答的帧之后留 1 ms 间隔。
- **接收**。只认当前等待的地址和命令的应答。其他字节计入 `stray`。应答超时计入该轮的 `timeouts`，这一轮继续。
- **回读**。每个轮保存最近一次位置和收到的时刻。四个轮都有比上一次交出的样本更新的位置时，`ZdtBus_Read` 给出一个样本：`pulses[i]` 就是电机 i 的计数，`ms` 取四个里最晚的收到时刻。任何一个轮的位置比 `feedback_timeout_ms`（默认 100）旧，`ZdtBus_Read` 返回假。
- **转速量化**。目标转速四舍五入成整数转每分，负值用方向位表示；超过 3000 限幅。
- **相对移动**。`ZdtBus_MoveRel` 把四个轮的相对量（编码器计数）换算成细分脉冲（乘 `steps_per_rev / counts_per_rev`），发四条相对位置帧（`sync` 为 1）加同步触发。移动期间不发速度帧，继续读位置。四个轮的位置都进入目标 ± `move_tol_counts` 并保持 `move_settle_ms` 后，`move_done` 置真。移动期间调用 `ZdtBus_SetRpm`，移动立即作废，下一轮改发速度帧。
- **使能**。`ZdtBus_Enable` 的值变化时发四条使能帧。关闭时目标转速清零，先发一轮零速度帧再发关闭。
- **上电**。没有调用过 `ZdtBus_SetRpm` 之前不发速度帧，只读位置。

## 4 主机上的电机模型

`firmware/host/zdt_sim.c` 是四个电机的总线模型，只用于仿真和工具测试，不是实测结论：

- 按整数转速积分位置，一圈 65536 计数；`acc` 为 0 时转速立即到位，否则每 `(256 − acc) × 50 µs` 变化 1 转每分（`RECALLED`）。
- 每个字节在线上占 10 位时间（115200 时 86.8 µs），应答在请求最后一个字节之后一个字节时间开始。
- 可配置：是否应答写命令、某个地址不应答、应答丢字节、初始位置、是否默认使能（默认是）。
- 相对位置帧按梯形速度走到目标后停住，并置到位标志。

## 5 未经核实的假设

| 编号 | 假设 | 由谁核实 |
| --- | --- | --- |
| Z-01 | 电机用 Emm_V5 风格的帧，校验固定 `0x6B` | `zdt_probe scan` |
| Z-02 | 四个轮电机在同一路串口上，主机能收到应答 | `zdt_probe scan` |
| Z-03 | 读实时位置的应答是 8 字节，一圈 65536 计数 | `zdt_probe watch`，手转车轮一圈 |
| Z-04 | 写命令是否应答 | `zdt_probe scan` 报告的应答设置，`jog` 时观察 |
| Z-05 | 细分数（每圈脉冲） | `zdt_probe info` |
| Z-06 | 地址 1–4 与车轮位置、正方向的对应 | `zdt_probe jog`，架空逐轮 |
| Z-07 | 上电默认使能 | `zdt_probe scan` 的状态标志 |
| Z-08 | 一轮 10 ms 内能完成四条速度帧和四次读位置 | 固件上车后看遥测里轮速样本的时间戳（RB-3 第 1 步）。电脑经 USB 转串口做不到毫秒级往返，`zdt_probe drive` 判断不了这一条 |
| Z-09 | 同步触发帧被支持 | `zdt_probe drive` |
