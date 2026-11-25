# K230 与 STM32F407 通信协议 R2

本文件对应 STM32F407ZGT6 与 K230 CanMV 的 R2 实现。K230 提供视觉观测，F407 决定路线、动作和货位变化。任务端从 USART3 读取视觉，从 USART6 读取雷达障碍；板级驱动单独提供底盘、夹爪与导轨反馈。

## 1. 接线与端口

| 链路 | F407 端 | 工程配置 | 对端 |
| --- | --- | --- | --- |
| K230 ↔ F407 | USART3，PB10 TX、PB11 RX | 115200，8N1，环形 DMA 接收 | 在 `run_f407_bridge.py` 填实际 `UART_ID`、`TX_PIN`、`RX_PIN` |
| 雷达 ↔ F407 | USART6，PC6 TX、PC7 RX | 115200，8N1，中断接收 | 候选端口。原包注释为 UART5，对端波特率、信号电平和引脚待核实 |
| 旧底盘驱动 | USART1，PA9 TX、PA10 RX | 115200，8N1 | 轮组地址 1–4 |
| 旧云台驱动 | USART2，PA2 TX、PA3 RX | 115200，8N1 | 云台偏航地址 5，升降地址 6 |

确认两侧信号电平后，TX 接对端 RX，RX 接对端 TX，共地。K230 与雷达使用各自的 UART 和帧格式。默认 K230 相机分工是 CSI1 扫码和巡线，CSI2 识别色块、槽圈和顶面。可以通过 `VISION_SETTINGS` 切换经过验证的相机配置。参见 [F407 UART 初始化](Core/Src/usart.c)、[CanMV 启动配置](K230/k230_transport_mvp/run_f407_bridge.py)和[相机分工](K230/k230_transport_mvp/k230/camera_roles.py)。

## 2. K230 ↔ F407 文本帧

```text
$BODY*HH\n
```

- 报文为可打印 ASCII，末尾为单个 LF 字节 `0x0A`。逗号分隔字段，`-` 表示未提供，布尔值用 `0`、`1`。整帧上限 768 字节，含起止和校验。普通字段最多 96 字节，`V.image_profile` 最多 384 个编码字节。
- `HH` 是对 `BODY` 的逐字节 XOR8，初值 0，输出两位大写十六进制。`BODY` 包括字段间的逗号，范围为 `$` 后到 `*` 前。文本中的 `%`、`,`、`*`、`$`、控制字符和非 ASCII UTF-8 字节在 `reason`、`raw_payload`、`image_profile` 使用 `%HH` 编码。先对编码后的报文校验，再解码字段。
- `tx_seq` 在每个发送方向独立计数，同一发送端的各帧型共享 `0–65535` 序号。接收端接受严格递增序号，允许跳号。F407 从 1 开始，K230 从 0 开始。序号用完后需要新会话。掉线或单端重启时，另一端的序号和相机帧号记录会保留。恢复前使电机硬件失能，再协调两端重开会话。
- 接收端遇到 `$` 开始新的帧。超长、校验错误、格式错误和重放帧会丢弃。F407 的不完整帧超时为 100 ms，K230 桥的默认值为 250 ms。串口写入只表示字节被本地驱动或发送队列接收，应用层用回包确认。

### 2.1 控制帧 C 和应答帧 A

```text
C,tx_seq,command,mode,target_id,station
A,tx_seq,command_seq,status,reason
```

| C 命令 | 参数 | K230 桥的应答 |
| --- | --- | --- |
| `PING` | 最后三项填 `-` | `PONG`，原因 `OBSERVATION_ONLY` |
| `MODE` | 模式、目标、工位。无目标或工位可填 `-` | `ACK`，原因 `MODE_SET`。不支持的模式回 `ERROR` |
| `STOP` | 最后三项填 `-` | `STOPPED`，退出当前 K230 观测服务。F407 自动流程仅发送 `PING` 和 `MODE` |

`A.command_seq` 指向收到的 `C.tx_seq`，`A.tx_seq` 属于 K230。通用帧还支持 `BUSY`、`DONE`、`UNKNOWN` 等应答状态。R2 F407 只用待应答命令对应的 `PONG` 和 `ACK` 确认链路及模式。自主心跳为 `A,tx_seq,0,PONG,HEARTBEAT`，F407 主动请求序号从 1 开始。`MODE ACK` 表示模式已设置，目标检测结果随后通过 `V` 返回。

| 模式 | `target_id` | R2 任务使用的工位 |
| --- | --- | --- |
| `IDLE` | `-` | 无工位。链路继续应答，暂停图像观测 |
| `QR` | `-` | 无工位。读取任务码 |
| `COLOR` | `1–6` 或 `-` | `RAW` 原料区与 `PROCESS` 精加工区取料 |
| `RING` | `1–3` 或 `-` | `PROCESS`、`BUFFER` 暂存区的首层放置 |
| `TOP` | `1–6` 或 `-` | `BUFFER` 第二层放置，对准同色支撑顶面 |
| `LANE` | `-` | 观测接口支持。R2 整轮任务走雷达地图 |

颜色编号 1 红、2 黄、3 蓝、4 绿、5 黑、6 青。工位取 `RAW`、`PROCESS`、`BUFFER` 或 `-`。带目标时使用单个数字。`SELFTEST` 在通用 C 帧语法中保留，CanMV R2 桥回复 `ERROR`。

### R36 车体定位帧 L

```text
L,tx_seq,frame_id,profile_id,x_mm,y_mm,yaw_mdeg,sigma_mm,sigma_mdeg,age_ms
```

| 字段 | 约束与含义 |
| --- | --- |
| `tx_seq` | 与 K230 的 A、V 等帧共享严格递增的发送序号 |
| `frame_id` | 同一会话严格递增，1–4294967295，K230 相机观测帧号 |
| `profile_id` | 1–65535，双方同一个已核实的安装与标定编号 |
| `x_mm,y_mm` | ±4000，有符号场地车体坐标，整数 mm |
| `yaw_mdeg` | ±180000，有符号航向，千分之一度 |
| `sigma_mm,sigma_mdeg` | 5–80 mm、460–9700 千分之一度，估计的校正权重输入 |
| `age_ms` | 0–155，由 K230 snapshot 返回起计的本帧处理时间 |

L 使用同一 ASCII、XOR8、LF 外壳。F407 只在握手有效时接收，把定位帧交给独立于任务模式确认的融合器。L 不触发任务状态切换，视觉目标及任务码仍使用 V。失去链路时清除缓存并撤回定位有效性。具体开关、时钟推算和标定写入见 [R36 视觉惯导联调](VISION_IMU_R36.md)。

### R40 运动先验帧 P

```text
P,tx_seq,profile_id,x_mm,y_mm,yaw_mdeg,age_ms
```

F407 → K230，使用相同的 `$BODY*HH\n` 外壳、校验和发送端共享序号。`profile_id` 为 1–65535，`x_mm,y_mm` 为 ±4000 的整数毫米，`yaw_mdeg` 为 ±180000 的千分之一度。`age_ms` 为 F407 发送时的采样年龄，0–150 ms。有效握手后，先处理待发的控制帧，再每隔至少 90 ms 尝试发送新鲜 P。P 不要求 ACK。

F407 使用准备好路线后板级提供的独立里程计，视觉融合后的位姿不回作 P。K230 检查 P 的标定编号与接收后累计年龄，小于等于 150 ms 时可用于消除地图歧义。L 仍由相机观测和场地地标匹配计算；P 过期、地标不足或候选歧义时不发 L。`IDLE` 暂停任务观测，启用的场地定位仍按周期工作。

### 2.2 视觉观测帧 V

```text
V,tx_seq,status,kind,camera_id,frame_id,timestamp_ms,target_id,coord_frame,u_px,v_px,x_mm,y_mm,angle_deg,score_hint,stable,is_simulated,calibration_id,station,plane,image_profile,target_pose_valid,reason,raw_payload
```

| 字段索引（从 0 起） | 用途 |
| --- | --- |
| 0–3 | 帧型 `V`、发送序号、状态和模式。状态为 `OK`、`NOT_FOUND`、`UNCALIBRATED`、`UNAVAILABLE`、`ERROR`。模式为 `QR`、`COLOR`、`RING`、`LANE`、`TOP` |
| 4–7 | 相机 `CSI0–CSI2`、相机帧号、采集端毫秒计数、目标编号。帧号与毫秒计数为 uint32。无图像的非 OK 帧允许帧号填 `-` |
| 8–14 | 坐标系、像素、毫米坐标、角度和分数。坐标系取 `IMAGE_PX`、`ROBOT_MM`、`WORLD_MM` 或 `NONE`。数值只能是有限数或缺省，绝对值上限 10000000，`score_hint` 为 0–100 的检测分数 |
| 15–19 | 稳定标记、仿真标记、标定 ID、工位、平面 |
| 20–23 | 图像 profile、物理位姿有效标记、诊断原因、模式原始值。图像 profile 对象按键排序并紧凑编码为 JSON，再做百分号转义。QR 任务串放在 `raw_payload` |

只有 `OK` 且坐标系为 `ROBOT_MM` 或 `WORLD_MM` 时，协议要求两个毫米坐标，其余情况均填 `-`。R2 任务入口使用 `IMAGE_PX` 的像素观测和同相机、同帧号的板级投影。QR 使用 `NONE`。货位码格式为 `AAA+BBB+CCC+DDD`，依次为第一批颜色、第一批加工槽、第二批颜色、第二批加工槽。每批三色各不相同，两批颜色集合相同，槽位分别为 `1/2/3` 的排列。暂存位按第一批颜色与槽位的对应关系确定。

### 2.3 时序与有效期

1. F407 发送 `PING`，收到相同 `command_seq` 的 `PONG` 后发 `MODE`。对应 `ACK` 到达后，开始接收当前模式的观测。修改模式、目标或工位时，先清空上一观测，等待新模式 ACK。
2. 发送端心跳周期为 1000 ms。F407 待应答超过 500 ms 时清除连接、模式与观测状态，再按 PING 周期恢复。错误的应答序号会忽略。
3. F407 检查相机帧号严格递增、帧与当前模式/指定工位/指定目标一致，并拒绝仿真标记帧。视觉诊断保留最近观测 300 ms。任务使用 `OK`、稳定且进入当前阶段后收到的观测，有效期为 175 ms。抓放目标和对准反馈要匹配相机 ID 与帧号。
4. 新鲜度从 F407 的本地接收时间计算。发送端 `timestamp_ms` 用于识别采样来源和顺序，两侧时钟独立。ACK、心跳和像素坐标均只提供各自的协议证据。运动和完成由 F407 的板级反馈确认。

### 2.4 串口联调示例

下面是交错的两路报文。每行应带一个 LF。`C` 发往 K230，`A` 和 `V` 发往 F407。最后两行演示观测服务的手动退出。

```text
$A,0,0,PONG,HEARTBEAT*0F
$C,1,PING,-,-,-*63
$A,1,1,PONG,OBSERVATION_ONLY*5E
$C,2,MODE,QR,-,-*5D
$A,2,2,ACK,MODE_SET*16
$V,3,OK,QR,CSI1,17,410,-,NONE,-,-,-,-,-,-,1,0,-,-,-,-,0,-,521+231+125+312*05
$C,3,MODE,RING,2,PROCESS*34
$A,4,3,ACK,MODE_SET*11
$V,5,OK,RING,CSI2,18,450,2,IMAGE_PX,320,180,-,-,-,-,1,0,-,PROCESS,PROCESS_PLANE,-,0,-,-*18
$C,4,MODE,IDLE,-,-*5C
$A,6,4,ACK,MODE_SET*14
$C,5,STOP,-,-,-*6F
$A,7,5,STOPPED,OBSERVATION_SERVICE_STOPPED*5C
```

### 2.5 材料快照扩展 S v1

```text
S,tx_seq,1,status,camera_id,frame_id,timestamp_ms,profile_id,width,height,IMAGE_PX,is_simulated,complete,count,reason,source_session
```

每个对象在头部后追加九个字段，最多三个对象。

```text
color_id,u_px,v_px,semimajor_px,semiminor_px,angle_rad,score_hint,stable,geometry_valid
```

| 状态 | `complete` | `count` |
| --- | --- | --- |
| `OK` | 1 | 1–3。物料椭圆完整位于图像内，`geometry_valid=1` |
| `NOT_FOUND` | 1 | 0。已完整观察，场景内无物料 |
| `UNKNOWN`、`UNAVAILABLE`、`ERROR` | 0 | 0。必须填写原因 |

相机限 CSI1、CSI2，宽高各为 1–4096 像素。`profile_id` 是完整采集和算法契约的 SHA-256（64 个小写十六进制字符），`source_session` 为 128 位会话标识（32 个小写十六进制字符）。长半轴不小于短半轴，短半轴大于 0，椭圆角度范围为 `[0, π)`。颜色 0 表示未知。单独的 `material_receiver` 可按相机、宽高、profile 和会话绑定接收；供上层使用还需完整、非仿真、稳定且全部颜色已知。当前 R2 `VisionLink` 仅统计 `S` 帧，运动任务使用 `V`。

下面是独立的空场示例。profile 和会话值为示例数据。

```text
$S,8,1,NOT_FOUND,CSI2,9,320,aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa,640,360,IMAGE_PX,0,1,0,-,bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb*42
```

文本帧以 [CanMV 编解码器](K230/k230_transport_mvp/ports/protocol.py)、[F407 解析器](Link/protocol.c)、[F407 会话](Link/vision_link.c)和[材料接收器](Link/material_receiver.c)为实现依据。

## 3. 雷达 ↔ F407 二进制帧

原始报文先做 COBS 编码，再追加 `0x00`。固定头 9 字节，CRC 2 字节，多字节字段为小端。R2 启动适配器的 payload 上限为 250 字节。

| 偏移 | 长度 | 字段 |
| --- | --- | --- |
| 0 | 2 | 标识 `4C 52`，即 ASCII `LR` |
| 2 | 1 | 协议版本字节，待核实 |
| 3 | 1 | 节点 ID，R2 配置范围 1–254 |
| 4 | 1 | 命令或事件编号，待核实 |
| 5 | 2 | 帧序号，F407 从 1 起、回卷跳过 0 |
| 7 | 2 | Payload 字节数 |
| 9 | N | Payload |
| 9+N | 2 | CRC-16/CCITT-FALSE，覆盖头和 payload。多项式 `0x1021`、初值 `0xFFFF`、无反射、无最终异或 |

| 阶段 | 请求 payload | 完成条件 |
| --- | --- | --- |
| `HELLO` | 空 | `HELLO` 事件 13 字节。偏移 0–1 为固件主次版本，2 为协议字节，3 为当前分区，4–7 为标定 X/Y（各 int16 mm），8–9 为标定航向 q6，10 为运行标记，11–12 为最大扫描点数 |
| `SELECT_ZONE` | 1 字节，分区 1 或 2 | `ACK` 成功且 `HELLO` 返回目标分区。当前分区已匹配时跳过 |
| `GET_PERSISTED_STATE` | 空 | `ACK` 成功且收到保存状态。payload 为 `33+count` 字节，偏移 10 为障碍数量，偏移 33 起为各格 ID |
| `SINGLE_MEASURE` | 空 | `ACK` 成功、收到障碍格、收到锁定状态 `status=4`。三者可乱序到达，齐全后才规划 |
| `HEARTBEAT` | 空 | READY 后每 500 ms 发送。合法状态或成功心跳 ACK 更新链路活性 |

`ACK` payload 为 `[command,result]`，`result=0` 成功。启动事务按当前命令编号匹配 ACK。障碍格事件格式为 `scan_seq[u32],count[u8],grid_id[u8]×count`，count 为 0–25，单个格 ID 为 0–24。状态事件共 5 字节，依次为 `status,mode,running,frame_count,overflow`，布尔值为 0 或 1。错误事件为 `code[u8],detail[u16]`。扫描溢出、异常障碍格、设备报错或 UART 错误进入故障。HELLO 每 200 ms 重试，启动总超时 20 s，选区、读保存状态与扫描各自超时 8 s，READY 后 5 s 无有效心跳应答或状态则判定掉线。

硬件对接需要从雷达头文件或抓包确认版本、节点、速率、分区、请求编号、事件编号和对应实车标定。由 `RadarProfile` 保存这些值，`confirmed` 表示已经按实机核实。HELLO 与保存状态中的位姿是雷达区域标定信息。连续车体位姿从独立底盘反馈读取。字段与时序见 [雷达适配器](Application/src/Radar.c)和 [RadarProfile](Application/inc/Radar.h)。

下面是主机回放中 HELLO 请求的编码结果。版本 `0x81` 与请求编号 `0x21` 为测试值。

```text
07 4C 52 81 01 21 01 01 01 03 10 34 00
```

## 4. F407 执行侧接口

| 接口 | 数据与确认 |
| --- | --- |
| `TransportBoardBindings.sample` | 提供本地毫秒采样时刻、车体位姿（mm/deg）、停车和行驶净空，以及夹爪动作反馈。视觉投影绑定当前 `transfer.id`、相机与帧号 |
| `TransportBoardBindings.apply` | 接收路线目标或夹爪命令。相同 `command_id` 表示继续当前动作。两个参数均为空时停止底盘并按需保持夹持 |
| `GripperCommand` | `transfer_id` 标识抓或放，`command_id` 标识单次动作。轴掩码 YAW=1、LIFT=2、SLIDE=4、JAW=8，姿态单位为度或毫米。闭合可要求检测接触 |
| `GripperFeedback` | `applied_command` 对应已执行命令，反馈包含实测位置、有效/停止/限位、接触和持料。`checked_transfer` 对应本次对准及放置确认。底盘位置与夹爪反馈有效期各 150 ms |

这些结构属于 F407 内部接口。导轨、夹爪、定位传感器的物理传输由实机板级实现决定。R2 发布配置默认留在诊断模式。定义见 [板级接口](Application/inc/TransportBoard.h)和[夹爪接口](Application/inc/Gripper.h)。

旧驱动台架可显式启用 `TRANSPORT_LEGACY_MOTOR_OUTPUT`。原有帧按如下次序发送，转速和脉冲计数使用大端，末字节固定为 `6B`。实际命令来源见 [旧驱动实现](Bsp/Source/bsp_usart.c)。

| 端口 | 旧驱动发送内容 |
| --- | --- |
| USART1 | `addr, F6, dir, rpm_hi, rpm_lo, 00, 00, 6B` |
| USART2 | `addr, FD, dir, rpm_hi, rpm_lo, C8, pulse_3, pulse_2, pulse_1, pulse_0, 01, 00, 6B` |

## 5. 复现

在装有 Python 3 和 GCC 的环境中，从 STM32 工程目录运行。

```sh
python3 -B tests/verify_board_pair.py
python3 -B tests/verify_model_mission.py
python3 -B tests/verify_motor_uart.py
```

模型回放中的雷达命令编号和定位反馈为测试数据。台架先核对 PING/PONG、MODE/ACK 以及 QR 观测，再接入核实后的雷达参数、板级传感器和执行器。上板状态见 [R2 交付说明](README.md)和[验证记录](VALIDATION.json)。
