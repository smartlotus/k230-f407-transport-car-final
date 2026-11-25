# 遥测契约 v1

F407 → 主机，单向。它有两个用途：运行时看状态（L1），以及把一次运行里核心读到的全部输入记下来，事后在主机上用同一份核心逐周期重放（L2）。

## 1 外壳和编码

- 文本帧 `$T,<类型>,<字段>*XX\n`。校验是 `$` 和 `*` 之间所有字节的异或，两位大写十六进制，和协议 v2 相同。只用 ASCII。单帧含外壳不超过 512 字节。
- 整数：十进制，有符号数带 `-`。
- 浮点：IEEE-754 单精度位模式的 8 位大写十六进制，不带前缀（`1.0` 写成 `3F800000`）。核心里不用浮点 printf。
- 字节串：大写十六进制，两位一字节。
- `step`：`Car_Init` 之后 `Car_Step` 被调用的次数，第一步是 1，`uint32`。除 H 外每帧都带所属的 `step`。
- 一步之内帧的顺序固定：`H? I A? G* V* R* E? O C? S? X?`。

## 2 级别

| 级别 | 输出 |
| --- | --- |
| 0 | 无 |
| 1 | H、S |
| 2 | 全部 |

级别来自 `CarConfig.telemetry_level`。板级默认值在 `config/mission.json` 的 `telemetry.level`；主机适配层默认 0。

## 3 帧

### H 头

```text
H,ver,config_id,level,drill,ports
```

`ver` = 1。`config_id` 是 8 位十六进制。`ports` 是十进制位掩码，记录 `Car_Init` 收到的 `CarPorts` 里哪些端口不是 `NULL`，按结构体声明顺序：now_ms 1，wheels_set_rpm 2，wheels_move_rel 4，wheels_read 8，motors_enable 16，arm_command 32，arm_read 64，imu_take 128，vision_read 256，vision_write 512，radar_read 1024，radar_write 2048，start_pressed 4096，estop_active 8192，start_zone 16384，telemetry 32768。重放时主机核心把同样的端口置空。第 1 步发一次，之后每 500 步发一次，都排在该步的 I 之前。

### I 输入（L2，每步一帧）

```text
I,step,now_ms,buttons,wheel_ok,wheel_ms,p0,p1,p2,p3,move_id,move_done,arm_ok,arm_ms
```

- `buttons`：bit0 `start_pressed`，bit1 `estop_active`，bit2 本步读过 `start_zone`，bit4–5 读到的值。
- `wheel_ok` 是 `wheels_read` 的返回值，后面六项是核心拿到的 `WheelSample`；返回假时记全 0，不管端口往结构体里写过什么。
- `arm_ok` 是 `arm_read` 的返回值，`arm_ms` 是核心拿到的 `ArmFeedback.ms`；返回假时核心把整个 `ArmFeedback` 清零再使用，`arm_ms` 和 A 帧内容都是 0。

### A 机构反馈（L2，有变化才发）

```text
A,step,applied_id,yaw,lift,slide,gap,flags
```

`flags`：valid 1，moving 2，limit_fault 4，contact 8，holding 16。本步核心拿到的 `ArmFeedback`（不含 `ms`）和上一次 A 帧不同，或者还没发过 A 帧时发出。重放时沿用最近一帧。

### G 陀螺样本（L2，每个样本一帧）

```text
G,step,ms,ax,ay,yaw_rate,stationary
```

按 `imu_take` 取出的顺序。

### V、R 收到的字节（L2）

```text
V,step,hex
R,step,hex
```

本步从感知口、雷达口读到的全部字节，按读取顺序，每帧最多 96 个原始字节，多了就连发几帧。没读到就不发。

### E 抓放证据（L2，调用了 `manip->sense` 的步）

```text
E,step,ok,target_id,target_frame_id,alignment_frame_id,target_camera_id,alignment_camera_id,yaw,lift,slide,gap,checked_transfer,flags
```

`ok` 是 `sense` 的返回值；返回假时其余字段全 0。`flags`：aligned 1，placement_confirmed 2。

### O 输出（L2，每步一帧）

```text
O,step,calls,kind,w0,w1,w2,w3,move_id,vision_len,vision_crc,radar_len,radar_crc,status_crc
```

- `calls`：1 调用了 `wheels_set_rpm`，2 它返回真；4 调用了 `wheels_move_rel`，8 它返回真；16 调用了 `arm_command`，32 它返回真；
  64 调用了 `vision_write`，128 它返回真；256 调用了 `radar_write`，512 它返回真；1024 调用了 `motors_enable`，2048 它最后一次的参数。
- `kind`：0 本步没有写轮子；1 转速，`w0..w3` 是最后一次写入的四个转速（浮点）；2 相对移动，`w0..w3` 是四个脉冲数（整数），`move_id` 是它的编号。`kind` 不是 2 时 `move_id` 为 0。
  同一步既有相对移动又写过转速时记 2。
- `vision_crc`、`radar_crc`：本步交给对应写端口的全部字节的 CRC-16/CCITT-FALSE（多项式 0x1021，初值 0xFFFF），4 位十六进制；`*_len` 是字节数。没写时为 `0,0000`。
- `status_crc`：本步 S 帧字段文本（`S,step,` 之后到 `*` 之前）的 CRC-32（与 `zlib.crc32` 相同），8 位十六进制。不管本步发不发 S 帧都要算。

重放时，写端口按 `calls` 里记录的返回值应答。

### C 机构指令（L2，有变化才发）

```text
C,step,id,axes,yaw,lift,slide,gap,close
```

本步调用了 `arm_command`，且内容和上一次 C 帧不同时发出。

### S 状态（L1）

```text
S,step,state,stop,zone,round_id,elapsed_ms,idle_ms,flags,loc,x,y,yaw,sigma_major,sigma_yaw,gyro_bias,speed_limit,vx,vy,wz,lane_clearance,
  radar,failed_stage,grid_count,turn_fallbacks,scan_mode,scan_station,scan_target,vision_accepted,vision_rejected,feature_frames,
  mission,mission_fault,stage,waypoint,operation,transfer×8,base_x,base_y,base_yaw,grip_stage,grip_fault,
  cargo×3,process×3,buffer×3,layers×3,task,drill,follow_state,follow_reached,now_ms,
  loc_mode,fix_pose,fix_point,fix_rejected,fix_dropped,fix_shift_mm,fix_edge,
  picks,places,selfcheck,launch,qr_search,radar_scans,route_scan
```

`launch`：0 无启动流程、1 展开、2 等视觉修正、3 等雷达重扫（M3-1）。`radar_scans` 是雷达累计接受的方格扫描数，`route_scan` 是当前路线由第几次扫描建成（0 = 无）。

（实际是一行。）取自 `CarStatus`，以实现时 `CarStatus` 的全部字段为准，之后新增的字段追加在末尾并同步改本节：枚举和整数写十进制数值，浮点写位模式，`task` 为空时写 `-`，`transfer×8` 和主机状态行里的八个数相同。
`flags`：time_up 1，stationary 2，wheels_still 4，slip 8，motion_allowed 16，motors_enabled 32，route_ready 64，vision_alive 128，vision_mode_confirmed 256，may_hold 512，holding 1024，bias_ready 2048。

发送时机：第 1 步；`step` 能被 5 整除的步（20 Hz）；以及下列任一字段和上一步不同的步：`state`、`stop`、`flags`、`loc`、`mission`、`mission_fault`、`stage`、`waypoint`、`operation`、`follow_state`、`grip_stage`、`grip_fault`。

### X 丢帧（任何级别）

```text
X,step,dropped_frames,dropped_bytes
```

遥测端口的签名是 `bool (*telemetry)(const uint8_t *data, size_t size)`：一步的全部帧一次交出，返回假表示整块都没收下。核心把这一块丢掉并累计帧数和字节数；下一次端口收下数据时，在那一步末尾补一帧 X，报告累计值。遥测端口是 `NULL` 时核心不编码，也不计丢帧。

## 4 重放

`host/tools/replay.py` 的规则：

1. 校验和不对的行计数并报告行号。L2 记录要求 I 帧的 `step` 从 1 起连续；出现缺口就在缺口处停下，报告“第 N 步缺失”，退出码非 0。
   实车录制要先启动录制器，再给 F407 上电或复位：记录必须从第 1 步开始，从中途开始的记录不能重放。
   串口录制通常在一步中间结束：记录末尾没有换行的半行直接丢弃，不算校验错误；最后一步记录下来的字节如果是重放生成字节的严格前缀，这一步算截断，不算分歧。容差模式下按帧比较前缀：记录的帧数少于重放的帧数，且每一帧按第 4 条的容差规则与重放同位置的帧相等即可。两种情况都在结果里写 `truncated_tail`，其余各步一致时退出码仍为 0。
2. 用 H 帧的 `level`、`drill`、`ports` 和旁注文件初始化一份新的主机核心：`ports` 里为 0 的端口置空；旁注 `source` 为 `board` 时先取板级配置（`CarConfig_Default` 的原值，不加主机夹具的覆盖），再叠加旁注里的配置覆盖项；`source` 为 `host` 时用主机默认配置加覆盖项。输入源全部切到注入模式（机构反馈、抓放证据、写端口返回值都来自记录）。
3. 每一步：按 I、A、G、V、R、E、O 的内容注入，调一次 `Car_Step`，取出这一步重新生成的遥测帧。
4. 比较重新生成的帧和记录的帧。
   - 精确模式（默认，用于主机上录的记录）：每一帧的文本必须逐字节相同。
   - 容差模式（`--tolerance`，用于实车记录，ARM 和主机的浮点结果不保证逐位相同）：I、A、G、V、R、E 必须相同；O、C、S 的整数和标志位必须相同；浮点字段按单位用绝对容差：长度 0.5 mm（S 的 `x`、`y`、`sigma_major`、`lane_clearance`、`base_x`、`base_y`，C 的 `lift`、`slide`、`gap`），线速度 0.5 mm/s（S 的 `speed_limit`、`vx`、`vy`），弧度量 0.001（S 的 `yaw`、`sigma_yaw`、`gyro_bias`、`wz`），角度量 0.0573°（S 的 `base_yaw`，C 的 `yaw`），转速 0.5 rpm（O 的 `w0..w3`）；`status_crc` 不比较。
5. 输出 JSON：步数、帧数、是否一致、第一处分歧（步、帧类型、字段、记录值、重放值）、各浮点字段的最大差、截断尾部 `truncated_tail`。一致时退出码 0。

记录文件 `.tlm` 就是端口收到的原始字节流。旁注文件 `<名字>.tlm.json` 记：产生记录的提交、`config_id`、来源（`host` 或 `board`）、主机配置覆盖项和场景参数、字节数和 SHA-256。

## 5 限制

- 任务模式下的实车重放要等 M4：那时 `manip->sense` 的实现进了核心，E 帧记录的就是它的输出。在那之前，实车重放覆盖启动、握手和底盘演练。
- L2 的码率：名义整轮（z1-g3）平均 331 B/步、p99 782、最大 846。460800 波特每步只能发 460.8 B，23% 的步超预算，按发送队列排队计算最坏积压约 17 KB；921600 波特没有一步超预算。所以 L2 要求遥测口不低于 921600 波特，或者 460800 波特配不小于 20 KB 的发送队列。L1 在 460800 波特下最大占 60%。
- 遥测串口和波特率在硬件事实表里仍是 UNKNOWN。

## 示例

下面每种帧一条，由 `host/tools/telemetry.py` 的 Python 参照编码器对同一组步记录和状态生成（级别 2）：

```text
$T,H,1,6C56A38F,2,0,65535*65
$T,I,1,12340,21,1,12330,120,-118,121,-119,7,0,1,12335*19
$T,A,1,42,3FC00000,43520000,420C0000,41400000,9*69
$T,G,1,12338,3CA3D70A,BC23D70A,3D4CCCCD,0*00
$T,V,1,01020304*1B
$T,R,1,AA55*1B
$T,E,1,1,5,88,89,1,2,3F000000,43480000,42200000,41200000,5,1*5F
$T,O,1,4095,1,42C80000,C2C80000,42C80000,C2C80000,0,4,89C3,0,FFFF,CF805A29*24
$T,C,1,9,15,3FC00000,43520000,420C0000,41400000,1*74
$T,S,1,2,0,1,3,45670,120,2544,1,44098000,C38C0000,3F000000,40C00000,3C23D70A,3A83126F,43C80000,43C78000,00000000,00000000,424A0000,5,255,2,0,1,2,5,120,3,87,3,0,1,2,5,5,2,1,3,2,1,1,0,44098000,C38C0000,41F00000,4,0,3,1,0,0,0,0,3,1,0,1,0,0,521+231+125+312,0,2,5,12340,0,0,0,0,0,00000000,0*702561F2
$T,X,2,8,675*32
```

`X` 那条来自端口拒收了第 1 步的整块（8 帧、675 字节）之后，第 2 步末尾补发的丢帧报告。
