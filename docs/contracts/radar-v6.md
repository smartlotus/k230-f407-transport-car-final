# 雷达协议 v6 契约

F407 是客户端，雷达板是设备。依据是雷达作者写的原始客户端 `docs/hardware/radar/original/`（`radar_v6.h`、`radar_v6.c`、`radar_startup.c`），SHA-256 登记在 `IMPORT_MANIFEST.json`。雷达板固件没有拿到。

本文分三层，可信程度不同：

| 层 | 来源 | 状态 |
| --- | --- | --- |
| 第 1–2 节：帧格式、编号、载荷布局 | 原始客户端的编码器和解析器 | 事实。主机上把原始客户端原样编译，和本仓库的两份实现逐字节比对 |
| 第 3 节：客户端状态机 | 原始客户端的行为，加上本仓库的重试规则 | 本仓库的设计。与原始客户端的差别逐条列出 |
| 第 5 节：设备怎样应答 | 从客户端的期望反推 | `ASSUMED`，H8 实车抓包后修订 |

实现：`firmware/core/radar/Radar.{h,c}`。Python 参照：`host/ref/radar_v6.py`。设备模型：`host/sim/kin/radar_peer.py`。原始客户端的主机构建：`firmware/tests/c/radar_ref/`。

## 1 帧

串口 115200 8N1（`radar_v6.h` 的注释；实车接线见 `docs/hardware/FACTS.md`）。

原始帧：

```text
'L' 'R' version node type seq_lo seq_hi len_lo len_hi payload[len] crc_lo crc_hi
```

- `version` = 6。`node`：设备节点号 1–254，默认 1；0 是广播。`type`：命令或事件编号。`seq`：发送方自己的 16 位序号。`len` ≤ 224。
- `crc`：CRC-16/CCITT-FALSE（多项式 0x1021，初值 0xFFFF，不反转，无末尾异或），覆盖 `'L'` 到载荷末尾。
- 线上：原始帧做 COBS 编码，后跟一个 `0x00` 作分隔。编码后（不含分隔）最长 237 字节。
- 多字节量都是小端。

接收规则（与 `link_decoder_feed`、`decode_message` 相同）：

- 两个 `0x00` 之间的非零字节是一块。空块忽略。
- 块长超过 237 字节：计一次坏帧，之后的字节丢弃到下一个 `0x00` 为止。
- 一块解码后，以下任一条不满足就计一次坏帧：COBS 合法；长度 ≥ 11；头是 `LR`；`version` = 6；`node` ≤ 254；`len` ≤ 224 且总长 = 11 + `len`；CRC 正确。
- 合法帧计入 `accepted`，坏帧计入 `rejected`，与原始客户端的 `good_frames`、`bad_frames` 逐帧相同。
- 合法但 `node` 不是本机配置的节点号：忽略，不刷新链路看门狗。

## 2 编号和载荷

本车用到的命令（F407 → 雷达）：

| 编号 | 名称 | 载荷 |
| --- | --- | --- |
| 0x01 | `CMD_HELLO` | 无 |
| 0x02 | `CMD_HEARTBEAT` | 无 |
| 0x05 | `CMD_SELECT_ZONE` | 1 字节：区域 1 或 2 |
| 0x13 | `CMD_GET_PERSISTED_STATE` | 无 |
| 0x08 | `CMD_SINGLE_MEASURE` | 无。14 圈方格扫描，只回障碍方格编号；雷达把结果存进自己的 Flash |

本车用到的事件（雷达 → F407）：

| 编号 | 名称 | 载荷 |
| --- | --- | --- |
| 0x81 | `EVT_HELLO` | 13 字节：固件主版本、次版本、协议版本、本次上电的工作区域（0 表示还没选）、x i16、y i16、朝向 u16（度 × 64）、是否在采集、单圈点容量 u16 |
| 0x82 | `EVT_ACK` | 2 字节：被应答的命令编号、结果（0 成功） |
| 0x83 | `EVT_STATUS` | 5 字节：状态、模式、是否在采集（0/1）、已取得的圈数、溢出（0/1）。状态 = 4 表示 14 圈扫描已锁定 |
| 0x8A | `EVT_ERROR` | 3 字节：错误码、附加信息 u16。错误码 10 表示没有选定工作区域 |
| 0x8D | `EVT_OBSTACLE_GRID` | 5 + n 字节：扫描序号 u32、n、n 个方格编号（0–24）。n = 0 是有效结果 |
| 0x8E | `EVT_PERSISTED_STATE` | 33 + n 字节：存储版本 u16 @0、记录序号 u32 @2、最近改位姿的区域 @6、方格结果是否有效 @9、n @10、区域 1 位姿 @11（x i16、y i16、朝向 u16）、区域 2 位姿 @18、n 个方格编号 @33。第 7、8、17、24–32 字节客户端不读 |

其余编号（`CMD_START` 0x03、`CMD_STOP` 0x04、`CMD_SET_POSE` 0x06、`CMD_SCAN_LOCKED` 0x07、`CMD_CALIBRATE` 0x09、`CMD_CLEAR` 0x0A、`CMD_RESET_CALIBRATION` 0x0B、`CMD_SAVE_POSE` 0x11、`CMD_PLAN_PATH` 0x14、`CMD_SET_NODE_ID` 0x17、`CMD_SET_POINT_CLOUD_OUTPUT` 0x19；`EVT_SCAN_BEGIN` 0x84、`EVT_SCAN_POINTS` 0x85、`EVT_SCAN_END` 0x86、`EVT_RESULT` 0x87、`EVT_CALIBRATION` 0x88、`EVT_STATS` 0x89、`EVT_PATH_RESULT` 0x8F）本车不发、收到就忽略。它们的名字和数值在 `host/ref/radar_v6.py` 里齐全，供抓包解码用。

位姿在雷达自己的场地坐标系里。原始客户端允许的范围是区域 1：x −200…500、y 1900…2600；区域 2：x −200…500、y −200…500。导航坐标系里区域 1 在 y ≈ 150、区域 2 在 y ≈ 2250，所以两个坐标系的 y 轴相反。障碍方格编号到路径边的映射在 `firmware/core/nav/path_plan.c` 的 `grid_to_edges`，和原始 `path_plan.c` 的同名函数逐格相同。

黄金向量在 `docs/contracts/radar-v6-vectors.json`，由 `python -B -m host.tools.gen_radar_vectors` 生成；测试要求原始客户端的编码器、Python 参照和核心三者都逐字节复现。

## 3 客户端状态机

接口见 `Radar.h`。`Radar_Prepare` 每个控制周期调用一次：先做超时判断，再给出此刻要发的一帧（最多一帧）。端口收下后调用 `Radar_Sent`；没收下就不调用，下个周期 `Radar_Prepare` 给出同一帧（序号不变）。序号从 1 开始，每发出一帧加一，回绕时跳过 0。时间比较全部用无符号减法，32 位毫秒计数回绕不影响结果。

**状态**（数值是遥测 S 帧的一部分，不改）：`DISABLED` 0、`HELLO` 1、`SELECT` 2、`READ` 3、`SCAN` 4、`READY` 5、`FAULT` 6。

**通用规则**

- 来自本节点的合法帧刷新 `last_rx_ms`，不论类型。
- 已连接（`SELECT`、`READ`、`SCAN`、`READY`）期间：每 500 ms 发一帧 `CMD_HEARTBEAT`，每 2000 ms 发一帧 `CMD_HELLO` 作探测，从连接时刻起算。5000 ms 没有收到本节点的合法帧，按链路丢失处理。
- 同一周期多帧到期时的先后：事务命令、探测、心跳。其余的留到下个周期。
- 事务（`SELECT`、`READ`、`SCAN` 各发一条命令，只发一次）：命令被端口收下后 1500 ms 内要收到 `EVT_ACK`（编号相同、结果 0）；收到后 8000 ms 内要收到该事务的最终事件。端口还没收下命令时不计时。命令发出之前到达的 ACK 和最终事件不算。
- 失败：记录原因（`error_kind`、`error_code`、`error_detail`、`error_state`），`failures` 加一，进入 `FAULT`。`FAULT` 不发帧，500 ms 后回到 `HELLO` 重新握手。已有的方格结果和 `scans` 保留。没有终止状态：雷达一直不应答时停在 `HELLO`，每 200 ms 发一帧 `CMD_HELLO`。

**`HELLO`**：从没发过，或距上一帧 `CMD_HELLO` 满 200 ms，就发一帧 `CMD_HELLO`。收到合法的 `EVT_HELLO`（13 字节、协议版本 6、区域 ≤ 2）即连接，不要求它是对本机某一帧的应答；内容存进 `hello`（之后每个合法的 `EVT_HELLO` 都更新它）。区域等于配置的区域 → `READ`，否则 → `SELECT`。13 字节但协议版本不是 6：记 `RADAR_ERR_PROTOCOL`（`error_code` 是那个版本号，`error_detail` = 0），留在 `HELLO`，不算失败。

**`SELECT`**：发 `CMD_SELECT_ZONE`。最终事件是区域等于配置区域的 `EVT_HELLO`。ACK 和它先后不限，都到了 → `READ`。

**`READ`**：发 `CMD_GET_PERSISTED_STATE`。最终事件是合法的 `EVT_PERSISTED_STATE`（长度 = 33 + n、n ≤ 25、方格编号 ≤ 24），内容存进 `persisted`。都到了 → `SCAN`。

**`SCAN`**：发 `CMD_SINGLE_MEASURE`。最终事件有两个，先后不限：合法的 `EVT_OBSTACLE_GRID`（长度 = 5 + n、n ≤ 25、方格编号 ≤ 24），和状态 = 4 的合法 `EVT_STATUS`（长度 5、第 3 和第 5 字节 ≤ 1）。ACK 和两者都到了：

- 该 `EVT_STATUS` 的溢出位是 0，或者已经连续重扫过 2 次：接受结果。写入 `grids`、`grid_count`、`scan_sequence`、`scan_ms`，`scans` 加一，`scan_overflow` 记下溢出位，→ `READY`。
- 否则记 `RADAR_ERR_OVERFLOW`（`error_code` = 0，`error_detail` = 命令编号），不算失败，立即重发 `CMD_SINGLE_MEASURE`。接受一次结果或失败一次之后，重扫次数清零。

**`READY`**：只做心跳和探测。`Radar_Rescan` 把状态改回 `SCAN` 再扫一次；成功后 `scans` 再加一。

**各状态下的异常**

| 事件 | 处理 |
| --- | --- |
| 当前事务命令的 `EVT_ACK` 结果不是 0 | 失败，`RADAR_ERR_DEVICE`，`error_code` = 结果，`error_detail` = 命令编号 |
| 事务命令发出后收到 3 字节的 `EVT_ERROR` | 失败，`RADAR_ERR_DEVICE`，`error_code` = 错误码，`error_detail` = 附加信息 |
| `READY` 下收到错误码 10 的 `EVT_ERROR` | 失败，`RADAR_ERR_ZONE`，`error_code` = 10，`error_detail` = 附加信息 |
| `READY` 下收到其他 `EVT_ERROR` | 只记录（`RADAR_ERR_DEVICE`、错误码、附加信息），不算失败 |
| `HELLO`、`FAULT` 下，或事务命令发出之前收到的 `EVT_ERROR` | 忽略 |
| ACK 或最终事件超时 | 失败，`RADAR_ERR_TIMEOUT`，`error_code` = 0，`error_detail` = 命令编号 |
| 事务命令发出后，`READ` 下 `EVT_PERSISTED_STATE` 不合法，`SCAN` 下 `EVT_OBSTACLE_GRID` 不合法 | 失败，`RADAR_ERR_BAD_EVENT`，`error_code` = 事件编号，`error_detail` = 0 |
| 不合法的 `EVT_STATUS`、`EVT_ACK`、`EVT_HELLO` | 忽略 |
| `READ`、`SCAN`、`READY` 下合法 `EVT_HELLO` 的区域不是配置区域 | 失败，`RADAR_ERR_ZONE`，`error_code` = 设备报告的区域，`error_detail` = 0（设备重启或被改了区域） |
| 5000 ms 没有本节点的合法帧 | 失败，`RADAR_ERR_LINK_LOST`，`error_code` 和 `error_detail` 为 0，`link_drops` 加一 |

**停用**：`Radar_Park` 之后不再发任何帧，收到的字节丢弃（计数器也不变），状态和结果保持不变，`Radar_Rescan` 返回假。

### 与原始客户端的差别

| 项 | 原始客户端（`radar_v6.c` 加 `radar_startup.c`） | 本实现 | 理由 |
| --- | --- | --- | --- |
| 选区被拒或超时 | 500 ms 后只重发选区 | 500 ms 后从 `HELLO` 重新握手 | 一条重试路径 |
| 读保存状态超时 | 停在读状态，直到 20 s 总超时 | 重新握手 | 原实现丢一帧就整轮失败 |
| 扫描被拒、设备报错、方格事件不合法或超时 | 启动流程立即报错，不重试 | 重新握手并重扫 | 出发前有时间重试，失败的代价是无法出发 |
| 扫描结束时带溢出位 | 照常使用结果 | 最多重扫 2 次，仍溢出才使用，并在 `scan_overflow` 里标记 | 原头文件说明溢出的结果不完整 |
| 20 s 总超时 | 有，超时后启动流程报错 | 没有 | 上电早于雷达就绪时能自行恢复 |
| 路线规划完成后 | 不再轮询雷达 | `Radar_Park`，同样不再收发 | 一致 |

名义流程（握手、选区、读状态、方格扫描）两者发出的命令和载荷相同。

## 4 整车里的使用

在 `firmware/core/app/car.c`。

- **出发前**：起点开关给出区域后 `Radar_Begin`。每得到一个新的扫描结果（`scans` 变化）就用它规划一次路线。规划失败时每 3000 ms `Radar_Rescan` 一次。自检的 `ROUTE` 项要求雷达在 `READY` 且路线已规划。
- **按下启动键**：再扫一次（`launch.radar_rescan` = 1 时）。与机构展开、等第一次视觉修正同时进行；三者都结束才出发。新结果到达后用它重新规划：成功就换成新路线，失败就保留原路线。`launch.radar_scan_timeout_ms` 内没有新结果，也保留原路线出发。这次重规划不重置定位器。
- **出发之后**：`Radar_Park`。雷达链路不再是运动授权的条件。
- 遥测 S 帧末尾的 `radar_scans` 是已接受的扫描次数，`route_scan` 是当前路线所用扫描的序号（`scans` 的取值）。出发后两者相等且 ≥ 2，说明路线来自按键后的扫描；`route_scan` 较小说明用的是出发前的结果。

按键时重扫的原因：上电扫描早于场地布置完成。调试阶段车可能不在启停区里，场地边有人，障碍和物料在调试结束前 30 秒才摆放（规则 S-02）；按下启动键是唯一确定“车在启停区、场地已定、人已离开”的时刻。代价是出发要等扫描结束，扫描时长见第 5 节。

## 5 对设备行为的假设（H8 要核对）

设备模型按下面的假设写。每一条在拿到抓包后改成事实或修订。

| 编号 | 假设 | 如果不成立 |
| --- | --- | --- |
| D-01 | `CMD_HELLO` 总是得到 `EVT_HELLO` | 握手不成立，协议要重读 |
| D-02 | 设备对 `CMD_HEARTBEAT` 是否应答未知。模型默认不应答 | 无影响：链路存活靠每 2 s 的探测 |
| D-03 | 空闲时设备是否主动发 `EVT_STATUS` 未知。模型默认不发 | 无影响 |
| D-04 | `CMD_SELECT_ZONE` 得到 ACK 和区域已更新的 `EVT_HELLO` | 选区超时后反复重试，出发前自检停在 `ROUTE` |
| D-05 | 上电后工作区域是 0，要先选区 | 区域已经正确时客户端直接读状态，不发选区 |
| D-06 | `CMD_SINGLE_MEASURE` 得到 ACK，扫描结束时发 `EVT_OBSTACLE_GRID` 和状态 4 的 `EVT_STATUS`，先后未知 | 客户端两种先后都接受 |
| D-07 | 一次扫描的时长未知。14 圈按常见转速估计 1.4–2.6 s，电机若要先起转会更长。模型默认 0 | 决定按键到出发的等待，以及 `launch.radar_scan_timeout_ms` 的取值 |
| D-08 | 扫描过程中其他状态码的含义未知。模型用 2 | 客户端只认状态 4 |
| D-09 | 没选区就扫描时设备回错误码 10 | 客户端按设备报错处理，重新握手 |
| D-10 | 溢出位平时是 0 | 每次扫描都溢出时，每次要多扫 2 遍 |
| D-11 | 雷达保存的两个区域位姿与本车在启停区的摆放一致 | 方格结果是错的。见 `docs/hardware/radar/README.md` |
