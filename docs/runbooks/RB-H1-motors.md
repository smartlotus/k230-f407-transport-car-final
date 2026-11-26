# RB-H1 轮电机台架核对（任务 M1-2 的实车部分）

需要：一个人、电脑、一个 3.3 V 的 USB 转串口。车架空，四个轮子离地。不需要烧录固件。

目的是核实 [轮电机总线契约](../contracts/zdt-bus.md) 第 5 节的九条假设。`scan`、`info`、`watch` 不会让电机转；`jog` 和 `drive` 会让轮子转，必须带 `--i-am-present`，并且轮子必须离地。

## 步骤

1. **接线**。把轮电机那一路串口从 F407 上断开（旧工程是 USART1，PA9 发、PA10 收），接到 USB 转串口：转接器 TX → 电机总线 RX，转接器 RX → 电机总线 TX，共地。电机驱动器照常供电。先量总线电平是不是 3.3 V；是 RS-485 的话换成 485 转接器。
2. **扫描**。

   ```sh
   python -B -m host.tools.zdt_probe --port <串口> --out h1-scan.txt scan --addresses 1-8
   ```

   判据：地址 1–4 都有应答。记下每个地址的固件版本、当前位置、状态标志和参数应答。没有应答时先查接线和波特率；应答的格式和契约不同也没关系，工具会原样打印，把输出交回即可。
3. **每圈计数**。运行下面的命令，在 20 秒内用手把左前轮向前转整一圈，然后逐个轮子重复：

   ```sh
   python -B -m host.tools.zdt_probe --port <串口> watch --addresses 1-4 --seconds 20
   ```

   记下：哪个地址的读数变了（地址和车轮位置的对应）、变了多少（每圈计数）、向前转时读数变大还是变小。
4. **逐轮点动**。确认轮子离地、周围没有线缆会被卷入：

   ```sh
   python -B -m host.tools.zdt_probe --port <串口> jog --address 1 --rpm 30 --seconds 1 --i-am-present
   ```

   地址 1–4 各做一次。记下每个地址转的是哪个轮、指令为正时轮子向前还是向后。按 Ctrl-C 会立即发停止帧。
5. **用车上的驱动跑一次**。电脑上运行固件里的同一份总线驱动，四轮同时低速转 2 秒后停：

   ```sh
   python -B -m host.tools.zdt_probe --port <串口> --out h1-drive.txt drive --rpm 30 --seconds 2 --i-am-present
   ```

   `--signs` 用第 4 步得到的方向（默认 1,-1,1,-1 是旧固件的值）。判据：超限数为 0，回读周期约 10 ms，四个轮测到的转速都在 30 附近，方向都是车向前。如果扫描显示写命令有应答，加 `--ack 1` 再跑一次。
6. **云台和升降电机**（旧工程在 USART2，地址 5、6）。同样的接法，只做 `scan --addresses 5-6` 和 `watch`，不要点动：机构有行程限位，点动留到 RB-8。

## 交回

- `h1-scan.txt`、`h1-drive.txt` 和每条命令的屏幕输出。
- 下面这张表：

| 项 | 值 |
| --- | --- |
| 总线电平和接口（TTL 或 RS-485）、接在 F407 的哪一路串口 | |
| 固件版本（每个地址） | |
| 地址 1、2、3、4 分别是哪个轮 | |
| 指令为正时各轮的转向（向前或向后） | |
| 每圈计数 | |
| 细分数（每圈脉冲），来自参数应答或驱动器菜单 | |
| 写命令有没有应答 | |
| `drive` 的超限数、超时数、回读周期 | |
| 云台、升降电机的地址、当前位置读数 | |

agent 据此把 `config/board.json` 的 `wheel_*` 各项和 `config/vehicle.json` 的 `wheels.pulses_per_rev`、`wheels.order`、`wheels.sign` 改成实测值，修订契约第 5 节，写 `evidence/m1/h1.json`。`board.wheel_output` 改成 1 之后固件才会向轮电机发指令，这一步在 RB-3 架空复核时做。
