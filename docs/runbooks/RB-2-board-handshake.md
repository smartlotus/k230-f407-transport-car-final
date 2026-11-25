# RB-2 双板实线握手和 K230 持久化（任务 M0-4）

需要：一个人、ST-Link、两个 USB 转串口（3.3 V）、电脑。电机不上电。

本步先用 v1 固件验证线路、引脚和电平，因为它不依赖任何新代码。v2 的同一检查在 M1-1 的固件能上板后重做一次，判据见第 6 步。

## 步骤

1. **烧录**。F407 烧 v1 诊断固件。优先用 R40 离线包里的 `Binaries/Transport_car.hex`，烧前核对 SHA-256 是 `00b0c471c1477e68b48d78fc58670b68e6825c98e564042c4675e0fc80783579`。没有离线包时，在装了 Arm GNU 工具链的机器上用旧仓库固定提交的 `firmware/stm32/Transport_car` 重编，并记下实际哈希。
2. **K230**。运行旧仓库的 `run_f407_bridge.py`，填 RB-1 得到的 `UART_ID`、`TX_PIN`、`RX_PIN`，`LOCALIZATION` 保持 `None`。
3. **接线**。先量 K230 串口引脚电平并记录。PB10 接 K230 RX，PB11 接 K230 TX，共地。两条线各并一路 USB 转串口的 RX 做旁听，115200 8N1。
4. **抓包**。两路各录一个文件，然后解码：

   ```sh
   python -B -m host.tools.wire_decode --protocol v1 --f407 f407_tx.bin --k230 k230_tx.bin
   ```

5. **v1 判据**。解码输出末尾的检查项全部是 PASS，即：
   - F407 的 PING 得到 `PONG`；
   - F407 的 `MODE,QR` 得到 `ACK`，且同一个 MODE 没有重发；
   - 对着前视相机出示任务二维码后，K230 发出带 15 个字符任务码的 `V,…,OK,QR,…`；
   - 坏帧数为 0。
6. **v2 判据**（M1-1 之后）。用 `--protocol v2` 解码，另外要求 HELLO 得到 `ACK,HELLO_OK`，并且 F407 发出了 M 帧。
7. **断线恢复**。拔掉 K230 的 TX 线 3 秒再接回。v1：F407 在 500 ms 应答超时后只发 PING，接回后重新 PING 和 MODE。v2：F407 回到 HELLO。
8. **K230 持久化**。依次在 `/sdcard`、`/data` 下新建目录、写一个文件、断电重启后读回，记下每一步的结果，确定应用安装目录。把应用入口配置成上电自启，断电重启三次，每次都确认服务自动运行。

## 交回

- 两路抓包文件和 `wire_decode` 的输出。
- 第 3 步量到的电平、实际使用的引脚。
- 第 8 步每个目录的写入和重启保留结果、最终安装目录、自启方式。

agent 据此写 `evidence/m0/m0-4.json`，并把引脚和安装目录写进 `config/board.json` 和 `docs/hardware/FACTS.md`。
