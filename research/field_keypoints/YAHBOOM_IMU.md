# 亚博智能十轴 AHRS 接入 STM32F407

供应商资料里的裸板版有 TTL UART 和 I²C，金属盒成品版由 USB 通信。按实物接口确认版本。此项目的参考驱动读 TTL 串口，K230 与雷达仍使用原 F407 USART3 和 USART6。给 IMU 选择一个经电控核实的空闲硬件 UART，并使用共地和符合电平要求的线路。PC 台架可从 Type-C 采集串口日志，USB 与 TTL 模式依厂商连接说明操作。 [厂商模块与引脚说明](https://www.yahboom.net/study/IMU/5989)

## 台架设置

1. 用厂商上位机确认 IMU 默认是否为 9600 bps、10 Hz，记录固件版本和安装方向。联调参考配置是 **115200、8N1、100 Hz，输出加速度、角速度、欧拉角三类帧**。3 × 11 字节 × 100 Hz 约为 33 kbps，按每字节十位计算。默认 10 Hz 无法满足 R36 的 45 ms IMU 有效窗口。
2. 确认加速度三轴 +1 g 符号、正转方向并测静态零偏。R36 的横纵向惯性更新使用横向和纵向加速度，航向传播使用校准后的陀螺 Z 轴，厂商 roll/pitch 用于重力投影。电机与钢构会影响磁航向，先用六轴模式验证相对航向和视觉校正。气压不参与平面位姿。
3. 从空闲 UART 收字节。在当前导航任务线程内清理硬件 FIFO 或 DMA 环形缓冲，调用 `YahboomImu_Feed`。串口错误、溢出或长间隔后按板级机制复位接收状态。每字节带与 `HAL_GetTick()` 同域的接收时刻。时间戳以收到加速度帧末尾时计，板上还需测数据内部时延及串口排队。
4. 将 `YahboomImu_Take` 接到 `TransportBoardBindings.read_imu`。板级停车信号与 IMU 静止一致时，驱动才给零速标志。驱动消费 0x51、0x52、0x53，检查 8 位和校验、组内顺序和完成时限。加速度使用 ±16g 标尺，陀螺使用 ±2000°/s 标尺。实测后填写 `ImuCalibration` 旋转矩阵和偏置。 [通信协议](https://www.yahboom.net/study/IMU/6001) · [厂商 STM32 UART 例程说明](https://www.yahboom.net/study/IMU/7192)

车上先采集静止、缓慢转动、直行启停和断线日志，检查采样频率、丢包、坐标符号、静止稳态和地面振动。当前通过 7 项主机夹具，包括倾斜去重力、带符号角速度、坏校验、不完整组、延迟、过期和 tick 回绕。板级 UART 绑定与真机校准待完成。

在交付根目录的 Linux/WSL 中执行接收器测试。

```sh
gcc -std=c11 -Wall -Wextra -Werror -Ifirmware/stm32/Transport_car/Application/inc \
  research/field_keypoints/yahboom_imu.c research/field_keypoints/test_yahboom.c \
  firmware/stm32/Transport_car/Application/src/IMU.c -lm -o /tmp/r37-imu-test
/tmp/r37-imu-test
```
