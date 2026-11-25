# K230 + STM32F407ZGT6 搬运车 R2

本版从用户提供的 `Transport_car.zip` 和 `rador.zip` 接续开发。交付包包含两端源码、STM32CubeMX 和 Keil 工程、GNU Release 固件、主机回放和校验清单。模型回放覆盖雷达启动、八段路线、两批三色搬运、双层堆叠和回库。

| 内容 | 工程位置 |
| --- | --- |
| K230 CanMV 启动入口 | `K230/k230_transport_mvp/run_f407_bridge.py` |
| F407 任务调度和抓放 | `Application/src/TransportMission.c`、`Gripper.c` |
| 雷达协议、A* 和路线生成 | `Application/src/Radar.c`、`path_plan.c`、`Navigation.c` |
| F407 硬件反馈与下发接口 | `Application/inc/TransportBoard.h` |
| CubeMX、Keil、GNU | `Transport_car.ioc`、`MDK-ARM/Transport_car.uvprojx`、`CMakeLists.txt` |
| 回放、编译和文件证据 | `tests/`、`VALIDATION.json`、包内 `SHA256.json` |
| 发布固件 | 包内 `Binaries/Transport_car.hex`、`.bin`、`.elf` |

## R36 视觉惯导扩展

R36 在 R2 基础上增加固定相机地标定位、F407 IMU 融合与失效停车。参见 [视觉惯导接入和试验说明](VISION_IMU_R36.md) 及 [L 帧协议](COMMUNICATION_PROTOCOL.md#r36-车体定位帧-l)。R2 参数与联调记录如下。

## 两端串口

报文、校验、联调示例与板级反馈见 [R2 通信协议](COMMUNICATION_PROTOCOL.md)。

F407 使用 USART3，PB10 为 TX，PB11 为 RX，115200 8N1。K230 的 `UART_ID`、`TX_PIN`、`RX_PIN` 按实际载板配置。交叉连接 TX 和 RX 并连接共地。将整个模块复制到 `/sdcard/transport_mvp_f407`，在 CanMV 运行 `run_f407_bridge.py`。`VISION_SETTINGS` 可配置与安装相机匹配的 `COLOR_CONFIG`、`RING_CONFIG` 和 `TOP_CONFIG`。PROCESS 取料读 COLOR，首层放置读 RING，BUFFER 第二层放置读 TOP。UART 参数由单独的引脚配置控制。

F407 用对应序号的 PONG 和 MODE ACK 确认链路及观察模式。视觉帧包含工位、目标、相机和帧号。放行抓放需要稳定帧与同一相机、同一帧号的坐标投影。视觉输出为像素。绑定层根据实测相机和工具参数转换到机械坐标，并声明是否在实际工作区。K230 负责观察，F407 负责路线、动作互锁和货位账本。

## 雷达启动与路线

原包 `path_plan.c` 的地图包含 9 节点、12 条边和 8 个任务段。地图原点在场地右上方，向左为 +X，向下为 +Y，距离单位 mm，航向依原图定义。障碍格按原映射封锁道路，A* 按到达朝向搜索并计入对接转角。路线输出离站点、各边终点、对接航向和停车点。任一任务段无路时，导航会保留该段编号并拒绝启动整轮任务。

适配保留了原 `radar_v6.c` 和 `radar_startup.c` 可验证的启动链。帧用 COBS、零分隔符和 CRC-16/CCITT-FALSE。选区后读取保存状态，再发单次扫描。扫描事务收到成功 ACK、障碍格及锁定状态后才生成路线。源码包缺少 `radar_v6.h`、`radar_startup.h`、`path_plan.h`，实际协议版本字节、命令及事件编号、发车与转向配置有待与对端确认。回放用单独的合成编号和场地参数。

F407 雷达候选口为 USART6，PC6 为 TX，PC7 为 RX，工程现配 115200 8N1，接收用中断与有界缓冲。原雷达源注释写的是 UART5，现场需要核实雷达端速率与接线。HELLO 和保存状态里的位姿是雷达区域标定值。底盘执行使用独立的车体定位和航向反馈。区域编号和导航场地坐标的对应由板级绑定显式配置。

## 抓放流程

任务码中的两批颜色和工位顺序各自保留。车辆每批在原料区将三件物料放入载具，精加工区卸下后重新装入载具，再在暂存区逐件放置。暂存位由第一批任务的颜色与槽位映射决定，第二批按同色叠放。回库前完成全部抓放并清空载具。

夹爪依次升到安全高度、调整云台与导轨、下降、闭合和试提。试提高度来自原模型的 10 mm。确认接触、到位且仍持料后才进入后续搬运。卸料后要求张开到位、无持料信号以及当前转移编号的放置回执。处理超时、限位触发、定位过期或载荷丢失时，撤回运动请求并保留可能持料的状态。控制循环将转移编号、执行命令编号和反馈编号分别核对。

模型使用光轴 100–400 mm、导轨 −25～35 mm、张口 60 mm、TCP 低于镜头 80 mm 等数据。试提、载具舱位几何和两层高度来自现有模型。主机使用合成像素和运动反馈，验证 F407 的任务流程和实际串口编解码。光学参数与试提结果需要在真实设备上分别测量。

## 构建与复现

在有 CMake、Ninja 和 Arm GNU Toolchain 的主机，从工程目录执行构建。

```sh
cmake --preset Release
cmake --build --preset Release
```

在有 Python 3 和 GCC 的主机执行回放。

```sh
python3 -B tests/verify_board_pair.py
python3 -B tests/verify_model_mission.py
python3 -B tests/verify_motor_uart.py
```

## 实机绑定状态

发布固件默认留在观测和诊断模式。`TransportBoard_GetBindings()` 的默认实现返回空。板级实现填入核实后的雷达及路线参数后可接收扫描和生成路线。底盘和夹爪执行进一步需要现场装置提供 `sample` 与 `apply`，包括里程计或融合定位、停车信号、导轨和夹爪驱动、限位及电流或接触反馈。使用 `TransportBoard_GetStatus()` 查看雷达状态、规划结果、任务段和故障信息。

USART1/2 仍保留旧驱动与 DMA 测试。发布构建关闭旧的周期下发任务，避免与后续板级控制争用串口。仅在原驱动台架构建时可启用 CMake 选项 `TRANSPORT_LEGACY_MOTOR_OUTPUT`，或在 Keil 工程中定义为 1。R2 尚无上板和实车验证记录。
