# 雷达 v6 接续

2026-11-25 从用户提供的 `radorhead` 导入 `radar_v6.h`、`radar_startup.h` 和 `path_plan.h`。三个头文件原样放在 [`original/`](original) 中，与 [`rador.zip`](rador.zip) 解出的同名 C 模块配对。文件来源和 SHA-256 见 [导入清单](../../../IMPORT_MANIFEST.json)。

## M3-1 主机开发

- `radar_v6.h` 定义协议版本 6、默认节点 1、广播节点 0、最大载荷 224 字节及命令和事件枚举。以头文件中的枚举和 `radar_v6.c` 的 COBS、CRC-16、帧布局为准，更新可移植核心及测试向量。
- `radar_startup.c` 给出客户端初始化和扫描顺序，`path_plan.h` 给出原规划器的结构与约束。当前整车配置和路线以 `config/` 为准。
- 三个原始 C 模块已通过 Cortex-M4 ARM GCC 语法检查。检查时临时声明了 `huart5`，因为当前 Cube 工程的 `usart.h` 只声明了 UART1、UART2、UART3 和 UART6。

## H8 实车验证

核对实车雷达型号和安装固件版本、接口电平、TX/RX 引脚、波特率及 DMA。原工程默认 UART5，归档里的 R40 记录给出的候选是 USART6。根据实际接线确定板端映射。

记录带方向与时间戳的原始串口字节。从上电握手开始，包含分区选择、扫描命令、ACK、障碍格和状态事件。保留采集配置和实际障碍布置，确认放置 0、1、2 个障碍时的报告和路线。采集结果放在 `wire_captures/<采集批次>/`，并登记 SHA-256。
