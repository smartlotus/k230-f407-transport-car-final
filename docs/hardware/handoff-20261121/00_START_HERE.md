# K230 / STM32F407 搬运车交接包

整理日期：2026-11-21。接收人可在 Devin 的原聊天和原工作区接续，解压后从本页开始。可直接粘贴 [随包消息](01_MESSAGE_TO_DEVIN.md)。

| 要找的资料 | 解压后入口 |
| --- | --- |
| 车体三维、尺寸图和实车照片 | [尺寸说明](02_VEHICLE_GEOMETRY.md)、[`03_vehicle/vehicle.blend`](03_vehicle/vehicle.blend)、`03_vehicle/drawings/`、`03_vehicle/car_photos/`（14 张） |
| 电气、机构和补测项目 | [硬件事实表](04_HARDWARE_FACTS.md)，另附历史电控源码、IMU 说明、现场抓包回填要求 |
| 两套冻结模型及雷达输入 | [输入说明](05_INPUTS_AND_BASELINE.md)，含 TopFace 板端目录、R37 浮点 ONNX 和 KModel、`rador.zip` 与 R40 侧雷达文件 |
| 官方任务和灰道地图 | `06_field/`，包括项目留存的官方任务书、场地 Blender 文件与语义图 |
| 旧电控源码、R40 / R41、Windows 工具链 | [输入和基线](05_INPUTS_AND_BASELINE.md)，`07_legacy_reference/` 为历史工程素材 |
| 来源及完整性 | `MANIFEST.json` 逐件列出路径、大小、来源和 SHA-256。外层 ZIP 有独立 `.sha256` 文件 |

## 给接手 AI 的版本说明

Devin 上次汇报的新仓库为 `~/Desktop/other/k230-f407-transport-car`，本地 `main` 为 `a7eb178`，当时未配置远端。本次在 Windows 的 K230 仓库和项目资料中未找到该提交及其 `docs/plan/`、`docs/runbooks/`、`evidence/m0/` 和 `evidence/m1/`。请保留你原工作区的新仓库，沿用其中六份计划和协议 v2；随包的 R40 资料、R41 显示代码以及原始电控工程供查源和移植参考。

当前车按一颗臂上向下相机分时使用：行驶看地面，停车后采工位画面。Devin 的新方案由 K230 通过 K 帧发地标像素，F407 做地图关联和位姿修正。历史 R40 的 P/L 双向定位、独立任务相机口径和 R2 的虚拟前视二维码相机留作历史背景。以原计划和 v2 契约控制接续实现。

优先按计划执行主机部分 `M1-1 → M1-5 → M1-6 → M1-7`。板级接线、正式车辆尺寸、相机各姿态标定及 RB-2 双板实线证据要在现场回填。`UNKNOWN` 项保持待测状态，初始仿真参数可按所在地计划的仿真配置使用。
