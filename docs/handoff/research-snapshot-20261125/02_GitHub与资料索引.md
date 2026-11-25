# K230 搬运车 GitHub、数据与证据索引

数据截止 2026-11-25T11:14:03+08:00。跳转仓库时先看用途和权限。提交链接固定版本，分支地址用于查看继续推进的状态。

## 项目仓库

| 仓库 | 访问 | 用途 | 默认分支固定入口 |
| --- | --- | --- | --- |
| [smartlotus/k230-f407-transport-car](https://github.com/smartlotus/k230-f407-transport-car) | 私有 | 正式整车 v2，F407 控制核心、CanMV、协议、联合验收与板级端口 | [`main@0582384`](https://github.com/smartlotus/k230-f407-transport-car/tree/0582384403d3b6e0fb02a15037b72103c4e0cb09) |
| [smartlotus/k230-continuous-sim](https://github.com/smartlotus/k230-continuous-sim) | 私有 | 连续仿真、R34–R41、原始输入、模型和历史分卷归档 | [`main@af28b77`](https://github.com/smartlotus/k230-continuous-sim/tree/af28b77e4a9d6125fc5c6b392979e13ef920238e) |
| [smartlotus/k230-vision-optimized](https://github.com/smartlotus/k230-vision-optimized) | 公开 | TopFace、RoadNet、CameraXY、R2 车模、早期板端与科研证据 | [`main@8bbec74`](https://github.com/smartlotus/k230-vision-optimized/tree/8bbec746f399905bb75041c3bea1c85c7a641705) |
| [smartlotus/k230worker-6ebd4c18](https://github.com/smartlotus/k230worker-6ebd4c18) | 私有 | 原始搬运 MVP、工作台、相机和通信的上游工作树 | [`ops/vscode-run@3d33b5a`](https://github.com/smartlotus/k230worker-6ebd4c18/tree/3d33b5a54b2230c4f8e19f294d758e95f09c21da) |
| [smartlotus/k230worker-20261103](https://github.com/smartlotus/k230worker-20261103) | 私有 | 11 月 3 日搬运 MVP、工作台、诊断及 OPS 历史快照 | [`main@057e195`](https://github.com/smartlotus/k230worker-20261103/tree/057e19579858e2fb803b4b82ab4a8eea594e02b3) |
| [smartlotus/k230-vision-next](https://github.com/smartlotus/k230-vision-next) | 私有 | 统一视觉历史快照，TopFace KPU、混合摄像头、时序定位与 STM32 协议 | [`main@6566467`](https://github.com/smartlotus/k230-vision-next/tree/656646760fe82ed55ef415c5c2d9e3cf62456d01) |

定位错仓时可用导入清单核对。旧的 `k230web` 是另一次电赛的水果识别项目日志，station、语音和聊天项目也各有独立用途。

## 分支入口

| 专题 | 分支 | 固定提交 |
| --- | --- | --- |
| k230-f407-transport-car | [ops/m5-round-acceptance](https://github.com/smartlotus/k230-f407-transport-car/tree/ops/m5-round-acceptance) | [d13a970](https://github.com/smartlotus/k230-f407-transport-car/commit/d13a9705fefa179631e6ce1d82cf5078d08f5f11) |
| k230-f407-transport-car | [ops/project-sync-20261124](https://github.com/smartlotus/k230-f407-transport-car/tree/ops/project-sync-20261124) | [d25ae53](https://github.com/smartlotus/k230-f407-transport-car/commit/d25ae53a1d2b0063982cb5bb1694f3f610d9012d) |
| k230-f407-transport-car | [ops/m5-blender-round](https://github.com/smartlotus/k230-f407-transport-car/tree/ops/m5-blender-round) | [02a0a0e](https://github.com/smartlotus/k230-f407-transport-car/commit/02a0a0e137bb3bda92c456449ecf2c901da59a35) |
| k230-f407-transport-car | [ops/m5-raw-batch](https://github.com/smartlotus/k230-f407-transport-car/tree/ops/m5-raw-batch) | [55b152f](https://github.com/smartlotus/k230-f407-transport-car/commit/55b152f855981451274b1da8f7d9d1f920adbe81) |
| k230-f407-transport-car | [ops/m5-buffer-stack](https://github.com/smartlotus/k230-f407-transport-car/tree/ops/m5-buffer-stack) | [90b4cff](https://github.com/smartlotus/k230-f407-transport-car/commit/90b4cff4d59f3d055a75d0f5a2c148ac452afb65) |
| k230-f407-transport-car | [ops/m5-close-view-reaim](https://github.com/smartlotus/k230-f407-transport-car/tree/ops/m5-close-view-reaim) | [c202d15](https://github.com/smartlotus/k230-f407-transport-car/commit/c202d15709bbf20bf981556ac59be5927fa05843) |
| k230-continuous-sim | [ops/vision-r3-1119](https://github.com/smartlotus/k230-continuous-sim/tree/ops/vision-r3-1119) | [8cf978d](https://github.com/smartlotus/k230-continuous-sim/commit/8cf978d7c82f1431ed2fdb9e9ef0fc9f042b070c) |
| k230-continuous-sim | [ops/r37-field-keypoints](https://github.com/smartlotus/k230-continuous-sim/tree/ops/r37-field-keypoints) | [160f8b3](https://github.com/smartlotus/k230-continuous-sim/commit/160f8b37f50d1593e70d67445879862b3180b98d) |
| k230-continuous-sim | [ops/r38-full-fusion](https://github.com/smartlotus/k230-continuous-sim/tree/ops/r38-full-fusion) | [5a64aa0](https://github.com/smartlotus/k230-continuous-sim/commit/5a64aa0a6d9c878270a47f386e58c159ddd7bd38) |
| k230-continuous-sim | [ops/r40-board-integration](https://github.com/smartlotus/k230-continuous-sim/tree/ops/r40-board-integration) | [59cb5a9](https://github.com/smartlotus/k230-continuous-sim/commit/59cb5a966179660b4243c0b34df8e80e7af15f31) |
| k230-continuous-sim | [ops/r41-mission-display](https://github.com/smartlotus/k230-continuous-sim/tree/ops/r41-mission-display) | [ce25367](https://github.com/smartlotus/k230-continuous-sim/commit/ce25367286b2257558478101b850ae077456744f) |
| k230-vision-optimized | [ops/topface-production-fps-20261116](https://github.com/smartlotus/k230-vision-optimized/tree/ops/topface-production-fps-20261116) | [b38864c](https://github.com/smartlotus/k230-vision-optimized/commit/b38864cf0fc11638a1943da17c98dfa878e0128e) |
| k230-vision-optimized | [ops/temporal-camera-v1-20261117](https://github.com/smartlotus/k230-vision-optimized/tree/ops/temporal-camera-v1-20261117) | [666bf36](https://github.com/smartlotus/k230-vision-optimized/commit/666bf36384883164f55992de6d20dc316ac61d49) |
| k230-vision-optimized | [ops/car-blender-1118](https://github.com/smartlotus/k230-vision-optimized/tree/ops/car-blender-1118) | [6066759](https://github.com/smartlotus/k230-vision-optimized/commit/6066759eaaf4182d925e3fb02723bb7cec1e264f) |

全部已读取的分支、完整 SHA 和目标表在 [机器可读清单](05_仓库分支与目标索引.json)。

## 整车架构与现场

| 内容 | 路径 | 固定链接 |
| --- | --- | --- |
| 正式 v2 仓库首页 | `README.md` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/blob/0582384403d3b6e0fb02a15037b72103c4e0cb09/README.md) |
| 旧仓、车模、模型、图纸的导入清单 | `IMPORT_MANIFEST.json` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/blob/0582384403d3b6e0fb02a15037b72103c4e0cb09/IMPORT_MANIFEST.json) |
| 目标、冻结输入和边界 | `docs/plan/01-goals-and-baseline.md` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/blob/0582384403d3b6e0fb02a15037b72103c4e0cb09/docs/plan/01-goals-and-baseline.md) |
| 坐标、模块、任务、计分与时序 | `docs/plan/02-architecture.md` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/blob/0582384403d3b6e0fb02a15037b72103c4e0cb09/docs/plan/02-architecture.md) |
| M0 到 M6、H 项及分阶段验收 | `docs/plan/04-work-plan.md` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/blob/0582384403d3b6e0fb02a15037b72103c4e0cb09/docs/plan/04-work-plan.md) |
| 验证方法和实车证据要求 | `docs/plan/05-verification-and-runbooks.md` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/blob/0582384403d3b6e0fb02a15037b72103c4e0cb09/docs/plan/05-verification-and-runbooks.md) |
| 比赛规则、单相机修订及计分口径 | `docs/plan/06-rules-digest.md` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/blob/0582384403d3b6e0fb02a15037b72103c4e0cb09/docs/plan/06-rules-digest.md) |
| 整车开发接续和新旧证据入口 | `docs/handoff/HANDOFF.md` | [d13a970](https://github.com/smartlotus/k230-f407-transport-car/blob/d13a9705fefa179631e6ce1d82cf5078d08f5f11/docs/handoff/HANDOFF.md) |
| 11 月 24 日专项回顾 | `docs/handoff/2026-11-24-integration-status.md` | [d25ae53](https://github.com/smartlotus/k230-f407-transport-car/blob/d25ae53a1d2b0063982cb5bb1694f3f610d9012d/docs/handoff/2026-11-24-integration-status.md) |
| 行驶接抓取、放置、叠放、扫码联合入口 | `docs/runbooks/RB-Blender-workcell.md` | [d13a970](https://github.com/smartlotus/k230-f407-transport-car/blob/d13a9705fefa179631e6ce1d82cf5078d08f5f11/docs/runbooks/RB-Blender-workcell.md) |
| Blender 背景行驶联调 | `docs/runbooks/RB-Blender-closed-loop.md` | [5966b33](https://github.com/smartlotus/k230-f407-transport-car/blob/5966b3317f83f3db8c425eecbbf4aeb5da90c4a2/docs/runbooks/RB-Blender-closed-loop.md) |
| 硬件逐项实测表和测法 | `docs/runbooks/RB-1-hardware-facts.md` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/blob/0582384403d3b6e0fb02a15037b72103c4e0cb09/docs/runbooks/RB-1-hardware-facts.md) |
| 真实双板握手验收 | `docs/runbooks/RB-2-board-handshake.md` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/blob/0582384403d3b6e0fb02a15037b72103c4e0cb09/docs/runbooks/RB-2-board-handshake.md) |
| 轮速参数和底盘标定 | `docs/runbooks/RB-3-chassis-calibration.md` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/blob/0582384403d3b6e0fb02a15037b72103c4e0cb09/docs/runbooks/RB-3-chassis-calibration.md) |
| 单摄像头、100 mm 高差、资料缺口 | `docs/hardware/FACTS.md` | [abfdba8](https://github.com/smartlotus/k230-f407-transport-car/blob/abfdba88f91f0e0cfb9f5fab079bcb1ffdf692aa/docs/hardware/FACTS.md) |
| 14 张原始车辆照片 | `docs/hardware/photos` | [abfdba8](https://github.com/smartlotus/k230-f407-transport-car/tree/abfdba88f91f0e0cfb9f5fab079bcb1ffdf692aa/docs/hardware/photos) |
| 两张尺寸和车轴图 | `docs/hardware/drawings` | [abfdba8](https://github.com/smartlotus/k230-f407-transport-car/tree/abfdba88f91f0e0cfb9f5fab079bcb1ffdf692aa/docs/hardware/drawings) |
| 任务书、评分、解析和参考场地图 | `assets/rules` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/tree/0582384403d3b6e0fb02a15037b72103c4e0cb09/assets/rules) |
| 板、车、相机、场地、任务和现场参数 | `config` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/tree/0582384403d3b6e0fb02a15037b72103c4e0cb09/config) |

## 现行代码与通信

| 内容 | 路径 | 固定链接 |
| --- | --- | --- |
| C/A/V/K/M 的正式线上契约 | `docs/contracts/protocol-v2.md` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/blob/0582384403d3b6e0fb02a15037b72103c4e0cb09/docs/contracts/protocol-v2.md) |
| 双端编码测试向量 | `docs/contracts/protocol-v2-vectors.json` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/blob/0582384403d3b6e0fb02a15037b72103c4e0cb09/docs/contracts/protocol-v2-vectors.json) |
| 遥测格式及重放 | `docs/contracts/telemetry.md` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/blob/0582384403d3b6e0fb02a15037b72103c4e0cb09/docs/contracts/telemetry.md) |
| 相机姿态、畸变及反投影 | `docs/contracts/camera-model.md` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/blob/0582384403d3b6e0fb02a15037b72103c4e0cb09/docs/contracts/camera-model.md) |
| 夹爪、伸缩、升降、云台 | `docs/contracts/arm-kinematics.md` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/blob/0582384403d3b6e0fb02a15037b72103c4e0cb09/docs/contracts/arm-kinematics.md) |
| 感知到机构动作的约束 | `docs/contracts/aligner.md` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/blob/0582384403d3b6e0fb02a15037b72103c4e0cb09/docs/contracts/aligner.md) |
| 定位更新接口与接受条件 | `docs/contracts/localizer-update.md` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/blob/0582384403d3b6e0fb02a15037b72103c4e0cb09/docs/contracts/localizer-update.md) |
| 控制器及阶段状态 | `firmware/core/app/car.c` | [d13a970](https://github.com/smartlotus/k230-f407-transport-car/blob/d13a9705fefa179631e6ce1d82cf5078d08f5f11/firmware/core/app/car.c) |
| F407 K230 会话、视觉接收和 M 帧 | `firmware/core/link/vision_link.c` | [d13a970](https://github.com/smartlotus/k230-f407-transport-car/blob/d13a9705fefa179631e6ce1d82cf5078d08f5f11/firmware/core/link/vision_link.c) |
| 正确抓放计数和状态 | `firmware/core/mission/status.c` | [d13a970](https://github.com/smartlotus/k230-f407-transport-car/blob/d13a9705fefa179631e6ce1d82cf5078d08f5f11/firmware/core/mission/status.c) |
| 板级适配 | `firmware/board` | [d13a970](https://github.com/smartlotus/k230-f407-transport-car/tree/d13a9705fefa179631e6ce1d82cf5078d08f5f11/firmware/board) |
| 原工程和旧协议参考 | `firmware/legacy` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/tree/0582384403d3b6e0fb02a15037b72103c4e0cb09/firmware/legacy) |
| CanMV 视觉、协议、显示和运行时 | `k230/app` | [d13a970](https://github.com/smartlotus/k230-f407-transport-car/tree/d13a9705fefa179631e6ce1d82cf5078d08f5f11/k230/app) |
| M 帧显示状态、重连与新轮清零 | `k230/app/display/mission_view.py` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/blob/0582384403d3b6e0fb02a15037b72103c4e0cb09/k230/app/display/mission_view.py) |
| 新正式仓的上板入口及台架用途 | `k230/bench/mission_service.py` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/blob/0582384403d3b6e0fb02a15037b72103c4e0cb09/k230/bench/mission_service.py) |
| M5 联合用例入口 | `host/sim/blender/process_batch.py` | [d13a970](https://github.com/smartlotus/k230-f407-transport-car/blob/d13a9705fefa179631e6ce1d82cf5078d08f5f11/host/sim/blender/process_batch.py) |
| 圆环与工位观测适配 | `host/sim/blender/process_closed_loop.py` | [d13a970](https://github.com/smartlotus/k230-f407-transport-car/blob/d13a9705fefa179631e6ce1d82cf5078d08f5f11/host/sim/blender/process_closed_loop.py) |
| 渲染、注入、仿真夹具和裁判 | `host/sim/blender` | [d13a970](https://github.com/smartlotus/k230-f407-transport-car/tree/d13a9705fefa179631e6ce1d82cf5078d08f5f11/host/sim/blender) |

## 地图场景与模型

| 内容 | 路径 | 固定链接 |
| --- | --- | --- |
| 灰道 Blender 场景和语义标签 | `assets/field` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/tree/0582384403d3b6e0fb02a15037b72103c4e0cb09/assets/field) |
| 车模、整轮场景及几何检查 | `assets/vehicle` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/tree/0582384403d3b6e0fb02a15037b72103c4e0cb09/assets/vehicle) |
| 物块 GLB 与 CAD 几何校验 | `assets/material` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/tree/0582384403d3b6e0fb02a15037b72103c4e0cb09/assets/material) |
| 主机 TopFace、RoadNet、R37 ONNX | `assets/models` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/tree/0582384403d3b6e0fb02a15037b72103c4e0cb09/assets/models) |
| 板端模型及接入版本 | `k230/models` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/tree/0582384403d3b6e0fb02a15037b72103c4e0cb09/k230/models) |

## 整车实验记录

| 内容 | 路径 | 固定链接 |
| --- | --- | --- |
| v2 计数与显示主机验证 | `evidence/m3/m3-3.json` | [0582384](https://github.com/smartlotus/k230-f407-transport-car/blob/0582384403d3b6e0fb02a15037b72103c4e0cb09/evidence/m3/m3-3.json) |
| 行驶和定位中断 | `evidence/m2/blender-loop.json` | [5966b33](https://github.com/smartlotus/k230-f407-transport-car/blob/5966b3317f83f3db8c425eecbbf4aeb5da90c4a2/evidence/m2/blender-loop.json) |
| 主机工位视觉与双端配对 | `evidence/m4/m4-4-host.json` | [d22b9f8](https://github.com/smartlotus/k230-f407-transport-car/blob/d22b9f804f219fd9bca7801dce31e381b41e8db8/evidence/m4/m4-4-host.json) |
| 首层平放、旧帧、错色和错槽 | `evidence/m4/m4-5-placement.json` | [9cef2ba](https://github.com/smartlotus/k230-f407-transport-car/blob/9cef2ba27d5a9cf48f6dbe74b2420fa53987ad94/evidence/m4/m4-5-placement.json) |
| 原料抓取、下爪闭爪、试提 | `evidence/m5/m5-1a.json` | [344bbe3](https://github.com/smartlotus/k230-f407-transport-car/blob/344bbe394813acca0836bb84bfabbfd9c664b1b5/evidence/m5/m5-1a.json) |
| Blender 行驶接红块抓取 | `evidence/m5/blender-pickup.json` | [c5023f9](https://github.com/smartlotus/k230-f407-transport-car/blob/c5023f95d529fe4ea0df60e4e02299fff4ec150f/evidence/m5/blender-pickup.json) |
| 黑块观察高度改变的正负对照 | `evidence/m5/close-view-reaim.json` | [c202d15](https://github.com/smartlotus/k230-f407-transport-car/blob/c202d15709bbf20bf981556ac59be5927fa05843/evidence/m5/close-view-reaim.json) |
| 圆环放置 RGB 验收 | `evidence/m5/process-ring.json` | [fc095f9](https://github.com/smartlotus/k230-f407-transport-car/blob/fc095f952c20088c47a929bfc94c17529501784b/evidence/m5/process-ring.json) |
| 多环停靠与净空 | `evidence/m5/process-docks.json` | [3ce8a3c](https://github.com/smartlotus/k230-f407-transport-car/blob/3ce8a3ca2075d581f6e31ae97b2c49ea557a6984/evidence/m5/process-docks.json) |
| 批次物料持久化与取回停点 | `evidence/m5/process-batch.json` | [234a24d](https://github.com/smartlotus/k230-f407-transport-car/blob/234a24dbbd8567d5156a11039411a6bc27ffdede/evidence/m5/process-batch.json) |
| 粗加工纯升降重看 | `evidence/m5/process-view-retry.json` | [6f60eef](https://github.com/smartlotus/k230-f407-transport-car/blob/6f60eef4e9ba079a6df807fc8c06db577f02b867/evidence/m5/process-view-retry.json) |
| 粗加工中间视位与接行驶 | `evidence/m5/process-aim-view.json` | [9a9995c](https://github.com/smartlotus/k230-f407-transport-car/blob/9a9995caabba6034488e805ea473a9b3d13c325b/evidence/m5/process-aim-view.json) |
| 转盘、短停窗、两批试提 | `evidence/m5/raw-batch.json` | [55b152f](https://github.com/smartlotus/k230-f407-transport-car/blob/55b152f855981451274b1da8f7d9d1f920adbe81/evidence/m5/raw-batch.json) |
| 三仓几何、入仓落点和再抓 | `evidence/m5/carrier-batch.json` | [de62259](https://github.com/smartlotus/k230-f407-transport-car/blob/de62259f6fd9fc04837cdf5b7b677d9c125849b3/evidence/m5/carrier-batch.json) |
| 暂存两层及缺支撑故障 | `evidence/m5/buffer-stack.json` | [90b4cff](https://github.com/smartlotus/k230-f407-transport-car/blob/90b4cff4d59f3d055a75d0f5a2c148ac452afb65/evidence/m5/buffer-stack.json) |
| 返航计算与拒绝输入 | `evidence/m5/m5-return-path.json` | [785ef7e](https://github.com/smartlotus/k230-f407-transport-car/blob/785ef7e6adbff39066b8c30534cd52fb971063f7/evidence/m5/m5-return-path.json) |
| 限时返航与停车命令 | `evidence/m5/m5-time-budget.json` | [f8b0b4c](https://github.com/smartlotus/k230-f407-transport-car/blob/f8b0b4c09af5587d1080ea4e92e25531746f34ea/evidence/m5/m5-time-budget.json) |
| Cortex-M4 工具链与固件尺寸 | `evidence/m5/arm-local-build.json` | [15be4a2](https://github.com/smartlotus/k230-f407-transport-car/blob/15be4a27e44f15acc008a6933983cc4c7acb1d18/evidence/m5/arm-local-build.json) |
| b03 归档，包含明确未完成状态 | `evidence/m5/blender-round.json` | [02a0a0e](https://github.com/smartlotus/k230-f407-transport-car/blob/02a0a0e137bb3bda92c456449ecf2c901da59a35/evidence/m5/blender-round.json) |
| 最新 RGB 样图诊断与视角探针 | `evidence/m5/blender-round-traces/view-diagnostics.json` | [d13a970](https://github.com/smartlotus/k230-f407-transport-car/blob/d13a9705fefa179631e6ce1d82cf5078d08f5f11/evidence/m5/blender-round-traces/view-diagnostics.json) |
| 独立分卷回放与图像 | `evidence/m5/blender-round-traces` | [d13a970](https://github.com/smartlotus/k230-f407-transport-car/tree/d13a9705fefa179631e6ce1d82cf5078d08f5f11/evidence/m5/blender-round-traces) |

## 仿真与板端历史

| 内容 | 路径 | 固定链接 |
| --- | --- | --- |
| 连续仿真迁往正式仓的入口 | `docs/plans/f407-integration-handoff-2026-11-24.md` | [a0bdb09](https://github.com/smartlotus/k230-continuous-sim/blob/a0bdb09ad65b8017be069e2f7264c9e66503feb2/docs/plans/f407-integration-handoff-2026-11-24.md) |
| 无人值守 R34 运行入口 | `research/car_sim/run_campaign.py` | [8cf978d](https://github.com/smartlotus/k230-continuous-sim/blob/8cf978d7c82f1431ed2fdb9e9ef0fc9f042b070c/research/car_sim/run_campaign.py) |
| R34 全跑批、封存和耐久 | `research/car_sim/evidence/r34-final-delivery.json` | [8cf978d](https://github.com/smartlotus/k230-continuous-sim/blob/8cf978d7c82f1431ed2fdb9e9ef0fc9f042b070c/research/car_sim/evidence/r34-final-delivery.json) |
| CameraXY 与模拟雷达 | `research/car_sim/evidence/r35-navigation-report.md` | [37e27e0](https://github.com/smartlotus/k230-continuous-sim/blob/37e27e0b273193551249e19dbc54fe85b8696d2d/research/car_sim/evidence/r35-navigation-report.md) |
| 视觉惯导集成 | `research/car_sim/evidence/r36-delivery-notes.md` | [b410ffd](https://github.com/smartlotus/k230-continuous-sim/blob/b410ffd35d26b17e0146134687541f791e711a5a/research/car_sim/evidence/r36-delivery-notes.md) |
| R37 数据、训练、定位、量化 | `research/field_keypoints/README.md` | [160f8b3](https://github.com/smartlotus/k230-continuous-sim/blob/160f8b37f50d1593e70d67445879862b3180b98d/research/field_keypoints/README.md) |
| R37 定量结果 | `research/field_keypoints/evidence/r37-results.json` | [160f8b3](https://github.com/smartlotus/k230-continuous-sim/blob/160f8b37f50d1593e70d67445879862b3180b98d/research/field_keypoints/evidence/r37-results.json) |
| 旧 R38 两轮与刚体证据 | `research/car_sim/evidence/r38-full-fusion-report.md` | [5a64aa0](https://github.com/smartlotus/k230-continuous-sim/blob/5a64aa0a6d9c878270a47f386e58c159ddd7bd38/research/car_sim/evidence/r38-full-fusion-report.md) |
| K230 实拍推理短测 | `research/field_keypoints/native/r39-board-witness.json` | [d224cac](https://github.com/smartlotus/k230-continuous-sim/blob/d224cacb24849e2ebea8981077447c0ba9e4389b/research/field_keypoints/native/r39-board-witness.json) |
| R40 旧版 P/L 协议、板端与离线包 | `docs/r40-board-integration/README.md` | [59cb5a9](https://github.com/smartlotus/k230-continuous-sim/blob/59cb5a966179660b4243c0b34df8e80e7af15f31/docs/r40-board-integration/README.md) |
| R40 USB 视觉和内存串口回执 | `docs/r40-board-integration/native-witness.json` | [59cb5a9](https://github.com/smartlotus/k230-continuous-sim/blob/59cb5a966179660b4243c0b34df8e80e7af15f31/docs/r40-board-integration/native-witness.json) |
| 旧协议与调试资料 | `firmware/stm32/Transport_car/COMMUNICATION_PROTOCOL.md` | [59cb5a9](https://github.com/smartlotus/k230-continuous-sim/blob/59cb5a966179660b4243c0b34df8e80e7af15f31/firmware/stm32/Transport_car/COMMUNICATION_PROTOCOL.md) |
| 历史 R41 显示代码 | `k230_transport_mvp/ports/display_port.py` | [ce25367](https://github.com/smartlotus/k230-continuous-sim/blob/ce25367286b2257558478101b850ae077456744f/k230_transport_mvp/ports/display_port.py) |
| 旧 R41 板端自检入口 | `k230_transport_mvp/run_mission_display.py` | [ce25367](https://github.com/smartlotus/k230-continuous-sim/blob/ce25367286b2257558478101b850ae077456744f/k230_transport_mvp/run_mission_display.py) |

## 历史全量归档

| 内容 | 路径 | 固定链接 |
| --- | --- | --- |
| 历史归档的总入口 | `project-archive/README.md` | [af28b77](https://github.com/smartlotus/k230-continuous-sim/blob/af28b77e4a9d6125fc5c6b392979e13ef920238e/project-archive/README.md) |
| 归档校验清单 | `project-archive/MANIFEST.json` | [af28b77](https://github.com/smartlotus/k230-continuous-sim/blob/af28b77e4a9d6125fc5c6b392979e13ef920238e/project-archive/MANIFEST.json) |
| KModel、来源和 SHA-256 | `project-archive/TRAINED_KMODELS.json` | [af28b77](https://github.com/smartlotus/k230-continuous-sim/blob/af28b77e4a9d6125fc5c6b392979e13ef920238e/project-archive/TRAINED_KMODELS.json) |
| 分卷哈希和覆盖总数 | `project-archive/supplemental/SUMMARY.json` | [af28b77](https://github.com/smartlotus/k230-continuous-sim/blob/af28b77e4a9d6125fc5c6b392979e13ef920238e/project-archive/supplemental/SUMMARY.json) |
| 逐文件来源、所在分卷和成员路径 | `project-archive/supplemental/SOURCE_CATALOG.jsonl.gz` | [af28b77](https://github.com/smartlotus/k230-continuous-sim/blob/af28b77e4a9d6125fc5c6b392979e13ef920238e/project-archive/supplemental/SOURCE_CATALOG.jsonl.gz) |
| 任务书、评分、命题解析和场地图片 | `project-archive/competition` | [af28b77](https://github.com/smartlotus/k230-continuous-sim/tree/af28b77e4a9d6125fc5c6b392979e13ef920238e/project-archive/competition) |
| 原电控、雷达、车图、物料 CAD | `project-archive/original-inputs` | [af28b77](https://github.com/smartlotus/k230-continuous-sim/tree/af28b77e4a9d6125fc5c6b392979e13ef920238e/project-archive/original-inputs) |
| 板端证据、读回与存储备份 | `project-archive/board-evidence` | [af28b77](https://github.com/smartlotus/k230-continuous-sim/tree/af28b77e4a9d6125fc5c6b392979e13ef920238e/project-archive/board-evidence) |
| 旧台架板端程序及 SD 样本 | `project-archive/board-runtime` | [af28b77](https://github.com/smartlotus/k230-continuous-sim/tree/af28b77e4a9d6125fc5c6b392979e13ef920238e/project-archive/board-runtime) |
| TopFace 发布包和训练材料 | `project-archive/training-releases` | [af28b77](https://github.com/smartlotus/k230-continuous-sim/tree/af28b77e4a9d6125fc5c6b392979e13ef920238e/project-archive/training-releases) |
| 旧 R2 至 R40 发布包 | `project-archive/deliverables` | [af28b77](https://github.com/smartlotus/k230-continuous-sim/tree/af28b77e4a9d6125fc5c6b392979e13ef920238e/project-archive/deliverables) |
| Devin 交接入口 | `project-archive/handoff/Devin_K230_F407_Handoff_20261121/00_START_HERE.md` | [af28b77](https://github.com/smartlotus/k230-continuous-sim/blob/af28b77e4a9d6125fc5c6b392979e13ef920238e/project-archive/handoff/Devin_K230_F407_Handoff_20261121/00_START_HERE.md) |
| M3-1 雷达缺件与现有原始源码 | `project-archive/handoff/Devin_K230_F407_Handoff_20261121/08_inputs/radar/README.md` | [af28b77](https://github.com/smartlotus/k230-continuous-sim/blob/af28b77e4a9d6125fc5c6b392979e13ef920238e/project-archive/handoff/Devin_K230_F407_Handoff_20261121/08_inputs/radar/README.md) |

## 早期视觉与研究

| 内容 | 路径 | 固定链接 |
| --- | --- | --- |
| 公开视觉仓首页 | `README.md` | [8bbec74](https://github.com/smartlotus/k230-vision-optimized/blob/8bbec746f399905bb75041c3bea1c85c7a641705/README.md) |
| 工作树和迁移图 | `docs/PROJECT_LAYOUT.md` | [86d4f3a](https://github.com/smartlotus/k230-vision-optimized/blob/86d4f3ae55a1e8452a0353cd1afa8cc1b478f2c2/docs/PROJECT_LAYOUT.md) |
| 旧项目导入来源 | `docs/UPSTREAM_IMPORT.json` | [86d4f3a](https://github.com/smartlotus/k230-vision-optimized/blob/86d4f3ae55a1e8452a0353cd1afa8cc1b478f2c2/docs/UPSTREAM_IMPORT.json) |
| R2 车模和右侧相机 | `research/car_sim/README.md` | [6066759](https://github.com/smartlotus/k230-vision-optimized/blob/6066759eaaf4182d925e3fb02723bb7cec1e264f/research/car_sim/README.md) |
| 无人值守连续仿真原计划 | `docs/plans/k230-vision-sim-iterations.md` | [9dd6c2b](https://github.com/smartlotus/k230-vision-optimized/blob/9dd6c2b6c0bcdf0a9313e5076600ea562bca70ac/docs/plans/k230-vision-sim-iterations.md) |
| TopFace 实机定量吞吐和边界 | `docs/STATUS.md` | [b38864c](https://github.com/smartlotus/k230-vision-optimized/blob/b38864cf0fc11638a1943da17c98dfa878e0128e/docs/STATUS.md) |
| 六色训练、导出和交付索引 | `docs/topface/README.md` | [b38864c](https://github.com/smartlotus/k230-vision-optimized/blob/b38864cf0fc11638a1943da17c98dfa878e0128e/docs/topface/README.md) |
| 正式数据拆分与接受记录 | `docs/topface/v11/training/FULL_DATASET_ACCEPTANCE.json` | [b38864c](https://github.com/smartlotus/k230-vision-optimized/blob/b38864cf0fc11638a1943da17c98dfa878e0128e/docs/topface/v11/training/FULL_DATASET_ACCEPTANCE.json) |
| TopFace 发布成员清单 | `docs/topface/v11/reports/FORMAL_COMPLETE_RELEASE_A01.json` | [b38864c](https://github.com/smartlotus/k230-vision-optimized/blob/b38864cf0fc11638a1943da17c98dfa878e0128e/docs/topface/v11/reports/FORMAL_COMPLETE_RELEASE_A01.json) |
| 云端归档运行器 | `research/topface/publisher` | [617877c](https://github.com/smartlotus/k230-vision-optimized/tree/617877c4e1ed0878f0d7c1dd741557a9d6187e05/research/topface/publisher) |
| 相机显示故障诊断 | `docs/validation/camera-diagnosis-20261116` | [85c2435](https://github.com/smartlotus/k230-vision-optimized/tree/85c24351d7831cab58bc15e8c87ff46f80c53e38/docs/validation/camera-diagnosis-20261116) |
| CameraXY 训练、CPU 滤波、板端试验 | `docs/temporal_camera/README.md` | [666bf36](https://github.com/smartlotus/k230-vision-optimized/blob/666bf36384883164f55992de6d20dc316ac61d49/docs/temporal_camera/README.md) |
| 模型和离线包索引 | `docs/temporal_camera/OFFLINE_HANDOVER.md` | [666bf36](https://github.com/smartlotus/k230-vision-optimized/blob/666bf36384883164f55992de6d20dc316ac61d49/docs/temporal_camera/OFFLINE_HANDOVER.md) |
| 定位可辨识性及对照结果 | `docs/temporal_camera/map-correction/OBSERVABILITY_AND_MOTION.md` | [666bf36](https://github.com/smartlotus/k230-vision-optimized/blob/666bf36384883164f55992de6d20dc316ac61d49/docs/temporal_camera/map-correction/OBSERVABILITY_AND_MOTION.md) |
| 双起点对称原始诊断 | `docs/temporal_camera/map-correction/SEMANTIC_SYMMETRY.json` | [666bf36](https://github.com/smartlotus/k230-vision-optimized/blob/666bf36384883164f55992de6d20dc316ac61d49/docs/temporal_camera/map-correction/SEMANTIC_SYMMETRY.json) |
| 同轨迹回放的原始数值 | `docs/temporal_camera/map-correction/MOTION_TEST_REPLAY.json` | [666bf36](https://github.com/smartlotus/k230-vision-optimized/blob/666bf36384883164f55992de6d20dc316ac61d49/docs/temporal_camera/map-correction/MOTION_TEST_REPLAY.json) |
| a08 域对齐与拒绝扩量 | `docs/temporal_camera/cloud/gray-map-pilot-a08/REPORT.md` | [666bf36](https://github.com/smartlotus/k230-vision-optimized/blob/666bf36384883164f55992de6d20dc316ac61d49/docs/temporal_camera/cloud/gray-map-pilot-a08/REPORT.md) |
| 原任务、仿真和协议接口 | `k230_transport_mvp` | [cc1e91f](https://github.com/smartlotus/k230worker-6ebd4c18/tree/cc1e91f79a0dfa78643504b2bc5d8c3ce611d941/k230_transport_mvp) |
| 早期工作台与现场软件 | `k230-workbench` | [d17226c](https://github.com/smartlotus/k230worker-6ebd4c18/tree/d17226c0b7861d2060fd545ba850399a68eb7785/k230-workbench) |
| 11 月 3 日快照记录 | `README.md` | [057e195](https://github.com/smartlotus/k230worker-20261103/blob/057e19579858e2fb803b4b82ab4a8eea594e02b3/README.md) |
| 统一视觉历史仓的项目说明 | `README.md` | [6566467](https://github.com/smartlotus/k230-vision-next/blob/656646760fe82ed55ef415c5c2d9e3cf62456d01/README.md) |
| CameraXY 和其它研究代码历史快照 | `research` | [6566467](https://github.com/smartlotus/k230-vision-next/tree/656646760fe82ed55ef415c5c2d9e3cf62456d01/research) |

## 本机与历史归档定位

- 主机聚合根为 `C:/Users/28389/Desktop/k230-project`。原电控 `stm32/Transport_car.zip`，原雷达客户端 `stm32/rador.zip`，车拍图与图纸 `models/carphoto/`，物块材料几何见 `models/` 与 F407 的 `assets/material/`。正式仓下的 `FACTS.md` 决定当前硬件事实。旧模型 80 mm 高差与现行 100 mm 分属不同版本。
- 11 月 21 日完整交接包在 `deliverables/Devin_K230_F407_Handoff_20261121.zip`。它还在连续仿真仓库的 `project-archive` 中有归档入口。该归档的 `supplemental/SOURCE_CATALOG.jsonl.gz` 支持按原相对路径检索。条目 `storage=git` 从 `project-archive/` 读 `path`；条目 `storage=zip` 从 `path` 所指分卷抽取 `member`。摘要记录 80,911 个来源文件和 13 个大分卷。大文件可能要求 Git LFS。
- 11 月 24–25 日主机原始运行根为 `D:/k230-f407-task-artifacts/2026-11-24`。每次在独立目录保存 `result.json`、所采画面和遥测，完成记录有源文件摘要。主机复现和真正烧录的入口见 F407 的运行手册。该 D 盘路径只在原主机适用。
- 11 月 20 日 R41 屏幕记录在 `experiments/r41-k230-lcd-smoke-20261120/`。11 月 16–18 日板端读回、旧存储相关记录见 `archives/board-readback-20261116`、`archives/board-verification-20261117` 与远端 `project-archive/board-evidence/`。
- 最初车型、TopFace 素材、CameraXY 的 A06/A07/A08、RoadNet 数据包、R34–R40、原料夹取和叠放方案、各发布 ZIP 的确切本机定位都在 [本地清单](04_本地资料清单.csv)。原始照片、完整权重与大体量运行数据通过清单和归档链接获取。

## 官方资料、依赖与研究入口

| 类别 | 入口 | 用途 |
| --- | --- | --- |
| 比赛官方 | [大赛官方门户](https://www.gcxl.edu.cn/new/index.html) | 赛事通知与组委会入口，站点偶有超时 |
| 比赛官方 | [比赛任务及运行附件 2-1](https://www.shiep.edu.cn/_upload/article/files/61/d5/340105744e3c9ee39242687d8129/0958691b-a187-48e7-a642-8440ce5b65c8.pdf) | 高校发布的组委会附件 |
| 比赛官方 | [评分与规则附件 2-2](https://aao.nuaa.edu.cn/_upload/article/files/64/62/86948fab4c828f3757ec5f2119a4/ad310f4d-4024-4a13-b87a-09f7aa146c17.pdf) | 高校发布的组委会附件 |
| 硬件依赖 | [Kendryte CanMV K230 固件](https://github.com/kendryte/canmv_k230) | CanMV 上游仓库和固件 |
| 硬件依赖 | [CanMV K230 开发文档](https://github.com/kendryte/k230_canmv_docs) | 取图、AI2D、LCD、UVC、UART 和板端示例 |
| 硬件依赖 | [K230 Linux 与 RT-Smart SDK 文档](https://www.kendryte.com/k230/en/main/index.html) | 厂商 SDK 与版本对照 |
| 硬件依赖 | [nncase 编译器 v2.11.0](https://github.com/kendryte/nncase/releases/tag/v2.11.0) | 与历史板端和 KModel 交付对照 |
| 硬件依赖 | [STM32F407ZG 芯片资料](https://www.st.com/en/microcontrollers-microprocessors/stm32f407zg.html) | 厂商数据手册与参考材料 |
| 硬件依赖 | [STM32CubeF4](https://github.com/STMicroelectronics/STM32CubeF4) | ST 上游 HAL、CMSIS 和中间件 |
| 仿真依赖 | [Blender 官方 GitHub 镜像](https://github.com/blender/blender) | 场景和渲染上游 |
| 仿真依赖 | [MuJoCo](https://github.com/google-deepmind/mujoco) | R2/R34/R38 刚体释放上游 |
| 仿真依赖 | [MuJoCo 接触仿真文档](https://mujoco.readthedocs.io/en/stable/overview.html) | 引擎与 Python/C 接口 |
| 仿真依赖 | [OpenCV QRCodeDetector 文档](https://docs.opencv.org/4.x/de/dc3/classcv_1_1QRCodeDetector.html) | 主机渲染扫码 |
| 研究文献 | [鲁棒蒙特卡洛定位](https://robots.stanford.edu/papers/thrun.robust-mcl.pdf) | 多位置候选对照 |
| 研究文献 | [Bajcsy 主动感知](https://doi.org/10.1109/5.5968) | 动作改变观察质量的原始工作 |
| 研究文献 | [视觉伺服基础](https://web.mit.edu/amcp/OldFiles/drg/Chaumette_Part_I.pdf) | 图像特征与控制残差 |
| 研究文献 | [闭环目标抓取视角选择](https://arxiv.org/abs/2207.10543) | 置信与补观察预算对照 |
| 研究文献 | [仿真域随机化](https://arxiv.org/abs/1703.06907) | 合成外观扰动与实物验证 |
| 云端训练 | [TopFaceNet Drive 根目录](https://drive.google.com/drive/folders/1MwltNmaI24HjvcxnG1w608qui42RAPKf) | 历史交付记录的地址，权限取决于账号 |
| 云端训练 | [TopFace 正式训练 06](https://www.kaggle.com/code/lotus30/k230-topface-v11-06-formal-training) | 历史 notebook，取具体版本需查训练回执 |
| 云端训练 | [TopFace 正式导出 07b](https://www.kaggle.com/code/lotus30/k230-topface-v11-07b-formal-conversion) | 历史转换，KModel 和 ONNX 以 SHA 核对 |
| 云端训练 | [CameraXY a06](https://www.kaggle.com/code/lotus30/k230-camera-xy-multiroute-pilot-a06) | 灰道正式对照 |
| 云端训练 | [CameraXY a07](https://www.kaggle.com/code/lotus30/k230-camera-xy-multiroute-pilot-a07) | 投影微调对照 |
| 云端训练 | [CameraXY a08](https://www.kaggle.com/code/lotus30/k230-camera-xy-multiroute-pilot-a08) | 像素对齐对照 |
| 历史参考 | [KFNet](https://github.com/zlthinker/KFNet) | 早期 CameraXY D 路线参考，未纳入比赛控制器 |
| 历史参考 | [BlenderProc](https://github.com/DLR-RM/BlenderProc) | 历史合成数据资料参考 |
| 历史参考 | [NanoDet](https://github.com/RangiLyu/nanodet) | 早期轻量视觉架构参考 |

### 历史训练地址补录

从项目记录提取以下 notebook 地址。具体是否实际运行、使用哪个版本和产物身份，以源仓的验收及回执为准。第三方权限由该服务控制。

- [k230-camera-xy-multiroute-pilot-a01](https://www.kaggle.com/code/lotus30/k230-camera-xy-multiroute-pilot-a01)
- [k230-camera-xy-multiroute-pilot-a02](https://www.kaggle.com/code/lotus30/k230-camera-xy-multiroute-pilot-a02)
- [k230-camera-xy-multiroute-pilot-a03](https://www.kaggle.com/code/lotus30/k230-camera-xy-multiroute-pilot-a03)
- [k230-camera-xy-multiroute-pilot-a04](https://www.kaggle.com/code/lotus30/k230-camera-xy-multiroute-pilot-a04)
- [k230-camera-xy-multiroute-pilot-a05](https://www.kaggle.com/code/lotus30/k230-camera-xy-multiroute-pilot-a05)
- [k230-camera-xy-multiroute-pilot-a06](https://www.kaggle.com/code/lotus30/k230-camera-xy-multiroute-pilot-a06)
- [k230-camera-xy-multiroute-pilot-a07](https://www.kaggle.com/code/lotus30/k230-camera-xy-multiroute-pilot-a07)
- [k230-camera-xy-multiroute-pilot-a08](https://www.kaggle.com/code/lotus30/k230-camera-xy-multiroute-pilot-a08)
- [k230-topface-v11-01-simulation-pilot](https://www.kaggle.com/code/lotus30/k230-topface-v11-01-simulation-pilot)
- [k230-topface-v11-01b-color-counterexamples](https://www.kaggle.com/code/lotus30/k230-topface-v11-01b-color-counterexamples)
- [k230-topface-v11-02-dataset-audit](https://www.kaggle.com/code/lotus30/k230-topface-v11-02-dataset-audit)
- [k230-topface-v11-03-pilot-training](https://www.kaggle.com/code/lotus30/k230-topface-v11-03-pilot-training)
- [k230-topface-v11-03b-geometry-refine](https://www.kaggle.com/code/lotus30/k230-topface-v11-03b-geometry-refine)
- [k230-topface-v11-04-full-shard-01](https://www.kaggle.com/code/lotus30/k230-topface-v11-04-full-shard-01)
- [k230-topface-v11-04-full-shard-02](https://www.kaggle.com/code/lotus30/k230-topface-v11-04-full-shard-02)
- [k230-topface-v11-04-full-shard-03](https://www.kaggle.com/code/lotus30/k230-topface-v11-04-full-shard-03)
- [k230-topface-v11-04-full-shard-04](https://www.kaggle.com/code/lotus30/k230-topface-v11-04-full-shard-04)
- [k230-topface-v11-04-full-shard-05](https://www.kaggle.com/code/lotus30/k230-topface-v11-04-full-shard-05)
- [k230-topface-v11-04-full-shard-06](https://www.kaggle.com/code/lotus30/k230-topface-v11-04-full-shard-06)
- [k230-topface-v11-04-full-shard-07](https://www.kaggle.com/code/lotus30/k230-topface-v11-04-full-shard-07)
- [k230-topface-v11-04-full-shard-08](https://www.kaggle.com/code/lotus30/k230-topface-v11-04-full-shard-08)
- [k230-topface-v11-04-full-shard-09](https://www.kaggle.com/code/lotus30/k230-topface-v11-04-full-shard-09)
- [k230-topface-v11-04-full-shard-10](https://www.kaggle.com/code/lotus30/k230-topface-v11-04-full-shard-10)
- [k230-topface-v11-05-full-audit](https://www.kaggle.com/code/lotus30/k230-topface-v11-05-full-audit)
- [k230-topface-v11-06-formal-training](https://www.kaggle.com/code/lotus30/k230-topface-v11-06-formal-training)
- [k230-topface-v11-07-compiler-linux-probe](https://www.kaggle.com/code/lotus30/k230-topface-v11-07-compiler-linux-probe)
- [k230-topface-v11-07b-formal-conversion](https://www.kaggle.com/code/lotus30/k230-topface-v11-07b-formal-conversion)
- [k230-topface-v11-07b-pilot-conversion](https://www.kaggle.com/code/lotus30/k230-topface-v11-07b-pilot-conversion)
- [k230-topface-v11-07c-formal-board-preview](https://www.kaggle.com/code/lotus30/k230-topface-v11-07c-formal-board-preview)
- [k230-topfacenet-original-cad-drive-smoke-20261114](https://www.kaggle.com/code/lotus30/k230-topfacenet-original-cad-drive-smoke-20261114)
- [Drive 交付记录](https://drive.google.com/drive/folders/1MwltNmaI24HjvcxnG1w608qui42RAPKf) · 来源 `worktrees/ops-topface-publisher-workflow/docs/topface/README.md`
- [Drive 交付记录](https://drive.google.com/file/d/1-1HJ0-PwbAQCPtSInzfq06cdIZ6mkarz) · 来源 `worktrees/ops-topface-production/docs/topface/README.md`

## 本次新增的 M5 交接

- b04 期间的矩阵交接。[固定交接](https://github.com/smartlotus/k230-f407-transport-car/blob/d13a9705fefa179631e6ce1d82cf5078d08f5f11/.ops/handoffs/m5-round-acceptance/20261125T030450-051fbc21.md) · [离线副本](evidence/m5-matrix-handoff.md)
- OpenCV 和轨迹可移植性修复。[固定交接](https://github.com/smartlotus/k230-f407-transport-car/blob/99f29401f87ff447d56cbfefd17a116f4648b674/.ops/handoffs/m5-host-portability/20261125T031207-1990ae12.md) · [离线副本](evidence/m5-portability-handoff.md)

公网附件 2-1 的 PDF 字节和项目归档的 SHA-256 已逐字节比对一致。附件 2-2 公网页可读取，离线附录使用项目归档已校验的版本。
