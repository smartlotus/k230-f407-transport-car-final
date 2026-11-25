# 仓库关系和开发入口

从 2026-11-25 起，`smartlotus/k230-f407-transport-car-final` 是整车的开发、交接和发布入口。除计划内引用和回溯外，后续整车改动与检查点均提交到本仓库。现有旧仓库没有接收本次迁移的任何写入。

| GitHub 仓库 | 与本仓库的关系 | 固定来源 |
| --- | --- | --- |
| `smartlotus/k230-f407-transport-car-final` | 当前整车主线，包含 F407、CanMV、配置、实车交接、目标模型、Blender 整轮和可回放证据 | [当前 main](https://github.com/smartlotus/k230-f407-transport-car-final/tree/main) |
| `smartlotus/k230-f407-transport-car` | 旧整车 v2，便携控制核心和双板协议的直接来源。旧 `main` 确认为 `0582384`，本仓库从更新的已验收分支取内容 | [整车验收基线 c8d4d32](https://github.com/smartlotus/k230-f407-transport-car/tree/c8d4d3206f08f01b1e955b0e5f0733f3a2366d99) |
| `smartlotus/k230-continuous-sim` | 上游 PC 连续仿真，保留 R34–R41、图纸、早期模型、仿真工位和实验归档。已核对的 KModel 集合拷入本仓库 | [仿真与归档 af28b77](https://github.com/smartlotus/k230-continuous-sim/tree/af28b77e4a9d6125fc5c6b392979e13ef920238e) |
| `smartlotus/k230-vision-optimized` | 视觉专项研发和板端性能验证。保留 TopFace、RoadNet、CameraXY、模型转换及实验资料 | [视觉主线 8bbec74](https://github.com/smartlotus/k230-vision-optimized/tree/8bbec746f399905bb75041c3bea1c85c7a641705) · [TopFace 交付记录](https://github.com/smartlotus/k230-vision-optimized/tree/b38864cf0fc11638a1943da17c98dfa878e0128e/docs/topface/v11) · [视觉 R3 源码基线](https://github.com/smartlotus/k230-vision-optimized/tree/49c78beda1a8439cbcb05615baba95dd27329bfa) |
| `smartlotus/k230worker-6ebd4c18` | 原始 MVP 和工作台，上游源码与工具链历史 | [固定快照 3d33b5a](https://github.com/smartlotus/k230worker-6ebd4c18/tree/3d33b5a54b2230c4f8e19f294d758e95f09c21da) |
| `smartlotus/k230worker-20261103` | 搬运 MVP 与诊断的早期快照 | [固定快照 057e195](https://github.com/smartlotus/k230worker-20261103/tree/057e19579858e2fb803b4b82ab4a8eea594e02b3) |
| `smartlotus/k230-vision-next` | 视觉合并历史，涵盖 TopFace KPU、摄像头和时序定位 | [固定快照 6566467](https://github.com/smartlotus/k230-vision-next/tree/656646760fe82ed55ef415c5c2d9e3cf62456d01) |

## 文件从哪里找

| 需要的内容 | 本仓库位置 |
| --- | --- |
| 接着开发、任务计划 | [HANDOFF](HANDOFF.md) · [规划](../plan/00-README.md) · [OPS](../../.ops/PROJECT.md) |
| 双板代码 | [F407](../../firmware) · [CanMV](../../k230) · [协议](../contracts/protocol-v2.md) |
| 规则、场地、地图 | [比赛规则](../../assets/rules) · [地图与 Blender 场地](../../assets/field) |
| 实车照片、尺寸和 3D | [交接包](../hardware/handoff-20261121) · [车体 Blender](../../assets/vehicle) · [物料模型](../../assets/material) |
| 当前模型 | [KModel](../../k230/models) · [ONNX](../../assets/models) |
| 历史训练和板端模型 | [Git 中的 KModel](../../research/model-archive) · [来源与哈希](archive-index.json) |
| 原始 ZIP、训练数据与导出、旧固件、已验收 ARM 编译产物 | [本仓库历史归档发布](https://github.com/smartlotus/k230-f407-transport-car-final/releases/tag/archive-20261125) · [下载文件清单](archive-index.json) |
| 原交付说明、报告、校验摘要 | [原交付资料](original-deliverables) |
| 仿真证据和早期来源记录 | [M5-2](../../evidence/m5/blender-round.json) · [原版任务交接](source-ops) · [导入清单](../../IMPORT_MANIFEST.json) |

新仓库以完整验收文件快照开始独立 Git 历史。源仓库的提交、分支与后续扩展保留在固定来源链接。原 OPS 交接和历史研究快照留作查证，本仓库用独立 OPS 项目身份。启动、下载和仿真均以本仓库的文件为入口。

`continuous-sim-af28b77-source.zip` 固定了上游源码树。按 `archive-index.json` 的 `continuous_sim_lfs_sources` 表，用发布附件还原其中的 LFS 指针文件。`vision-topface-b38864c-research.zip` 保存 TopFace 交付时的资料、脚本和环境依赖。`vision-r3-49c78be-source.zip` 固定了视觉 R3 源码树和后续研究资料。

三份雷达 v6 头文件已与原始 `.c` 文件并存，并登记 SHA-256。H8 仍需实车固件标识、UART 连接和双向抓包。正式实车验收还需硬件事实、双板握手和底盘标定。[雷达资料](../hardware/radar/README.md) · [实车接续](HANDOFF.md#10-建议的下一步)
