# 2026-11-24 整车集成进度与接续计划

继续开发从 `ops/m5-close-view-reaim` 的 `c202d15` 接续。该版本在 `f8b0b4c` 的限时返航基础上加入黑块低位重瞄，包含此前的 Blender、工位、返航路径和 ARM 构建更新。Blender 联合样本在 `ops/m5-blender-workcell` 的 `c5023f9` 复现。正式仓库 `main` 的已合并基线是 `0582384`，下表的后续成果保存在各任务分支。验收条件沿用[工作计划](../plan/04-work-plan.md)。现有验收覆盖主机与 Blender，实车整轮仍待 H17。

## 已验证的工作

| 范围 | 结果 | 固定证据 |
| --- | --- | --- |
| M2-4 行驶 | R37 和 F407 控制链接入 Blender。两起点的行驶闭环与定位中断行为已有记录。 | [5966b33](https://github.com/smartlotus/k230-f407-transport-car/blob/5966b33/evidence/m2/blender-loop.json) |
| M4-4 工位视觉 | 主机运行时接通 COLOR、TOP、RING、QR 的 v2 V 帧，K230 135 项和双板主机配对 2 项通过。H14 的原生取图、吞吐和内存仍需板端验证。 | [d22b9f8](https://github.com/smartlotus/k230-f407-transport-car/blob/d22b9f8/evidence/m4/m4-4-host.json) |
| M5-1a 原料抓取 | 新帧瞄准和重瞄，分别确认下爪和闭爪，经试提才计数。错帧、视野丢失、偏移超限、夹空和滑落在主机故障用例中触发相应保护。 | [344bbe3](https://github.com/smartlotus/k230-f407-transport-car/blob/344bbe3/evidence/m5/m5-1a.json) |
| M4-5 首层加工区放置 | 释放应答后抬到核验位，按新帧颜色和指定货位确认。旧帧、重复帧、错色、错位、缺帧和不稳定结果均未写入放置账本。车载仓和二层码垛待验证。 | [9cef2ba](https://github.com/smartlotus/k230-f407-transport-car/blob/9cef2ba/evidence/m4/m4-5-placement.json) |
| 视觉行驶接原料工位 | 起点 2 的 `z2-drive-a07` 用了 123 张 Blender 行驶图，接受 107 次点修正、221 次边缘修正，红块夹爪接触误差 1.71 mm、试提 10 mm，1,749 步精确重放。空工位未下爪并超时，该版本的近光轴黑块样本漏检。 | [联合证据](https://github.com/smartlotus/k230-f407-transport-car/blob/c5023f9/evidence/m5/blender-pickup.json) · [运行方法](https://github.com/smartlotus/k230-f407-transport-car/blob/c5023f9/docs/runbooks/RB-Blender-workcell.md) |
| M5-1 低位黑块重瞄 | −1.4 EV 下，首次低位偏差触发一次重试。夹爪抬至台架行驶高度 400 mm，确认到位后微调，再分别以三帧确认下爪和闭爪。独立接触误差 2.18 mm，试提 10 mm 后计一次抓取，2,460 步精确重放。−2.6 EV 下重试一次后仍拒绝闭爪，零计分，2,479 步精确重放。闭爪视觉残差门限 2 mm，重瞄上限 4 mm，此功能默认关闭。 | [验证证据](https://github.com/smartlotus/k230-f407-transport-car/blob/c202d15/evidence/m5/close-view-reaim.json) · [样图与遥测](https://github.com/smartlotus/k230-f407-transport-car/blob/c202d15/evidence/m5/close-view-reaim-traces.zip) |
| 整轮主机基线 | 两轮分别完成 12 抓、12 放，各有 6 次原料视觉抓取及 6 次加工区视觉确认。虚拟时长 79.79 s 和 75.21 s，8,307 步和 7,848 步精确重放。其余阶段沿用主机夹具。 | [整轮证据](https://github.com/smartlotus/k230-f407-transport-car/blob/c5023f9/evidence/m5/blender-pickup.json) |
| M5-1 返航路径与预计时间 | 路径生成覆盖 42 组已走路线组合和 12 类拒绝输入。6 组末站闭环返航均在计算预算内，车体包络未越界。 | [785ef7e](https://github.com/smartlotus/k230-f407-transport-car/blob/785ef7e/evidence/m5/m5-return-path.json) |
| M5-1 限时返航 | 42 s 限时下两起点分别用 40.69 s、28.92 s 返航并回放一致。58 s 限时下两起点各保留 3 次计分抓取，分别用 41.61 s、29.84 s 返航。四轮均无越界。10 s 硬期限用例首次故障正好在 10 s，轮命令为零。 | [f8b0b4c 限时证据](https://github.com/smartlotus/k230-f407-transport-car/blob/f8b0b4c/evidence/m5/m5-time-budget.json) |
| ARM 本机构建 | Ubuntu 24.04 WSL2 上用 ARM GCC 13.2.1 完成 Cortex-M4 构建，生成 ELF、HEX、BIN。黑块重瞄版的链接器报告 Flash 106,312 字节、SRAM 47,376 字节。实机烧录、走时和机构协同待验。 | [15be4a2 构建入口与基线证据](https://github.com/smartlotus/k230-f407-transport-car/blob/15be4a2/evidence/m5/arm-local-build.json) · [最新构建数据](https://github.com/smartlotus/k230-f407-transport-car/blob/c202d15/evidence/m5/close-view-reaim.json) |
| 硬件资料 | 恢复 14 张原始照片，镜头中心至闭爪中心的竖直距离为 100 mm。集成配置 `c478259b`，主线仍为 `a602c499`。 | [abfdba8 硬件事实表](https://github.com/smartlotus/k230-f407-transport-car/blob/abfdba8/docs/hardware/FACTS.md) |

`z2-drive-a07` 的二维码、雷达、机构反馈和车载仓交接使用主机夹具。下爪仍用 2.5 px，闭爪在该台架试验用 2 mm 平面残差。该参数是仿真配置，实车参数需标定。另有像素残差的对照、红块单工位重复、空工位及黑块漏检原始记录。[遥测和样图](https://github.com/smartlotus/k230-f407-transport-car/blob/c5023f9/evidence/m5/blender-pickup-traces.zip)

## 下一步和验收

1. **M5-1 故障恢复与时间预算。** 在 `c202d15` 上把已验证的黑块单次重瞄纳入故障矩阵，再补 LOST、链路恢复和新障碍对照。返航只在已核验、机构收拢且载荷状态明确的停靠点触发。板端继续等待实测的速度和工位动作时间，再校准阈值及余量。保留原故障矩阵和库存计数证据。
2. **M4 工位覆盖。** 下一项是把 Blender 真实渲染接入 PROCESS 首层放置，将新帧货位确认和独立接触及落点判定接入现有控制链。随后补加工区取回、车载仓、二层码垛，并核验黑块 COLOR 回退和 RING 标定。空工位、邻近同色、错槽与滑落继续参与对照。[工位计划](../plan/04-work-plan.md#m4-单工位抓放)
3. **M5-2 完整闭环。** 复用已验证的 Blender 行驶、红块取物和黑块重瞄子链，逐段接入真实渲染的工位观测与独立接触及放置裁判。验收为两起点 × 两任务码共四轮，再加计划要求的三组故障停车或返航证据。整个流程保留遥测及精确重放。[整轮计划](../plan/04-work-plan.md#m5-整轮)
4. **实车准备。** 补 RB-1 的相机、UART、机构、轮速、工位、仓位和转盘时序实测，执行 RB-2 上电串口握手。M3-1 仍需要雷达对端头文件或原始字节抓包。上述资料到齐后再做板端 H14、单工位和 H17，记录帧龄、机构反馈和失效保护。[RB-1](../runbooks/RB-1-hardware-facts.md) · [RB-2](../runbooks/RB-2-board-handshake.md) · [雷达缺件](https://github.com/smartlotus/k230-continuous-sim/blob/af28b77/project-archive/handoff/Devin_K230_F407_Handoff_20261121/08_inputs/radar/README.md)

## 三仓协作入口

- **整车项目 `k230-f407-transport-car`** 维护 F407 控制、K230 视觉、协议和联合验收。本页汇总目前可复现的提交，后续整车集成在这里进行。[导入清单](../../IMPORT_MANIFEST.json) · [协议 v2](../contracts/protocol-v2.md)
- **历史项目 `k230-continuous-sim`** 提供 R40、R41、地图、识别模型和原始工程的固定来源。需要复查历史时按提交读取，新的整车代码和证据归集到正式仓库。[归档索引](https://github.com/smartlotus/k230-continuous-sim/blob/af28b77/project-archive/README.md)
- **公开项目 `k230-vision-optimized`** 提供 TopFace 权重、预处理、像素解码、样本及早期视觉试验。正式仓库使用 v2 的 V 帧，F407 根据相机外参和工作面作坐标变换。CameraXY 仅用于离线对照。后续视觉结果以正式仓库的 M4-4 和工位证据为交接依据。[视觉仓固定入口](https://github.com/smartlotus/k230-vision-optimized/blob/8bbec74/README.md)
