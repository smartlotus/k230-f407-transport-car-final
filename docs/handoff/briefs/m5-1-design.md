# M5-1 任务流程接入对准器的设计

依据 [交接第 10 节](../HANDOFF.md#10-建议的下一步)、[任务表](../../plan/04-work-plan.md)和[修订第 16 节](../../plan/07-revisions.md)。本文给出主机实现顺序和验收条件。工位视觉、放置确认、车载仓实测和整轮复核分别依赖 M4-4、M4-5、RB-8 和 M5-2。

## 接口和证据

- `Car_Step` 每 10 ms 调用 `ManipProvider.sense`。生产实现持有一个 `Aligner`，以 `MissionTransfer.id` 标识当前动作。请求的模式、站点和目标编号沿用 `select_transfer` 的 `VisionScan`。原料和加工取料由 `COLOR` 提供颜色目标，首层放置由 `RING` 提供货位，二层放置由 `TOP` 提供底块目标。车载仓目前使用 `VISION_IDLE`，由标定的货位姿态和 M4-5 的持料、放置证据驱动。
- 用工位类别、动作、货位、层数选择 `AlignTask.plane_z_mm`、`grip_lift_mm` 和 `gap_mm`。只有在机构位姿有效、相机模式已确认、底盘停稳时才用 `Aligner_Step`。`ARM_OK` 才可给出机构目标。不可达时保留车体坐标系的 `base_move_mm` 和诊断状态，交给任务流程判断。Provider 只产生证据，由 `Car_Step` 仲裁底盘和机构指令。
- `target_frame_id`、`alignment_frame_id` 和相机 ID 保留原始帧身份。每次转移、重瞄、微移或链路重连时清除对准计数。模式切换确认且机构、底盘重新停稳后，等相机管线的在途帧清空，再开始计数。现有 V 帧提供接收时刻，没有曝光时刻。主机夹具可先按已知曝光延迟模拟，实车需以 RB-8 的管线延迟和姿态反馈验证该窗口。重复帧不会增加计数。
- 当前 `ManipEvidence` 同时携带机构目标、对准和放置确认。实现时保留其帧身份检查。`placement_confirmed` 须匹配本次 `transfer.id`，并发生在松爪确认之后。`AlignResult.aligned` 只授权开始下爪。载物、放置和货位更新继续由 `GRIP_PROOF`、`GRIP_VERIFY`、`finish_transfer` 判定。

对应入口见 [ManipProvider](../../../firmware/core/manip/manip_provider.h)、[Aligner](../../../firmware/core/manip/aligner.h)、[Car_Step](../../../firmware/core/app/car.c)、[任务流程](../../../firmware/core/mission/TransportMission.c)、[夹爪状态机](../../../firmware/core/manip/Gripper.c)和[当前主机工位](../../../firmware/host/host_workcell.c)。

## 每次转移的顺序

| 步骤 | 进入和退出条件 |
| --- | --- |
| 取景 | 到站、连续停稳、机构在观察位且模式确认后接收新帧。选定有效目标后进入 `GRIP_RAISE`、`GRIP_AIM`。同一转移的等待、重瞄和微移共用一个时间预算。 |
| 重新瞄准 | 先等 `applied_id` 匹配且机构停稳。若下一批帧显示残差超限，且新目标相对已执行目标超过现有执行轴反馈容差，更新同一 `transfer.id` 的 yaw/slide 目标，发新 `ArmCommand.id`。发出的目标在对应命令完成前保持固定。位置到达后需重新累计对准帧。取料张爪结束后，在下爪前重新检查对准。 |
| 底盘微移 | 只处理持续不可达且方向可确认的目标。夹爪撤回、`tool_clear_for_drive`、定位和场地净空均有效时，把位移建议限制在工位实测允许包络内，用现有 `wheels_move_rel` 路径发出。该路径期间独占轮控输出，等待匹配 `move_id` 的 `move_done` 和停稳证明。成功后以新位姿建立工位停靠基准，再重新取景。中断时写零转速取消相对动作。当前 `Mission_Tick` 对 `MISSION_TARGET` 要求静止和 `Navigation_At`，实现时只给明确的微移阶段开例外，完成后立即恢复两项约束。 |
| 下爪 | 机构和底盘停稳时，由同一转移、相机和当前帧的对准结果授权进入 `GRIP_LOWER`。锁存目标、高度、转移号和这一小段垂直动作时限，禁止横向再瞄与底盘动作。`Aligner_Step` 在机构运动期间会清空对准计数，垂直运动必须使用这份授权检查自身命令和反馈。急停、链路失效、定位失效、执行器超限、底盘移动或一帧有效观测明确否定目标时，立即按既有停止路径处理。无匹配到达或超时同样停止。 |
| 证明与收杆 | 用接触和试提反馈验证取料，用松爪后的独立工位证据验证放置。撤回、收杆并达到 `GRIP_DONE` 后由 `finish_transfer` 更新货位和计数一次。若可能已持料或已松爪而结果不明，保留状态、禁止重做转移，进入现有 `MISSION_TOOL` 停止路径。 |

## 实现顺序和参数

1. 先做主机对准 Provider 和重新瞄准。工位夹具保留并显式选择，可分别提供有误差的合成 V 帧与理想目标作为对照。模拟接触、持料和放置分别由事件和夹具状态给出。生产入口在缺失工位或车载仓证据时等待后报超时。遥测继续记录原有 `E` 证据、机构和车轮命令，复用现有重放输入。若扩展日志，先补序列化版本和旧记录解析测试。见[遥测契约](../../contracts/telemetry.md)。
2. 再接入底盘微移和超时策略。单次新观察只允许启动一个有界动作。重试只允许在下爪之前且同一转移仍可安全重做。主机初值可设每次转移最多重瞄 2 次、微移 1 次、微移不超过 20 mm，用于触发验收路径。真机微移默认上限 0 mm，等标定工位净空、相对动作反馈和机构收杆联锁后再配置。
3. 再接入限时返航。启动计时沿用 `Car_Step` 按键时间。每次开始新转移前比较剩余时间与“经当前已知可行路段返航的估时 + 收杆及停车余量 + 本次转移预算”。抓放中发现预算不足时完成当前可验证的安全步骤，确认载荷与收杆状态后走返航。无可靠位姿、可用路线或机构安全证明时停车。链路恢复后先重新握手并清除旧目标，LOST 由当前定位恢复逻辑给出有效位姿后才能继续。恢复后的首次动作仍需新的工位帧。按[架构故障表](../../plan/02-architecture.md)保留有界等待和恢复，M6-1 扩展恢复策略。

机构运动学使用 [现有合同](../../contracts/arm-kinematics.md)，对准沿用 [现有配置](../../../config/mission.json) 的 2.5 px、3 帧、175 ms、40 px。工位平面高度、张爪预留、车载仓姿态、微移包络和时间预算为主机假设，录入配置时标 `ASSUMED`。合成场景可用同一平面高度生成和验证观测，再单独注入高度误差。用 [RB-1](../../runbooks/RB-1-hardware-facts.md) 和 [RB-8](../../plan/05-verification-and-runbooks.md) 实测工位、仓位、TCP 和管线延时。车道、轮径、横移和视觉更新参数按交接原要求留待实测。

## 主机验收

| 用例 | 可检查的通过条件 |
| --- | --- |
| 重瞄成功和超时 | 一次目标偏移触发新命令 ID，原 ID 不被重用。三个不同新帧达到现有阈值后才出现下爪输出。持续超界、过期和重复帧各自超时，计数为零。 |
| 微移成功和拒绝 | 合成目标从不可达变可达，只接受一条限幅微移，轮控输出不与 RPM 并发。过量、拒绝、丢确认、急停和假 `move_done` 均进入停止或有界重取景，禁止下爪。 |
| 垂直动作和持料 | 正常升降导致对准计数清空时，已授权的垂直段可等待本命令反馈。急停、失步、意外漂移、夹空及试提后滑落被识别。 |
| 放置和车载仓 | 旧确认、空仓取料、错色、错层、放置未确认和重复完成事件都不得改账或加分。对应有效反馈让现有货位逻辑只提交一次。 |
| 恢复和返航 | 重跑现有 11 项故障，再加观测重试成功/失败、LOST 恢复、链路恢复及限时返航。检查首个停机时刻、轮输出、货位账本、最终停车和重放一致性。 |
| 整轮 | 两个起点均通过主机任务与本车库存校验，日志区分内部动作和得分动作。之后 M5-2 用两个起点 × 两套任务码及三组故障，接入真实 Blender 工位图像与独立裁判。 |

## 和视觉优化仓库的衔接

对比基线为整车 `0582384` 和视觉优化 `8bbec74`。整车的冻结导入源为 `k230-continuous-sim` R40 和 R41 显示，另有归档资产。视觉优化仓来自 `k230worker-6ebd4c18` 的 `ops/k230-fps`。`k230_transport_mvp` 的模式与消息格式需要通过整车 v2 适配。见[整车导入清单](../../../IMPORT_MANIFEST.json)和[视觉优化导入清单](https://github.com/smartlotus/k230-vision-optimized/blob/8bbec746f399905bb75041c3bea1c85c7a641705/docs/UPSTREAM_IMPORT.json)。

| 领域 | 视觉优化仓的已有成果 | 整车集成方式 |
| --- | --- | --- |
| TopFace | 专项分支的单相机 1000 帧实测 10.84 FPS，USB 600 帧 8.42 FPS。已验证权重哈希与整车跟踪的 KModel 一致。 | 复用冻结权重、AI2D 和顶面中心解码、金样本和性能记录。M4-4 接到 `VisionAdapter`，用 v2 `V` 发 640×360 源图像像素。机构外参、工位平面和机械控制放在 F407。 |
| 行车定位 | CameraXY 专项直接回归光心 XY，a08 TCN4 中位误差 680 mm、P95 1951 mm，远场恢复 0/10。 | CameraXY 保留离线对照。比赛控制沿用 R37 冻结权重和 `K` 帧。F407 对轮式里程计与陀螺预测做视觉有界纠正，`Car_Step` 输出轮控和 `M` 权威任务状态。 |
| Blender | R2 工位视觉仿真三轮各 12 抓、12 放，使用预设底盘线路和几何夹取代理。 | 复用已归档场景、车体、地图与物料几何。轮控由现行 C 核心驱动实际视觉反馈。工位图像和接触证据接入后按 M5-2 做整轮判定。 |

参考[TopFace 板端记录](https://github.com/smartlotus/k230-vision-optimized/blob/b38864cf0fc11638a1943da17c98dfa878e0128e/docs/validation/topface-production-fps-20261116/README.md)、[CameraXY 离线交接](https://github.com/smartlotus/k230-vision-optimized/blob/ops/temporal-camera-v1-20261117/docs/temporal_camera/OFFLINE_HANDOVER.md)、[R2 Blender](https://github.com/smartlotus/k230-vision-optimized/blob/6066759eaaf4182d925e3fb02723bb7cec1e264f/research/car_sim/README.md)、[整车定位契约](../../contracts/localizer-update.md)和[整车双板协议](../../contracts/protocol-v2.md)。
