# Blender 原料工位闭环

入口调用正式 K230 v2 运行时、TopFace 解码器和 F407 `Car_Step`。Blender 导入原始 GLB 物料并按机构当前位姿拍摄。冻结浮点 ONNX 使用输出合同规定的 BGR 均值和标准差。检测结果经 `VisionAdapter` 和串口 `V` 帧进入 F407，不使用台架真值作为观测。

## 运行

在已安装 Blender 5.3、GCC，以及 `requirements-host.txt` 中 NumPy、Pillow、OpenCV、ONNX Runtime 的环境运行。Windows 可从 WSL 调用 Windows Blender，输出目录须在 Windows 已挂载路径下。

```sh
PYTHONPATH=.:k230 python -B -m host.sim.blender.workcell_closed_loop \
  --blender "$BLENDER" --zone 2 --task '152+312+215+123' --clamp-tolerance-mm 2 --out build/workcell-red
PYTHONPATH=.:k230 python -B -m host.sim.blender.workcell_closed_loop \
  --blender "$BLENDER" --zone 2 --omit-block --clamp-tolerance-mm 2 --out build/workcell-empty
PYTHONPATH=.:k230 python -B -m host.sim.blender.workcell_closed_loop \
  --blender "$BLENDER" --zone 2 --task '152+312+215+123' --render-drive --clamp-tolerance-mm 2 --out build/workcell-drive
```

每组运行使用新输出目录。输出包括第一张工位图 `pickup-first.png`、最后一张曝光图 `current.png`、遥测及重放报告、逐帧感知和独立接触验收的 `result.json`。`--render-drive` 额外启用 Blender 行驶场景、冻结 R37、RGB 边缘和全地标。该模式保留 F407 的车道门限。

2 mm 是台架闭爪时的平面残差门限，取独立几何裁判 4 mm 横向上限的一半。下爪阶段保持 2.5 px。两段各自累积新帧。零值使用像素门限，适用于对照复现。红块通过组合行驶与取料验证。黑块在当前曝光的近光轴姿态漏检，诊断记录随[验收数据](../../evidence/m5/blender-pickup.json)和[遥测及样图](../../evidence/m5/blender-pickup-traces.zip)归档。

## 黑块复核

起点 1 的黑块在两档曝光下能识别，但初次低位复核超过 2 mm 闭爪门限。仿真可用 `--close-reaim-limit-mm 4` 允许一次微调。夹爪保持张开，机构先沿升降轴返回行驶高度。确认到位且静止后才调整水平位置。第二次下爪和闭爪都需要重新取帧，沿用原门限。超出重瞄范围或再次出现低位偏差时停止抓取。该功能默认关闭，启用所用的尺寸和距离须经实车标定。

```sh
PYTHONPATH=.:k230 python -B -m host.sim.blender.workcell_closed_loop \
  --blender "$BLENDER" --zone 1 --task '521+231+125+312' --exposure -1.4 \
  --clamp-tolerance-mm 2 --close-reaim-limit-mm 4 --out build/workcell-black
```

−1.4 EV 试验通过，独立接触判据测得 2.18 mm 横向误差并确认试提 10 mm。−2.6 EV 在允许的一次微调后仍超过闭爪门限，停止且得分为零。两组均精确重放。

[黑块验收记录](../../evidence/m5/close-view-reaim.json) · [前后对照遥测和样图](../../evidence/m5/close-view-reaim-traces.zip)

## 加工区首层放置

`process_closed_loop` 将 Blender 图像接入 K230 的环位识别和冻结 TopFace，经 v2 串口进入 F407。对准前，F407 在稳定停靠位接收三张不同帧号的环位观测，用环平面求出目标关节位姿。夹持物料可能在对准后遮住环，机构回读到位后才下爪和开爪。F407 抬到检查高度后再次等待三张符合环位和颜色的新帧，再写入放置记录。

台架复用原始场地和物块 CAD。圆环先用完整轮廓识别，也允许用图像中的圆候选和多圈细笔画确认不连续印线。环号用台架标定的像素范围绑定。每个相机姿态和载荷位置用 Blender 渲染，静止期间沿用那张图像，按相机时钟发送连续帧。车身位姿来自主机运动学，原料、车载仓、二维码、雷达和机构反馈沿用主机夹具。落点判据用放手时的实际关节和车身反馈计算落点对环心的误差，释放采用低间隙竖直落下模型。真实机构的动态和光照仍需现场试验。

```sh
export PYTHONPATH=.:k230:host/sim/blender/k230_transport_mvp
python -B -m host.sim.blender.process_closed_loop \
  --blender "$BLENDER" --out build/process-ring1
python -B -m host.sim.blender.process_closed_loop \
  --blender "$BLENDER" --case missing --out build/process-missing
python -B -m host.sim.blender.process_closed_loop \
  --blender "$BLENDER" --case offset --out build/process-offset
python -B -m host.sim.blender.process_closed_loop \
  --blender "$BLENDER" --case unreachable --out build/process-unreachable
```

当前名义停靠位用于 1 号环。2、3 号环采用各自的停靠位。车辆只在夹具收回且确认未持料时换位。驶入时按名义航向平移，到位后转向。返回时反序执行，回到名义停靠位才切换工位。放置和后续取回所用的同一组环位偏移也经过两次主机整轮验证。台架配置保留车道定位门控，环位扫掠用已审核净空和最大方向的位置不确定度。板端默认关闭该配置，启用前需实测机构和工位参数。

从两个起点分别验证 2、3 号环。3 号环旧候选会在持料时遮挡环面，最终偏移采用场地 X 正向 90 mm、Y 负向 5 mm、航向减 22°。独立裁判逐样本检查了 2、3 号环的正反向扫掠。以下命令可复现，`--zone` 取 1 或 2。

```sh
python -B -m host.sim.blender.process_closed_loop \
  --blender "$BLENDER" --case redock --slot 2 --zone 2 --out build/process-dock2
python -B -m host.sim.blender.process_closed_loop \
  --blender "$BLENDER" --case redock --slot 3 --zone 2 --out build/process-dock3
```

[独立净空和落点](../../evidence/m5/process-docks.json) · [停靠遥测和真值轨迹](../../evidence/m5/process-docks-traces.zip)

[加工区验收记录](../../evidence/m5/process-ring.json) · [原始图像与遥测](../../evidence/m5/process-ring-traces.zip)

## 加工区连续放置与取回

`process_batch` 把两次加工区访问串起来。每次实际松爪后，按仿真车身与关节反馈把 CAD 物块留在场景里。后续的圆环观察、放置复核和取回会看到场景中尚未取回的相邻物块。F407 用颜色和已知环位约束选件，分别确认下爪和闭爪。独立几何裁判验证对向夹持和 10 mm 试提后，仿真才从环位移走物块。缺件对照在取回前移走目标，同时保留邻件。

```sh
export PYTHONPATH=.:k230:host/sim/blender/k230_transport_mvp
python -B -m host.sim.blender.process_batch \
  --blender "$BLENDER" --zone 2 --out build/process-batch
python -B -m host.sim.blender.process_batch \
  --blender "$BLENDER" --zone 2 --case missing-retrieval --out build/process-batch-missing
```

本台架用 235 mm 复核高度和 153 mm 取回时的光学高度，保留用户给出的 100 mm 镜头到夹持中心垂直距离。1 号环也采用了测试专用的停靠偏移，缩短滑台伸出距离。场地、车体和机构其余尺寸沿用模型值。驱动定位、原料区、车载仓、暂存区和机构反馈沿用主机夹具。加工区视觉取回默认关闭。

备选观察高度在加工区配置中启用。松爪后的首个观察位到位并等待 900 ms 仍无合格结果时，夹具保持打开，只移动升降轴到 185 mm 重新取帧。取回首次观察无合格结果时，可在车身停稳、夹具收回并确认空载后下降到该环位的备选高度。此仿真配置对 1、2、3 号环分别用 290、315、290 mm。取得颜色和环位匹配的观测后，夹具先抬回行驶高度，再对准并执行下爪。闭爪沿用原门限和试提判据。两次观察都失败时，保留原超时停车行为。

起点 2 的任务码 `152+312+215+123` 完成两批各三次加工区放置和取回，126.73 秒回到终态。起点 1 的另一组任务码完成三次放置和一次取回，第二次取回在闭爪前被对准门限拦下。缺件对照超时停车，期间未发出闭爪指令。

[批次基线和失败样本](../../evidence/m5/process-batch.json) · [备选视角验收记录](../../evidence/m5/process-view-retry.json) · [图像与遥测](../../evidence/m5/process-view-retry-traces.zip)

3 号环首次远拍得到的中心在该失败样本中偏差 4.88 mm，185 mm 中间视角的同一物块中心偏差 0.49 mm。2 号环先在行驶高度尝试对准，到位后等待 900 ms 仍无合格对准就改用 235 mm 视角。若取回时已换过观察高度，直接用中间视角。这个配置的松爪复核备选高度为 205 mm，取回的首次备选高度按环位分别为 290、210、290 mm。对应环位在行驶高度完成水平瞄准，再只走升降轴到观察位。若需修正，先抬回行驶高度并确认到位，再改方位角或滑台。中间视角须有新的稳定帧才能允许下爪，闭爪仍要用下爪后新取得的三张稳定帧验证。缺件和重复帧对照分别检查进夹取前和中间视角时的停车行为。

在同一轮测试渲染行驶与工位视觉时，加上 `--render-drive`。这个模式用 Blender 场地图像和冻结 R37 生成定位输入，并用独立裁判逐周期检查底盘包络和最终停靠位置。二维码、雷达、原料、车载仓、暂存区和执行器反馈由主机夹具提供。

```sh
python -B -m host.sim.blender.process_batch \
  --blender "$BLENDER" --zone 2 --task 152+312+215+123 --render-drive \
  --out build/process-with-drive
python -B -m host.sim.blender.process_batch \
  --blender "$BLENDER" --zone 2 --case repeated-aim --out build/process-repeated-aim
python -B -m host.sim.blender.process_batch \
  --blender "$BLENDER" --zone 1 --case drive-blackout --out build/process-drive-blackout
```

四种起点和任务码组合均通过加工区两批裁判。接入渲染行驶后，起点 2 在 121.88 秒内完成该台架整轮。起点 1 完成第一批后，在第二批黑块放置复核停车。用这次的遥测恢复了车身和相机姿态，215 mm 辅助视角可识别该黑块。缺件、重复帧和行驶黑屏三个对照均在当轮安全停车。

[中间视角验收记录](../../evidence/m5/process-aim-view.json) · [图像与遥测](../../evidence/m5/process-aim-view-traces.zip)

## 原料转盘两批联试

`--render-raw` 从场地 Blender 转盘和物块 CAD 生成原料区画面。每批三块在进站时按任务码装入三个杯位，随后按固定转向运转。台架的原料区停靠位沿 x 轴偏移 −45 mm，杯位半径为 120 mm，每次纯转动 120 度用 2 秒，每次停歇 3.1 秒。F407 从经冻结 TopFace 的像素观测选件，水平瞄准后在 260 mm 观察位重新对准，并在 238.646 mm 闭爪高度使用新帧验证。

独立裁判检查闭爪时仍处于同一停歇窗、两侧夹指抓住同一件物料，并完成 10 mm 试提。试提通过后，渲染器才移除转盘上的那一件物料。二维码、雷达和执行器反馈仍由主机夹具提供，转盘参数和停靠位置须经实车复核。

```sh
python -B -m host.sim.blender.process_batch \
  --blender "$BLENDER" --zone 2 --task 152+312+215+123 --render-raw \
  --out build/process-with-raw
python -B -m host.sim.blender.process_batch \
  --blender "$BLENDER" --zone 2 --case raw-short-dwell --out build/raw-short-dwell
```

起点 2 的两批原料和加工区联试在 150.77 秒完成，6 次原料抓取全部通过裁判。起点 1 已通过首批 3 次原料抓取和 3 次加工区放置，在随后的加工区取回停车。925 ms 停歇的对照在闭爪前停止。工作区联试的松爪复核备选高度采用 215 mm。

[原料转盘验收记录](../../evidence/m5/raw-batch.json) · [图像与遥测](../../evidence/m5/raw-batch-traces.zip)

## 车载仓几何联试

`--physical-carrier` 启用原料渲染和三个模拟仓位。仓底中心在车体坐标中分别是 (−100, 65, 81)、(−100, −10, 81)、(−100, −85, 81) mm，来自归档台架。F407 用当前机构几何解算方位角与滑台，按原料或加工区抓取高度计算松爪位置。车载仓再取的夹持中心比仓底高 30 mm。

台架保留物块在原抓取时相对夹爪的偏移，并按实际关节回读计算入仓落点。只有仓位为空且落点误差不超过 4 mm 才登记入仓。再次夹取须经独立对向接触和试提检查，载荷及接触回读由主机夹具提供。

```sh
python -B -m host.sim.blender.process_batch \
  --blender "$BLENDER" --zone 2 --task 152+312+215+123 --physical-carrier \
  --out build/process-with-carrier
```

两个起点各完成 12 次入仓、12 次再取，最大入仓误差分别为 2.78 和 3.92 mm。将 1 号仓的目标在 x 方向偏移 8 mm 后，裁判拒绝登记该次入仓。

[车载仓验收记录](../../evidence/m5/carrier-batch.json) · [图像与遥测](../../evidence/m5/carrier-batch-traces.zip)

## 暂存区平放与码垛

`--render-buffer` 同时启用原料转盘和车载仓台架。暂存区按每个环位的短停靠路径靠近，入场和离场沿用标称停靠位。底层从圆环观测求放置目标；上层先用三张新的同色下层顶面观测求支撑中心。400 mm 视角在 900 ms 内未确认支撑时，夹爪保持夹持，只降低升降轴到 325 mm，取得新观测后先回到行驶高度再调整水平关节。控制器在松爪后再拍摄物块验证颜色和环位。

暂存区裁判从底盘和关节反馈、夹持时实际偏移计算落点。底层按赛场环线评分，上层核对同色支撑、最多 8 mm 的偏心和 60 mm 层高。缺下层对照在上层目标识别前移走对应物块。其余仓位仍保留在场景中。

```sh
python -B -m host.sim.blender.process_batch \
  --blender "$BLENDER" --zone 2 --task 152+312+215+123 --render-buffer \
  --out build/process-with-buffer
python -B -m host.sim.blender.process_batch \
  --blender "$BLENDER" --zone 2 --case missing-support --out build/buffer-missing-support
```

工作区联试中，两个起点均完成 6 次原料抓取、12 次入仓和再取、6 次加工区放置和取回、以及暂存区的 3 次底层平放和 3 次上层码垛。使用主机行驶观测时，起点 2 用时 176.07 秒，起点 1 用时 183.90 秒，后者超出整轮限时。缺下层对照在保持载荷的状态下停车，只发出一次降低观察高度的升降命令。三轮遥测均逐周期精确重放。

[暂存区验收记录](../../evidence/m5/buffer-stack.json) · [图像与遥测](../../evidence/m5/buffer-stack-traces.zip)

## 整轮闭环矩阵

同时启用 `--render-drive --render-buffer --render-qr`。F407 通过同一个 `Car_Step` 执行扫码、行驶、两个批次的抓放和最后返程。K230 运行同一套任务模式和 UART 收发逻辑。行驶和工位推理沿用冻结模型。二维码由 Blender 渲染，OpenCV 提供主机图像解码，K230 的任务码解析和连续帧确认后才向 F407 发送结果。板面采用规则规定的 80 mm 图案，侧视角和焦距使用仿真假设。实车俯视相机的读码姿态仍需标定。

```sh
export PYTHONPATH=.:k230:host/sim/blender/k230_transport_mvp
for zone in 1 2; do
  for task in 152+312+215+123 521+231+125+312; do
    python -B -m host.sim.blender.process_batch \
      --blender "$BLENDER" --zone "$zone" --task "$task" \
      --render-drive --render-buffer --render-qr --out "build/round-$zone-$task" || exit
  done
done
python -B -m host.sim.blender.process_batch \
  --blender "$BLENDER" --zone 1 --task 521+231+125+312 \
  --render-drive --render-buffer --render-qr --case drive-blackout --out build/round-drive-blackout
for fault in raw-short-dwell missing-support; do
  python -B -m host.sim.blender.process_batch \
    --blender "$BLENDER" --zone 2 --task 152+312+215+123 \
    --render-drive --render-buffer --render-qr --case "$fault" --out "build/round-$fault" || exit
done
```

工位和行驶联试用 175 mm 的备选松爪复核视角，上层对应加高 60 mm。加工区 2 号环的取回搜索备选高度为 190 mm。复核保持原有颜色匹配、几何约束和连帧门槛。独立裁判检查 6 次原料抓取、6 次加工区放置与取回、12 次入仓与再取、6 次暂存区放置、车体轮廓与停车位置。整轮上限为 180 秒，原料转盘停歇、雷达回执和执行器反馈属于主机仿真条件。

圆环部分的主机图像适配器先在整像素网格验证印刷线。三条有效同心线无法同时确认时，改用半像素网格。补采仍需实拍像素提供同样的暗线对比与方向覆盖，环位和连续帧判据沿用 K230 和 F407 的逻辑。

原先漏检的 1 号环画面可找到 4 条独立同心线。抹除该环后，同一图像上的另外两个环无法冒充该目标。此前验收用的 31 张圆环图像经复跑，目标中心与原记录均相差不超过 2 像素。

整轮配置的短停靠速度为 130 mm/s。加工区 1 号环采用 200 mm 搜索高度和 185 mm 瞄准高度，暂存区上层备用观察高度为 275 mm。

加工区闭爪前若近拍与目标存在小幅偏差，控制器先抬升再调整水平关节。抬升后用新的同色、同环位观测复核目标，保留已确认的近拍修正。下爪后重新采集三帧并通过 2.4 mm 门槛才允许闭爪。近拍仍冲突时停车。车载板端配置保持关闭，待机构和相机外参实测后启用。

| 起点 | 任务码 | 用时（秒） | 车道最小净空（mm） | 停车最小余量（mm） |
| --- | --- | ---: | ---: | ---: |
| 1 | `152+312+215+123` | 177.34 | 19.93 | 2.24 |
| 1 | `521+231+125+312` | 178.25 | 20.03 | 2.31 |
| 2 | `152+312+215+123` | 172.19 | 20.20 | 2.31 |
| 2 | `521+231+125+312` | 171.38 | 20.17 | 2.34 |

四组用同一份配置。每轮完成 12 次场地抓取、12 次场地放置、同色码垛和完整返程。码垛最大偏心 3.42 mm，最长连续静止 12.03 秒。行驶视觉断流和短停歇分别在越界和闭爪前停车。缺少支撑的对照停车时保持夹持。七份遥测均精确重放。

解压任意跑次的 ZIP，将 `round.tlm` 和 `round.tlm.json` 留在同一目录，运行 `python -B -m host.tools.replay <目录>/round.tlm`。JSON 清单记录每份文件的 SHA-256。[整轮验收记录](../../evidence/m5/blender-round.json) · [整轮图像与遥测](../../evidence/m5/blender-round-traces)

## 验收边界

单原料块台架选择近光轴的夹取姿态，任务码由主机夹具提供。整轮使用 `--render-qr` 时，由 Blender 提供码板图像。原料台高度来自 Blender 场地，夹持中心比镜头低 100 mm 来自用户。逐帧渲染排除训练场景中已烘焙的物块。独立裁判用仿真夹爪位姿和 CAD 计算夹指对向接触与试提有效性。雷达回执和机构反馈由主机夹具驱动。赛场工位尺寸、台面承托、接触动力学、采集帧龄和实际照明须经实车验收。

## 带种子的整轮矩阵

上面“整轮闭环矩阵”的四轮结果来自 Windows 上的一条确定性轨迹，在 macOS arm64 上不能复现。原因和量测见[稳健性记录](../../evidence/m5/blender-robustness.json)和[修订第 19 节](../plan/07-revisions.md)。现在的口径是带渲染种子的矩阵：

```sh
export PYTHONPATH=.:k230:host/sim/blender/k230_transport_mvp
python -B -m host.sim.blender.round_matrix --blender "$BLENDER" --out build/round-matrix \
  --zones 1,2 --tasks 152+312+215+123,521+231+125+312 --seeds 0,1,2 --jobs 2 --json build/round-matrix.json
python -B -m host.sim.blender.round_matrix --summarise build/round-matrix
```

一轮在这台机器上要 10–20 分钟。已有 `result.json` 的组合会跳过。每行给出是否通过、用时、夹持偏心和入仓偏心的最大值、车道和停车余量、取回时用过的视位高度、没通过的原因。

单轮入口 `process_batch` 的新选项：`--seed N` 选渲染噪声样本（不给时用场景自带的种子）；`--radar-scan-ms N` 设雷达设备模型的扫描时长；`--ladder 350,185,235` 是加工区取回的高度梯，空串关闭；`--set 键=值` 在全部内置配置之后覆盖一项。

渲染进程不再保留上一帧的场景数据，同一个请求在任何时候都得到同一张图。

2026-11-26 在 macOS arm64 上 12 轮里 7 轮通过，各轮的数值和没通过的原因在稳健性记录里。这是没有调过任何门限的结果。
