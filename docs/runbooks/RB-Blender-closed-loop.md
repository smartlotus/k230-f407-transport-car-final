# Blender 行驶视觉闭环

此入口用于 M2-4 的 Blender 行驶段验证。主机使用当前固件核心、运动学车体和 K230 v2 运行时。每次曝光用运动学真值和臂上相机外参设置 Blender 相机，渲染冻结的灰道场景。RGB 图像经冻结 R37 浮点 ONNX 和 K230 的生产解码器生成像素点，经 K 帧送入 F407。真值仅用于渲染和包络裁判。

## 运行

用 Python、C 编译器、Blender 5.3 和 `requirements-host.txt` 中的 NumPy、Pillow、ONNX Runtime。试验边缘通道还需要 OpenCV。Windows 可以在 WSL 中运行 Python 和 GCC，`--blender` 指向 `/mnt/c/…/blender.exe`，`--out` 使用 WSL 可写的 Windows 挂载路径。

```sh
python -B tools/run.py sim blender --blender "$BLENDER" --zone 1 --edges --all-landmarks --out build/blender-zone1
python -B tools/run.py sim blender --blender "$BLENDER" --zone 2 --edges --all-landmarks --out build/blender-zone2
python -B -m host.tools.replay build/blender-zone1/round.tlm
```

每次运行使用新目录。输出有 `first.png`、最终曝光图 `current.png`、`result.json` 及带元数据的二级遥测 `round.tlm` 和 `round.tlm.json`。离开程序后可用同一固件版本逐字节重放遥测。

默认每 100 ms 渲染一帧、虚拟帧龄 90 ms，使用 CPU Cycles 4 samples、曝光 −2.6 EV，启用车道门限。首次曝光用三个点检查 Blender 与固件参考投影的一致性。结果记录场景和模型 SHA-256、实际渲染与定位修正次数、车体包络和最小净空。

## 对照

- `--blackout-ms 6300` 在虚拟时钟达到 6300 ms 后只让视觉发送空观测。运行仍走 v2 会话，预期在定位丢失后停车。
- `--edges` 用 RGB 直线和两侧颜色提取灰/黄及灰/场外边，在主机启用边类型 0、1。阈值只在冻结 Blender 场景内验证。
- `--all-landmarks` 让主机额外使用圆环中心和场地外角，便于与理想观测比较。
- `--no-lane-gate` 用于隔离车道不确定度门限的作用。该模式的跑完结果只作诊断。

两个起点在开启车道门限且同时使用实验边缘和全地标时均完成。只用默认 R37 观测时，车辆在转盘附近因定位不确定度停车。默认观测加实验边缘时能驶过该处，在后续路段停车。结果、输入哈希和精确重放计数见 [Blender 行驶证据](../../evidence/m2/blender-loop.json)。[原始记录包](../../evidence/m2/blender-loop-traces.zip) 包含相机样图、裁判结果、遥测和重放报告。

## 验收边界

此入口的二维码、工位观测、执行器和雷达复用主机夹具。训练场景中原有的固定障碍物不会渲染，避免与主机雷达选择的路线自相矛盾。路线每 10 ms 通过包络裁判，按规则把车道越界和启停区贴场地外沿分别记录。完整 M5-2 验收还需要 M5-1 任务状态机接入、真实渲染工位感知、MuJoCo 抓放及四轮与三项故障对照。现场参数以实测为准。
