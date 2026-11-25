# R37 无标识赛道关键点训练与仿真

以官方灰道的原有黄色区角点、启停区角点、工位圆环和场地角点作为地标。地图共 32 个点，现场无需放置标签。训练使用本机 CPU，模型为 36,764 参数的卷积骨干与热图/偏移头。

## 交付内容

- `models/` 中的 PyTorch 最佳和终轮 checkpoint、TorchScript、浮点和 uint8 ONNX、K230 KModel。nncase 2.11.0 Simulator 的 250 帧 F1 为 87.4%。量化与上板状态见 `kmodel-evaluation.json`。
- `assets/field_keypoints/` 中的训练图像来源包、独立 Blender 转移验证集与俯视纹理。训练/验证/测试分区以数据包内的整条轨迹为单位。
- `evidence/` 中的学习曲线、评估、预先声明的仿真相机轨迹、RGB、投影标签、每 100 ms 的估计结果和验收记录。
- `research/field_keypoints/` 中的数据、训练、导出、地图匹配和仿真源码。所附 STM32 源文件用于在 PC 上调用现有融合器。
- 电控接入看 [亚博十轴 IMU 接入说明](research/field_keypoints/YAHBOOM_IMU.md) 和 `yahboom_imu.c/.h`。

## 训练和导出

本地训练使用 500 张既有 Blender 训练图像与 1,400 张现有地图纹理投影变体。模型的三个输出区段是四类热图 logits，以及按类配对的 X/Y 亚像素偏移。输入为 RGB NCHW，640×360 到 160×90 后上下各填 3 行 114。KModel 输入是 uint8，内部执行一次 ÷255。TorchScript 和 float ONNX 输入为 float32 的 [0,1]。

阈值 0.45 由 250 张验证图像选择，正式测试保留 10 条原始 Blender 路线与 4 条额外路线。像素命中以类别相同且距离 ≤4 px 为准。

| 数据 | F1 | 正确匹配点误差 P95 |
| --- | ---: | ---: |
| A08 250 张独立测试图像 | 88.0% | 1.63 px |
| 独立高分辨率 Blender 源图，100 张 | 96.1% | 1.15 px |

原留出路线中圆环和外边界角点很少。374 张单独新渲染图像组成四条回放路线，覆盖工位圆环和长灰道。西侧圆环点 F1 99.3%，南侧圆环点 F1 65.3%，南侧曝光与少量遮挡条件仍需补数据。场地角点泛化待验证。

地图匹配根据纯视觉点几何生成候选，拒绝重复外观造成的同样合理候选。250 张测试中，从小范围位置与航向先验出发，100 帧匹配通过，接受帧位置 P95 为 14.3 mm，未记录超过 80 mm 或 12° 的错配。同图冷启动 0 帧获准，100 帧因多个相似解拒绝。其余无足够点或解算失败。此处先验是离线限定范围的扰动测试，动态回放使用 STM32 C 状态作为实时先验。

## Blender CPU 仿真复核

证据中的正常曝光为 `-2.6 EV` 相对该 Blender 场景原始亮度，具体曝光和 8 samples 均为仿真假设。原亮度版本作过曝压力对照，三个路径无法放行，西侧圆环仍可定位。两次渲染保留同一模型权重。亚博数据表的典型加速度及角速度噪声用于设定模拟量级，零偏值和相机参数均需实测。整段回放采用预设的平滑轨迹，首帧位置和航向为已知起点条件，后续定位只使用相机和 IMU 输入。

| 场景 | F407 接受视觉修正 | 融合位置 P95 | 相同运动的纯惯导 P95 | 定位有效性 |
| --- | ---: | ---: | ---: | --- |
| 蓝区局部往返 | 69 | 2.6 mm | 229.1 mm | 启动后连续有效 |
| 南侧圆环往返 | 47 | 9.6 mm | 118.7 mm | 启动后连续有效 |
| 西侧圆环往返 | 49 | 3.4 mm | 109.4 mm | 启动后连续有效 |
| 东侧长灰道往返 | 22 | 全时段 1,676 mm | 2,023 mm | 2.91 s 触发失效，最长无有效校正 17.47 s |

西侧圆环主动屏蔽 14 次相机采样时，1.61 s 首次失效。另测未校零偏的假设，西侧附近融合 P95 上升至 22.2 mm。焦距、相机与车体变换和 IMU 温漂都待车上量测。此处回放不驱动车体，触发失效的路径代表应停车，不将预设轨迹抵达视为闭环回库成功。

### 下一轮仿真建议

优先把底盘编码器速度和陀螺仪航向引入东侧灰道，用同一套相机与障碍比较三组合成传感器：视觉+IMU、轮速+IMU、三者融合。按启动、进入灰道、回到下一可见地标和停车四段量测横向误差、航向偏差、恢复耗时及误接收。再在蓝区和两个工位上保留同一几何测低光、高亮饱和、反光和遮挡。南侧工位添加多视角实拍标注，补齐有效圆环样本后，用整次走车作留出。真实底盘制动、打滑及通信时延通过台架采样确认后，再决定有效续航窗口。

## 复现

解压根目录中安装 `research/field_keypoints/requirements-r37.txt`。本次 PyTorch 使用 CPU wheel。Windows 的 C 仿真入口使用 Ubuntu-24.04 WSL GCC，Linux 可直接调用 GCC。

Bash 示例，PowerShell 可把参数放在同一行。

```bash
data=(--mask assets/r2/field/field_mask.png --preview assets/field_keypoints/field_preview.png \
      --pilot assets/field_keypoints/pilot-a08.zip --smoke assets/field_keypoints/smoke-r1.zip)
python -B research/field_keypoints/train.py "${data[@]}" --out results/retrain
python -B research/field_keypoints/simulate.py "${data[@]}" --weights models \
      --scene assets/r2/field/field_gray_v1.blend --reuse-render evidence/normal \
      --exposure-offset=-2.6 --render-samples 8 --fault-track west-ring-return --out results/replay
python -B research/field_keypoints/verify_results.py models/training-evaluation.json results/replay/simulation.json
```

把 `--reuse-render evidence/normal` 替换为 `--blender <程序路径>` 可重新渲染。量化复现使用 [nncase 2.11.0](https://github.com/kendryte/nncase/releases/tag/v2.11.0) 与对应 KPU 插件，随后运行 `compile_kmodel.py`。板端还需建立实际相机标定、场地坐标到导航坐标变换、可信运动先验和 CanMV 适配，再验证 FPS、视野覆盖与实际定位误差。
