# 相机模型契约 v1

臂上相机把像素换成车体系里某个水平面上的点，以及反过来。F407 用它把 K 帧的像素投到地面做定位（M2-3），之后抓放对准也用它（M4-2）。C 实现在 `firmware/core/geom/camera.c`，Python 参照实现在 `host/ref/camera.py`，两者都只按本文件写。坐标系定义见 `docs/plan/02-architecture.md` 第 3 节。

## 1 符号

| 符号 | 含义 | 来源 |
| --- | --- | --- |
| (u, v) | 640×360 源图像素，u 向右，v 向下，像素中心在整数坐标上。K 帧里的整数是 0.1 像素，先除以 10 | K 帧 |
| fx, fy, cx, cy | 内参，单位像素，对应 640×360 源图 | `config/camera_arm.json` |
| k1, k2 | 径向畸变系数 | `config/camera_arm.json` |
| R_AC | 安装矩阵 `mount`，3×3，行优先 9 个数。把相机系向量换到臂系 | `config/camera_arm.json` |
| pivot | 云台转轴在车体系的位置 (pivot_x, pivot_y) | `config/vehicle.json` |
| r_cam | 转轴到光心的水平距离，沿臂方向 | `config/vehicle.json` 的 `arm.camera_radius_mm` |
| e_lat | 光心相对臂中线的横向偏移 | `config/vehicle.json` 的 `arm.camera_lateral_mm` |
| θ | 云台角，弧度，θ=0 臂指向车头，逆时针为正 | 机构反馈或配置的行驶视位 |
| h | 光心离地高度，mm | 机构反馈或配置的行驶高度 |
| z_p | 目标平面的高度，mm；地面是 0 | 调用方 |

**相机系 C。** +x 是图像向右，+y 是图像向下，+z 沿光轴指向镜头外。

**臂系 A。** 随云台转动。x_A = (cos θ, sin θ)，y_A = u(θ) = (−sin θ, cos θ) 是臂的指向，z_A 向上。臂系里的水平向量 a 换到车体系是 R(θ)·a，R(θ) = [[cos θ, −sin θ], [sin θ, cos θ]]。

**安装矩阵。** d_A = R_AC · d_C。它必须是旋转矩阵：各行两两正交、长度为 1、行列式为 +1，偏差不超过 1e-3。镜头垂直朝下、图像上方朝臂的外端时，R_AC = diag(1, −1, −1)。安装偏角、俯视带来的镜像和倾斜都在这个矩阵里。

**光心位置。** c_B(θ) = pivot + r_cam · (−sin θ, cos θ) + e_lat · (cos θ, sin θ)。

## 2 像素到归一化坐标（去畸变）

```text
xd = (u − cx) / fx          yd = (v − cy) / fy
畸变模型：xd = xn · s，yd = yn · s，s = 1 + k1·r² + k2·r⁴，r² = xn² + yn²
```

求逆用定点迭代，固定 8 次：初值 xn = xd、yn = yd；每次按当前 (xn, yn) 算 s，再令 xn = xd / s、yn = yd / s。任何一次 s ≤ 0.2 就失败。迭代完把 (xn, yn) 代回畸变模型，和 (xd, yd) 的差在任一分量上超过 1e-4 也失败。

## 3 像素到平面上的点

```text
d_A = R_AC · (xn, yn, 1)ᵀ
要求 d_A.z < −0.2（射线朝下），否则失败
要求 h − z_p ≥ 20 mm，否则失败
t   = (h − z_p) / (−d_A.z)
p_B = c_B(θ) + R(θ) · (t·d_A.x, t·d_A.y)
```

雅可比 J = ∂p_B / ∂(u, v)，2×2，单位 mm/像素，行优先 [∂x/∂u, ∂x/∂v, ∂y/∂u, ∂y/∂v]。用中心差分：在 (u ± 0.5, v) 和 (u, v ± 0.5) 各投一次，相减。四次投影有一次失败就整体失败。

## 4 平面上的点到像素

```text
a   = R(θ)ᵀ · (p_B − c_B(θ))
w   = (a.x, a.y, −(h − z_p))
d_C = R_ACᵀ · w
要求 d_C.z > 0，否则失败
xn  = d_C.x / d_C.z          yn = d_C.y / d_C.z
(xd, yd) 按第 2 节的畸变模型由 (xn, yn) 算出
u = fx·xd + cx               v = fy·yd + cy
inside = 0 ≤ u ≤ 639 且 0 ≤ v ≤ 359
```

`inside` 为假不算失败，像素照常返回。

## 5 有效性

模型有效的条件：fx、fy 大于 0；全部参数是有限数；安装矩阵满足第 1 节的旋转矩阵条件。配置里任何一项还是 `UNKNOWN` 时，板级配置给出全 0 的模型，`Cam_Valid` 返回假，定位器不做视觉更新。

## 6 接口

```c
typedef struct { float fx, fy, cx, cy, k1, k2; float mount[9]; } CameraModel;
typedef struct { float pivot_x_mm, pivot_y_mm, radius_mm, lateral_mm; } CameraArm;
typedef struct { float theta_rad, height_mm; } CameraView;

bool Cam_Valid(const CameraModel *m);
bool Cam_Undistort(const CameraModel *m, float u, float v, float *xn, float *yn);
void Cam_Distort(const CameraModel *m, float xn, float yn, float *u, float *v);
void Cam_LensBody(const CameraArm *arm, const CameraView *view, float out_xy[2]);
bool Cam_PixelToBody(const CameraModel *m, const CameraArm *arm, const CameraView *view,
                     float u, float v, float plane_z_mm, float out_xy[2]);
bool Cam_PixelToBodyJac(const CameraModel *m, const CameraArm *arm, const CameraView *view,
                        float u, float v, float plane_z_mm, float out_xy[2], float jac[4]);
bool Cam_BodyToPixel(const CameraModel *m, const CameraArm *arm, const CameraView *view,
                     float x_mm, float y_mm, float plane_z_mm, float out_uv[2], bool *inside);
```

C 用单精度，不用动态内存，不依赖 HAL。Python 参照实现用双精度，函数一一对应。

## 7 限制

- 畸变只有两项径向系数。镜头是鱼眼或畸变更大时，RB-5 的残差会超标，届时再扩模型。
- 光心高度 h 和云台角 θ 的零位由机构标定给出（M4-1、M4-2）。行驶视位用 `arm.drive_theta_deg` 和 `arm.drive_height_mm`。
- 滚动快门和运动模糊不在模型里；取帧延迟由 `camera_arm.latency_ms` 在定位器里补偿。
