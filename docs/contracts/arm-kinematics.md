# 机构运动学契约（arm kinematics）

符号沿用 `docs/contracts/camera-model.md`：云台角 θ（θ=0 臂指向车头，逆时针为正），臂方向 u(θ) = (−sin θ, cos θ)，横向 n(θ) = (cos θ, sin θ)，导轨伸出量 s，光心离地高度 h。

**几何量** `ArmGeom`：`pivot`（云台轴在车体系的位置）、`r_cam`（轴到光心）、`tcp_out`（光心到夹持中心沿臂方向的距离，s = 0 时）、`tcp_lat`（夹持中心相对臂中线的横向偏移，新配置量 `arm.tcp_lateral_mm`，初值 0，`ASSUMED`）、`tcp_below`（夹持中心比光心低多少）。

**正解**

```text
r      = r_cam + tcp_out + s
tcp_B  = pivot + r·u(θ) + tcp_lat·n(θ)
高度    = h − tcp_below
```

自检点：pivot = (79.05, 33)，r_cam = 180，tcp_out = 15，tcp_lat = 0：θ = −90°、s = 0 → (274.05, 33)；θ = 0、s = 10 → (79.05, 238)。

**逆解** 给定车体系里的目标点 p：

```text
d  = p − pivot            ρ² = |d|²
ρ² ≤ tcp_lat² → TOO_CLOSE
r  = sqrt(ρ² − tcp_lat²)
θ  = wrap(atan2(d.y, d.x) − atan2(r, tcp_lat))
s  = r − r_cam − tcp_out
```

然后按行程判断，顺序固定：θ 不在 [`yaw_min`, `yaw_max`] → `YAW_LIMIT`；s < `slide_min` → `SLIDE_SHORT`；s > `slide_max` → `SLIDE_LONG`；否则 `OK`。无论哪种结果都输出算出的 θ 和 s（`TOO_CLOSE` 时 r 在 sqrt 前截到 0，输出保持有限）。

**不可达时的底盘建议**：把 θ 截到行程内、s 取行程中点，算出这时的夹持中心 q，建议的车体系位移 m = p − q（底盘按 m 平移后目标落在行程中段）。`OK` 时 m = 0。

**夹持中心的像素**：夹持中心和相机都装在臂上，所以它在图像里的位置只取决于 s 和高度差，不随 θ 变：

```text
(u, v) = Cam_BodyToPixel(相机模型, 视位 {θ, h}, tcp_B(θ, s), 目标平面高度 z_p)
```

这是把夹持中心竖直投到目标平面上的那个点在图像里的位置；`tcp_below` 不参与这个投影，它只决定下爪的高度。对准的目标是让被观测目标的像素落到这个像素上。

**接口**

```c
typedef struct { float pivot_x_mm, pivot_y_mm, r_cam_mm, tcp_out_mm, tcp_lat_mm, tcp_below_mm; } ArmGeom;
typedef struct { float yaw_min_rad, yaw_max_rad, slide_min_mm, slide_max_mm; } ArmReach;
typedef enum { ARM_OK, ARM_TOO_CLOSE, ARM_YAW_LIMIT, ARM_SLIDE_SHORT, ARM_SLIDE_LONG } ArmSolveStatus;

void Arm_Tcp(const ArmGeom *g, float theta_rad, float slide_mm, float out_xy[2]);
ArmSolveStatus Arm_Solve(const ArmGeom *g, const ArmReach *reach, const float target_xy[2],
                         float *theta_rad, float *slide_mm, float base_move_xy[2]);
bool Arm_TcpPixel(const ArmGeom *g, const CameraModel *cam, const CameraArm *cam_arm,
                  float theta_rad, float height_mm, float slide_mm, float plane_z_mm,
                  float out_uv[2], bool *inside);
```

单精度，无动态内存，不含 HAL。Python 参照 `host/ref/arm_kin.py` 独立写，双精度。
