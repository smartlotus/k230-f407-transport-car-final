# 对准器契约（aligner）

机构停在观察位，K230 给出目标在臂上相机里的像素。对准器把它变成机构目标（云台角和导轨伸出量），并判断"夹持中心已经在目标正上方"。它不发指令、不管流程，只是每个周期给出证据。

**输入**

```c
typedef struct {
    uint32_t transfer_id;      /* 本次抓放的编号 */
    VisionMode mode;           /* 期望的观测模式 */
    VisionStation station;
    uint8_t target_id;         /* 期望的目标（颜色或槽位），0 表示不限 */
    float plane_z_mm;          /* 目标平面离地高度（物料顶面或圆环所在平面） */
    float grip_lift_mm;        /* 下爪时的光心高度 */
    float gap_mm;              /* 下爪前的夹爪开度 */
} AlignTask;

typedef struct {
    float tol_px;              /* 初值 2.5 */
    uint8_t frames;            /* 连续满足的帧数，初值 3 */
    uint32_t max_age_ms;       /* 观测的最大年龄，初值 175 */
    float max_step_px;         /* 相邻两帧目标像素的最大跳变，初值 40；超过就重新计数 */
} AlignConfig;
```

每周期另外给：最新的 V 观测（`VisionObservation`）、机构反馈（`ArmFeedback`）、当前时刻、相机模型、`CameraArm`、`ArmGeom`、`ArmReach`。

**每周期的处理**

1. 观测可用的条件，全部满足才往下走，否则本周期没有证据（返回假），连续计数清零：`valid`、`has_pixels`、不是仿真帧、相机是臂上相机（`camera_id == VISION_CAMERA_ARM`）、`now − received_ms ≤ max_age_ms`（无符号回绕安全减法）、模式和工位与任务一致、`target_id` 与任务一致（任务的为 0 时不比）。机构反馈 `valid` 为假时同样返回假。`Cam_PixelToBody` 或 `Arm_TcpPixel` 投影失败时同样返回假并清零。
2. 视位取机构反馈：θ = `actual.yaw_deg` 换成弧度，h = `actual.lift_mm`。目标在车体系的位置 p = `Cam_PixelToBody`(相机模型, CameraArm, 视位{θ, h}, 观测像素, `plane_z_mm`)；失败则返回假、计数清零。
3. `Arm_Solve`(p) 得到状态、θ*、s*、底盘位移建议。
4. 夹持中心像素 c = `Arm_TcpPixel`(当前 θ, h, 反馈里的 `slide_mm`, `plane_z_mm`)；像素误差 e = 观测像素 − c。
5. 连续计数：这一帧的 `frame_id` 和上一次计入的不同时才更新。满足"|e| ≤ `tol_px`、机构不在动（`moving` 为假）、`stable` 为真、与上一次计入的帧的目标像素相差不超过 `max_step_px`"则加一；跳变超限时这一帧作为新的起点，计 1 还是 0 取决于它自己是否满足前三条；其余情况清零。`transfer_id` 变化时计数、上一帧像素/帧号、`alignment_frame_id` 全部重置。
6. 输出（返回真）：

```c
typedef struct {
    ArmSolveStatus reach;       /* 第 3 步的状态 */
    GripperPose target;         /* yaw = θ*（度），slide = s*，lift = grip_lift_mm，gap = gap_mm；reach 不是 OK 时仍然填 */
    float base_move_mm[2];      /* reach 不是 OK 时的车体系位移建议，否则 0 */
    float error_px[2];          /* e */
    uint8_t streak;             /* 当前连续计数 */
    bool aligned;               /* reach 为 OK 且 streak ≥ frames */
    uint32_t target_frame_id;   /* 算出 target 用的那一帧 */
    uint32_t alignment_frame_id;/* 最近一次计入连续计数（streak 变 ≥1）的帧；没有则 0 */
    uint8_t camera_id;
} AlignResult;
```

`aligned` 只在 `reach` 为 `OK` 时可能为真。

当调用者显式提供正的 `AlignTask.planar_tol_mm` 时，单帧残差门限在目标平面上判定。使用第 2 步投影得到的目标位置减去 `Arm_Tcp` 给出的实际夹爪平面位置，按毫米比较两者的欧氏距离。零值沿用像素门限。两种模式都输出像素残差，`AlignResult.within_tolerance` 是当前一帧的残差判据。调用者切换模式或移动相机后需清空已有对准计数。

**接口**

```c
typedef struct { ... } Aligner;   /* 连续计数、上一帧像素和帧号、当前 transfer_id */
void Aligner_Reset(Aligner *a);
bool Aligner_Step(Aligner *a, const AlignConfig *cfg, const AlignTask *task,
                  const VisionObservation *obs, const ArmFeedback *arm, uint32_t now_ms,
                  const CameraModel *cam, const CameraArm *cam_arm,
                  const ArmGeom *geom, const ArmReach *reach, AlignResult *out);
```

单精度，无动态内存，不含 HAL。Python 参照 `host/ref/aligner.py` 独立写，双精度。
