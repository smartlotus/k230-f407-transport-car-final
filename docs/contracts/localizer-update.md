# 定位器视觉更新契约 v1

F407 用 K 帧里的关键点像素修正位姿。输入是一帧 K、当前定位器状态和相机模型；输出是接受或拒绝，以及接受时对位姿、协方差和位姿历史的修正。C 实现在 `firmware/core/est/loc_update.c`，Python 参照实现在 `host/ref/loc_update.py`，两者都只按本文件写。坐标系见 `docs/plan/02-architecture.md` 第 3 节，相机模型见 `docs/contracts/camera-model.md`，K 帧见 `docs/contracts/protocol-v2.md` 第 6 节。

记号：位姿 p = (t, ψ)，t = (x, y)，N 系，mm 和弧度。R(ψ) = [[cos ψ, −sin ψ], [sin ψ, cos ψ]]。`wrap` 把角度折到 (−π, π]。P 是 3×3 协方差，状态顺序 (x, y, ψ)。地标 L 是 N 系里的点，带类别。

## 1 配置

| 名称 | 初值 | 含义 |
| --- | --- | --- |
| `enabled_kinds` | 取自 `field.enabled_landmark_kinds` | 参与更新的点类别 |
| `min_score` | 40 | 点的最低分数（0–100） |
| `sigma_px` | 2.0 | 像素噪声 1σ，像素 |
| `sigma_model_mm` | 4.0 | 相机模型和地图误差的地面下限 1σ |
| `trusted_radius_mm` | 480 | 点到光心地面投影点的最大水平距离 |
| `occlude_half_x_mm`、`occlude_half_y_mm` | 车宽/2 + 10、车长/2 + 10 | 车体遮挡矩形（车体系，中心在原点） |
| `cand_max_mm` | 380 | 候选地标到预测位置的最大距离 |
| `assoc_chi2` | 13.82 | 候选的马氏距离平方上限（2 自由度 99.9%） |
| `baseline_mm` | 85 | 成对求解的最小基线 |
| `pair_residual_mm` | 35 | 观测基线和地图基线的最大差 |
| `inlier_mm` | 28 | 内点的最大残差 |
| `cost_per_mm`、`cost_per_rad` | 0.12、28 | 假设代价里位置偏移和航向偏移的权重 |
| `ambiguity_cost` | 12 | 代价差在此之内的另一个假设算“同样好” |
| `ambiguity_mm`、`ambiguity_rad` | 85、0.18 | “同样好”的假设位姿相差超过此值就判歧义 |
| `hyp_gate_mm`、`hyp_gate_rad` | 500、0.33 | 跟踪时假设相对先验的最大偏移（M2-4c：周期混叠需要更宽的门限） |
| `reloc_gate_mm`、`reloc_gate_rad` | 500、0.15 | 重定位时的同一门限 |
| `pose_chi2` | 11.34 | 位姿创新量门限（3 自由度 99%） |
| `point_chi2` | 9.21 | 单点创新量门限（2 自由度 99%） |
| `point_confirm_mm`、`point_confirm_rad`、`point_confirm_ms` | 30、3°、600 | 跟踪时大修正单点更新的两帧确认（见 4.2） |
| `max_delay_ms` | 200 | 帧时刻到当前的最大延迟 |
| `latency_ms` | 取自 `camera_arm.latency_ms` | 曝光到 K230 取帧返回的延迟 |
| `reloc_sigma_mm`、`reloc_sigma_rad` | 150、4° | 进入重定位时协方差放宽到的下限 |

常量：每帧最多用 8 个点，每个点最多 4 个候选。

## 2 一帧的处理

输入：K 帧（`received_ms`、`age_ms`、点表）、当前时刻 `now_ms`、是否处于重定位 `reloc`。相机视位固定为行驶视位（θ、h 取 `drive_view`），目标平面 z_p = 0。

**第 0 步 帧时刻和历史位姿。** t_f = `received_ms` − `age_ms` − `latency_ms`（无符号 32 位运算）。`now_ms` − t_f > `max_delay_ms` → `STALE`。p = `Loc_PoseAt(t_f)`，取不到 → `NO_HISTORY`。协方差用当前的 P（200 ms 内的变化忽略）。

**第 1 步 投影和筛选。** 按帧内顺序逐点处理，凑满 8 个可用点就停：

1. 类别不在 `enabled_kinds` 里，或分数低于 `min_score` → 丢弃。
2. (u, v) = 帧内整数 / 10。`Cam_PixelToBodyJac` 失败 → 丢弃。得到车体系地面点 b 和雅可比 J。
3. |b.x| ≤ `occlude_half_x_mm` 且 |b.y| ≤ `occlude_half_y_mm` → 丢弃（被车体挡住）。
4. b 到 `Cam_LensBody` 的距离 > `trusted_radius_mm` → 丢弃。
5. 量测协方差 R_b = `sigma_px`² · J·Jᵀ + `sigma_model_mm`² · I。

一个可用点都没有 → `NO_POINTS`。

**第 2 步 候选。** c = cos ψ_p，s = sin ψ_p。对每个可用点和每个同类别的地标 L：

```text
d  = L − t_p
ẑ  = (c·d.x + s·d.y, −s·d.x + c·d.y)          地标在车体系里的预测位置
ν  = b − ẑ                                    |ν| > cand_max_mm 则不是候选
H  = [[−c, −s,  ẑ.y],
      [ s, −c, −ẑ.x]]
S  = H·P·Hᵀ + R_b                             行列式 ≤ 1e-9 则不是候选
d² = νᵀ·S⁻¹·ν                                 d² ≤ assoc_chi2 才是候选
```

每个点留 d² 最小的 4 个候选，按 d² 升序，相同时地标序号小的在前。没有候选的点从表里去掉。表空 → `NO_CANDIDATES`。

**第 3 步 只剩一个点。**

- `reloc` 为真 → `RELOC_NEEDS_PAIR`。
- 候选多于一个 → `AMBIGUOUS`。
- 唯一候选的 d² > `point_chi2` → `GATE`。
- 否则做二自由度更新，用第 2 步的 ν、H、S、R_b：

```text
K = P·Hᵀ·S⁻¹            δ = K·ν
P ← (I − K·H)·P·(I − K·H)ᵀ + K·R_b·Kᵀ，然后对称化（P ← (P + Pᵀ)/2）
```

  状态 `ACCEPTED_POINT`，转第 6 步。例外：|(δx, δy)| > `point_confirm_mm` 或 |δψ| > `point_confirm_rad` 的单点修正不直接施加，按 4.2 两帧确认，状态 `PENDING`。

**第 4 步 两个及以上的点：成对假设。** 门限 (g_mm, g_rad) 在跟踪时取 `hyp_gate_*`，重定位时取 `reloc_gate_*`。

枚举顺序固定：点对 (i, j)，i < j，按表内顺序；候选 a ∈ C_i、b ∈ C_j，各按候选顺序。

```text
base = |b_j − b_i|                     base < baseline_mm 则跳过这个点对
head = atan2(b_j.y − b_i.y, b_j.x − b_i.x)
对每组 (a, b)，a 和 b 是同一个地标则跳过：
  w = L_b − L_a                        | |w| − base | > pair_residual_mm 则跳过
  ψ_h = wrap(atan2(w.y, w.x) − head)
  dψ  = |wrap(ψ_h − ψ_p)|              dψ > g_rad 则跳过
  t_h = ½·(L_a + L_b − R(ψ_h)·(b_i + b_j))
  shift = |t_h − t_p|                  shift > g_mm 则跳过
  评估这个假设（见下）
```

评估假设 (t_h, ψ_h)：

1. 对表里每个点 k：g = t_h + R(ψ_h)·b_k；在它的候选里找离 g 最近的地标，距离 e ≤ `inlier_mm` 才算匹配（距离相同时候选顺序靠前的优先）。
2. 匹配按 (e, k) 升序排。依次取，地标已经被前面的匹配占用的跳过，得到一组一一对应的匹配。
3. 匹配少于 2 个，或任意两个匹配的地标之间的距离都小于 `baseline_mm` → 假设作废。
4. n = 匹配数，err = e 的平均值，cost = err + `cost_per_mm`·shift + `cost_per_rad`·dψ。

最优假设：n 最大；n 相同时 cost 最小；仍相同时先枚举到的。没有任何有效假设 → `NO_CONSENSUS`。

歧义检查：再枚举一遍，存在另一个假设满足“n 等于最优的 n、并且位置差 > `ambiguity_mm` 或 |wrap(航向差)| > `ambiguity_rad`”→ `AMBIGUOUS`。代价差条件只在重定位时启用（`reloc` 为真时另要求 cost − 最优 cost ≤ `ambiguity_cost`）；跟踪时周期混叠的两个解 n 相同但代价可以差很多，代价差会把它藏起来（M2-4c）。

**第 5 步 位姿量测和三自由度更新。** 用最优假设的匹配 (b_k ↔ L_k)，k = 1…n：

```text
b̄ = 匹配点的 b 的平均          L̄ = 匹配地标的平均
A = Σ (b_k − b̄)·(L_k − L̄)                           点积
B = Σ (b_k − b̄)×(L_k − L̄)       p×q = p.x·q.y − p.y·q.x
ψ_z = atan2(B, A)               t_z = L̄ − R(ψ_z)·b̄

信息矩阵 Λ = Σ H_kᵀ·R_k⁻¹·H_k，其中 H_k 按第 2 步的式子在 (t_z, ψ_z) 处取值，R_k 是该点的 R_b
Λ 的行列式 ≤ 1e-12 → NO_CONSENSUS
R_z = Λ⁻¹

ν = (t_z.x − t_p.x, t_z.y − t_p.y, wrap(ψ_z − ψ_p))
S = P + R_z                     d² = νᵀ·S⁻¹·ν          d² > pose_chi2 → GATE
K = P·S⁻¹                       δ = K·ν
P ← (I − K)·P·(I − K)ᵀ + K·R_z·Kᵀ，然后对称化
```

状态 `ACCEPTED_POSE`。

**第 6 步 施加修正。** δ = (δx, δy, δψ) 是 t_f 时刻位姿的修正量。

```text
p′ = (t_p + (δx, δy), wrap(ψ_p + δψ))
对当前位姿和历史环里的每一项 q：
  t_q ← t_p′ + R(δψ)·(t_q − t_p)
  ψ_q ← wrap(ψ_q + δψ)
```

即把 t_f 之后走过的相对运动原样接在修正后的位姿上。协方差就是上面算出的 P。

**被拒时**位姿、协方差、历史都不变。

## 3 结果

```c
typedef enum {
    LOCU_ACCEPTED_POSE, LOCU_ACCEPTED_POINT,
    LOCU_STALE, LOCU_NO_HISTORY, LOCU_CAMERA,       /* CAMERA：相机模型无效 */
    LOCU_NO_POINTS, LOCU_NO_CANDIDATES,
    LOCU_RELOC_NEEDS_PAIR, LOCU_NO_CONSENSUS, LOCU_AMBIGUOUS, LOCU_GATE,
    LOCU_PENDING                                    /* M2-4c：大修正单点待确认（4.2） */
} LocUpdateStatus;

typedef struct {
    LocUpdateStatus status;
    uint8_t usable_points;       /* 第 1 步之后 */
    uint8_t candidate_points;    /* 第 2 步之后 */
    uint8_t matches;             /* 接受时用到的点数 */
    uint8_t landmark[8];         /* 接受时各匹配的地标序号，按匹配顺序；其余 255 */
    float d2;                    /* 创新量的马氏距离平方；没算到时 0 */
    float dx_mm, dy_mm, dyaw_rad;/* 施加的 δ；被拒时 0 */
    Pose2 measured;              /* ACCEPTED_POSE 时的 (t_z, ψ_z) */
} LocUpdateResult;
```

“有效拒绝”指 `NO_CANDIDATES`、`NO_CONSENSUS`、`AMBIGUOUS`、`GATE` 四种：帧里有能用的点，但没有通过候选、一致性或门限，且该帧可用点数不少于 2（重定位只接受多点解，单点帧既不能恢复也可能只是一个假点）。`NO_POINTS`、`RELOC_NEEDS_PAIR` 和其余拒绝不计入连续拒绝数。`PENDING` 计入“被拒”（`fix_rejected`）但不计入连续有效拒绝数——它不是证据拒绝，只是修正量待确认。

## 4 确认机制

### 4.1 重定位的两帧确认

`Loc_Inflate(σ_mm, σ_rad)`：P ← diag(max(P₀₀, σ_mm²), max(P₁₁, σ_mm²), max(P₂₂, σ_rad²))，非对角元清零。

重定位的解要**两帧确认**才生效（M2-4b）：处于 RELOC 时每帧先用 `Loc_Solve` 求解而不提交；只有当连续两帧的 `ACCEPTED_POSE` 解在 `reloc_confirm_mm`（30 mm）、`reloc_confirm_rad`（3°）内一致、且两帧时刻 t_f 相差不超过 `reloc_confirm_ms`（600 ms）时，才在后一帧上重跑 `Loc_Update` 提交。挂起的候选只被新的 `ACCEPTED_POSE` 解覆盖；非接受的更新结果（含被门限拒绝的解）和没进入更新的帧（STALE/NO_HISTORY/CAMERA 或视位未就绪）都不影响挂起状态；进入或离开 RELOC 以及初始化时清掉。

### 4.2 跟踪时的单点确认（M2-4c）

跟踪和 HOLD 模式下（重定位不走 `Loc_Update`），一帧的结果是单点更新且 |(δx, δy)| > `point_confirm_mm` 或 |δψ| > `point_confirm_rad` 时不直接施加：

- 如果手里有一个待确认的单点修正，它的帧时刻在这一帧之前不超过 `point_confirm_ms`，且两者的 δ 相差不超过（`point_confirm_mm`，`point_confirm_rad`），就施加**这一帧**的修正（状态 `ACCEPTED_POINT`）。
- 否则把这一帧的 δ 和帧时刻记为待确认，不改状态，状态 `PENDING`。

修正量不超过阈值的单点更新、多点更新照常直接施加。待确认的修正在这些时候清掉：施加了任何一次点更新（单点或多点）；进出 HOLD、RELOC；新一轮开始（`Loc_Init`）；超过 `point_confirm_ms` 未被确认（下一次需要确认的帧会覆盖它）。边更新被施加时不清——边只改法向，不影响沿运动方向的那一大段修正。实现上待确认状态存在定位器里（`pt_pending_valid`、`pt_pending_d[3]`、`pt_pending_tf`），一帧只做一次状态修改。

## 5 数值

C 用混合精度：几何、候选、假设枚举、歧义检查和第 5 步 (t_z, ψ_z) 的最小二乘用单精度（`sinf`/`cosf`/`atan2f`/`hypotf`）；协方差代数（K、δ、Joseph、Λ、R_z、S、d²）用双精度；修正施加用单精度。2×2 和 3×3 的逆用伴随矩阵除以行列式。对称化在每次更新后做一次。Python 参照实现用双精度。

## 6 限制

- 协方差不随延迟回溯：用当前的 P 当作 t_f 时刻的 P。延迟上限 200 ms 内这个近似可以接受；延迟变大要重新评估。
- 位姿量测用不加权的最小二乘（第 5 步），量测协方差用各点的 R_b 算。点的噪声差别很大时不是最优。
- 边缘观测见第 7 节。
- 全部初值都是假设，要用 M2-4 的仿真和 M2-5、M2-7 的实测修订。

## 7 边缘观测

K 帧里的边缘是图像上的一条线段，表示灰道和另一种地面颜色的分界。它提供两个量：车到这条分界线的法向距离，和分界线的方向。沿线方向的位置它不提供。

### 7.1 约定

**K 帧里的端点顺序**（`docs/contracts/protocol-v2.md` 第 6 节同步补这一条）：线段从 (u1, v1) 到 (u2, v2)，图像里灰道在向量 n_img = (v2 − v1, −(u2 − u1)) 指向的一侧。图像 v 向下，所以沿线段方向看，灰道在左手边。

**地图边的端点顺序**（`config/field.json` 的 `map_edges_mm`）：边从 E1 = (x1, y1) 到 E2 = (x2, y2)，单位方向 d_N，长度 L。灰道在法向 n_N = (d_N.y, −d_N.x) 指向的一侧。`host/tools/edge_audit.py` 用 `field_mask.png` 核对每条启用类别的边。

### 7.2 配置

| 名称 | 初值 | 含义 |
| --- | --- | --- |
| `enabled_edge_kinds` | [0] | 参与更新的边类别；初值只有灰道与黄区的边界 |
| `edge_min_score` | 40 | 边的最低分数 |
| `edge_min_len_mm` | 120 | 线段投到地面后的最小长度 |
| `edge_sigma_mm` | 5.0 | 法向距离的量测噪声 1σ |
| `edge_sigma_rad` | 0.5° | 方向量测噪声的下限 1σ |
| `edge_gate_rad` | 15° | 候选地图边的最大方向差 |
| `edge_gate_mm` | 100 | 候选地图边的最大法向距离 |
| `edge_end_margin_mm` | 40 | 线段中点沿地图边方向允许超出端点的量 |
| `edge_chi2` | 9.21 | 创新量门限（2 自由度 99%） |

每帧最多处理 2 条边（K 帧的上限）。

### 7.3 处理

在同一帧的点更新（第 2 节）之后做，不管点更新是接受还是拒绝。`reloc` 为真时整帧的边都不处理。第 0 步的 `STALE`、`NO_HISTORY`、相机无效同样适用。

按帧内顺序逐条处理。每条边开始时重新取 p = `Loc_PoseAt(t_f)`（前面的点更新或上一条边可能已经改过历史），协方差用当前的 P。

```text
E1  类别不在 enabled_edge_kinds 里，或分数低于 edge_min_score → 跳过
    两个端点 (u, v) = 帧内整数 / 10，各自 Cam_PixelToBody 得 b1、b2；失败 → 跳过
    中点像素 ((u1+u2)/2, (v1+v2)/2) 处 Cam_PixelToBodyJac 得雅可比 J；失败 → 跳过
E2  ℓ = |b2 − b1|                         ℓ < edge_min_len_mm → 跳过
    m = (b1 + b2)/2
    m 在车体遮挡矩形内，或到 Cam_LensBody 的距离 > trusted_radius_mm → 跳过
E3  灰道一侧在地面上的方向  g = J · n_img
    d = (b2 − b1)/ℓ            n_obs = (−d.y, d.x)；若 n_obs·g < 0 则取反
    α_obs = atan2(n_obs.y, n_obs.x)
E4  c = cos ψ_p，s = sin ψ_p            g_m = t_p + R(ψ_p)·m
    对每条同类别的地图边：
      ν_α = wrap(α_obs − (atan2(n_N.y, n_N.x) − ψ_p))       |ν_α| > edge_gate_rad 则不是候选
      along = (g_m − E1)·d_N                               along < −edge_end_margin_mm 或 > L + edge_end_margin_mm 则不是候选
      h_d = n_N·(g_m − E1)                                 |h_d| > edge_gate_mm 则不是候选
    没有候选 → EDGE_NO_CANDIDATE；多于一个 → EDGE_AMBIGUOUS
E5  r_m = (−s·m.x − c·m.y, c·m.x − s·m.y)
    H = [[n_N.x, n_N.y, n_N·r_m],
         [0,     0,     −1     ]]
    ν = (−h_d, ν_α)
    R = diag(edge_sigma_mm², 2·edge_sigma_mm²/ℓ² + edge_sigma_rad²)
    S = H·P·Hᵀ + R             d² = νᵀ·S⁻¹·ν            d² > edge_chi2 → EDGE_GATE
E6  K = P·Hᵀ·S⁻¹              δ = K·ν
    P ← (I − K·H)·P·(I − K·H)ᵀ + K·R·Kᵀ，然后对称化
    按第 2 节第 6 步把 δ 施加到当前位姿和历史环 → EDGE_ACCEPTED
```

量测的含义：线段中点 m 是车体上的一个固定点，它应当落在地图边所在的直线上，所以 h_d（它到直线的有符号距离）的观测值是 0；灰道一侧法向在车体系里的角度应当是地图边的法向角减去航向。

### 7.4 结果和接口

```c
typedef enum {
    LOCE_ACCEPTED, LOCE_SKIPPED,            /* SKIPPED：E1、E2 里被跳过 */
    LOCE_NO_CANDIDATE, LOCE_AMBIGUOUS, LOCE_GATE
} LocEdgeStatus;

typedef struct {
    uint8_t count;                 /* 处理过的边数，0–2 */
    LocEdgeStatus status[2];
    uint8_t map_edge[2];           /* 接受时的地图边序号，其余 255 */
    float d2[2];
    float dx_mm, dy_mm, dyaw_rad;  /* 本帧各条边施加的 δ 之和 */
} LocEdgeResult;

void Loc_UpdateEdges(Localizer *loc, const LocUpdateConfig *cfg, const CameraModel *cam,
                     const CameraArm *arm, const CameraView *view,
                     const VisionFeatures *frame, uint32_t now_ms, bool reloc,
                     LocEdgeResult *out);
```

边的接受和拒绝不影响第 3 节的连续有效拒绝数（那只看点）。

### 7.5 数值

和第 5 节相同：投影、候选用单精度，协方差代数（S、d²、K、δ、Joseph）用双精度。

### 7.6 限制

- 只用直线段。圆环边缘、转盘边缘不在这里。
- 灰道与场地外的边界（类别 1）在地图里是整条 2400 mm 的场地边线，实际被工位和启停区打断，初值不启用。
- K230 上的边缘检测算法不在本契约里（M2-6 的板端部分）；仿真里的边由真值合成。
