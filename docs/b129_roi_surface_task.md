# B129-P2 任务书：seg 作为 ROI，点云按表面分解

基线：`b129 @ 2a7ed15`（P1 已合并，`V4_fast_v2` 同数据集对照）。
本文档只改**几何输入的分解方式**，不改三个模型、不改置信度、不改任何已有质量门。

---

## 0. 先确认你的判断

**是的，seg 就是 ROI。** 但它在管线里已经扮演过两个角色，现在要加第三个：

| 阶段 | seg 的角色 | 现状 |
|---|---|---|
| kpt8 关键点 | **裁剪窗口**：`prepareR9Roi(rgb, seg_frame.instances[i])` | **已有** |
| 几何证据 | `RAW_MASK` 轮廓、`mask_iou` 复核 | **已有** |
| 几何测量区域 | 点云的取样区域 | **这就是问题所在** |

第三行是错的用法。seg 应该只给 **ROI（区域候选）**，而**测量区域必须由点云自己分解出来**。

### 证据（`benchmark_v2 / P1_video`，1056 行实例）

| 观测量 | 数值 | 含义 |
|---|---|---|
| `geom_mask_raw_valid − eroded_valid` | 中位 **18 点 / 815 点 = 2.2%** | 腐蚀几乎无效 → 污染不在边界 |
| `geom_plane_max_fraction` | 中位 **0.426** | 点云里不止一个面 |
| 失败 69 条 平面覆盖 / `foreign` | **0.426 / 0.216** | — |
| 成功 2 条 平面覆盖 / `foreign` | **0.602 / 0.022** | 单面主导时 `foreign` 合格 |

**关键旁证**：`foreign` 与平面覆盖的组内相关系数只有 **−0.19**——因为 71 条的覆盖几乎全挤在 0.42–0.43，组内没有变化。所以"两个方块合并"目前是**假设，不是结论**。
本任务书的第一项（W0）就是把它变成结论。

---

## 1. 目标架构

```
seg mask  ──► ROI（只决定"看哪里"，不决定"怎么量"）
   │
   ├─► 点云（mask 内，边缘腐蚀 1–2 px）
   │      │
   │      ├─► 序列平面分割（最多 3 面，第 2 面加正交约束）
   │      │        ├─► 单面 → 面 → 立方体（yaw + 边长）
   │      │        └─► 近正交双面 → 公共棱边 = 边长 → 立方体（主路径）
   │      │
   │      └─► 每个 surface 独立计算 plane_cover / foreign / iou
   │
   └─► mask 只用于：重投影复核（已有 mask_iou ≥ .82）、远景点预算（已有）
```

**核心变化：`foreign` / `plane_cover` 从"整个掩码的点云"改为"单个 surface 的点云"。**
这样它们才是有效判据——现在它们量的是"掩码里有没有别的东西"，那本来就一定有。

---

## 2. 工作项

### W0 埋点（必须先做，不改任何判据）

在现有 evidence 行新增：

```
surface_n                       序列平面分割出的面数（1/2/3）
surface_share_0/1/2             每个面的内点数占比（如 "0.43,0.31,0.12"）
foreign_by_surface              每个面内部异物占比（逗号分隔）
plane_angle_deg                 相邻两面法向夹角
edge_len_mm                     两面交线长度
mask_erode_removed              腐蚀削掉的点数（已有，补一个占比）
```

**判定规则（跑完一轮回放就能定案）**：

| `surface_share_0` | 结论 | 走哪条路 |
|---|---|---|
| ≥ 0.80 | 单面，点云干净 | 现有路径不动，问题在别处 |
| 0.30–0.50 且有第二面 ≥ 0.25 | **多面合并** | 走 W2 单面路径 |
| 全部 < 0.30 | 噪声太大 | 先做 W4（深度清理） |

验收：埋点必须能覆盖 ≥ 95% 的 `CLOUD_COVERAGE` 行（69 条里 ≥ 66 条有 surface 数据）。

---

### W1 深度断层切分掩码（seg 作为 ROI 的正式用法）

**开源对照**：OpenCV `connectedComponents` + 深度图 `Canny`；`Open3D` `cluster_dbscan`。
**不引入依赖**，用已有的 OpenCV。

```cpp
// 新增 nvwa_common/include/nvwa_common/b129_roi_split.hpp
// 输入：mask（256x256 图形空间）、depth、K
// 输出：N 个 sub-mask（按深度断层切分）
// 规则：mask 内相邻像素的深度差 > max(.10, 3*band) 即断开
//       200mm 方块在 2m 处的台阶 ≈ 0.20m = band(0.013) 的 15 倍 → 阈值安全
```

**验收**：`surface_n ≥ 2` 的实例中，sub-mask 数应与其一致率 ≥ 80%。

---

### W2 序列平面分割（主路径）

**开源对照**：PCL `SACMODEL_PERPENDICULAR_PLANE`（[文档](https://pointcloudlibrary.gitlab.io/documentation/group__sample__consensus.html)）——拟合第二平面时约束方向垂直于第一平面。

**不引 PCL**，30 行等价实现（我们已有平面拟合器）：

```cpp
// 第 1 面：现有 RANSAC，取内点 ≥ 25% 的最大平面
// 第 2 面：只在"第 1 面内点之外"的点上拟合，并加约束
//         |n1 · n2| < sin(12°)      ← 这就是 SACMODEL_PERPENDICULAR_PLANE 的全部
// 第 3 面：同法，用于侧视双块
```

**每个面独立成为一个候选**，独立计算 `plane_cover` / `foreign` / 重投影。

**验收**：`foreign` 按 surface 计算后，合格率（≤.05）应从 2/71 升到 ≥ 30/71。

---

### W3 单自由度立方体假设（借鉴 CubeSLAM 的自由度判断）

**开源对照**：[CubeSLAM](https://github.com/shichaoy/cube_slam) / [arXiv 1806.00557](https://arxiv.org/abs/1806.00557)——从 2D 框生成立方体假设、用点云打分选最优，不要求可见轮廓是矩形。

**只借思想，不引代码**：我们已知重力方向、方块轴对齐，所以位姿只有 **yaw + 边长** 两个未知量（2 个参数），不需要 4 条边 4 个角。

```cpp
// 从 surface 的主轴（平面内 PCA 主方向）给出 yaw 候选
// 用面内点云的 minAreaRect 边长作为边长候选（200 / 350 二选一）
// 打分：重投影 IoU + plane_cover − foreign
```

**这条是替换 `ORTHO` / `EDGE_LENGTH` 那两类失败的**，不是新增分支。

---

### W4 深度清理（可后置，但建议同批做）

**开源对照**：OpenCV `cv::bilateralFilter` / `cv::ximgproc::guidedFilter`（彩色引导深度上采样）+ 深度边缘剔除。

两件事，都可插拔：

1. **边缘剔除**：深度 `Canny` → 膨胀 1–2 px → 在 mask 内去掉边界带（现在腐蚀只削 2%，这个方法直接削掉飞点）。
2. **引导滤波补全**：远景块只有 ~20 个有效点，band 顶到 .024 上限；补全后可收紧 band。

**验收**：远景（≥2 m）单块有效点中位数上升 ≥ 50%，`domain`/`range` band 不再触顶。

---

### W5 预算调度（EDF，配合 W1–W3）

**开源对照**：EDF（最早截止优先）。远景 = 没有替代路径 = 截止最早。

```cpp
// 1) 候选按 z 降序，同 z 按平面内点数降序
// 2) 保留 1 个名额给本帧 z 最大者
// 3) 证据：recovery_order_z_m / recovery_reserved
```

**不改总预算 4**。验收：`BUDGET` 71 → ≤10，2.5–3 m 的 6 条全部至少尝试一次。

---

### W6 不做的事（明确禁止）

- 不放宽 `foreign ≤ .05`、`plane_cover ≥ .90`、`mask_iou ≥ .82`、`interior ≥ 12`；
- 不放宽 `METRIC_SIZE` 尺寸窗口（wh 中位 214×347 是形状问题，不是窗口问题）；
- 不引入 PCL / Open3D / CGAL / TEASER++ 作为依赖（AGENTS.md：上游只当教科书）；
- 不改 `spanCellsFromFace` 的 slack / 块数上限 16 / `.65` 地板；
- 不改三个模型、不改 `pose_confidence` / `seg_confidence`；
- 推断结果必须 `inferred=true` + `size_status=NOT_MEASURED`，永不进 verified / 致动。

---

## 3. 实施顺序与判据

| 步骤 | 内容 | 通过条件（否则回滚该步） |
|---|---|---|
| 1 | W0 埋点 + 一轮回放 | ≥95% 的 `CLOUD_COVERAGE` 行有 `surface_*` |
| 2 | 定案：走"多面合并"还是"噪声太大" | 依据 W0 表格 |
| 3 | W2 单面分解 | `foreign` 合格率 ≥ 30/71 |
| 4 | W1 深度切分 | sub-mask 数与 `surface_n` 一致率 ≥ 80% |
| 5 | W3 yaw 假设 | `NO_QUAD` 141 → ≤70 |
| 6 | W5 预算 | `BUDGET` 71 → ≤10 |
| 7 | W4 深度清理 | 远景点数 +50%，band 不触顶 |

**每一步都要单独打 label**，同一 `benchmark_v2` 对照：

```bash
B128_METRIC_RECT=preview B128_ZOOM=off \
  bash scripts/b128_replay.sh replay benchmark_v2 --label P2_W0
B128_METRIC_RECT=preview B128_ZOOM=off B128_REPLAY_VIDEO=1 \
  bash scripts/b128_replay.sh replay benchmark_v2 --label P2_W0_video
```

---

## 4. 验收指标

| 编号 | 指标 | 基线 `P1_video` | 目标 |
|---|---|---|---|
| A1 | `foreign` 合格率（按 surface 计） | 2/71 | **≥30/71** |
| A2 | 1.5–2 m CAD | 75/214 = 35.0% | **≥55%** |
| A3 | 2–2.5 m CAD | 10/59 = 16.9% | **≥35%** |
| A4 | 近景 CAD（<1.5 m） | 407/576 = 70.7% | **不下降** |
| A5 | `NO_QUAD` | 141 | **≤70** |
| A6 | `BUDGET` | 71 | **≤10** |
| A7 | `METRIC_SIZE` | 193 | **≤60** |
| A8 | 几何 P95（无视频模式） | 10.72 ms | **≤12 ms** |
| A9 | 完整回放 | 176/176 | **176/176** |
| A10 | 推断进认证通道 | 0 | **0** |

**对照纪律**：
- 性能数字只用**无视频**的 label；
- 视频 label 只看画面，`performance_comparable=false` 自动标记；
- 2.5–3 m 只有 6 条、≥3 m 无样本 → **不得对 3 m 以上做任何结论**；
- CAD 成功数 ≠ 识别准确率，必须分开报，并给分母。

---

## 5. 风险与对策

| 风险 | 对策 |
|---|---|
| 序列平面分割增加耗时 | 每实例最多 3 面，单面 RANSAC 已有；预算内多耗 ≈1 ms，A8 会立刻暴露 |
| 深度断层把单个方块切成两半 | 阈值用 `max(.10, 3*band)`，且切分后仍做 `mask_iou ≥ .82` 复核 |
| 单面分解后候选数暴涨，预算更饿 | W5 必须与 W2 同批上线，否则先做 W5 |
| 引导滤波改变原有深度分布 | W4 独立开关 `B129_DEPTH_CLEAN=0|1`，可单独回滚 |

---

## 6. 与开源的关系（一句话对照表）

| 开源项目 / 技术 | 我们借什么 | 怎么落地 |
|---|---|---|
| [CubeSLAM](https://github.com/shichaoy/cube_slam) | 自由度判断：假设生成 + 投影打分 | 只借思想，2 参数（yaw + 边长） |
| PCL [`SACMODEL_PERPENDICULAR_PLANE`](https://pointcloudlibrary.gitlab.io/documentation/group__sample__consensus.html) | 第二平面加正交约束 | 30 行等价实现，不引库 |
| OpenCV `connectedComponents` / `Canny` | 深度断层切分、边缘剔除 | 直接用已有 OpenCV |
| OpenCV `ximgproc::guidedFilter` | 深度引导补全 | 可插拔，默认关 |
| PCL `DBSCAN` / Open3D `cluster_dbscan` | 合并面分簇 | 用 W2 的平面分割替代，不引库 |
| [SUK 矩形分解](https://library.utia.cas.cz/separaty/2012/ZOI/suk-rectangular%20decomposition%20of%20binary%20images.pdf) | 凹掩码分解 | 已被 W2 覆盖，不再单独实装 |
