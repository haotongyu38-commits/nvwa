# B132 · 可见壳（visible shell）：远景 0.20 token 与"相机真正看得到的那部分"比较

## 0. 一句话

`topFromBasePlane` 把 0.20 层的点云与**整个** 0.20 立方体壳比较，因此对实测的远景 class-2 掩膜
必然拒绝：这些掩膜的深度云只有 0.096–0.154 m，是 0.20 m token 高度的**下半段**，整壳覆盖率
0.000。本轮新增第二条通路 `topFromBaseVisibleShell`：把 0.20 立方体按 CAD 约束放在已验证 0.35
底座的顶面、用底座的 yaw，算出**底座遮挡后相机真正能看到的壳**（可见面 + 遮挡线），只与这部分
比较。它仍然只是**推断候选**（`inferred=true`、`size_status=NOT_MEASURED`），永远不会变成已验证
立方体。

## 1. 模型与公式

代码位置：`nvwa_common/include/nvwa_common/top_from_base_plane.hpp:637`
（`topFromBaseVisibleShell`），辅助 `nvwa_common/include/nvwa_common/top_from_base_plane.hpp:580`
（`topFromBaseRayBox`）、`:601`（`TopFromBaseVisibilityFrame`）。

**假设（CAD 约束）**：token 边长 `e=0.20`，底面完整贴在底座的顶面（`baseTopPlane` 给出的
`plane`，法向 `up`），水平朝向随底座（`u=axes.col(u_axis)`、`v=axes.col(v_axis)` 是底座的两个
水平列，`v` 即远景底座拟合的深度轴），横向中心 `(a,b)` 待定，高度
`c = plane + u·a + v·b + up·e/2`。比例 0.20/0.35 = 0.5714 与"居中"由下面的门限约束。

**相机**：光心在底座自身坐标系里是 `C = -axesᵀ·base.center`（`:721`）。

**遮挡（V2）**：底座立方体 `|x|≤H`（`H=0.35/2`）本身是遮挡体。射线 `origin + t·dir`
对盒 `|x−center|≤half` 的入射参数（`:580`）：

```
t_enter = max_k ( (-half−oc_k)/od_k, (half−oc_k)/od_k 中的较小者 )      oc = origin−centre
t_exit  = min_k ( …… 较大者 )
t<0 或 t_enter>t_exit 或 t_exit<0  →  +∞（不相交）
```

面上一点 `P` 被底座挡住 ⟺ `topFromBaseRayBox(C, local(P)−C, 0, H) < 1`（`:789`）。

**可见面（V1）**：六个面里外法向 `n` 满足 `n·(C−c) ≥ 0` 的面才进入"可见壳"（`:842` 的面采样、
`:895` 的点级判定）。可见壳的分辨率 `n = clamp(ceil(e / (band/2)), 2, 64)`（`:836`）——
采样间距是深度带的一半，比测量它的噪声更细，不引入新常数。

**期望可见轮廓**：把 0.20 立方体 8 个角用**同一套** `K/D` 投影（`:913`），窗口取"观测掩膜
包围盒 ∪ 期望包围盒"（`:923`）。窗口内每个像素做两次 `topFromBaseRayBox`：`t_token` 与
`t_base`，`t_token < t_base` 的像素就是"相机先看到 token"的像素（`:953`），即期望可见轮廓
`visible_px`；`full_px` 是无遮挡的整轮廓。由此得到

```
visible_fraction = visible_px / full_px          # 该位姿下能看到 token 的比例
covered_fraction = 期望可见像素中落在观测掩膜内的比例   # 掩膜覆盖了可见壳多少
iou              = 两者交并比
residual_px      = 观测掩膜最大轮廓到"最近期望可见像素"的最大距离（单边，遮挡本就会让期望更大）
```

**点云落在可见壳上（覆盖）**：对点云每一点 `p`，取其底座局部坐标 `d = local(p) − c`，当**存在
某个面**满足 `|d_k − ±e/2| ≤ slab`、另两轴 `|d_j| ≤ e/2+slab`、该面朝向相机（V1）且未被底座
遮挡（V2）时，计为落在可见壳上（`:881–899`）。取"任一面"而不是"最大坐标那一面"：面棱上的点
同属两面，最大坐标选哪个与相机看到什么无关（实测 837 点里有 95 点纯粹因为横向偏移大于深度偏移
被误判为背面）。`coverage = on_shell / points`。

## 2. 容差全部来自既有噪声模型（无新常数）

| 量 | 定义 | 实测（z≈2.3–3.2 m） |
|---|---|---|
| `band` | `rangeDepthBand(z)=clamp(.0032z²,.006,.024)` | 0.017–0.024 m |
| `slab` | `rangeSupportWidth(band,.010)=max(.010,band)` | 0.017–0.024 m |
| `rim` | `rangeBoundaryRim(band,fx)`（构造上 = 2 px/边） | ≈0.0087 m |
| `grazing` | 掩膜四角射线的最小 `|up·ray|` | — |
| `scale` | `clamp(1/max(grazing,.35),1,3)` | 1–3 |
| `tolerance_m` | `rangeSizeTolerance(band,.025,fx)+rim·scale` | 0.052–0.058 m |
| `high_tolerance_m` | `tolerance_m+rim·scale` | — |
| `silhouette_tolerance_px` | `tolerance_m·fx/z_layer` | 12.0–14.6 px |
| `rim_px` | `ceil(rim·fx/z_layer)`（= 2 px） | 2 px |

新增的两个常量只有两个、且都是已有语义的复用，不是拟合出来的：
`topFromBaseShellCoverageFloor = .78`（`:568`，与共享拟合器
`fitLocalCube` 同一个覆盖率下限）、`topFromBaseStripCoveredFloor = .35`（`:575`，
"可见壳至少被掩膜覆盖三分之一才算看到一条可见带"）。

## 3. 新增拒绝码（原有拒绝码全部保留）

前置条件与 `topFromBasePlane` 完全一致（`NOT_TOP200`/`BASE_EDGE`/`BASE_NOT_VERIFIED`/
`POINT_COUNT`/`BAND`/`QUAD`/`MASK`，以及 `baseTopPlane` 的 `BASE_NOT_UPRIGHT` 等，倾斜 > 15°
的底座直接拒绝）。之后按顺序：

| 码 | 判据 |
|---|---|
| `SLAB_SUPPORT_LOW` / `SLAB_COVERAGE` | 层内点数 < 80；层内点占比 < 0.85（与平面内通路同一判据） |
| `VISIBLE_HYPOTHESIS_OFF_BASE` | 横向中心超出 `(H−e/2)+tolerance_m`，即 token 站不到底座顶面上 |
| `OCCLUDED_STRIP_EMPTY` | 可见壳采样为空，或期望可见像素 < 400 |
| `VISIBLE_SILHOUETTE_PROJECTION` | 期望轮廓投影出现非有限值 |
| `VISIBLE_SILHOUETTE_WINDOW` | 窗口退化或 > 4000 px |
| `OCCLUDED_STRIP_AMBIGUOUS` | 观测掩膜 ≥ 1 的像素全部落在"底座自身轮廓 + 边界 rim"内：这条证据属于底座，不能解释成 token |
| `VISIBLE_SILHOUETTE_OVERREACH` | `residual_px > silhouette_tolerance_px` |
| `VISIBLE_SHELL_COVERAGE` | 点云落在可见壳上的比例 `< .78` |
| `VISIBLE_STRIP_TOO_SMALL` | 掩膜对可见壳的覆盖 `< .35` |
| `VISIBLE_STRIP_WIDTH` | 实测横向宽度不在 `e ± tolerance_m` 内 |
| `VISIBLE_STRIP_DEPTH` | 实测深度跨度 > 可见壳深度 `+ high_tolerance_m` |
| `VISIBLE_STRIP_HEIGHT` | 云的高度范围超出 `[遮挡线 − slab, CAD 顶 + slab]` |

接受时 `reason = TOP_FROM_BASE_PLANE_VISIBLE_SHELL`（`:1018`、`:1051`），构造的立方体
`inferred=true`、`size_status=NOT_MEASURED`、边长 `0.20`、yaw/up 与底座一致
（`:1044–1050`）。**平面内通路的 `top_from_base_reason` 不被改写**，因此
`far_mask_200`（独立的 0.20 判定）与既有断言全部不变。

三个横向中心候选（`:738–778`）：
`MEASURED`（实测足迹中心）、`BASE`（居中在底座上）、
`NEAR`（把 token 的近侧面放在点云深度分布的**众数**上，窗口宽 2·slab——噪声带已经表示
"两个样本不可区分"的宽度；横向中心取同一窗口内的样本。实测最近的单个样本比主体前沿 2.4–4.2 cm，
所以原来的"最小值 + 1 slab"把 token 放进了自己的表面以内，必然拒绝）。每个候选的结论都记录在
`visible_trace`（例如 `MEASURED:VISIBLE_HYPOTHESIS_OFF_BASE;BASE:VISIBLE_SHELL_COVERAGE;NEAR:OK`）。

## 4. 调用点与证据键

* `nvwa_common/include/nvwa_common/preview_front_face.hpp:840`（`previewFarMaskCube`）：仅当
  `verified_base` 存在、平面内通路**没有**导出、且其拒绝码属于
  `CAD_COVERAGE / OFF_BASE / SILHOUETTE_RESIDUAL / FOOTPRINT_TOO_LARGE / CAD_RATIO / EDGE_LENGTH`
  时调用；`SLAB_COVERAGE` 等"层本身不存在"的拒绝码不触发（`frame_315/0` 的 350 叠块因此照旧拒绝）。
  接受时 `top_from_base=true`、`top_from_base_cube=visible.cube`，`top_from_base_reason` 保持原样。
  另起一组 `top_from_base_visible_*` 证据字段。
* 节点证据键 `far_mask_top_from_base_visible`
  （`nvwa_br/nvwa_br_tensorrt/src/tensorrt_box_pipeline_node.cpp:3613`）：
  `reason / derived / hypothesis / centre_m / visible_fraction / covered / coverage / on_shell /
  iou / residual_px / tolerance_px / expected_px / observed_px / occlusion_m / strip_m /
  width_m / depth_m / mask_on_base / trace`。
  同时 `far_mask_top_from_base_metrics` 增加 `candidate=`（是否已有候选），而 `derived=`
  改回只表示**平面内**导出，二者不再混淆。
* 复算工具 `nvwa_common/test/b132_far_mask_replay.cpp:90`（`visibleExtra`，trait 探测，additive）。

## 5. 实测（13 段会话 / 247 帧 / 475 个掩膜，2026-12-19 数据）

复算命令见 §7。**回归控制**：475 行 `FARMASK`（单帧判定、`cube=`、`far_mask_350`、
`far_mask_200`、`single_*`）与 `HEAD` 逐字节相同；只有 4 行 `FARBASE*/FARBASE2*` 发生变化
（`frame_2081/2`、`frame_2082/2` 的 `derived` false→true）。

聚合量前后一致（因为本通路不产生已验证立方体）：

| 量 | 前 | 后 |
|---|---|---|
| `cube=` BASE / TOP / NONE | 11 / 1 / 463 | 11 / 1 / 463 |
| `single_cube=` BASE / TOP / NONE | 8 / 1 / 466 | 8 / 1 / 466 |
| `far_mask_350` OK/OK_MULTI_FRAME/EDGE_LENGTH/SIDE_SUPPORT/ORTHO/CAD_FIT/CORNER/INTERIOR | 8/3/38/23/15/8/1/1 | 同 |
| `far_mask_200` EDGE_LENGTH/ORTHO/OK/INTERIOR/SIDE_SUPPORT | 91/3/1/1/1 | 同 |
| `top_from_base` 尝试 | 12 | 12 |
| `top_from_base` `derived=true` | **0** | **2** |

### 五条被点名的掩膜

| 掩膜 | 平面内拒绝 | 可见壳结论 | 假设 | 可见比例 | 掩膜覆盖 | 点云覆盖 | 轮廓残差/容差 | 遮挡线 | 宽/深 | `mask_on_base` |
|---|---|---|---|---|---|---|---|---|---|---|
| `frame_2081/2` | `CAD_COVERAGE` | **接受** `TOP_FROM_BASE_PLANE_VISIBLE_SHELL` | `NEAR` (a=+0.005, b=−0.090) | 0.898 | 0.496 | 0.846 | 1.91 / 12.10 px | −0.000 m | 0.194 / 0.194 | 0.000 |
| `frame_2082/2` | `OFF_BASE` | **接受** `TOP_FROM_BASE_PLANE_VISIBLE_SHELL` | `NEAR` (a=−0.008, b=−0.124) | 0.922 | 0.547 | 0.872 | 1.37 / 12.19 px | 0.000 m | 0.194 / 0.194 | 0.076 |
| `frame_2083/2` | `CAD_COVERAGE` | 拒绝 `VISIBLE_SHELL_COVERAGE` | `NEAR` (a=+0.014, b=−0.088) | 0.917 | 0.514 | 0.643 | 2.87 / 12.02 px | 0.000 m | 0.194 / 0.194 | 0.039 |
| `frame_1629/2` | `CAD_COVERAGE` | 拒绝 `VISIBLE_SHELL_COVERAGE` | `NEAR` (a=+0.018, b=−0.055) | 0.935 | 0.539 | 0.691 | 6.69 / 14.57 px | 0.004 m | 0.196 / 0.196 | 0.000 |
| `frame_1988/2` | `SILHOUETTE_RESIDUAL` | 拒绝 `VISIBLE_SHELL_COVERAGE` | `NEAR` (a=−0.020, b=−0.079) | 0.917 | 0.537 | 0.548 | 9.96 / 14.53 px | 0.004 m | 0.196 / 0.196 | 0.152 |

三条拒绝全部落在**点云侧覆盖率**这一项（0.548 / 0.643 / 0.691 < .78），而两条接受的
（0.846 / 0.872）在该门限两侧有明显间隔，不是贴着阈值挑出来的。被拒掩膜的点云里有 25–33% 的点
落在 token 体积**内部**（`|d_k|` 明显小于 `e/2`），即掩膜边界的深度渗漏；这是"部分检出不许当成
已验证"的正当拒绝理由。

### 这五条掩膜实际测到的几何（重力对齐、以底座中心为原点的独立测量）

底座顶面在 `h=+0.175`（0.35/2）。掩膜点云在顶面以上的高度段、横向/深度跨度：

| 掩膜 | 顶面以上 h 段 | 用途 |
|---|---|---|
| `frame_2081/2` | 0.037 – 0.133 m | 掩膜只覆盖真实 0.20 m token 的下半段 |
| `frame_2082/2` | 0.027 – 0.138 m | 同上 |
| `frame_2083/2` | 0.030 – 0.136 m | 同上 |
| `frame_1629/2` | 0.011 – 0.134 m | 同上 |
| `frame_1988/2` | −0.032 – 0.119 m | 下探到底座顶面以下（含块体前脸像素） |

沿同一深度带把掩膜上方继续扫描，五条掩膜上方都存在 0.195–0.232 m 高的实体（宽 0.21–0.25 m），
即现场确实有一个 0.20 m 的 token；掩膜自身的 0.10–0.15 m 只是它的下半段。这一点与"遮挡"无关：
相机相对底座顶面的高度差只有 ±0.03 m（`frame_1629` 为 −0.346 m），token 前脸距底座近顶边
0.075–0.175 m，遮挡阴影只有 0.01–0.03 m 且落在底部/背面。

### 假阳性审计（本轮新接受的两条）

| 项 | `frame_2081/2` | `frame_2082/2` |
|---|---|---|
| 会话 | `20261219_223301_18603` | `20261219_223301_18603` |
| 帧 / 序列 | `frame_2081` / 2081 | `frame_2082` / 2082 |
| z 层 | 3.155 m（掩膜带 0.024） | 3.131 m（0.024） |
| 底座判定 | 同帧 mask 0：`far_mask_350=OK_MULTI_FRAME`，`cube=BASE`，`cube_edge=0.350`，`cube_cov=0.815`，`fused_350=OK` | 同帧 mask 0：`OK_MULTI_FRAME`，`cube=BASE`，`cube_cov=0.927`，`fused_350=OK` |
| 独立 0.20 判定（不变） | `far_mask_200=EDGE_LENGTH` | `far_mask_200=EDGE_LENGTH` |
| 平面内拒绝（不变） | `CAD_COVERAGE`（整壳覆盖率 0.000，残差 11.66/12.10 px） | `OFF_BASE` |
| 可见比例 / 覆盖 / 点云覆盖 | 0.898 / 0.496 / 0.846 | 0.922 / 0.547 / 0.872 |
| 轮廓残差 / 容差 | 1.91 / 12.10 px（IoU 0.485） | 1.37 / 12.19 px（IoU 0.540） |
| 遮挡线 / 可见带 | −0.000→0.194 m（相机只比顶面高 ≤0.03 m，底座遮挡 ≈0） | 0.000→0.194 m |
| 是否是真人会认的 token | 是：顶面以上 0.037–0.133 m 的点云（§5 表）之上，同一深度带继续扫描到 0.20 m 高处的实体承载面，宽 0.21–0.25 m；轮廓残差 1.9 px | 是：顶面以上 0.027–0.138 m 的点云，上方同样扫描到 0.20 m 实体；轮廓残差 1.4 px |

> 注意：这里**没有**"被底座遮挡所以看不见上半段"这种解释。实测相机相对底座顶面的高度差只有
> ±0.03 m（`frame_1629` 例外，−0.346 m），token 前脸距底座近顶边 0.075–0.175 m，遮挡阴影只有
> 0.01–0.03 m 且落在 token 的**底部/背面**，而掩膜缺的是**顶部**。因此 `visible_fraction` 接近 1
> （0.90–0.92），缺失部分由 `covered_fraction`（≈0.5）如实记录——它反映的是分割掩膜只标了
> token 的下半段，不是几何遮挡。

## 6. 单测与拒绝矩阵

`nvwa_common/test/test_b132_top_from_base_visible.cpp`（已登记进 `scripts/b132.sh` 的 `check)`）：

```
PASS visible ray-box slab test
PASS visible occlusion model (the base cube hides its own far face)
PASS visible shell accepts a half-height mask: hypothesis=MEASURED visible_fraction=0.904 covered=0.454 coverage=1 residual_px=4.78 tolerance_px=9.68
PASS visible shell with the top face seen: visible_fraction=1 covered=1
PASS 350 block mask refused: SLAB_COVERAGE support=0.65
PASS 0.35 strip-shaped mask refused: VISIBLE_SILHOUETTE_OVERREACH residual_px=19.26 tolerance_px=9.82
PASS neighbour layer refused: SLAB_SUPPORT_LOW
PASS token+block front-face blob refused: SLAB_COVERAGE support=0.751
PASS blob wider than the token refused: VISIBLE_SILHOUETTE_OVERREACH
PASS mask on the base's own silhouette refused: OCCLUDED_STRIP_AMBIGUOUS mask_on_base=1
PASS tilted base refused: BASE_NOT_UPRIGHT
PASS visible preconditions unchanged (NOT_TOP200/BASE_NOT_VERIFIED/POINT_COUNT)
PASS cloud beside the base refused: VISIBLE_HYPOTHESIS_OFF_BASE
PASS caller keeps the candidate inferred: reason=EDGE_LENGTH visible=TOP_FROM_BASE_PLANE_VISIBLE_SHELL
ALL PASS test_b132_top_from_base_visible
```

覆盖要求的拒绝矩阵：350 块掩膜（整高 与"只有下半段"两种形状）、相邻层、
token+底座整面前景块、比 token 宽的前景块、只落在底座自身轮廓上的掩膜（歧义，显式理由）、
倾斜底座、站在底座外的点云；接受侧另有"相机在顶面上方（整壳可见）"的近距离几何。

## 7. 复算命令

```bash
# 单测
g++ -std=c++17 -O2 -I/usr/include/eigen3 -Invwa_common/include \
  nvwa_common/test/test_b132_top_from_base_visible.cpp \
  $(pkg-config --cflags --libs opencv4) -o /tmp/test_vis && /tmp/test_vis

# 全量回放（13 段会话 / 247 帧 / 475 掩膜）
g++ -std=c++17 -O2 -I/usr/include/eigen3 -Invwa_common/include \
  nvwa_common/test/b132_far_mask_replay.cpp \
  $(pkg-config --cflags --libs opencv4) -o build/b132_pair_replay/farmask
frames=(); for d in /home/yht/nvwa_b132_debug_*/frames; do
  mapfile -d '' -t c < <(find "$d" -mindepth 1 -maxdepth 1 -type d -name 'frame_*' -print0 | sort -z)
  frames+=("${c[@]}"); done
build/b132_pair_replay/farmask "${frames[@]}" > /tmp/farmask_after.txt
grep '^FARBASE' /tmp/farmask_after.txt | grep 'class=2' | grep -o 'vis_[a-z_]*=[^ ]*'

# 工程内检查 / 构建 / 引擎校验
bash scripts/b132.sh check
bash scripts/b132.sh build      # 需要干净工作树；receipt 必须等于 HEAD
bash scripts/b132.sh engines
```

基线对比：把 `HEAD` 的 `nvwa_common/include` 与回放源码导出到临时目录后编译同一份回放源码，
逐行 `diff`（去掉 `vis_*` 字段后 475 行 `FARMASK` 完全一致，只有 4 行 `FARBASE*` 的
`derived` 由 false 变 true）。
