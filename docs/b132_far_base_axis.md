# B132 远距基座→顶层派生的竖直轴（base → top axis）

状态：根因定位 + 实现 + 离线重放与单元测试记录。
只有离线回放和合成单元测试，**没有**硬件/上车/相机测试结论，也没有任何精度或
成功率承诺。

## 1. 根因

`topFromBasePlane` 用

```cpp
// 修正前 nvwa_common/include/nvwa_common/top_from_base_plane.hpp:139-143
const Eigen::Vector3d up=base.axes.col(2).normalized();
const Eigen::Vector3d u =base.axes.col(0).normalized();
const Eigen::Vector3d v =base.axes.col(1).normalized();
const Eigen::Vector3d plane=base.center+up*(base.edge*.5);
```

把基座立方体的“顶面”当成 `center + axes.col(2)·edge/2`；节点的
`verified_base_for`（修正前
`nvwa_br/nvwa_br_tensorrt/src/tensorrt_box_pipeline_node.cpp:2579-2580`）用同一个
假设算高度窗 `gap ∈ [−0.06, +0.40]`。

问题：`axes.col(2)` 只有在**近距**生产者那里才是顶面法向。两处生产者填轴的约定不同：

| 生产者 | 实测的面 | `axes.col(2)` 是什么 | 竖直轴在哪 |
|---|---|---|---|
| 近距 `fitLocalCube(measured,cloud,edge,partial,up)`（v3 堆叠路径） | 积木的**顶面** | 顶面法向（≈ 重力上方向） | col(2) |
| 远距 `previewFrontQuadCube` → `fitLocalCube`（b132 far-mask 路径，`preview_front_face.hpp:144`，`axes.col(1)` 在 `:147` 重正交化） | 积木的**前立面** | 前立面法向 = **深度轴**（指向远离相机） | 前立面内最接近重力的那条切线：这次掩膜是 col(1)，下一个掩膜是 col(0) |

`physical_cad.hpp:94` 的 `q.axes.col(0)=x; q.axes.col(1)=y; q.axes.col(2)=x.cross(y)`
说明 `col(2)` 的定义就是“被拟合的那个面的法向”，不含任何重力语义。

实测（本仓库离线重放，光学坐标系 `up = (0,-1,0)`）：

| 已验证 350 基座 | `axes.col(2)` | `col(2)·up` | 竖直切线 | `|切线·up|` |
|---|---|---|---|---|
| `frame_1629/0` | (0.011, −0.074, 0.997) | 0.074 | **col(1)** | 0.9973 |
| `frame_1988/0` | (0.028, −0.003, 1.000) | 0.003 | **col(0)** | 0.9952 |

于是“顶面”落到了基座的**背面**：`frame_1629/0` 的 `center + col(2)·0.175`
在 `z = 2.659`，而该基座实测前立面在 `z ≈ 2.31`，真正的顶面在
`(x, y, z) ≈ (−0.235, −0.346, 2.471)`（即 `center + col(1)·(−0.175)`）。
所有同层目标的云因此落在“顶面”下方 0.33–0.39 m，先被高度窗拒掉，
`top_from_base` 连尝试都做不到：HEAD 上 475 个掩膜 `derived = 0`，
尝试 4 次（3 次测完被判 `FOOTPRINT_TOO_LARGE`，1 次触发条件不符
`NOT_GRAZING_FAILURE`）。

`nvwa_common/test/test_b132_top_from_base.cpp` 的 `verifiedBase()` 手工把
`axes.col(2)` 设成 `kUp=(0,−1,0)`，即只测了“实测面就是顶面”的合成情形，
所以这个错误一直没有被单测发现。

## 2. 修正：竖直轴明确由重力选择，并记录

新增 `baseTopPlane()`（`nvwa_common/include/nvwa_common/top_from_base_plane.hpp`），
规则与仓库里已有的“无定向立方体取最竖直轴”完全一致
（`physical_cad.hpp:274` `localCubeBottomPose`、`preview_tower_model.hpp:31`、
`preview_occluded_base.hpp:29`、`b131_pair_geometry.hpp:262`）：

```cpp
for j in 0..2:  d_j = |axes.col(j) · world_up|        // world_up 默认 (0,-1,0)
k = argmax d_j
if best - runner_up < .20      -> BASE_UP_AMBIGUOUS   // 约 45°，两轴并列
if best < .9659 (cos 15°)      -> BASE_NOT_UPRIGHT    // 沿用 preview_occluded_base 的同一个常数
up = axes.col(k)，符号由重力给（up·world_up > 0）
point = base.center + up·base.edge/2                  // 真正的顶面中心
```

输出 `BaseTopPlane{ok, axis, up, point, alignment, runner_up, reason}`：
**选了哪一列、对齐度多少、次优多少** 全部上报，供人审计。

调用点（只有一条调用链，都是远距）：

- `topFromBasePlane`（`top_from_base_plane.hpp:237`）改用 `baseTopPlane`，
  并把 `up_axis / up / up_alignment / up_runner_up` 写进结果；
  基座不合格时原因直接沿 `BASE_NOT_UPRIGHT` / `BASE_UP_AMBIGUOUS` 上抛。
- 节点 `verified_base_for`（`tensorrt_box_pipeline_node.cpp:2586`）用同一个函数
  算高度窗：不是“直立”（或列歧义）的基座直接跳过，绝不去猜是哪一面。
- `previewFarMaskCube` 把轴信息与被拒尝试的度量继续往上抛；
  新增证据键 `far_mask_top_from_base_axis`：
  `up_axis=1,up=(0.003,-0.997,-0.074),alignment=0.9973,runner_up=0.0738,rule=GRAVITY_COLUMN,depth_axis_col2=true`。
- `far_mask_top_from_base_metrics` 增加 `coverage / slab_support / points / in_slab`；
  被拒的派生同样带着 `height_m / edge_m / ratio / tol_m`（以前只在 `derived=true`
  时才有数字，等于判决不可审计）。

### 2.1 轴约定（明确声明）

`LocalCube`：`center` 是**立方体中心**，`axes` 正交（`det = +1`），三个方向
都占 `±edge/2`；**结构体里不存“哪根是上”**。

- **深度轴（被拟合面的法向）永远是 `axes.col(2)`**：
  `fitLocalCube` / `fitSizeUnknownCube` / `previewFrontQuadCube` 都这样写，
  远距基座里它就是实测前立面法向（`depth_axis_col2=true` 会写进证据）。
- **竖直轴由 `baseTopPlane` 选，并写进 `up_axis`**：
  近距基座 `up_axis = 2`（与修正前 `col(2)` 完全一致）；
  远距基座 `up_axis = 0` 或 `1`（掩膜角点顺序决定，见上表）。
- `topFromBasePlane` 的两个面内轴固定为
  `u_axis = (axis==2 ? 0 : axis==0 ? 1 : 0)`、`v_axis = (axis==2 ? 1 : 2)`：
  `u` = 面内水平切线（“面内左右边”），`v` = 深度方向（近距即 col(1)，远距即 col(2)）。
  `axis==2` 时与修正前逐字节相同。
- 派生出的 0.20 立方体 **`cube.axes == base.axes`**（不重新定向）：
  它的 `col(2)` 仍然是基座的深度轴，竖直轴是 `up_axis` 那一列，
  两者由单测 `assert(|cube.axes.col(2)·up| < 1e-9)` / `assert(|cube.axes.col(up_axis)·up| > .999)` 钉住。
- 近距立方体的生成与消费**没有任何改动**：`fitLocalCube`、
  `localCubeBottomPose`、`measurePreviewLayerContact`、`preview_dual_face`、
  `span_lattice_cubes` 一字未动；`test_b132_top_from_base.cpp` 与其余 9 个测试程序
  在改动前后输出逐字节相同（见 §4.3）。

## 3. 离线重放（全部 13 个 session / 247 帧 / 475 掩膜）

### 3.1 判据列：**一字未变**

全部 475 行 `FARMASK` 的 `diff` 为空（判据列一字未变）：

| 聚合 | 修正前 (HEAD 1a5fd26) | 修正后 |
|---|---|---|
| `cube=` | NONE 463 / TOP200 1 / BASE350 11 | 同 |
| `far_mask_350` | `--`378, ORTHO 15, SIDE_SUPPORT 23, EDGE_LENGTH 38, CAD_FIT 8, OK 8, OK_MULTI_FRAME 3, INTERIOR_SUPPORT 1, CORNER_SUPPORT 1 | 同 |
| `far_mask_200` | `--`378, EDGE_LENGTH 91, ORTHO 3, INTERIOR_SUPPORT 1, SIDE_SUPPORT 1, OK 1 | 同 |
| `quad` | `--`326, OK_BOUNDARY_RIM 56, OK 40, MASK_CONCAVITY 36, MASK_IOU 13, MASK_QUAD_FAIL 2, RECTIFIED_OK 1, MASK_CLIPPED 1 | 同 |
| `cloud_evidence` | SINGLE 472 / MULTI_FRAME 3 | 同 |
| `SUMMARY` | `frames=247 masks=475 base350_verified=11 top200_verified=1 base350_multi_frame=3` | 同 |

350/200 的判决没有一个变化，这正是这次修正的边界。

### 3.2 高度窗里的 `gap_m`（同帧已验证 350 基座，节点自己的规则）

`FARBASE2` 31 行里 class-2（0.20 令牌）掩膜 5 个（上一轮文档写“12 个”数不对；
31 行里其余是 class-0 的基座自身/下层块/邻块）：

| 掩膜 | 修正前 `gap_m` | 修正后 `gap_m` | 选中的基座轴 | 对齐度 |
|---|---|---|---|---|
| `frame_2081/2` | −0.365 | **+0.064** | 1 | 0.9928 |
| `frame_2082/2` | −0.394 | **+0.056** | 0 | 0.9914 |
| `frame_2083/2` | −0.346 | **+0.066** | 1 | 0.9944 |
| `frame_1629/2` | −0.335 | **+0.075** | 1 | 0.9973 |
| `frame_1988/2` | −0.342 | **+0.053** | 0 | 0.9952 |

5 个全部从“低于窗下界 0.27–0.33 m”变成窗内 `[+0.053, +0.075]`。
用**会话内**（非节点规则）基座做的旁证测量（`diag_gap`）也一致：
同帧基座对 `frame_1629/2` 是 −0.335 → +0.075；对 `frame_1988/2` 是 −0.342 → +0.053。

其余 class-0 掩膜的 `gap_m` 也随之正确：基座自身掩膜 −0.17（自身云中位在自身
顶面下方半个块高）、下层块 −0.52、更上一层块 +0.176/+0.188、0.46 m 之上 +0.459/+0.470。
旧规则下这些数字毫无物理意义（全部落在 −0.33 附近），现在每一个都能用几何解释。

### 3.3 `top_from_base` 尝试与被拒原因

| | 修正前 | 修正后 |
|---|---|---|
| 派生尝试（`!= NOT_ATTEMPTED`） | **4**（3 个 `FOOTPRINT_TOO_LARGE` + 1 个 `NOT_GRAZING_FAILURE`） | **12**（`CAD_COVERAGE` 6、`OFF_BASE` 2、`SILHOUETTE_RESIDUAL` 2、`SLAB_COVERAGE` 2） |
| `derived=true` | **0** | **0** |
| `HEIGHT_WINDOW` 拒（未尝试） | 28 | 24 |

### 3.4 5 个 class-2 候选的详细数字（修正后）

| 掩膜 | 选中轴 | 高 `height_m` | 足迹水平 `a` (m) | 足迹深度 `b` (m) | 超出基座顶面 `overhang` | 壳覆盖 `coverage` | `[0,0.20]` 层内占比 `slab_support` | 轮廓前向模型 `residual/tolerance px` | 结论 |
|---|---|---|---|---|---|---|---|---|---|
| `frame_2081/2` | 1 | 0.064 | −0.111…+0.104 | −0.214…−0.108 | 0.039 | 0.000 | 1.000 | 11.66 / 12.10 | `CAD_COVERAGE` |
| `frame_2082/2` | 0 | 0.056 | −0.110…+0.113 | −0.248…−0.111 | 0.073 | 0.000 | 1.000 | — | `OFF_BASE` |
| `frame_2083/2` | 1 | 0.066 | −0.115…+0.112 | −0.212…−0.093 | 0.037 | 0.000 | 1.000 | 10.66 / 12.02 | `CAD_COVERAGE` |
| `frame_1629/2` | 1 | 0.075 | −0.125…+0.122 | −0.206…−0.011 | 0.031 | 0.007 | 1.000 | 13.71 / 14.57 | `CAD_COVERAGE` |
| `frame_1988/2` | 0 | 0.053 | −0.135…+0.113 | −0.213…−0.037 | 0.038 | 0.000 | 0.994 | 15.99 / 14.53 | `SILHOUETTE_RESIDUAL` |

读法（这就是“200 到底能不能派生”的答案）：

1. 几何现在**对了**：云的 99.4–100% 落在基座顶面之上 0–0.20 m 的层里，
   水平方向在 ±0.13 m 内、深度方向在基座前立面附近，这就是“坐在 350 块顶面上”的位置。
2. 但云端的高度只有 **0.053–0.075 m**（0.20 立方体的可见前立面中位高应为 0.10 m），
   宽度 0.21–0.25 m、深度 0.11–0.21 m 且整体比“居中令牌”靠前 0.06–0.10 m；
   结果是派生 0.20 立方体的 0.78 壳覆盖率只有 **0.000–0.007**。
3. 轮廓前向模型的残差在 10.7–16.0 px，窗口 12.0–14.6 px：5 个里 2 个刚好落进窗口，
   3 个超出——这个判决与“对象比 CAD 矮一半”的既有测量一致
   （见 `docs/b132_far_cloud_multiframe.md` §6 与
   `test_b132_top_from_base.cpp` 的 `testEndToEndHalfHeightBlobIsRefused`）。

**结论**：轴修正解除了真正的阻塞（派生第一次被真正执行，几何第一次可说清），
但 **0.20 派生没有因此出现：`derived` 仍然 0**。挡住它的不是轴、不是覆盖率门限，
而是这批录制掩膜本身的形状——它们是约 0.06 m 高、0.22 m 宽的斑块，
不满足 0.20 立方体的壳支撑。要拿到 `derived=true`，需要能看到 0.20 令牌完整立面的
画面，而不是放宽任何门限。

## 4. 单元测试

新增 `nvwa_common/test/test_b132_far_base_axis.cpp`，注册进
`scripts/b132.sh` 的 `check)`。它先在真几何上把远距基座**用真正的远距拟合器**
造出来（`previewFrontQuadCube` 拟合一个 0.35 立方体的前立面云 + 四角像素），
再用这个基座跑 `topFromBasePlane`：

```
PASS far base axis convention: col(2) is the depth axis (dot up=0), vertical tangent in col(1)/col(0), top plane 0 0.4 3.9 vs back face z=4.075
PASS far base derives 0.20 token: up_axis reported, derived cube keeps the base depth axis
PASS far base foreshortened: up_axis=1 residual_px=0.95447 tolerance_px=9.73305 (near-style control identical, up_axis=2)
PASS near-style base unchanged: up_axis=2, plane on col(2), edge=0.2 height=0.2 ratio=0.571429
PASS tilted base refused: 30deg -> BASE_NOT_UPRIGHT, 45deg -> BASE_UP_AMBIGUOUS, yaw/roll about up still derives
PASS far base refusals: base verified, CAD ratio, floating, beside, overhanging (edge_a=0.2), point count
PASS baseTopPlane contract: refusals named, up sign is gravity's
PASS b132 far base axis
```

断言要点：

- 远距基座 `|col(2)·up| < 1e-9` 且 `|竖直切线·up| > .999`；两个角点顺序分别得到
  `up_axis = 1` 和 `up_axis = 0`；旧的 `col(2)` 假设被钉死为“基座背面”：
  `center + col(2)·0.175 = (0, 0.575, 4.075)`，距真实顶面中心 0.2475 m。
- 竖直切线的**符号来自重力**：远距基座 `col(1)·up = −1`（掩膜角点自上而下走），
  仍得到 `up = (0,−1,0)`。
- 派生成功的两个断言：`inferred=true`、`size_status=NOT_MEASURED`、
  `axes == base.axes`、`|col(2)·up| < 1e-9`、`|col(up_axis)·up| > .999`、
  底面正好在基座顶面、同心距 0.10。
- 与近距式基座（`col(2)=kUp`）在同一输入上**结果完全相同**
  （中心、`edge_a/b`、`silhouette_px`、`silhouette_tolerance_px` 逐项相等），
  只是 `up_axis` 分别是 1/0 与 2。
- 拒判：`BASE_NOT_UPRIGHT`（30° 倾斜，`alignment = cos30 = 0.866`）、
  `BASE_UP_AMBIGUOUS`（45°，两轴并列，`alignment == runner_up`）、
  绕竖直轴滚转/偏航仍可派生、CAD 比例（0.30/0.35 足迹）、
  悬空 +0.30 m（`SLAB_SUPPORT_LOW`）、旁边 0.30 m（`OFF_BASE`）、
  悬挑（中心在基座顶边，`overhang = 0.100 m`，`OFF_BASE`）、
  0.20 令牌不能当 350 基座（`BASE_EDGE`）、未验证/低覆盖/非正交基座（`BASE_NOT_VERIFIED`）、
  点数量与 NaN。
- 被拒尝试的度量必须上报：`points / in_slab / height_m / silhouette_px / up_axis` 都有值。

### 4.1 `bash scripts/b132.sh check`

`check)` 全部 PASS：36 行 `PASS`，退出码 0（8 个纯头文件程序 +
`test_b132_top_from_base.cpp` + `test_b132_far_cloud_fusion.cpp` +
新增的 `test_b132_far_base_axis.cpp` + `b54_debug_capture --self-test` +
`test_b131_audit.py`）。

构建与引擎（同一 commit）：

```
[B123] VERIFIED BUILD 54681bb | .../nvwa_132_sym12k/install/nvwa_br_tensorrt | B123_TOWER_CARDS_V4
build/nvwa_br_tensorrt/b123_build_receipt 第一行 = 54681bbf8c41…  ==  git rev-parse HEAD
[B132] 3 engine checksums verified in .../models/b56/r9
  ac1404752b1da1e3fb7dbb0d37677de5c564cd9636844719efcd5a4ca4a6e5ba  r9_box_detect_cls_fp16.engine
  a731bb7be966fe0be0d75453054bbf371b9a6ee0cbcb1e8528b58e1acb655d8d  r9_box_instance_seg_fp16.engine
  3cdd7c731accaabdea1d5dd0a8aa2c818e1699b06e734284adca775daeea6e61  r9_cube_kpt8_roi_fp16.engine
```

没有导出、没有换引擎。

### 4.2 近距回归：逐字节相同

把 HEAD 的 `nvwa_common/include` 与 `nvwa_common/test` 用
`git archive HEAD | tar -x` 解到临时目录，同一份测试源码分别对旧头文件与新头文件编译，
输出 `diff`：

```
SAME  b132_observed_tower
SAME  preview_tower_semantics
SAME  weighted_preview_fusion
SAME  b131_far_instance
SAME  b131_seg_proposal
SAME  b130_stack
SAME  b130_seam_core
SAME  b130_display_policy
SAME  b132_far_cloud_fusion
IDENTICAL top_from_base suite output
```

（其中 `test_b132_top_from_base.cpp` 打出来的被断言数字全部未变，例如
`edge=0.2 height=0.2 ratio=0.571429 tol=0.0583033 grazing=0.0499221`、
`foreshortened accept: edge_a=0.2 edge_b=0 height=0.1 residual_px=0.95447 tolerance_px=9.73305`。）

## 5. 假阳性审计

| 想排除的 | 结果 | 证据 |
|---|---|---|
| 200 令牌被当成 350 基座 | 不可能 | `remember_base` 要求 `edge == .35` 且 `!inferred`；派生立方体 `inferred=true`、`edge=.20`，且 `verified_bases` 只收 `w.base_cube`（`edge≥.25`）；单测 `BASE_EDGE`。`far_mask_350`/`cube=` 聚合修正前后完全相同（11 个 BASE350）。 |
| 邻块被当成令牌 | 被拒 | 同帧 350 块掩膜：基座自身 `gap = −0.17`、下层块 `−0.52`、更上一层块 `+0.176/+0.188` → 进入派生后 `SLAB_COVERAGE`（`slab_support = 0.597/0.642`，因为 0.35 高的云超出 `[0,0.20]` 层）；0.46 m 之上的掩膜被高度窗拒（`+0.459/+0.470`）。 |
| 倾斜塔产生伪顶面 | 被拒 | `alignment ≥ 0.9659`（cos 15°，沿用 `preview_occluded_base.hpp` 的 `MIDDLE_NOT_UPRIGHT` 门限）否则 `BASE_NOT_UPRIGHT`；45° 并列则 `BASE_UP_AMBIGUOUS`。单测 `baseTopPlane` 对 30°/45° 直接给出这两个原因，`topFromBasePlane` 原样上抛。 |
| 近距判决被改 | 没有 | `FARMASK` 475 行 `diff` 为空；9 个既有测试程序输出逐字节相同；`topFromBasePlane` 只被 `previewFarMaskCube`（远距，`z ≥ 1.5`）调用；`verified_base_for` 只被 `run_far` 调用。 |
| 派生路径之外的消费方 | 未触及 | `fitLocalCube` / `localCubeBottomPose` / `measurePreviewLayerContact` / `preview_dual_face` / `span_lattice_cubes` / `b131_*` 全部未改。 |

## 6. 交付判定（诚实版）

- 根因：**已定位并修正**（远距基座的 `axes.col(2)` 是深度轴，不是竖直轴）。
- 尝试次数 4 → **12**；`gap_m` 从 −0.33…−0.39 进入窗内 +0.053…+0.075。
- `derived=true`：**0 → 0，没有出现**。5 个 class-2 候选现在能被测量、能被解释，
  但都被 `CAD_COVERAGE`(3) / `OFF_BASE`(1) / `SILHOUETTE_RESIDUAL`(1) 拒绝，
  原因是掩膜云只有约 0.06 m 高、0.22 m 宽，不是 0.20 立方体的壳。
  这是“数据不是 200 令牌”的判决，不是门限或坐标约定的判决。
- 350 基座验证率、200 独立验证率、`cloud_evidence` 分布：**完全不变**
  （11/475、1/475、SINGLE 472 / MULTI_FRAME 3）。
- 没有放宽任何门限、没有改任何近距语义、没有触碰引擎。
- **没有**硬件/实车测试结论。

### 6.1 仍然存在的缺口（这次没动，记录在此）

1. **多帧验证出的 350 基座不会给同一掩膜自己派生顶层**：
   `previewFarMaskCube` 内部那次 `previewFarMaskCube(fusion->cloud, …, nullptr, nullptr)`
   对 `verified_base` 传的是 `nullptr`，所以“本掩膜靠 5 帧融合才验证成 350”时，
   它自己的 200 派生不会被尝试；同帧里**之前**的掩膜验证出的基座才能被复用
   （节点 `remember_base` 收的是 `w.far_mask.cube`，含多帧基座）。
   实测里 2081/2082/2083 三个 class-2 掩膜走的是“前一个掩膜的多帧基座”，
   所以这次 5 个候选都能被测量；但这条限制本身仍然在。改它属于另一处改动。
2. **基座只在同帧内复用**：`verified_bases` 是每帧的，跨帧基座不使用
   （本轮 `diag_gap` 的会话级测量给出了跨帧数字，只是为了旁证，不是节点行为）。
3. 0.20 派生要真的产出 `derived=true`，需要看到 0.20 令牌足够大的可见立面；
   这批录制里那 5 个掩膜的云只有约 0.06 m 高。

## 7. 复现

```bash
cd /data/workspace/nvwa_132_sym12k
# 编译离线仪器
g++ -std=c++17 -O2 -I/usr/include/eigen3 -Invwa_common/include \
  nvwa_common/test/b132_far_mask_replay.cpp $(pkg-config --cflags --libs opencv4) \
  -o build/b132_pair_replay/farmask
# 或
bash scripts/b132.sh replay-farmask <frames 目录>

# 全量重放（13 个 session / 247 帧 / 475 掩膜）
frames=(); for d in /home/yht/nvwa_b132_debug_*/frames; do
  mapfile -d '' -t c < <(find "$d" -mindepth 1 -maxdepth 1 -type d -name 'frame_*' -print0 | sort -z)
  frames+=("${c[@]}"); done
build/b132_pair_replay/farmask "${frames[@]}" > /tmp/farmask_after.txt
grep '^FARBASE' /tmp/farmask_after.txt | grep ' class=2 '        # 5 个 class-2 候选
tail -1 /tmp/farmask_after.txt

# 单元测试
bash scripts/b132.sh check
# 编译与引擎校验
bash scripts/b132.sh build && bash scripts/b132.sh check && bash scripts/b132.sh engines
```

未入库的一次性诊断（本轮用的，放在 `build/b132_pair_replay/` 之外，不进 git）：
`diag_gap`（对每个远距 class-2 掩膜给出旧/新轴规则下的 `gap_m`）、
`probe_axis`（打印已验证基座的 `col(0..2)` 与两种“顶面”位置）。
