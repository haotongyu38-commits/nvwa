# B132 远距 350 基座的云支撑复核（多帧） / far 350 base cloud support (multi-frame)

状态：测量 + 实现记录。仅离线回放与单元测试，**没有**硬件/上车测试结论。

## 1. 问题

`previewFarMaskCube` 的 350 基座层在远距被**云支撑**类判决挡住，而不是被平面、尺寸或正交判决挡住：
475 个掩膜里 423 个能走到度量门，其中 37 个（class-0）用 `fitFarSilhouetteSquare`
量出的面边长已经落在派生窗口 [0.3163, 0.3587] 内，随后在
`SIDE_SUPPORT`(15) / `CAD_FIT`(4) / `CLOUD_COVERAGE`(2) 等云判决上失败。

## 2. 先测量：这些被拒的点到底在哪里

仪器：`build/b132_pair_replay/diag_gates.cpp`（未入库的离线诊断，同一采样/平面/
轮廓平方/门限代码），把每个失败掩膜的**整团掩膜云**相对拟合前平面的残差分布、
每边 5 个切向分箱的支撑数、以及 CAD 壳在 1x/1.5x/2x 容差下的覆盖率打出来。

实测（全部 13 个 session、247 帧、475 掩膜）：

| 掩膜 | z (m) | band (mm) | σ_MAD (mm) | in-band/全云 | 壳覆盖@24mm | @36mm | @48mm |
|---|---|---|---|---|---|---|---|
| frame_1718/0 | 3.05 | 24.0 | 24 | 424/653 = 0.649 | 0.698 | 0.861 | 0.951 |
| frame_2079/0 | 3.05 | 24.0 | 34 | 358/692 = 0.517 | 0.629 | 0.801 | 0.871 |
| frame_515/0  | 2.88 | 24.0 | 40 | 330/701 = 0.471 | 0.615 | 0.745 | 0.827 |
| frame_878/0  | 2.67 | 22.8 | 39 | 402/816 = 0.493 | 0.626 | — | — |

关键结论（这决定了设计方向）：

1. **残差分布是单峰宽尾噪声，不是第二个面。**
   `frame_878/0` 掩膜内 7511 个像素对拟合平面的残差直方图（20 mm 分箱）：
   `-140:27 -120:74 -100:244 -80:335 -60:679 -40:981 -20:1685 0:1807 +19:1008 +39:666 +59:5`。
   只有一个模式，没有侧面的第二个峰。帧内深度跨度 2.608–2.776 m（168 mm）。
   `frame_2079/0` 的逐面支撑：前平面 339 点 rms 13.7 mm、+X 面 134 点 rms 13.9 mm、
   +Y 面 63 点 rms 13.6 mm —— 但 ±24 mm 带内 `+X` 面本来就该有 ~48 点（均匀假设），
   134 点里超出噪声底的部分不足以构成一个独立可用、可做残差判定的侧面。
   对离面点单独做 RANSAC 得到的“第二平面”法向夹角 29°–85°、rms 12 mm，
   与**对噪声拟合**无法区分：把它当成第二面就是自欺。
   → **方向 (a) 多表面在这批数据上没有可测收益**，而且接触面（前脸/侧脸交线）处的
   飞点本来就没有 in-band 点，硬把它算作支撑等于放宽 `SIDE_SUPPORT`。

2. **0.78 覆盖率是对“点级噪声”的度量，而 24 mm 带在 2.6–3.1 m 只有 0.7–1.0σ。**
   `band = clamp(0.0032 z², 0.010, 0.024)`，而实测 σ_MAD = 24–40 mm。
   高斯下 P(|r| ≤ 24 mm) 在 σ = 34 mm 时约 0.52，与实测 in-band 0.47–0.52 一致；
   要 0.78 需要 σ ≤ 19.6 mm。**单帧数据达不到，不是因为几何不对，而是因为噪声。**

3. **相机的多帧观测是独立的。** 同一 session 的连续 5 帧间隔 33.35 ms（`meta.txt`
   的 `stamp_ns`），机位与塔都不动，因此可以对**同一像素**做时间维平均。
   逐像素 5 帧融合后重新拟合平面（离线测量）：

   | 组 | 单帧 in-band(24mm) | 逐像素均值融合 | 去极值均值(去1高1低) |
   |---|---|---|---|
   | 2079..2083 | 0.376–0.608 | 0.802 | 0.782 |
   | 1718..1722 | 0.447–0.669 | 0.769 | 0.736 |
   | 875..879   | 0.453–0.564 | 0.755 | 0.671 |

   → 融合把 σ 降到约 12–13 mm（median|r| 从 21.9→11.6 mm），0.78 门第一次变得可达。

## 3. 设计：多帧融合云 + 不变的门限

**不改任何门限**：`0.78` 壳覆盖率、`4/5` 侧边分箱、14/16 内点格、≥2 角点支撑、
`rangePlaneRmsFromBand`、`rangeSizeTolerance` 全部保持原值；
`band` 仍由 `clamp(.0032 z², .010, .024)` 给出。唯一变化是**云的来源**：
同一检测在最近若干帧的同像素深度做时间维去极值平均，得到噪声更小的云，
然后**同一个** `previewFarMaskCube` 在同一张掩膜、同一个 ROI、同一组 K/D 上重跑一遍。

规则（`nvwa_common/include/nvwa_common/far_cloud_fusion.hpp`）：

- 只累加同一 class、**更早的 frame sequence**、`stamp` 年龄 ≤ 500 ms、且与当前框
  IoU ≥ 0.5 的历史观测；最多 4 帧（+ 当前帧 = 5）。
  违反分别记 `TRACK_RESET_STALE` / `TRACK_RESET_MASK` / `TRACK_FRAMES_LOW`。
- 每个像素必须至少有 3 帧的有效观测（含当前帧），否则该像素不进融合云
  → `FUSED_POINT_COUNT`。
- 融合值 = **去极值均值**（n≥3 时去掉一个最大值和一个最小值，其余取平均；
  n=3 即中值）。这是稳健且有效的估计量，实测优于单取中值。
- 同一像素在一帧内只可能出现一次；`sequence` 必须严格更早，因此同一帧重复喂入
  不会被当成多帧证据（`TRACK_DUPLICATE`）。
- **运动/变尺检测**：对每个参与帧 j 做 leave-one-out——该帧深度减去“其余帧均值”，
  在共享像素上**取中值**得 `offset_j`，再取各帧 `|offset_j|` 的最大值。
  **为什么是中值而不是均值（实测）**：在 5 组录制的静态 5 帧上，
  同一像素跨帧残差的中值偏移是 0–22 mm，而**均值**偏移是 4–83 mm——均值被少数
  飞点主导，会把静态塔全部判成移动。容差取 **1 个 `band`**（3 m 时 24 mm）：
  静态组全部 ≤22 mm 通过，而位移 >band 的塔会把融合云劈成双峰，0.78 覆盖率与
  4/5 侧边门限自己就会拒绝。`offset_mean_m` 也一并记录，便于审计。
- **同检测检测**：当前像素能在该历史帧里找到同像素有效深度的比例 ≥ 0.5，
  否则该帧不参与（`TRACK_RESET_MASK`），并报告 `agreement_min`。

融合云只允许**升级 350 基座**，且只在单帧 350 的失败属于**云支撑类判决**
（`CLOUD_COVERAGE` / `SIDE_SUPPORT` / `INTERIOR_SUPPORT` / `CORNER_SUPPORT` /
`CAD_FIT` / `PLANE_SUPPORT_LOW` / `MASK_DOMINANCE`）时才尝试。
单帧的轮廓/尺寸/正交判决不会被多帧推翻——那些判决与深度噪声无关。
200 层不从融合云取独立判决；`top_from_base` 派生路径保持原样，
派生立方体仍然 `inferred=true` / `NOT_MEASURED`。

新判决码：`OK_MULTI_FRAME`（`far_mask_350`）、证据字段
`far_mask_cloud_evidence = SINGLE | MULTI_FRAME`，以及
`far_mask_single_350`（被替换前的单帧判决）、`far_mask_fusion`（融合状态）。

## 4. 结果（离线重放，全部 475 个掩膜 / 247 帧 / 7 个录制 session）

回归控制：把同一批输入分别用 `fusion=nullptr` 与带融合各跑一次，
`single_350/single_200/single_reason/single_cube/single_cov` 是“改动前那一行会有的判决”。
逐行逐列对比 `/tmp/farmask_before.txt`：**475/475 掩膜的既有非判决列完全相同，
单帧判决列 0 处不一致**（`far_mask_350`、`far_mask_200`、`reason`、`cube`、`cube_cov`）。

| 统计量 | before | after |
|---|---|---|
| `cube=` BASE350 | 8 | **11** |
| `cube=` TOP200 | 1 | 1 |
| `far_mask_350 = OK` | 8 | 8 |
| `far_mask_350 = OK_MULTI_FRAME` | — | **3** |
| `far_mask_350 = SIDE_SUPPORT` | 25 | 23 |
| `far_mask_350 = CAD_FIT` | 9 | 8 |
| `far_mask_200 = OK` | 1 | 1 |
| `cloud_evidence = MULTI_FRAME` | — | 3 |

融合状态被调用 475 次的分布：`NO_HISTORY` 296、`TRACK_FRAMES_LOW` 53、
`POINT_COUNT` 31、**`OK_MULTI_FRAME` 29**、`TRACK_RESET_MASK` 26、
`TRACK_RESET_STALE` 23、`TRACK_RESET_MOVED` 17。

21 个“云支撑类拒绝”的候选掩膜里：9 个因为历史帧不足（`TRACK_FRAMES_LOW`，录制包每次
触发只存 5 帧，组内第 1–2 帧没有 3 帧历史）、6 个 `TRACK_RESET_MOVED`、
1 个 `TRACK_RESET_STALE`、6 个拿到可用融合云，其中 **3 个升级成功**。

## 5. 假阳性审计：新通过 3 个 350 基座

| 掩膜 | class | z | 轮廓边（sil_edge） | 单帧判决 | 多帧判决 | 融合帧/序列 | span | offset | 像素一致率 | 融合覆盖率 |
|---|---|---|---|---|---|---|---|---|---|---|
| `…/frame_2081/0` | 0 | 3.044 m | 0.3688 m | `CAD_FIT` | `OK_MULTI_FRAME` | 3 / 2080,2079 | 66.7 ms | 4.00 mm | 0.963 | 0.815 |
| `…/frame_2082/0` | 0 | 3.058 m | 0.3031 m | `SIDE_SUPPORT` | `OK_MULTI_FRAME` | 4 / 2081,2080,2079 | 100.0 ms | 10.67 mm | 0.977 | 0.927 |
| `…/frame_2083/0` | 0 | 3.029 m | 0.3531 m | `SIDE_SUPPORT` | `OK_MULTI_FRAME` | 5 / 2082,2081,2080,2079 | 133.3 ms | 9.25 mm | 0.964 | 0.937 |

三条都是同一个 session `nvwa_b132_debug_20261219_223301_18603` 的同一座塔（2079–2083
连续 5 帧，帧距 33.35 ms），额外证据**全部来自真实的多帧**（同一像素、同一掩膜、
同一 class、序列号严格递增），**没有**任何几何或阈值改动：`0.78` 覆盖率、
`4/5` 侧边分箱、16 格内点、2 角点、`rangeSizeTolerance` 都按原值在融合云上重算。
三个立方体均为 `inferred=false`、`size_status=NOT_MEASURED`（实测尺寸仍是
`size_status` 之外的 CAD 判据给出，未把 CAD 尺寸写成实测尺寸）。

真实远距 class-2 掩膜的命运（0.150 m 前缩轮廓，逐个核对；四条都测得 `sil_edge = 0.1500 m`）：

| 掩膜 | z | sil_edge | sil_iou | 单帧 350/200 | after 350/200 | cube | 融合状态 |
|---|---|---|---|---|---|---|---|
| `frame_1718/2` | 3.051 m | 0.1500 | 0.5229 | `EDGE_LENGTH`/`EDGE_LENGTH` | `EDGE_LENGTH`/`EDGE_LENGTH` | `NONE` | `TRACK_RESET_STALE` |
| `frame_2079/2` | 3.037 m | 0.1500 | 0.6517 | `EDGE_LENGTH`/`EDGE_LENGTH` | `EDGE_LENGTH`/`EDGE_LENGTH` | `NONE` | `TRACK_RESET_STALE` |
| `frame_2080/2` | 3.044 m | 0.1500 | 0.6087 | `EDGE_LENGTH`/`EDGE_LENGTH` | `EDGE_LENGTH`/`EDGE_LENGTH` | `NONE` | `TRACK_FRAMES_LOW` |
| `frame_1362/3` | 2.567 m | 0.1500 | 0.4980 | `EDGE_LENGTH`/`EDGE_LENGTH` | `EDGE_LENGTH`/`EDGE_LENGTH` | `NONE` | `NO_HISTORY` |

四条 `top_from_base` 仍 `NOT_ATTEMPTED`，`cloud_evidence=SINGLE`。也就是说：
**多帧证据没有把任何一个 200 token 升格成 350 基座**，也没有让任何一个 200 变成
“已验证 200”——它们的拒绝来自 `EDGE_LENGTH`（轮廓边 0.150 m，与 CAD 0.20/0.35 都
差得远超派生窗），这是轮廓判决，按设计不被多帧推翻。

## 6. 收益：350 基座确实多了 3 个，但 200 派生**仍然没有被触发**——原因已定位

`far_mask_350` 验证率 8/475 → **11/475**（+0.63 个百分点，相对 +37.5%）。
但 `top_from_base` 的尝试次数 **before 4 次 / after 4 次，`derived=true` 都是 0**。

实测定位（`build/b132_pair_replay/diag_up`，未入库的诊断程序）：
`frame_2081/0` 的 350 基座 `axes.col(2) = (+0.057, −0.027, +0.998)`——
即 `fitLocalCube` 给出的第三轴是**实测面法向（深度轴，指向远离相机）**，
不是重力上方向。`topFromBasePlane` 用 `up = base.axes.col(2)`、
`plane = center + up·edge/2` 构造“基座顶面”，实际得到的是基座的**背面**
（`plane_z = 2.660` 而实测前面在 2.485）。因此节点 `verified_base_for` 的高度窗
`gap ∈ [−0.06, +0.40]` 对所有同深度处的物体都拒绝：实测 12 个远距 class-2 掩膜的
`gap = −0.33 … −0.39 m`（例如 `frame_2081/2` 为 −0.365 m），
而窗的下界是 −0.06 m。

也就是说：**剩下的缺口不在 0.78 覆盖率门限，而在 option-2 基座→顶层派生用错了轴**。
`nvwa_common/test/test_b132_top_from_base.cpp` 里的 `verifiedBase()` 手工把
`axes.col(2)` 直接设成 `kUp=(0,−1,0)`（世界竖直方向），所以单测覆盖的是
“实测面就是顶面”的合成情形，而远距路径实测到的是前立面。修正它意味着给整条
`top_from_base` 路径换几何约定（还牵涉近距路径），属于另一个独立改动，
本次**没有**静默修改，只把实测数字留在这里。

> **后续（已修）**：这个轴问题在 `docs/b132_far_base_axis.md` 里独立修掉了——
> 竖直轴改为由重力对齐显式选择（`baseTopPlane`），并把选中的列、对齐度写进
> 结果与证据键 `far_mask_top_from_base_axis`。修正后 `top_from_base` 尝试 4 → 12 次，
> class-2 掩膜的 `gap_m` 从 −0.335…−0.394 进入 −0.06…+0.40 窗内（+0.053…+0.075），
> 但 `derived=true` 仍然 0：5 个候选云都只有约 0.06 m 高、0.22 m 宽，
> 壳覆盖率 0.000–0.007，不是 0.20 立方体。本节的 350 基座验证率
> （11/475）与其余判据列在修正前后逐字节相同。
> 上表“12 个远距 class-2 掩膜”一数在本次重放里复核为 **5 个**
> （`FARBASE2` 31 行里其余是 class-0）；`gap` 区间 −0.33…−0.39 与实测一致。

剩余噪声缺口（同一次重放里的实测）：候选掩膜的 `sigma_MAD = 24–40 mm`，
而共享 `band = clamp(.0032 z²,.010,.024) = 24 mm`；单帧“壳内点比例”0.615–0.698，
5 帧去极值平均后升到 0.782–0.937，刚好跨过 0.78。也就是说
**单个 mask 只差约 8–16 个百分点的覆盖率，而这部分缺口就是噪声；
要继续提高只能靠更多帧，而录制包每次触发只有 5 帧**。

## 7. 复现

```
cd /data/workspace/nvwa_132_sym12k
bash scripts/b132.sh check                     # 含新的 test_b132_far_cloud_fusion
bash scripts/b132.sh replay-farmask <含 frame_* 的 frames 目录>
# 或直接：
g++ -std=c++17 -O2 -I/usr/include/eigen3 -Invwa_common/include \
    nvwa_common/test/b132_far_mask_replay.cpp $(pkg-config --cflags --libs opencv4) \
    -o build/b132_pair_replay/farmask
build/b132_pair_replay/farmask $(cat /tmp/farmask_frame_list.txt) > /tmp/farmask_after.txt
bash scripts/b132.sh build && bash scripts/b132.sh engines
```
