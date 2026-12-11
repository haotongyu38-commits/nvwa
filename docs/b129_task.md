# B129 任务书：几何恢复的决策层重构

基线：`V4_fast_v2`（176 帧回放，CAD：<1 m 71.3% / 1–1.5 69.5% / 1.5–2 35.0% /
2–2.5 16.9% / 2.5–3 0/6）。
本文档只覆盖**几何恢复的决策与判据**，不碰回放基础设施、不碰三个模型、不改置信度。

---

## 0. 分支：新开 `b129`，不要继续在 `128test` 上改

```bash
cd /data/workspace/nvwa_b123_audit
git switch -c b129 128test        # 3787152
```

理由三条：

1. **回放基线要能随时回来**。`V4_fast_v2` 是靠 `--label` 复现的构建标签，不是分支；
   把 B129 放在独立分支上，任何时刻都能 `git switch 128test` 重跑 V4 做同期对照。
2. **B129 动的是决策层**（恢复路由、预算调度、判据），正是最近六轮改动最密集的
   `tensorrt_box_pipeline_node.cpp` 几何段。混在 `128test` 上会让 A/B 无法归因。
3. `128test` 有外部协作者在推送，B129 的探索性改动不该污染那条线。

---

## 1. 我核对到的三条代码事实（决定方案的关键）

### 1.1 格分解其实已经在跑，但它要不到轮廓

```cpp
// tensorrt_box_pipeline_node.cpp:2828
std::vector<nvwa::LocalCube> span_cells;
if(!cube&&!inferred)span_cells=nvwa::spanLatticeCubes(measured,points);
if(span_cells.empty()&&!far_mask.cells.empty())span_cells=far_mask.cells;
```

`NO_QUAD` 的实例**已经会进这一行**。但 `spanLatticeCubes` 内部要求
`supportedFace` 给出一个 `FaceOutline`（≥3 边、≥2 角），而 `MASK_CONCAVITY`
（凹掩码 = 两个方块连成一片）**恰好给不出矩形四边形**。所以那批实例空手而归。

### 1.2 `size.rejects_top` 在三条路径上否决了 200

```cpp
:2094   if(size.rejects_top)dual200="SIZE_VETO";            // 双面
:2097   if(size.rejects_top)face200="SIZE_VETO";            // 正面
        b128MetricRect(..., size.rejects_top)               // 米制矩形
```

`rejects_top` 来自**图像空间轮廓 > 260 mm**（`SUPPORTED_SPAN_GT_260MM` /
`MULTI_PLANE_OUTLINE_GT_260MM`）。远景合并面轮廓 0.69–0.71 m → 永远是 true →
**200 假设在这三条路径上一次都没被尝试过**。

### 1.3 距离门在同一个函数里出现两次

```cpp
b128_metric_rect.hpp  b128MetricSkip():   if(!std::isfinite(z)||z<2.||z>4.)return "SKIP_DISTANCE";
b128_metric_rect.hpp  b128MetricRect():   if(out.z<2.||out.z>4.){out.reason="DISTANCE";return out;}
```

109 条 `NO_QUAD` 是被第一处拦下的，不是被算法判死的。

---

## 2. 工作项（按预期收益 / 成本排序）

### P1 距离路由 → 证据路由（109 条，约 4 行）

**改动**

```cpp
// b128_metric_rect.hpp — b128MetricSkip()
// The distance stood in for "the perspective quad gate is unreliable here". That
// is an assumption about the gate, not about the object: every one of the 141
// NO_QUAD refusals already had a fitted plane (median 673 valid points), and 109
// of them were skipped by this line alone. Route on evidence.
if(!std::isfinite(z)||z<.60||z>4.)return "SKIP_DISTANCE";   // physical limit only
```

```cpp
// b128_metric_rect.hpp — b128MetricRect() 内部
if(out.z<.60||out.z>4.){out.reason="DISTANCE";return out;}
```

其它门槛（`plane.inliers>=40`、`xy>=80`、`plane_fraction>=.20`、`rmse`、
`foreign_frac<=.05`、`mask_iou>=.82`）**一律不动**——它们才是真正的证据门。

**风险**：近景本来由图像四边形处理得很好（69.5%），米制矩形在近景可能产生
误报。所以 P1 必须与 P2 的顺序调整同时做，且验收里有近景护栏。

### P2 恢复预算按证据与距离排序（16 条 BUDGET，其中 2.5–3 m 全部被拒）

现状：共享预算合计 4 次/帧，按实例顺序消耗，近景先耗尽。
**2.5–3 m 的 6 条实例全部 `BUDGET`，它们不是"证明拟合不了"，是"没轮到"。**

**改动**（`tensorrt_box_pipeline_node.cpp` 恢复候选遍历处，`b128RecoveryBudget`
被调用的那一层）：

1. 候选按 **z 降序**排序，同 z 按平面内点数降序；
2. **保留 1 个名额**给本帧 z 最大的合格候选（确保最远目标至少有一次机会）；
3. 每帧证据记录：`recovery_order_z_m`（逗号分隔）与 `recovery_reserved`，
   证明保底名额真的被执行。

**不要**提高总预算上限（4 次）——先证明排序修好后 BUDGET 就够用。

### P3 双平面公共棱边判据（252 次尝试 / 4 次成功 → 目标 ≥30%）

**先埋点，后定阈值。** 现在 `previewDualFaceCube` 只回一个 reason 字符串，
无法判断 248 次失败卡在哪。

**埋点**（`previewDualFaceCube` 的输出结构与证据行）：

```
dual_face_edge_len_mm     两平面交线跨度（公共棱边实测长度）
dual_face_angle_deg       两平面法向夹角
dual_face_face0_mm        第一平面裁剪后的宽×高
dual_face_face1_mm        第二平面裁剪后的宽×高
dual_face_size_residual   棱边与 200/350 的最小残差
dual_face_iou             重投影与掩码的 IoU
```

**候选判据（用已知样本验证过，可用作第一版实现）**

样本：第 32 帧第 4 号实例，z=1.527 m、804 点、两面 RMS 4.19/3.88 mm、
面尺寸 388.6×329.8 与 346.6×311.7、**棱边跨度 325.4 mm** → 当前 `NO_QUAD`。

按第一版判据：

| 判据 | 计算 | 该样本 |
|---|---|---|
| 棱边尺寸 | `\|edge_span − e\| ≤ rangeSizeTolerance(band,.025) + rim` | `\|325.4−350\|=24.6`，容差 `≈37.3` ✅ |
| 唯一性 | 另一个边长必须不满足 | `\|325.4−200\|=125` ✗ ✅ 唯一 |
| 平面夹角 | `\|90° − angle\| ≤ 12°`（先用埋点分布校准） | 待测 |
| 面尺寸 | 每面单边窗口 `[e−.025−rim, e+.55e]` | 329.8 ∈ [321,542] ✅；388.6 ≤ 542 ✅ |
| 重投影 | `mask_iou ≥ .82`、覆盖率 ≥ .90 | 已有的门，不动 |

即：**棱边长度是主判据，面尺寸是辅助，2D 四边形不再是必要条件。**

### P4 凹掩码走格分解（复用 S1，`MASK_CONCAVITY` 那批）

`spanLatticeCubes` 要一个 `FaceOutline`。凹掩码给不出四边形，但**不需要四边形**——
格分解只用它的坐标系和面内范围。

**改动**：在 `spanLatticeCubes` 之前加一个"平面 AABB 合成轮廓"的兜底：

```cpp
// tensorrt_box_pipeline_node.cpp:2828 之前
// A concave mask is two blocks merged: it yields no rectangle, but the lattice
// never needed one. It needs a frame on the measured plane and the extent the
// blocks span, which the plane itself provides.
if(!cube&&!inferred&&measured.single_face){
  if(auto face=nvwa::planeExtentFace(measured,points)){   // 新增：minAreaRect 平面点 → FaceOutline
    span_cells=nvwa::spanCellsFromFace(*face,measured.planes.front(),points);
  }
}
if(span_cells.empty()&&!cube&&!inferred)span_cells=nvwa::spanLatticeCubes(measured,points);
```

新增 `planeExtentFace(measured, cloud)`：取平面内点 → `cv::minAreaRect` → 用 minAreaRect
的四个角点构造 `FaceOutline`（`corners[4]`、`plane`）。这就是 P4 的全部新代码。

**注意**：`spanCellsFromFace` 的 slack、块数上限（16）、`.65` 地板、`filled` 密度规则
**一个都不许改**（S1 实测：1009 个网格产出里 1000 个是 2 块，产出量已经够）。

---

## 3. 测量纪律（先埋点，后调参）

任何阈值调整前必须先用回放跑一遍带埋点的版本，给出分布。禁止"看着 4 条样本就改常数"。
本轮 P3 的 12° 和 P4 的触发条件都必须在埋点分布出来后确认。

回放流程（每次约 8 秒，成本已经很低）：

```bash
git switch b129
bash scripts/b123.sh build
B128_METRIC_RECT=preview B128_ZOOM=off \
  bash scripts/b128_replay.sh replay benchmark_v1 --label B129_P1
B128_METRIC_RECT=preview B128_ZOOM=off \
  bash scripts/b128_replay.sh replay benchmark_v1 --label B129_P1P2
```

**同一个 `benchmark_v1` 数据集**，`--label` 区分，逐项对照。不要换数据集。

---

## 4. 验收

| 编号 | 指标 | V4_fast_v2 | B129 目标 |
|---|---|---|---|
| E1 | 1.5–2 m CAD 产出 | 35.0% | **≥55%** |
| E2 | 2–2.5 m CAD 产出 | 16.9% | **≥35%** |
| E3 | 近景 CAD 产出（<1.5 m） | 70.4% | **不下降** |
| E4 | `NO_QUAD` | 141 | **≤70** |
| E5 | `BUDGET` | 16 | **≤4** |
| E6 | 几何 P95 | 10.815 ms | **≤12 ms** |
| E7 | 回放完整帧 | 176/176 | **176/176** |
| E8 | 双面恢复成功率 | 4/252 = 1.6% | **≥30%** |
| E9 | 推断结果进入认证通道 | 0 | **0** |

辅助诊断指标（必须一起报，否则无法判断是"真变好"还是"换了个失败方式"）：
`span_lattice_cells` 分布、`b128_metric_rect_reason` 分布、`dual_face_*` 分布、
各距离桶的分母。

**样本量警告**：2.5–3 m 只有 6 条、3 m 以上没有。E2 之外不得对 3 m 以上做任何结论。

---

## 5. 红线

- 所有恢复产出（格分解 cell、米制矩形、双面立方体）必须 `inferred=true`、
  `size_status=NOT_MEASURED`，`physical_source` 标明来源，永不进入 verified 塔位、永不用于致动。
- 不改三个模型的置信度（0.30 实验已证否：中景 43.3%→3.0%）。
- 不改 `spanCellsFromFace` 的 slack / 块数 / `.65` 地板 / 密度填充规则。
- 不改近景既有路径（`previewFrontQuadCube` 的 `mask_boundary` 分支、`fitLocalCube`）。
- 不改 `nvwa_meic` / `nvwa_update` / vendored 上游；TR/BR 不交换运行时数据。
- 报数必须分开「CAD 成功」与「推断产出」，不得相加称识别率。

---

## 6. 不做的事

- 不做推理缓存（回放 8 秒一轮，没必要）。
- 不继续堆 V5/V6 式的米制矩形补丁。
- 不碰回放基础设施（已验收）。
- 不放宽 `mask_iou >= .82`、覆盖率 `>= .90`、轮廓 `>= .85`、`interior >= 12` 这些质量门。
