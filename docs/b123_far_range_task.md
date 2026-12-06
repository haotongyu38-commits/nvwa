# 远景识别任务书（B123，基线 b6e9c91）

## 0 一句话结论

远景不是"模型看不见"。段落在，深度也在（rms 3 mm 级），但几何在 2.5 m 之外**一个都没成**，
而且失败原因**没有任何一处被记录下来**——所以现在修哪一刀都是猜。

## 1 实测（2026-12-06 19:35 采集，2030 帧，commit b6e9c91，OPTICAL_LOCAL）

命令：`python3 scripts/b123_far_stats.py debug/b54/session_20261206_193510_19073.jsonl.gz`

```
frames=2030 geometry attempted=5856 measured=1870 budget_skipped=248
far_mask attempts=705 recovered=0

按实测距离（unknown = 没有深度样本，连几何行都没产生）：
  <1.5m     instances=   55  CAD=  18 ( 32.7%)
  1.5-2.5m  instances= 1602  CAD= 430 ( 26.8%)
  >=2.5m    instances=  166  CAD=   0 (  0.0%)
  unknown   instances= 4234  CAD=   0 ( 0.0%)

far_mask_reason: NOT_DOMINANT 705 | LEGACY_CAD_AVAILABLE 448 | BUDGET 389
                 NOT_ELIGIBLE 275 | NEAR_LEGACY 6
front_face_gate: NO_FACE 1370 | CAD_AVAILABLE 448 | NO_MATCHED_POSE 4 | ELIGIBLE 1
inlier_fraction 1.5-2.5m: n=658 p50=0.44 p90=0.64 max=0.77
inlier_fraction >=2.5m:   n= 47 p50=0.35 p90=0.55 max=0.69
```

段实例 6103 个，`merged_seg=0`、`size_rejected_seg=43`、`geometry_depth_insufficient=6`、
`geometry_no_plane=1`。也就是说 **5856 − 1870 − 43 − 6 − 1 = 3936 次尝试失败且没有原因**。

## 2 失败阶梯（现状，按证据强度排序）

| # | 事实 | 证据 | 影响 |
|---|---|---|---|
| L1 | 远景 `previewFarMaskCube` **705 次尝试 0 次成功** | 帧级 `far_mask_recovered` 全程 0 | 远景专用通道等于不存在 |
| L2 | 100% 失败于 `NOT_DOMINANT`：inlier 中位 0.40–0.44、最大 0.77，门槛 0.85 | 每实例 `far_mask_inlier_fraction` | 判据不可达，不是噪声问题 |
| L3 | 判据分母是 **ROI（bbox+4px）整坨点云**，不是掩码内点 | `preview_front_face.hpp:241-248` | 背景/相邻块/第二个面全部进分母 |
| L4 | 同一掩码里确实有 2–3 个面，每个面 rmse 3.0–3.6 mm、abs_normal_z 0.65–0.99 | 每实例 `size_audit_plane_0/1/2` | 「单主导面」前提在 1.5 m 外不成立 |
| L5 | 389 条实例 `BUDGET` 饿死；远景排在整条梯子最后，共用 21/24 ms、3 次上限 | `node:2084` | 与块数正相关地被推迟 |
| L6 | 275 条 `NOT_ELIGIBLE`：贴边 `b.y1<5`、或 outline/span > 0.40 | `node:2078-2081` | 塔顶块恒被裁切 |
| L7 | 3936 次尝试无原因（占 67%）；NO_GEOMETRY 行只有 9 个字段，无任何 reason | 行内容对比 | **无法定位，这是当前最贵的一条** |
| L8 | `front_face_gate=NO_FACE` 1370/1823（75%），`front_plane_rmse/abs_normal_z` 全为 `--` | 行字段 | 近景单面法在这些视角同样不成立 |

## T1 诊断闭环（必须先做）

- 每个实例一个 `geom_fail_reason`，枚举固定：
  `SAMPLE_EMPTY | POINTS_LOW:n | NO_PLANE | PLANE_RMS | NOT_DOMINANT | GRAZING |
  NO_QUAD | AMBIGUOUS_SIZE | NO_VERIFIED_SQUARE | SIZE_VETO | CLIPPED | BUDGET | EXPIRED`。
- 落在 `b53/instance/*` 行上；`NO_GEOMETRY` 行也必须带 reason（现在完全空白）。
- `drawDepthGeometry` 里每一处 `continue` 前打点；`b123_sampling[si].reason` 是现成通道。
- 同时把 T2 要的三个量落盘：掩码内点数、命中平面的点数、两者占比。
- **验收**：`attempted == measured + Σreasons`，误差 0；且 `unknown` 桶归零。

## T2 远景平面判据的分母

`nvwa_common/include/nvwa_common/preview_front_face.hpp:241-248`：

```cpp
for(const auto& p:cloud){ ... if(std::abs(e)<=out.band_m){++n;sum+=e*e;} }   // 分母=ROI 全部点
out.inlier_fraction=double(n)/cloud.size();
if(n<80||out.inlier_fraction<.85){out.reason="NOT_DOMINANT";return out;}
```

- 分母改为**掩码内点**（`native_mask(roi)` 命中的点），并加绝对量兜底：
  `n_mask >= 120`、`n_plane/n_mask >= .80`、`rms <= rms_limit`、`|n.z| >= .45` 全部保留。
- 只动分母与门槛，**不动** band 噪声模型、尺寸门、方形子集保护。
- 上限提示：按现有 rms 重算，inlier≥0.40 & rms≤12 mm 可救 451/705（64%）**平面门**；
  后面四边拟合还会再砍，所以本条验收是
  `far recovered > 0` 且 `recovered/attempts >= 20%`，不是"全成"。

## T3 远景的真实形态问题：多面（决定上限）

L4 说明远景块同时露 2–3 个面，任何"单面占 85%"的判据都注定失败。

- 方案 A（先做，保守）：按 `size_audit_plane_*` 的像素支撑挑**最大的那个面**，只在该面的
  像素子集上跑 `previewRectifiedMaskQuad`，其余面的点不入拟合。
- 方案 B（后做，正确）：远景也走两面 CAD（复用 `dual_face` 语义，但按低点数重设阈值）。
- 验收：A 完成后 ≥2.5 m 的 CAD ≥25%（对齐 1.5–2.5 m 的现状 26.8%）。
- 底线：A/B 都不得绕过 `reject_top`、方形子集保护与 `NOT_MEASURED` 溯源。

## T4 预算与顺序

- 按实测 median z 排序：`>=1.5 m` 的实例先走平面/远景路径，再走近景 front/dual。
- 远景每次 ≤6 ms、每帧 ≤2 次独立余地，不占用近景额度。
- 验收：`far_mask_reason=BUDGET` 占 attempts <10%（现在 389/(705+389)=36%）。

## T5 67% 实例根本没几何（与远景并列的第二大块）

T1 之前不猜结论。已知线索，按此顺序证伪：

1. 先看 T1 的原因分布；若 `SAMPLE_EMPTY`/`POINTS_LOW` 占多数，进入 2。
2. `sample()` 只保留 4 邻域内部点（erode），stride 由 **RGB 面积**推（`grid_target` 1000/1500），
   而深度是 848×480 上采样到 1280×720：远景 60×90 px 的掩码里独立深度样本远少于像素数。
   改法是按深度分辨率定 stride/腐蚀，远景小 ROI 自适应重采样。
3. 通道已有但基本没启用：`adaptive_depth_retries` 全程 319、`dense_small_roi_samples` 108
   （相对 5856 次尝试），先确认开关条件是否覆盖远景。

## 禁止事项

- 不得把远景结果标成直接测量的角点：`size_status=NOT_MEASURED`、`physical_source=FAR_MASK_DEPTH` 必须保留。
- 不得放宽 `reject_top` / 尺寸门来"让远景通过"；不得让候选进 `metric_full`。
- 不得声称硬件验证，除非真的跑了相机；录像统计只能写"录像统计"。
- 不改 vendored 上游包；TR/BR 不交换运行期数据。
- 回归门槛：`nvwa_weighted_preview_fusion_tests`、`nvwa_track_reference_tests`、
  `nvwa_preview_tower_pose_tests` 全绿。

## 验收（一次新采集，同机位同动作）

```bash
B54_JITTER_AUDIT=1 bash scripts/b123.sh run
python3 scripts/b123_far_stats.py debug/b54/last_valid.jsonl.gz
```

基线 → 目标，逐条达成，不跳步：

| 步骤 | 指标 | 基线 | 目标 |
|---|---|---|---|
| T1 | 原因覆盖率 | 33%（measured/attempted） | 100%（attempted = measured + Σ原因） |
| T2 | far recovered / attempts | 0 / 705 | ≥20% |
| T2 | ≥2.5 m CAD | 0.0% | >0% |
| T4 | BUDGET 占比 | 36% | <10% |
| T3-A | ≥2.5 m CAD | 0.0% | ≥25% |
| 全程 | 1.5–2.5 m CAD | 26.8% | 不得下降 |
| 全程 | 塔卡片 | — | 不得出现未经验证的"已验证" |

## 提交粒度

T1 → T2 → T4 → T3-A →（可选 T3-B），每步一个 commit，各自附带本文件的数字更新与可复现命令。
不允许把 T2 与 T3 混进同一个提交，也不允许在没有新采集数字的情况下提交行为改动。
