# B128 米制矩形恢复：第二轮修复提示词（数据驱动）

实测依据：`~/128test_logs/METRIC_RECT.jsonl.gz`，构建 `2b753ec`，579 帧 / 1874 实例行
（1831 行带 metric 证据）。**结论：`b128MetricRect` 一次都没有成功。**

```
PREVIEW_SUPPORTED          0
b128_metric_rect_supported = 0   在 578/579 帧
b128_metric_rect_drawn     = 0   在 578/579 帧
preview=true 的行          0
```

尝试是发生了的（778 行真正进入函数），失败漏斗：

| 关口 | 行数 | 占尝试 |
|---|---|---|
| `PLANE_SUPPORT` | 443 | **57%** |
| `BUDGET` | 187 | 24% |
| `METRIC_SIZE` | 110 | 14% |
| `NO_SUPPORTED_RECT` | 15 | 2% |
| `METRIC_EXTENT` | 14 | 2% |
| `RECT_SUPPORT` | 9 | 1% |
| `DISABLED_OR_INELIGIBLE`（未进入） | 972 | 另有 |

---

## 提示词

```
你是 nvwa 项目的 C++ 视觉/几何工程师，工作目录 /data/workspace/nvwa_b123_audit，
分支 128test。严格遵守仓库 AGENTS.md：不改 nvwa_meic / nvwa_update，不改 vendored
上游，TR/BR 不交换运行时数据，合成测试不得声称硬件验证，任何部分检测的塔候选不得
称为 verified。

背景（已实测确认，不要重新论证）：
928bd04 的米制平面矩形恢复（nvwa_common/include/nvwa_common/b128_metric_rect.hpp，
环境变量 B128_METRIC_RECT=preview）在 579 帧里成功率是 0：
  preview_supported = 0，preview=true 的行 = 0，supported/drawn 恒为 0。
778 行真正进入了函数，失败漏斗是：
  PLANE_SUPPORT 443（57%）、BUDGET 187（24%）、METRIC_SIZE 110（14%）、
  RECT_SUPPORT 9、NO_SUPPORTED_RECT 15、METRIC_EXTENT 14。

按这个漏斗修四件事，只改 b128_metric_rect.hpp 与它在 tensorrt_box_pipeline_node.cpp
的调用点，不要碰近景路径、不要碰 span_lattice_cubes.hpp、不要改置信度。

【修复 1：PLANE_SUPPORT 过严（占 57%，最大项）】
现判据：plane.inliers.size()>=40 && plane.rmse<=.012 &&
        xy.size()>=80 && plane_fraction>=.35 &&
        sqrt(residual/xy.size()) <= min(.012, .70*band)
实测 plane_fraction 分布集中在 0.157–0.405，大量行在 .35 以下被拒。
改为：
  - plane_fraction 门槛 .35 → .20（方块在 2–3 m 时点云里有相当比例属于侧面/背景）；
  - 保留 rmse 判据不放宽（它是几何质量的底线）；
  - 修掉一个实现缺陷：out.plane_fraction 在循环里被"最后一个平面"覆盖，
    应记录"所考察平面中的最大值"，否则证据行误导调试；
  - 在 out 里区分 reason：PLANE_SUPPORT（点数不足）/ PLANE_RMS（残差过大），
    两者现在混在一起，无法判断该放松哪个。

【修复 2：METRIC_SIZE 的窗口与实测尺度不符（14%）】
现判据：|width-edge|>.035 || |height-edge|>.035 → METRIC_SIZE（即 200→[165,235]，
350→[315,385]）。
实测被拒行的宽高：均值 244×229 mm，范围 160–393 / 150–360。
也就是说点云范围系统性把 200 方块量成 ~245（边缘外溢），落在两个窗口之间的死区。
改为与图像空间一致的**单边窗口**：
  - 200：接受 [.20 - .025 - band_rim, .20 + .55*.20]，即下限用 rangeSizeTolerance，
    上限按轮廓外溢放宽到 ~265 mm；
  - 350：接受 [.35 - .025, .35 + .55*.35] ≈ [325, 542]；
  - 复用 nvwa_common/range_noise.hpp 里的 rangeSizeTolerance / rangeBoundaryRim，
    不要在这份代码里另写一套常数。
理由：图像空间早就用同一套单边窗口（previewFrontQuadCube 的 size_hi），
米制路径漏掉了这一条，才在 244 mm 处一律拒。

【修复 3：BUDGET 饿死（24%）】
现判据：metric_rect_attempts>=2 或 steadyNs()-work_start>=18 ms → BUDGET。
一帧常有 3–6 个远景实例，前两个用完额度，其余全 BUDGET。
改为：
  - 每帧上限 2 → 4；
  - 与 far-mask 通路**共享**同一个每帧合计上限与同一个截止时刻（work_start+21 ms），
    两者不得各算各的；
  - 帧级证据里同时记录 metric_rect_attempts 与 far_mask_attempts，便于判断谁占用了预算。

【修复 4：DISABLED_OR_INELIGIBLE 不可诊断（972 行）】
现在这四个条件共用一个字符串，无法判断该动哪一条：
  !base_cube && !top_cube / hint.source=="RAW_MASK" / outline_m<=.40 / span<=.40 /
  5 px 边框内
改为分别输出：
  SKIP_HAS_CUBE / SKIP_SOURCE / SKIP_OUTLINE / SKIP_SPAN / SKIP_BORDER
不允许再用合一的字符串。实测这 972 行里 outline_mm 多为 0 或 ~360，
必须先知道是哪一条在拦。

红线（违反即回退）：
- 成功产出的 cube 必须 inferred=true、size_status=NOT_MEASURED，
  physical_source=B128_METRIC_RECT_PREVIEW，ordered_gate=NON_INDEPENDENT_MASK；
  永不进入 verified 塔位、永不用于致动。
- 不得放宽 rmse / mask_iou≥.82 / mask_coverage≥.90 / 轮廓覆盖率≥.85 这四道质量门。
- 不得改 spanCellsFromFace 的 slack 或块数上限。
- 不得改 pose_confidence / seg_confidence。
- 不得改近景路径（previewFrontQuadCube 的 mask_boundary 分支、fitLocalCube）。

测试：为每条修复补单元测试（平面比例 .20 的边界、244 mm 应被 200 的单边窗口接受、
帧内 4 个实例的预算分配、五种 SKIP_* 原因各自可达）。
ctest --test-dir build/nvwa_common 全过；ctest --test-dir build/nvwa_br_tensorrt 6/6。

验收（重录一轮 B128_ZOOM=off B128_METRIC_RECT=preview，与本次同场景）：
  - preview_supported 从 0 → 每帧均值的 ≥5%，且总 supported ≥ 40；
  - PLANE_SUPPORT 占比 57% → ≤30%；
  - METRIC_SIZE 占比 14% → ≤5%；
  - BUDGET 占比 24% → ≤10%；
  - 同一实例双来源（b128_metric_rect_preview=true 且 physical_source 含 FAR_MASK）= 0；
  - 1.5–2 m CAD 成功率不低于 64%；几何 P95 ≤12 ms。

报数纪律：
  - 必须给分母，并按距离分桶（1–1.5 / 1.5–2 / 2–2.5 / 2.5–3 / ≥3）；
  - 本次 2–2.5 m 的 16.3% 与 S1 基线的 15.3% 属于**不同录像**，不得当作改善证据；
    在米制路径产出 0 的情况下，任何 CAD 率变化都只能归因于场景差异；
  - 1–1.5 m 与 ≥3 m 样本不足，只能写"样本不足"；
  - 不得声称已修好效果，不得声称硬件验证通过。
```
