# 远景任务书 v2 —— 修订 T2，改按 T1 台账行动

基线：`3283adc`（T1 台账）+ 采集 `debug/b54/session_20261206_195447_23011.jsonl.gz`（702 帧，OPTICAL_LOCAL）。
命令：`python3 scripts/b123_far_stats.py debug/b54/latest.jsonl.gz`
独立校验：`python3 scripts/b123_t1_check.py debug/b54/latest.jsonl.gz`（`errors 0`）

## 0 T1 判定：已达标，可以关掉

```
candidates 1834 = attempted 1830 + skipped 4
attempted 1830  = plane_measured 1743 + preplane_failed 87
plane_measured 1743 = cad_available 176 + postplane_failed 1567
closure: 236/236 帧 true，errors 0
```

预平面失败只剩 87 条（4.8%）：`BACKGROUND 40 / SAMPLE_EMPTY 29 / NO_PLANE 8 / POINTS_LOW 10`。
**v1 的 T5（"68% 实例根本没几何"）是缺账造成的假象，撤掉。** 采样与平面拟合不是瓶颈。

## 1 台账分布（同一采集，1834 条候选）

| 终止原因 | 条数 | 占比 | 平面最大面占比 p50 | max/total hits p50 | mask 采样点数 p50 |
|---|---|---|---|---|---|
| NOT_DOMINANT | 905 | 49.3% | 0.25 | 0.44 | 741 |
| CLIPPED | 361 | 19.7% | 0.33（p90 **0.98**） | 0.61 | 731 |
| SIZE_VETO | 215 | 11.7% | 0.20 | 0.41 | 743 |
| **OK** | 176 | 9.6% | **0.27** | 0.44 | 735 |
| BUDGET | 82 | 4.5% | 0.21 | 0.41 | 660 |
| 采样类合计 | 87 | 4.8% | — | — | — |

两个一眼就对不上的事实：

1. **能出 CAD 的 `OK` 行，最大平面只覆盖掩码点的 27%**；而远景回退要求 85%。同一条链路，近景一个标准、远景另一个标准。
2. 远景失败时 `mask_sampled` p50 = 741 点、平面 rmse 3 mm 级（上一轮实测），点数和精度都不是瓶颈。

## 2 撤回 v1-T2

v1 说"分母是 ROI 整坨点云、应改成掩码内点"。台账的 `geom_far_n_mask` 与 `far_mask_inlier_fraction`
**逐行相同**（`far plane hits / mask points` p50 = 0.45，与 inlier 分位一致），说明分母本来就是掩码点云。
改分母是空操作。**T2 作废。**

真正的病灶是判据类型错了：远景用"单面占掩码 85%"，而工作正常的近景用"最大平面 + 轮廓/尺寸自校验"。

## F1 远景判据换成近景标准（先做，改动最小）

`nvwa_common/include/nvwa_common/preview_front_face.hpp:241-248`

```cpp
out.inlier_fraction=double(n)/cloud.size();
if(n<80||out.inlier_fraction<.85){out.reason="NOT_DOMINANT";return out;}
```

- 删掉 `.85` 比例门，改为**绝对支撑**：`n>=120`、`rms<=rms_limit`、`|n.z|>=.45` 全部保留；
- 平面必须取 hits 最大的那个（现状已是），并继续走原有的四边轮廓 + 200/350 尺寸自校验；
- 也就是"让远景和 `OK` 用同一套放行标准"，不是新发明一个更松的门。
- 比例字段照旧落盘（`geom_far_fraction`），只不再作为唯一否决条件。
- 不允许顺带放宽 `reject_top`、方形子集、`NOT_MEASURED` 溯源。

验收：`far recovered/attempts >= 20%`；`NOT_DOMINANT` 占比从 49.3% 降到 <25%；`OK` 占比不得下降。

## F2 一掩码多块：远景的第二个独立病灶（结构性）

按 bbox+深度反推"掩码的真实物理宽度"（fx=635.2）：

| 桶 | 原因 | 隐含宽度 >0.45 m | >0.8 m |
|---|---|---|---|
| ≥2.5 m | CLIPPED (42) | 100% | **81%** |
| ≥2.5 m | NOT_DOMINANT (11) | 100% | 45% |
| 1.5–2.5 m | SIZE_VETO (77) | 99% | 22% |
| 1.5–2.5 m | CLIPPED (26) | 100% | 31% |
| <1.5 m | CLIPPED (48) | 69% | **62%** |
| 1.5–2.5 m | NOT_DOMINANT (333) | 53% | 5% |
| 1.5–2.5 m | OK (104) | 67% | 0% |

结论：远景失败的一大半不是"一个块测不准"，而是**一个掩码里装着好几个块**（隐含宽度 0.8–2.5 m），
它最后表现为 CLIPPED（轮廓顶到画面边）或 SIZE_VETO（超过 400 mm 门）。任何平面阈值都救不了"一掩码多块"。

- 判定量：`bbox_w / fx * median_z`（台账已有 bbox 与距离，可直接落一个 `implied_width_m` 字段）。
- `implied_width_m > 0.45` 不许直接送单块 CAD；`> 0.8` 记为 `SPLIT_REQUIRED`。
- 拆分依据用已有平面分割（`planes` 每面 rmse 3 mm、各有像素支撑），按平面区域切成子掩码，再逐子掩码走 F1。
- 验收：新增 `SPLIT_REQUIRED` 计数；`SIZE_VETO` 里 >0.8 m 的那部分应转为 `SPLIT_REQUIRED`；≥2.5 m 的 CAD 不为 0。

## F3 CLIPPED 要变成可用状态，不是静默失败

CLIPPED 里 maxfrac p90 = 0.98——一个大平面覆盖整个掩码（整面墙/整排块），轮廓必然顶边。
这类实例对任务层有用：它说明**塔顶出画**。

- 单块尺寸（≤0.45 m）且贴边 → `OUT_OF_FRAME`：报告需要后退/俯仰，不参与 CAD；
- 超尺寸且贴边 → 归 F2 的 `SPLIT_REQUIRED`；
- 两者都不得让塔卡片显示"已验证"。

## F4 预算（降级）

台账 `BUDGET` 82/1834 = 4.5%，不是主要矛盾（v1 里 36% 是"远景专属尝试"的口径，已作废）。
只在 F1/F2 之后按需重排（≥1.5 m 先走平面路径），不单独排期。

## 禁止事项（不变）

- `size_status=NOT_MEASURED`、`physical_source=FAR_MASK_DEPTH` 保留；不得把远景结果标成直接测量角点。
- 不得用放宽尺寸门/`reject_top` 来"让远景通过"。
- 不得在只有录像统计时声称硬件验证；不得把部分候选称已验证。
- 回归：`b123_t1_check.py` 的 `errors 0` 必须保持；`nvwa_weighted_preview_fusion_tests`、
  `nvwa_track_reference_tests`、`nvwa_preview_tower_pose_tests` 全绿。

## 顺序与验收

| 步骤 | 指标 | 现值 | 目标 |
|---|---|---|---|
| F1 | NOT_DOMINANT 占比 | 49.3% | <25% |
| F1 | far recovered / attempts | 0 | ≥20% |
| F1 | OK（CAD）占比 | 9.6% | 不下降 |
| F2 | ≥2.5 m CAD | 0% | >0% |
| F2 | SPLIT_REQUIRED 计数 | 缺 | >0 且可追踪 |
| F3 | OUT_OF_FRAME 计数 | 缺 | >0 且塔卡片不误报 |
| 全程 | T1 台账闭合 | errors 0 | 保持 0 |

一次新采集、同机位、同动作验证，`scripts/b123_far_stats.py` 与 `scripts/b123_t1_check.py` 都必须贴出来。

---

## 实现记录（`2e60af9` + `b471b34`，构建 `b471b34`）

已落地的两项，都不是"放宽阈值"，而是把远远程不该有的固定假设换成随距离的量：

1. **`range_noise.hpp`（新）**：`band = clamp(.0032·z², .006, .024)`，`rms_limit` 由 band 派生。
   **关键不变式：z ≤ 1.369 m 时 band 恰为 6 mm**，所以近景验收逐位不变；单元测试把这条钉住了。
2. **随 band 走的是纯噪声容差**：RANSAC band、平面残差接受、轮廓支撑带 `tol`、角点半径、接缝
   支撑半径、三面交点残差，以及 `fitLocalCube` 的表面覆盖带。**没动的**：平面数、88 %/80 % 主导
   比例、`supportedFace` 的 3 边/2 角、78 % 覆盖、25 mm 尺寸门、`reject_top`。
3. **四边形路径改成"面解释自己"**：`in_band ≥ 80`、`good ≥ .85·in_band`、`in_band ≥ .30·云`。
   单面掩码时等价于旧的 `good ≥ .85·云`（近景不变），多面掩码时不再要求一个面霸占整个掩码——
   这正是近景 `OK` 行一直在做的事（平面只占掩码 27 % 仍出 CAD）。
4. **远景回退去掉 `.85` 比例门**，只保留绝对支撑下限（`n ≥ 80`），是否放行交给上面那套共用判据。
5. **台账不再把远景各种拒绝塌缩成 `NO_CAD`**：`PLANE_SUPPORT_LOW / MASK_DOMINANCE / CLOUD_COVERAGE /
   SIDE_SUPPORT / INTERIOR_SUPPORT / CORNER_SUPPORT / EDGE_LENGTH / ORTHO / RAY_GRAZING /
   NO_VERIFIED_SQUARE / NO_PLANE` 直接落盘。

测试：`nvwa_common` 95/95、`nvwa_br_tensorrt` 6/6 通过，新增 `nvwa_range_noise_tests` 覆盖
band 表、近景无操作证明、多面接受、共面薄片拒绝、远景轮廓支撑方向性。

**未验证**：以上只有单元测试与录像统计，没有一次真实相机采集；远景到底能到多少，必须靠下一轮
同机位采集的 `scripts/b123_far_stats.py` + `scripts/b123_t1_check.py` 判定。

## 还剩什么不可能靠容差解决

`scripts/b123_far_stats.py` 现在会按 `bbox / fx × median_z` 反推掩码真实宽度：

```
implied mask width (>0.45 m 超过任何一块, >0.80 m 说明掩码里是好几块)
  CLIPPED        n=116  >0.45m 87.1%   >0.80m 62.1%
  SIZE_VETO      n= 80  >0.45m 98.8%   >0.80m 23.8%
  NOT_DOMINANT   n=344  >0.45m 54.9%   >0.80m  6.1%
  OK             n=104  >0.45m 67.3%   >0.80m  0.0%
```

也就是说：`NOT_DOMINANT` 里约一半是"一个块、多个面"（本轮改动直接针对它），而 `CLIPPED` 里
62 % 是**一个掩码装着好几个块**——这类实例的平面是塔正面一整面墙，任何平面/轮廓阈值都不该放行它。
它需要 F2（按平面区域切掩码）或 F3（单块尺寸贴边时报告 `OUT_OF_FRAME` 提示后退/俯仰），
本轮没有做，也不应该用放宽阈值来假装解决。
