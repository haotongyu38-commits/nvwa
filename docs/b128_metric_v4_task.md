# B128 米制矩形 V4 任务书（精确到代码）

实测依据：`~/128test_logs/METRIC_V3.jsonl.gz`，构建 `f2b84f1`，642 帧 / 1925 实例行。

## 0. 结论先行

V3 的目标（验证接地缺边假设）**已经得到答案，答案是"假设错"**；而且它把 64 条本来
能进入下一关的实例挡掉了。整轮只成功 **1 次**（`supported=1` 只出现在 1/642 帧）。

三个机械关卡，都有精确证据，V4 一次修完：

| 关卡 | 行数 | 证据 |
|---|---|---|
| **`CLOUD_COVERAGE`** | **110** | 中位覆盖率 0.686，门槛 0.85；其中 **88 条四边四角全支持** |
| **`METRIC_SIZE`** | **131** | 46 条宽高都落在 200 窗口内，却因 `veto_top` 从未测试 200 |
| **`RECT_SUPPORT`（V3 新规则）** | **128** | 66 条"恰好缺一边"，其中 **64 条缺的不是最低边** |

---

## 1. C3 假设已被证伪（先给结论）

V3 的 `b128_metric_rect_support` 字段统计（128 条 `RECT_SUPPORT`）：

| 情况 | 行数 |
|---|---|
| 恰好缺一条边 | 66 |
| ├ 缺的是接地边 | **2** |
| └ 缺的不是接地边 | **64** |
| 缺两条边 | 34 |
| 四边齐全（倒在角/内部格） | 15 |
| 缺三条 / 缺四条 | 11 / 2 |

**一致率 2/66 = 3.0%，远低于验收线 70%。接地假设被否决。**
真实原因：缺的是**被相邻方块遮挡的那条竖边**，不是接触地面的那条边。
所以 V3 的 `unsupported!=ground → 拒绝` 规则本身在制造失败，必须回退。

---

## 2. 改动一：回退接地门槛（`RECT_SUPPORT` 128 条）

**文件**：`nvwa_common/include/nvwa_common/b128_metric_rect.hpp`

```cpp
      candidate.ground_side=ground;
      candidate.side_mask=side_mask;
      // The grounded-side hypothesis is falsified: of 66 refusals with exactly
      // one unsupported side, 64 miss a side that is not the lowest one. The
      // missing side is the one occluded by the neighbouring block in the row,
      // not the contact edge. Any single missing side is therefore allowed; the
      // ground_side and side_mask fields stay so that the distribution keeps
      // being measured, but they no longer gate.
      if(candidate.sides<3||candidate.corners<3||candidate.interior<12){
        record(candidate,"RECT_SUPPORT",4);continue;
      }
```

删除 `unsupported>=0&&unsupported!=ground` 这一项。其余（`sides>=3`、`corners>=3`、
`interior>=12`、`ground_side`/`side_mask` 的**记录**）全部保留。

---

## 3. 改动二：覆盖率判据量错了对象（`CLOUD_COVERAGE` 110 条）

### 3.1 现状（V3）

```cpp
      size_t good=0;
      for(const auto& pt:cloud){
        const Eigen::Vector3d d=(q.axes.transpose()*(pt-q.center)).cwiseAbs();
        // Range-dependent residual, but not a range-dependent object size.
        if(d.maxCoeff()<=half+.025&&std::abs(d.maxCoeff()-half)<=band)++good;
      }
      q.coverage=double(good)/cloud.size();candidate.cloud_coverage=q.coverage;
      if(q.coverage<.85){record(candidate,"CLOUD_COVERAGE",6);continue;}
```

`|maxCoeff-half|<=band` 要求点**落在候选立方体的表面上**，分母却是**整块实例点云**
（含地面外溢、相邻方块、侧面）。这测的是"掩码贴不贴"，不是"立方体对不对"。
实测 110 条里 88 条四边四角全支持、内部格 16/16 已满，仍然只有 0.686。

### 3.2 改为：平面覆盖 + 内部异物检测

```cpp
      // The old numerator required every instance point to lie on the candidate
      // cube's surface, which tests how tight the mask is, not whether the cube
      // is real: floor spill and the neighbouring block sit in the same cloud and
      // can never be on the surface. Measured on 110 refusals: median 0.686, and
      // 88 of them had all four sides, all four corners and 16 of 16 interior
      // cells. The cube is now asked to explain the points that do lie on the
      // measured face, and to swallow no point that cannot be a block.
      size_t plane_in=0;
      for(const auto& p:uv)
        if(std::abs(p.x()-a0)<=half+side_tol&&std::abs(p.y()-b0)<=half+side_tol)++plane_in;
      const double plane_cover=double(plane_in)/double(std::max<size_t>(1,uv.size()));
      size_t foreign=0;
      for(const auto& pt:cloud){
        const Eigen::Vector3d d=(q.axes.transpose()*(pt-q.center)).cwiseAbs();
        if(d.maxCoeff()<half-.5*band)++foreign;   // strictly inside: not a face
      }
      const double foreign_frac=double(foreign)/double(std::max<size_t>(1,cloud.size()));
      q.coverage=plane_cover;candidate.cloud_coverage=plane_cover;
      candidate.foreign_fraction=foreign_frac;
      if(plane_cover<.90||foreign_frac>.05){record(candidate,"CLOUD_COVERAGE",6);continue;}
```

结构体新增：

```cpp
  double foreign_fraction=0.;   // 落在立方体内部的点数 / 全部点数
```

证据行新增 `b128_metric_rect_foreign`（`foreign_frac`）与 `b128_metric_rect_plane_cover`。

**为什么这不是"放宽"**：旧判据方向错（要求地面点也在表面上，永远达不到）；
新判据方向对且更严——它新增了"立方体内部不许有异物"这条真正的证伪条件
（旧代码里 `maxCoeff<=half+.025 && |maxCoeff-half|<=band` 对**内部点**是免疫的）。

---

## 4. 改动三：`veto_top` 不该否决 200 假设（`METRIC_SIZE` 131 条）

### 4.1 现状

```cpp
      if(edge<.25&&veto_top)continue;
```

`veto_top` 来自 `size.rejects_top`，由**图像空间轮廓**撑大触发：

```
preview_size_evidence.hpp:37  SUPPORTED_SPAN_GT_260MM
preview_size_evidence.hpp:40  MULTI_PLANE_OUTLINE_GT_260MM
```

即"轮廓超过 260 mm"。但米制矩形的尺寸来自**平面点的裁剪范围**，与轮廓无关。

实测 `METRIC_SIZE` 131 条：**46 条的宽和高都落在 200 窗口 `[0.151, 0.265]`**，
而它们的 `outline_mm` 是 260–301 mm。也就是说：轮廓 260–301 触发 `rejects_top` →
200 假设被 `continue` 跳过 → 只剩 350 → 尺寸不符 → 报 `METRIC_SIZE`。
**这些方块根本从来没有被按 200 测过一次。**

### 4.2 改为：删掉这一条否决

```cpp
      // veto_top comes from the image-space outline spanning more than 260 mm
      // (SUPPORTED_SPAN_GT_260MM / MULTI_PLANE_OUTLINE_GT_260MM). That is a
      // statement about the silhouette, not about the measured rectangle: on a
      // merged far face the outline spans two blocks while the metric extent is
      // still one 200. Measured: 46 of 131 METRIC_SIZE refusals have both metric
      // extents inside the 200 window and an outline of 260-301 mm. The size
      // window already refuses a 350 read as a 200, so the outline veto is not
      // needed here; it stays in force for the image-space paths.
      (void)veto_top;   // kept in the signature, no longer gates the 200 edge
```

函数签名不变（避免动调用方与测试），只删掉那次 `continue`。

**风险评估**：一个真正的 350 方块，其米制矩形会量到约 350，落在 200 窗口之外
（窗口上限 0.265），因此不会被误判成 200。`FACE_DIRECTION`、`SILHOUETTE`、
`mask_iou>=.82`、`mask_coverage>=.90`、`foreign_frac<=.05` 全部保留。

---

## 5. 预期规模（三处叠加）

| 池 | 行数 | 说明 |
|---|---|---|
| 已过支持检查、倒在覆盖率 | 110 | 改动二直接覆盖 |
| 被接地规则挡掉 | 64 | 改动一放回，再走改动二 |
| 200 从未被测试 | 46 | 改动三覆盖 |
| 合计潜在 | **≈220** | 即使按 50% 转化，PREVIEW_SUPPORTED 也应到 80–110 |

---

## 6. 验收（重录一轮，`B128_ZOOM=off B128_METRIC_RECT=preview`）

| 编号 | 指标 | V3 基线 | 验收线 |
|---|---|---|---|
| D1 | `PREVIEW_SUPPORTED` 行数 | **1** | **≥80** |
| D2 | `CLOUD_COVERAGE` 行数 | 110 | **≤25** |
| D3 | `METRIC_SIZE` 行数 | 131 | **≤40** |
| D4 | `RECT_SUPPORT` 行数 | 128 | **≤40** |
| D5 | 同实例双来源 | 0 | 保持 **0** |
| D6 | 1–1.5 m CAD 成功率 | 46.1% | **≥44%** |
| D7 | 2–2.5 m CAD 成功率 | 11.1% | 记录即可 |
| D8 | 几何 P95 | — | **≤12 ms** |
| D9 | 推断结果进入认证通道 | 0 | **0** |

C3（接地一致率 ≥70%）**本轮作废**：实测 3.0%，假设不成立。保留 `ground_side`/`side_mask`
字段继续统计分布，但不再作为验收项，也不再作为门槛。

若 D1 仍不足，按新漏斗（`CLOUD_COVERAGE`/`foreign_frac`/`SILHOUETTE`/`METRIC_EXTENT`）
继续分析，**不得再放宽到达 0.90 的 `plane_cover` 或 0.05 的 `foreign_frac`**。

---

## 7. 红线（不变）

- 米制矩形产出必须 `inferred=true`、`size_status=NOT_MEASURED`、
  `physical_source=B128_METRIC_RECT_PREVIEW`、`ordered_gate=NON_INDEPENDENT_MASK`，
  永不进入 verified/致动。
- 不得改 `mask_iou>=.82`、`mask_coverage>=.90`、轮廓覆盖率 `>=.85`、
  `interior>=12`、`corners>=3`、`sides>=3`、平面比例 `.20`、`PLANE_RMS` 判据。
- 不得改 `spanCellsFromFace`（slack、块数上限）、不得改置信度、不得改近景路径。
- 共享预算（合计 4 次 / 21 ms 截止 / 24 ms 接受）保持。

---

## 8. 报数纪律

- 「CAD 成功」与「PREVIEW_SUPPORTED」分开报，不得相加称识别率。
- 按距离分桶并写分母。本轮 1–1.5 m 有 534 条（占 27.7%），2–2.5 m 655 条、
  2.5–3 m 598 条，三桶都要单独给数。
- 本轮 2–2.5 m 的 11.1% 与 V2 的 15.6%、V1 的 15.3% **是不同录像**，不构成退化结论。
- 不得声称效果已改善，不得声称 CTest / 硬件验证通过（以实际执行输出为准）。
