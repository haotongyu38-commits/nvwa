# B128 米制矩形 V3 任务书（精确到代码）

实测依据：`~/128test_logs/METRIC_V2.jsonl.gz`，构建 `90777b6`，547 帧 / 1626 实例行。

## 0. 一句话

V2 的四项修复都已生效（PLANE_SUPPORT 442→0、SKIP_* 分诊断已输出、尺寸窗口已单边化），
但成功率仍是 **0**，因为剩下的关卡只有一个：

```
if(candidate.sides!=4||candidate.corners!=4||candidate.interior<12) → RECT_SUPPORT
```

## 1. 漏斗（METRIC_V2）

| reason | 行数 |
|---|---|
| `SKIP_OUTLINE` | 459（面 >0.40 m，按设计不归米制矩形管） |
| `SKIP_HAS_CUBE` | 383（已有立方体，正确） |
| **`RECT_SUPPORT`** | **291（真正的靶心）** |
| `METRIC_SIZE` | 98 |
| `BUDGET` | 94 |
| `SKIP_BORDER` | 81 |
| `SKIP_DISTANCE` | 66（z<2，正确） |
| `CLOUD_COVERAGE` | 48 |
| `METRIC_EXTENT` | 41 |
| `PLANE_RMS` | 24 |
| `SILHOUETTE` | 2 |
| **`PREVIEW_SUPPORTED`** | **0** |

## 2. 291 条 RECT_SUPPORT 的逐项数据（决定性证据）

| 项 | 实测均值 | 门槛 | 达到门槛的行数 |
|---|---|---|---|
| `interior` | **15.74 / 16** | ≥12 | **291 / 291（全部达到）** |
| `sides` | 2.93 / 4 | =4 | 只有 67 |
| `corners` | 2.67 / 4 | =4 | 只有 61 |
| 三项同时满足 | — | — | **0** |

support 三元组分布前十：`3,4,16`(43)、`3,3,16`(41)、`4,3,16`(39)、`3,2,16`(31)、
`4,2,16`(18)、`2,3,16`(15)、`2,2,16`(14)、`3,1,16`(11)、`2,1,16`(10)、`3,4,15`(8)。

**内部占用 100% 达标，缺的固定是一整条边和一到两个角。**
这不是传感器稀疏（稀疏会先打掉 interior），而是**几何原因：方块接地的那条边，
深度点落在接触线上，被 band 判据滤掉**。要求 `sides==4` 等于要求"方块不接地"，
物理上不可能。z 中位 2.15 m、范围 2.03–3.06 m，全部是正常眼前的方块。

---

## 3. 改动（唯一必改项）

**文件**：`nvwa_common/include/nvwa_common/b128_metric_rect.hpp`
**位置**：`b128MetricRect()` 内，`candidate.sides=0; ... if(candidate.sides!=4||...)` 这一段
（V2 版本第 185–188 行附近）

### 3.1 现状

```cpp
      candidate.sides=0;for(const auto& side:sides)
        candidate.sides+=std::count(side.begin(),side.end(),true)>=4;
      candidate.corners=std::count_if(corners.begin(),corners.end(),[](int n){return n>=2;});
      candidate.interior=std::count(interior.begin(),interior.end(),true);
      if(candidate.sides!=4||candidate.corners!=4||candidate.interior<12){
        record(candidate,"RECT_SUPPORT",4);continue;
      }
```

### 3.2 改为（接地感知）

```cpp
      // A block rests on something: the depth points of its contact edge lie on
      // the floor or on the block below and are filtered out by the band test.
      // Demanding all four sides is therefore demanding that the block does not
      // touch anything. Measured on 291 refusals: the 4x4 interior cells are
      // filled on every single one (mean 15.74 of 16), while only 67 have four
      // supported sides. The unsupported side is allowed, but only if it is the
      // grounded one; the other three must still be supported.
      const Eigen::Vector3d fc_probe=origin+a0*x+b0*y;
      const std::array<Eigen::Vector3d,4> side_mid{
        fc_probe-half*x,fc_probe+half*x,fc_probe-half*y,fc_probe+half*y};
      // physical_cad.hpp uses gravity_up=(0,-1,0); the grounded side is the one
      // whose midpoint sits lowest, i.e. has the largest y.
      int ground=0;double gy=side_mid[0].y();
      for(int k=1;k<4;++k)if(side_mid[k].y()>gy){gy=side_mid[k].y();ground=k;}
      int unsupported=-1,supported_sides=0,side_mask=0;
      for(int k=0;k<4;++k){
        if(std::count(sides[k].begin(),sides[k].end(),true)>=4){++supported_sides;side_mask|=1<<k;}
        else unsupported=k;
      }
      candidate.sides=supported_sides;
      candidate.corners=std::count_if(corners.begin(),corners.end(),[](int n){return n>=2;});
      candidate.interior=std::count(interior.begin(),interior.end(),true);
      candidate.ground_side=ground;
      candidate.side_mask=side_mask;
      if(candidate.sides<3||(unsupported>=0&&unsupported!=ground)||
         candidate.corners<3||candidate.interior<12){
        record(candidate,"RECT_SUPPORT",4);continue;
      }
```

### 3.3 配套：结构体加两个字段（便于下一轮验证假设）

`struct B128MetricRect` 里加：

```cpp
  int ground_side=-1,side_mask=0;
```

证据行 `b128_metric_rect_support` 的格式从 `%d,%d,%d` 扩展为 `%d,%d,%d,%d,%d`
（sides,corners,interior,ground_side,side_mask）。

**必须记录这两项的原因**：本次改动基于"缺的那条边是接地边"这个假设。
如果下一轮数据显示 `unsupported != ground` 占多数，说明假设错，必须回退并按
`side_mask` 重新分析。**不许在没验证这个假设的前提下继续放宽。**

### 3.4 不要动的地方

- `interior<12` 保持（291/291 都达到，它是有效的质量门）。
- `side_tol`、`corners` 的 0.035 半径、`sides` 的 4/5 分箱规则保持。
- `b128MetricSizeAllowed`（已单边化：200→[.175-band,.265]，350→[.325,.5425]）保持。
- 平面门槛（`.20`）与 `PLANE_RMS` 保持。
- 质量门 `mask_iou>=.82`、`mask_coverage>=.90`、轮廓覆盖率 `>=.85`、`cloud_coverage`
  保持原值，**一个都不许放宽**。
- `B128 共享预算`（合计 4 次、21 ms 截止）保持。

---

## 4. 次级项（先看数据，不预判改）

1. **`METRIC_SIZE` 98 行**：证据里已有 `b128_metric_rect_wh_mm`，先给出这 98 行的
   宽高分布，再决定是窗口问题还是测量问题。**不要在看到分布前动窗口。**
2. **`CLOUD_COVERAGE` 48 行**：现在被 RECT_SUPPORT 挡在前面，放开后会暴露，
   预期占比不大。
3. **`SKIP_OUTLINE` 459 行**（面 0.69–0.71 m）：按设计属于 far-mask/格分解的范围，
   不是米制矩形的靶子。不要为了它放宽 `.40` 限制。

---

## 5. 测试（先写测试）

`nvwa_common/test/test_b128_metric_rect.cpp` 新增：

1. **接地允许**：合成一个平面点集，底面那条边的带内点全部剔除 → 必须返回 `cube`
   （sides=3、unsupported==ground）。
2. **非接地缺边仍拒**：剔除**顶面**那条边 → 必须 `RECT_SUPPORT`。
3. **内部不足仍拒**：只填 4 个内部格 → 必须 `RECT_SUPPORT`（interior<12）。
4. **角不足仍拒**：三边齐全但只有 1 个角 → 必须 `RECT_SUPPORT`。
5. **ground_side 正确性**：构造已知朝向的平面（法向朝 +x），断言 ground_side
   指向世界 y 最大的那条边。

命令：

```bash
colcon build --symlink-install --packages-select nvwa_common nvwa_br_tensorrt \
  --cmake-args -DNVWA_BUILD_TENSORRT=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo
ctest --test-dir build/nvwa_common --output-on-failure
ctest --test-dir build/nvwa_br_tensorrt --output-on-failure
```

---

## 6. 验收（重录一轮，`B128_ZOOM=off B128_METRIC_RECT=preview`）

| 编号 | 指标 | V2 基线 | 验收线 |
|---|---|---|---|
| C1 | `PREVIEW_SUPPORTED` 行数 | **0** | **≥60** |
| C2 | `RECT_SUPPORT` 行数 | 291 | **≤80** |
| C3 | 假设验证：`unsupported==ground` 占比 | 未知 | **≥70%**（低于则回退 §3.2） |
| C4 | 同实例双来源 | 0 | 保持 0 |
| C5 | 1.5–2 m CAD 成功率 | 56.9% | ≥55% |
| C6 | 2–2.5 m CAD 成功率 | 15.6% | 记录即可，不作承诺 |
| C7 | 几何 P95 | — | ≤12 ms |

**C2 的预期**：sides≥3 且 corners≥3 的三元组约占 291 的 45%（`3,4,16` 43 +
`3,3,16` 41 + `4,3,16` 39 + `4,2,16` 18 中扣掉 corners=2 的），因此 C1 ≈ 100–130、
C2 ≈ 0–60 是合理预期；若 C1 < 60，说明还有第二道关（大概率 `CLOUD_COVERAGE` 或
`SILHOUETTE`），按新漏斗继续分析，不要回头放宽质量门。

---

## 7. 报数纪律

- 必须分开报「CAD 成功」与「米制矩形 PREVIEW_SUPPORTED」，两者是不同等级的证据，
  不得相加称识别率。
- 必须按距离分桶并写分母。
- 本次 V2 的 2–2.5 m 15.6%、2.5–3 m 17.2% 与上一轮（15.3% / 32.8%）**是不同录像**，
  不构成任何改善或退化结论；米制路径产出为 0，CAD 率变化只能归因于场景差异。
- 不得声称效果已改善；不得声称硬件验证通过。
