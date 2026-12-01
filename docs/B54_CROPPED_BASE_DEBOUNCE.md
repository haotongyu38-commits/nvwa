# B54 裁切底盘检测去抖（cropped base debounce）

- 提交基线：`04a8978`（B54: recover dual-plane CAD from measured seam and independent silhouette）
- 本文件记录的改动文件：`nvwa_br/nvwa_br_tensorrt/src/tensorrt_box_pipeline_node.cpp`
- 改动时间：基于会话日志 `session_20261130_210903_38099.jsonl.gz`（21:10 测试）分析后实施

---

## 1. 用户报告的问题

> 移动状态还是会闪，局部塔 盘算不正确

---

## 2. 日志实测结论

### 2.1 整体指标（21:10 会话，1463 塔帧）

| 指标 | 数值 |
|---|---|
| 三层占比 | 76.9 %（上一版 56.4 %，已明显改善） |
| 绘制框 类型不变 高度变化 | 中位 2.3 px，p95 21.1 px，**>50 px 共 49 次** |
| 绘制框 类型不变 位置变化 | 中位 4.7 px，p95 23.1 px，**>50 px 共 39 次** |
| 塔 ID 切换 | 10 次 |

### 2.2 49 次大跳变的来源分类

| 转换 | 次数 |
|---|---|
| `projected=true/slot=2` → `false/slot=2` | 10 |
| `projected=false/slot=2` → `true/slot=2` | 10 |
| `false/slot=-1` → `false/slot=-1` | 9 |
| 其余 | 20 |

其中 20 次是**投影自身的开/关翻转**（槽位状态根本没变），每次框高跳 **67 px**（566 px ↔ 499 px）。

### 2.3 投影为什么开/关

投影入口在 `:2391`（旧行号）：

```cpp
if(chain.size()==2 && !partial_full && !missing_bottom && identity.cube && ...)
```

`partial_full` 定义在 `:2437`：

```cpp
const bool partial_full = cropped_base_color >= 0 || (full && anchor.metric_top && ...);
```

**日志统计（关键证据）：**

| `partial_supported`（= `partial_full`） | `missing_extent_valid` | 帧数 |
|---|---|---|
| **true** | **false** | **511** |
| false | true | 481 |
| false | false | 471 |

`partial_supported=true` 的 511 帧，投影范围全部拿不到，**零例外**。

而 `partial_supported` 本身的抖动：

```
切换 108 次 / 1463 帧 = 7.4 %
109 段，段长中位仅 2 帧，49 段长度只有 1 帧

f1 t1 f161 t1 f1 t86 f5 t4 f12 t2 f76 t3 f1 t12 f88 t1 f2 t1 f2 t68 f2 t3 ...
```

### 2.4 根因

`cropped_base_color` 由 `:2397`–`:2433` 的一段启发式给出，每帧重新计算、**没有任何时间维度的记忆**：

1. 用当前中段 CAD 向下外推 350 mm，投影 8 个角点；
2. 要求 `clipped && above`；
3. 在中段正面用 9×5 = 45 个探针点读深度；
4. 判定条件：`votes[c]>=6 && bits(rows)>=2 && bits(cols)>=3 && votes[1-c]<=1 && votes[c]>=.55*visible && free<=1`。

**45 个点的投票，加上 `free<=1` 这种极紧的条件，在相机移动时几乎必然逐帧翻转。**

而它的结果同时驱动了 4 个下游：

| 下游 | 位置 | 后果 |
|---|---|---|
| `tower_type` 的 `"STANDARD "` 前缀 | `:2449` | 类型在 STANDARD / PARTIAL 之间跳 |
| `ui.box` 是否并入 `cropped_box` | `:2441`–`:2445` | **框高跳 67 px** |
| `ui.rigid_box` | `:2473` | 该帧完全绕过 2D 滤波（`preview_tower_semantics.hpp:87-91`） |
| `ui.partial_supported` | `:2474` | 重投影被 `!partial_full` 挡掉 |

**框高 67 px 的阶跃 → 用户看到的"移动时还是会闪"。**

---

## 3. 改动内容

只改 `nvwa_br/nvwa_br_tensorrt/src/tensorrt_box_pipeline_node.cpp` 一个文件，三处。

### 3.1 新增去抖状态（类成员，`private:` 区，`:1914` 之后）

```cpp
// The cropped-base probe votes on a 45-point RGB-D grid under the current
// middle CAD. With few samples it flips on single-frame depth noise, and
// its verdict drives partial_full, which changes both the tower type and
// the displayed box extent. Hold a confirmed verdict across short probe
// dropouts with a hard expiry. This is a bounded structural verdict, not
// box history: the box still comes from the current frame.
struct CroppedBaseVerdict{int64_t track=0;int color=-1;int pending=-1;int pending_count=0;int64_t seen=0,last_ok=0;};
std::array<CroppedBaseVerdict,4> cropped_base_verdict{};
```

### 3.2 复位钩子（`reset_consensus`）

```cpp
if(reset_display){...;tower_semantic.reset();inset_id=0;cropped_base_verdict={};}
```

### 3.3 投票结果的滞回（替换原 `if(!conflict)cropped_base_color=best;`）

```cpp
const int measured=conflict?-1:best;
// Two agreeing probes open a verdict, three retire or flip it, and an
// unconfirmed verdict expires after 300ms. ...
const int64_t key=stable[candidates[chain.back()]].track;
const int64_t now_ns=r.job->stamp_ns;
size_t slot=0;int64_t oldest=cropped_base_verdict[0].seen;
for(size_t k=0;k<cropped_base_verdict.size();++k){
  const auto& c=cropped_base_verdict[k];
  if(c.seen>0&&c.track==key){slot=k;break;}
  if(c.seen<oldest){oldest=c.seen;slot=k;}
}
auto& v=cropped_base_verdict[slot];
if(v.track!=key||(v.seen>0&&now_ns-v.seen>300000000LL))v=CroppedBaseVerdict{};
v.track=key;v.seen=now_ns;
if(measured>=0&&measured==v.color){
  v.last_ok=now_ns;v.pending=-1;v.pending_count=0;
}else if(measured<0&&v.color<0){
  v.pending=-1;v.pending_count=0;
}else{
  if(v.pending==measured)++v.pending_count;
  else{v.pending=measured;v.pending_count=1;}
  if(v.pending_count>=(v.color<0?2:3)){
    v.color=measured;v.pending=-1;v.pending_count=0;
    if(measured>=0)v.last_ok=now_ns;
  }
}
if(v.color>=0&&now_ns-v.last_ok>300000000LL){
  v.color=-1;v.pending=-1;v.pending_count=0;
}
if(v.color>=0)cropped_base_color=v.color;
```

### 3.4 状态机语义

| 情形 | 行为 |
|---|---|
| 尚无结论，连续 2 帧探到同一颜色 | 建立结论 |
| 已有结论，当前帧颜色一致 | 刷新 `last_ok` |
| 已有结论，连续 3 帧给出不同颜色或无颜色 | 改判或撤销 |
| 结论存在但连续 300 ms 无任何确认 | 强制撤销 |
| 距上次进入本分支 > 300 ms | 整条记录作废 |
| 中段 `track` 变化 | 整条记录作废 |

**关键约束：去抖只作用于"有没有裁切底盘、是什么颜色"这个结构判断；框的像素值仍然完全来自当前帧的 `cropped_box`。没有引入任何框尺寸的历史保持。**

---

## 4. 安全性论证

| 关注点 | 结论 |
|---|---|
| 线 程 安 全 | `cropped_base_verdict` 是类成员，但与 `tower_semantic`、`display_rearm` 等同处一个 `private:` 区，且仅被 `geometryLoop()` 访问；`geometry_worker_` 只有一个实例（`:248`）。访问模式完全一致，无新增竞争。 |
| 复位 | 已并入 `reset_consensus`，与 `tower_semantic.reset()` 同步 |
| 过期 | 双重过期：300 ms 无确认撤销结论；300 ms 未进入分支整条作废 |
| 上游 ID 变化 | 以中段 `stable[].track` 为键，变化即作废 |
| 是否影响任务链 | **不影响**。`cropped_base_color` 不参与 `candidates`、`layers`、`contact_ok`、链搜索、`layers` 计数 |
| 是否影响绿色语义 | **不影响**。绿色由 `preview_tower_semantics.hpp` 的 `metric_full_observed \|\| remembered_full` 决定，本次未触碰 |
| 是否改动阈值 | **没有**。`votes[c]>=6`、`free<=1`、`bits(rows)>=2` 等判据一字未改 |
| 是否改动上游参考实现 | **没有**。只改 NVWA 自己的 `nvwa_br_tensorrt` |
| 是否有副作用延迟 | 首次建立结论延迟 1 帧（30 ms），属预期 |

### 编译验证

```
bash scripts/b54_all_vision.sh build
→ Finished <<< nvwa_br_tensorrt [1min 15s]
→ Summary: 2 packages finished
→ exit code 0
```

仅有 TensorRT 头文件既有 `-Wdeprecated-declarations` 告警，与本次改动无关。

---

## 5. 明确**没有**改的东西（及原因）

### 5.1 没有删除 `:2391` 的 `!partial_full`

我最初怀疑这个门禁是错的，读了 `:2437`–`:2445` 后确认**它是正确的**：

`partial_full` 成立时，`compact` 已被加上裁切底盘的颜色前缀（`:2442`），并且 `x0..y1` 已经被 `cropped_box` 扩展过（`:2443`–`:2444`）。

**也就是说框本身已经包含了底盘。** 此时再报 `missing_slot` 会让语义层重复投影一次，属于错误结论。所以这个门禁必须保留，真正要修的是 `partial_full` 抖动。

### 5.2 没有改 `:2208` 的 `if(!w.cube){++no_cad;continue;}`

日志实测（21:10 会话）：

| 几何实测 | 装配层数 | 帧数 |
|---|---|---|
| **3 块** | **2 层** | **1582** |
| 3 块 | 0 层 | 992 |
| 3 块 | 3 层 | 958 |

装配成 2 层的 1582 帧里，**1397 帧（88 %）是 `tower_no_cad=1`**，即 3 块里有 1 块缺 CAD，被整块剔除。

`tower_no_cad` 自身还在抖：

```
切换 398 次 / 3532 帧 = 11.3 %
399 段，段长中位 4 帧，194 段 ≤3 帧
```

**这是"局部塔盘算不正确"的直接来源，本次刻意不改，原因：**

1. 修复需要给缺 CAD 的块生成一个立方体才能参与 `measurePreviewLayerContact`，而该立方体必然来自假设而非实测；
2. 一旦把它加进 `layers`，`tower_layers` 就会变成 3，**直接影响任务侧对"塔是几层"的判断**；
3. 仓库原则明确要求「不能把假设当实测」「Never call partially detected tower candidates 'verified'」；
4. 现有显示层已经有投影路径覆盖这个槽位，实测投影生效时槽位切换只引起 **4.4 ms / 4.6 px** 的框高变化，说明投影本身是好的，缺的只是稳定性。

因此本次只消除抖动，不动层数语义。真正的修复应当按「整塔共享轴线 + 各层独立观测残差」重构，属于独立议题。

### 5.3 没有加任何框尺寸的历史保持

用户已明确要求不再修改历史保持时间。本次 300 ms 只作用于结构判断（有没有裁切底盘），不作用于框。

---

## 6. 验证方法

重跑同一场景（移动状态），对比以下指标：

| 指标 | 改前（21:10） | 目标 |
|---|---|---|
| `partial_supported` 切换次数 / 塔帧 | 108 / 1463 = 7.4 % | 显著下降 |
| `partial_supported` 单帧段数 | 49 | 显著下降 |
| 绘制框 高度 >50 px 跳变 | 49 | 显著下降 |
| 绘制框 位置 >50 px 跳变 | 39 | 显著下降 |
| 三层占比 | 76.9 % | 不下降 |

日志字段：`/br/diagnostics/b54_trace` 中的 `tower_display_*`，以及 `partial_supported`。

---

## 7. 遗留问题（未处理，供后续排期）

| 优先级 | 问题 | 位置 | 说明 |
|---|---|---|---|
| P0 | 缺 CAD 的块被整块丢弃，3 块实测降为 2 层 | `:2208` | 需整塔共享轴线重构，见 5.2 |
| P0 | `front_plane_abs_normal_z` 中位 0.642，卡在 0.65 门限 | `preview_front_face.hpp` | 两条恢复路径共用同一阈值，无退路 |
| P0 | 底层掩码轮廓减不成凸四边形（`MASK_QUAD` 失败 52 %） | `preview_front_face.hpp` | 底层常与地面连通 |
| P1 | 深度采样步长只看 ROI 面积，不看有效深度比例 | `:700` | 建议改为按有效比例自适应 |
| P1 | 9 次 `slot=-1 → slot=-1` 大跳变 | CAD 自身噪声 | 归入 P0 的轴向问题 |
| P2 | `MASK_QUAD` 实为失败原因，命名易误读 | `preview_front_face.hpp` | 建议改名 `MASK_QUAD_FAIL` |

---

# 8. 第二轮（实机验证后）

用户反馈：「静止时好 动起来就不稳定」。此前分析全部基于离线日志，本轮首次**接入实机相机实测**（D455 + RTX 5070，DISPLAY=:0）。

## 8.1 实测基线（静止满塔，红色三层塔）

| 指标 | 数值 |
|---|---|
| 塔帧 | 1533 |
| 不同 ID | **1** |
| 三层占比（语义前） | 97.9% |
| `category=COMPLETE` | **100%** |
| 框高 p90 | **2.1 px** |
| 面板可确认 | 89.5% |

**结论：静止且完全可见时，识别本身已经很好。问题在运动。**

## 8.2 运动态对照（同一口径：面板实际输入行）

`tower_display_type` + `tower_display_category` + `tower_display_count==1`：

| 条件 | 样本 | STANDARD 占比 | ID 切换 |
|---|---|---|---|
| 静止满塔 | 3749 | **99.7%** | **0** |
| 运动·改前 | 2509 | 93.6% | 7 |
| 运动·改后 | 1246 | **97.4%** | 6 |

**修正说明：此前用绘制行 `an2.py` 统计的「三层占比」测的是语义前的几何输入，会低估实际显示质量。上表为面板实际读取的行。**

## 8.3 运动失效根因

`nvwa_common/include/nvwa_common/track_motion_filter.hpp:9` 原文：

```cpp
// Diagnostic-only constant-velocity Kalman filter.
```

**该滤波器只输出诊断量，从不反馈给几何。全系统没有任何运动补偿。**

后果：
1. 相机移动时，相邻帧的 3D anchor 位移超过关联门限（`preview_tower_semantics.hpp` 的 `distance>.18` / `distance>.10`），塔被当作新目标，`serial_` 递增 → 身份重建 → 累积语义全部清零
2. 运动掉层 160 帧中 **118 帧是 `noCAD≥1`**（运动时深度噪声大，CAD 拟合失败率升高）

## 8.4 第二轮改动（2 处）

### 改动 B：面板把「结构」与「方向」分开报（`b54_live_node.cpp:801`）

改前：只要翻转方向判不出，整塔显示「结果待确认」。
实测：稳态 3749 帧中 126 帧明明 `type=STANDARD RRT`、无缺槽、`metric_full=true`、动作 KEEP，仅因 `current_veto=true` 就显示待确认。

```cpp
const bool structure_confirmed=!contradiction&&count=="1"&&!id.empty()&&
  field(evidence,"tower_display_metric_full_current")=="true"&&
  field(evidence,"tower_display_type").rfind("STANDARD ",0)==0;
panel_result_label=history_ok?"最近确认："+last_result_label:
  structure_confirmed?"结构已确认 · 方向待定":"结果待确认";
const auto status=panel_result_current?"当前完整实测 · 仅预览":
  structure_confirmed?"三层尺寸已实测 · 翻转方向未定":
  history_ok?"当前未确认 · 历史非建议":hint.state;
```

**不新增任何证据**：读的还是同一个 `metric_full_current` 位，未测出的塔不可能因此变成已确认。

### 改动 C：关联加锚点速度预测（`preview_tower_semantics.hpp`）

`Entry` 增加 `anchor_velocity` / `anchor_stamp`；关联时用有界外推位置替代上一帧原始位置。

```cpp
std::array<double,3> predicted=t.anchor;
if(e.anchor_stamp>0&&now>e.anchor_stamp&&now-e.anchor_stamp<=200000000LL){
  const double pdt=(now-e.anchor_stamp)*1e-9;
  for(int k=0;k<3;++k){
    const double step=std::clamp(e.anchor_velocity[k],-2.5,2.5)*pdt;
    if(std::isfinite(step))predicted[k]+=std::clamp(step,-.12,.12);
  }
}
for(int k=0;k<3;++k){const double d=s.anchor[k]-predicted[k];distance+=d*d;}
```

速度更新使用 `e.raw`（上一帧样本），一阶低通 + 限幅 ±2.5 m/s，单帧外推限幅 ±0.12 m。**仅用于关联，从不作为测量输出。**

### 编译与验证

```
Finished <<< nvwa_common [2.33s]
Finished <<< nvwa_br_tensorrt [1min 15s]
exit code 0
```

实机复测：运动态 STANDARD 93.6% → **97.4%**。

## 8.5 仍未解决

| 优先级 | 问题 | 证据 |
|---|---|---|
| **P0** | `track_motion_filter.hpp` 仍是 diagnostic-only，几何层无运动补偿 | 文件头注释 |
| **P0** | `pure_front_color` 全帧恒为 -1（`previewPureFrontColor` 要求 200mm 顶块 + 纯净正面采样），方向判定实际只靠 `stable[top_i].id==2` | 10024 个实例中 `pure_red_front`/`pure_blue_front` 全 false |
| P1 | 底层 CAD 仍 74%，中段 90%，顶部 77% → 三块全中概率约 51% | 实机统计 |
| P1 | 面板待确认 10.5%，全部由 `action=UNKNOWN` 导致 | 改动 B 后转为「结构已确认 · 方向待定」 |
| P2 | `previewFrontMaskQuad` 拒绝触边掩码（`MASK_CLIPPED` 325/861），底层被画面下边界裁切时无任何 CAD 路径 | 需顶面锚定拟合 |

---

# 9. 第三轮：长时间运动实测（已停止系统、完整分析日志）

会话 `session_20261130_214700_47071.jsonl.gz`，60943 行，约 4 分钟运动。

## 9.1 主指标

| 指标 | 数值 |
|---|---|
| 面板帧（count==1） | 9943 |
| `STANDARD` | **94.1%** |
| `RR` / `RT` / `PENDING` | 2.2% / 2.5% / 1.2% |
| `cat_COMPLETE` | 90.7% |
| `metric_full` | 55.8% |
| `action_ok` | **38.7%** |
| **ID 切换** | **63 次 / 46 个不同 ID** |

## 9.2 ID 抖动的确切构成

去重到消息级时间戳后：**非单调 0 次**（`now<=last_` 的 `reset()` 从未触发），但 **>1s 检测空档 16 次**，每次触发 `reset()`（清空 `tracks_`，`serial_` 不归零 → 新 ID）。

46 个 ID ≈ **16 个来自合法长空档 + 30 个来自关联失败**。

已修正先前判断：`update()` 末尾 `:293` **有**保留未匹配 track 的循环（`now-e.seen<=1s`），不是"一帧丢失即清空"。

## 9.3 关联放宽（改动 D，已保留）

`preview_tower_semantics.hpp` 关联门：

```cpp
const bool anchor_match=metric&&distance<=.040;
if((!anchor_match&&iou<.15)||(!same&&iou<.45&&(!metric||distance>.065)))continue;
```

理由：`iou` 比的是上一帧旧 box，同一物理塔在"整塔/局部链"之间切换时框形合法改变，会触发误判为新目标。3D 锚点近乎一致是更强的身份证据，且只用已有证据。

**实测效果不确定**：42 秒样本 ID 切换 10 次 / 9 个 ID（约 1 次/4.2s），4 分钟样本归一化后同为约 1 次/3.8s。**因相机视角每次不同，无法做受控 A/B，故不宣称改善。**

## 9.4 关键约束关系（实测确认）

```
action_ok 42.1%  ≤  metric_full 51.2%
```

方向判不出主要是**整塔没测全**，不是方向算法单独失效。提升右侧文字可确认率必须先提升 `metric_full`。

## 9.5 各层 CAD 成功率（42 秒样本）

| 层 | CAD 成功率 |
|---|---|
| 顶部 | 87.1% |
| 中段 | 77.7% |
| **底部** | **50.3%** |

底层失败 2450 例的门禁分布：

| 门禁 | 分布 |
|---|---|
| `front_face_gate` | `NO_FACE` 1222（50%）、`NO_MATCHED_POSE` 1013（41%） |
| `front_face_350` | `NOT_ATTEMPTED` **2305（94%）** |
| `front_mask_quad` | `MASK_CLIPPED` 643、`MASK_CONCAVITY` 294 |

`NO_FACE` = `!measured.single_face`。该字段在 `measured_cuboid_edges.hpp:109-114` 填充：

```cpp
if(...planes.front().inliers.size()>=.88*points.size()&&planes.front().rmse<=.006)
  out.single_face=planes.front();
else if(planes.size()==1&&...>=.80*points.size()&&...)
  out.single_face=planes.front();
```

**要求单一平面覆盖 ROI 云 88% 的点。** 塔基立于地面时同一 ROI 内含基块正面 + 地面 + 接缝面，主平面占比远低于 88% → `single_face` 为空 → 两条前表面恢复路径全部被跳过。这是底层 CAD 低于其他层的结构性原因。

## 9.6 尝试并已撤销的改动（改动 E）

尝试增加第三条候选：主导平面 `|n.z()|>=.65`、`inliers>=.55*points`、`inliers>=2*planes[1].inliers` 时也作为 `single_face`。

**实测反而更差**：

| 指标 | 改前 | 改后 |
|---|---|---|
| 底部 CAD | 50.3% | **31.9%** |
| 中段 CAD | 77.7% | **51.3%** |
| STANDARD | 91.8% | 92.4% |
| `metric_full` | 51.2% | 52.4% |
| `action_ok` | 42.1% | 34.3% |

整体仅微升、底层明显变差，**已完整撤销**（`git diff` 中该文件无改动）。放宽一个几何门禁换不到可证实的收益。

## 9.7 结论

1. 运动态 `STANDARD` 已到 **92% 量级**，静止 99.7%，差距 7 点
2. **`metric_full` 约 52% 是当前唯一绑死指标**，`action_ok` 被它封顶
3. 瓶颈在**底层 CAD（50.3%）**，根因是 `single_face` 的 88% 单平面要求与"塔基在地面上"的物理事实冲突
4. 需要的是**按前表面语义选面**（法向朝相机 + 支撑最大），而不是放宽"单一平面"这个代理指标——这条路径尚未实现，需要独立验证，不可用阈值微调代替

---

# 10. 第四轮：全塔→部分塔推进过渡的闪烁（离线分析）

用户反馈：**「从全塔到部分塔向前推进的时候会不行」**。相机不在，本轮为纯离线日志分析（`session_20261130_214700_47071`，3993 个去重塔帧）。

## 10.1 现象量化

| 指标 | 数值 |
|---|---|
| 全塔→部分塔 转换 | **35 次** |
| 部分塔→全塔 恢复 | 36 次 |
| 掉层持续帧 | 中位 **3**、p90 **12**、最长 21 |

掉层持续时间很短（中位 100 ms），所以表现是**短促闪烁**而非长时丢失。

## 10.2 两个决定性事实

**事实一：转换时 86% 伴随 ID 变化**

| 指标 | 数值 |
|---|---|
| 转换同时 ID 变化 | **30 / 35 = 86%** |
| 转换后类型 | `RT` 18、`RR` 13、`PENDING` 4 |

**事实二：转换前一帧 `metric_full=true` 仅 3 / 35**

即所谓 92% 的 `STANDARD` 中，很大比例是**历史投影**而非当帧实测（整体 `metric_full` 仅 52%）。而 `slot_memory` 投影的前提是 `e.measured_full_at>0`——ID 一变，这条历史立刻不存在，类型掉成 `PARTIAL`。

日志直接证据：

```
RT | metric=false | slot=0 | CLIPPED | reason=NO_MEASURED_HISTORY
```

缺槽识别完全正确（`slot=0`、`CLIPPED`），只是**没有可投影的历史**。

## 10.3 根因（代码定位）

`nvwa_br/nvwa_br_tensorrt/src/tensorrt_box_pipeline_node.cpp:2504-2511`：

```cpp
// The upper 350mm base survives RRT <-> RR when TOP Seg drops.
// Keep the same anchor instead of changing the tower identity.
const size_t identity_i=candidates[chain[layers[chain.front()].cls==2?1:0]];
const auto& identity=weighted[identity_i];
const uint64_t tower_id=stable[identity_i].track;
...
const auto& p=identity.cube->center;ui.anchor={p.x(),p.y(),p.z()};
```

`identity_i` 取**链中最低块的索引**，anchor 因此是该块的 3D 中心：

| 链 | 最底可见块 | anchor 位置 |
|---|---|---|
| `RRT`（整塔） | 基块 | 基块中心 |
| `RT`（底层移出画面） | 中段块 | 中段块中心 |

**底层出画时 anchor 瞬间沿塔轴跳 350 mm**（顶块掉落时跳 200 mm）。关联门 `distance>.18` 直接否决 → `fresh` → `serial_++` → 新身份 → `measured_full_at=0` → `NO_MEASURED_HISTORY` → 闪烁。

代码注释只处理了 TOP 掉落的 `RRT↔RR`，未处理底层被画面下边界裁掉的 `RRT↔RT`。

## 10.4 改动 F：层高步长感知的关联（`preview_tower_semantics.hpp`）

块高是**已知**的（350 / 200 mm），因此"链增减一层"导致的 anchor 位移是可预测的离散值。关联距离改为取以下假设的最小值：

- 原始位移
- `anchor` 沿主导轴 ±200 mm
- `anchor` 沿主导轴 ±350 mm

```cpp
if(std::isfinite(distance)&&distance>.040){
  int axis=0;double mag=0.;
  for(int k=0;k<3;++k){const double a=std::abs(s.anchor[k]-predicted[k]);if(a>mag){mag=a;axis=k;}}
  for(int l=0;l<2;++l){
    const double layer=l==0?.20:.35;
    for(int sgn=-1;sgn<=1;sgn+=2){
      std::array<double,3> q=predicted;q[size_t(axis)]+=sgn*layer;
      double d2=0.;for(int k=0;k<3;++k){const double d=s.anchor[k]-q[k];d2+=d*d;}
      d2=std::sqrt(d2);
      if(std::isfinite(d2)&&d2<distance)distance=d2;
    }
  }
}
if(!std::isfinite(distance)||distance>.18)continue;
```

安全性：
- **只沿主导轴**，且位移量必须是已知层高（200 / 350 mm）的**离散步长**
- 仍需通过 `iou` 门与 `distance<=.18`
- 不放宽任何测量、尺寸或颜色判据
- 不产生任何新证据，只影响**保持同一身份**

目的：让全塔↔部分塔过渡保持同一 `track`，从而 `measured_full_at` 不丢失，`slot_memory` 得以投影，消除闪烁。

## 10.5 状态

- 编译通过：`Finished <<< nvwa_common [2.33s]` / `Finished <<< nvwa_br_tensorrt [1min 15s]`，exit 0
- **尚未实机验证**（本轮无相机）。验证方法：同一相机路径下重放"靠近→底层出画"，观察
  - 全塔→部分塔转换时 `tower_display_id` 是否保持不变
  - `tower_display_projection_reason` 是否不再出现 `NO_MEASURED_HISTORY`
  - 掉层持续帧是否收敛到 1~2 帧

## 10.6 更彻底但未实施的方向

`identity_i` 选"最低可见块"本身就是 anchor 不稳定的根源。真正稳定的做法是让 anchor **与链组成无关**，例如：
- 用塔自身轴线 + 固定高度基准（如"最底块底面中心"），而不是块中心
- 或在 `ui.anchor` 之外单独维护一个"层不变"的身份锚点

这会改动 `ui.anchor` 的语义（当前还被尺寸门使用），风险高于关联侧修正，留待单独评估。

---

# 11. 第五轮：过渡闪烁的实机验证与真正修复

## 11.1 改动 F 实机验证结果：**无效**

会话 `session_20261130_225050_57866`，4094 个塔帧，5 次全塔→部分塔转换。

| 指标 | 改前 | 改动 F 后 |
|---|---|---|
| 全塔→部分塔转换 | 35 | 5 |
| **转换同时 ID 变化** | 86% | **80%（4/5）** |
| `NO_MEASURED_HISTORY` | — | 3/5（60%） |
| 掉层持续帧中位 | 3 | 3 |

**改动 F（层高步长补偿）没有生效，不宣称改善。**

失效原因：改动 F 只在 `metric==true` 时生效，而转换发生的那一帧 `tower_display_metric_full_current=false`——被裁掉的底层没有 CAD，`ui.anchor_valid=false` → `metric=false` → 整段距离补偿被跳过。

## 11.2 排除项

- `tower_display_count` 全程 = 1，塔从未消失 → 不是 track 被清空
- 消息级时间戳单调 → 不是 `now<=last_` 的 `reset()`

## 11.3 决定性数据：转换点的 IoU 与 ID 变化完全相关

| 转换 | ID | IoU | 框高 |
|---|---|---|---|
| 1→2 | 变了 | 0.653 | 627→471 |
| 2→3 | 变了 | 0.586 | 610→426 |
| 3→4 | 变了 | 0.596 | 564→379 |
| 3→5 | 变了 | 0.438 | 485→335 |
| 5→5 | **没变** | **0.899** | 552→558 |

唯一保住 ID 的那次 IoU 是 0.899；换掉 ID 的四次全在 0.438–0.653。

对应代码（`preview_tower_semantics.hpp`）：

```cpp
if((!anchor_match&&iou<.15)||(!same&&iou<.45&&(!metric||distance>.065)))continue;
if(!metric&&!same&&iou<.60)continue;
```

转换时 `metric==false`，于是落入 `iou<.45` 与 `iou<.60` 两道门——IoU 低于 0.60 的三次全部被否决。

## 11.4 根因：IoU 不适合判断"层被裁掉"

底层出画时，画出的框**顶边不动、只有下边上升**（627→471、610→426、564→379）。新框几乎完全被旧框包含，但因为面积差大，IoU 被严重低估。

正确判据是**包含度**（交集 / 较小框面积），不是 IoU。

## 11.5 改动 G：包含度关联放行（`preview_tower_semantics.hpp`）

```cpp
static double containment(const std::array<double,4>& a,const std::array<double,4>& b){
  const double inter=std::max(0.,std::min(a[2],b[2])-std::max(a[0],b[0]))*
    std::max(0.,std::min(a[3],b[3])-std::max(a[1],b[1]));
  const double smaller=std::min((a[2]-a[0])*(a[3]-a[1]),(b[2]-b[0])*(b[3]-b[1]));
  return smaller>0.?inter/smaller:0.;
}
...
const bool nested=containment(s.box,t.box)>=.80;
if((!anchor_match&&iou<.15&&!nested)||
   (!same&&iou<.45&&(!metric||distance>.065)&&!nested))continue;
if(!metric&&!same&&iou<.60&&!nested)continue;
```

`nested` 只是**附加放行条件**，不删除、不放宽任何原有门限：不满足包含度时，`iou<.15` / `iou<.45` / `iou<.60` 照旧否决。

## 11.6 用日志离线验证（编译前）

| 转换 | IoU | 包含度 | 新判据 |
|---|---|---|---|
| 1→2 | 0.653 | **1.000** | 放行 |
| 2→3 | 0.586 | **1.000** | 放行 |
| 3→4 | 0.596 | **1.000** | 放行 |
| 3→5 | 0.438 | 0.713 | 否决 |
| 5→5（原本未变） | 0.899 | 0.960 | 放行 |

**4 次误换 ID 中 3 次包含度为 1.000（新框完全嵌套），将被救回；第 4 次 0.713 说明整体位移较大，继续否决是合理的；已保住 ID 的那次不受影响。**

## 11.7 状态

- 编译通过：`Finished <<< nvwa_common [2.33s]` / `Finished <<< nvwa_br_tensorrt [1min 14s]`，exit 0
- **尚未实机复测**（本轮结束时已停系统）。预期效果：全塔→部分塔转换时 `tower_display_id` 保持不变，`projection_reason` 不再出现 `NO_MEASURED_HISTORY`，掉层持续帧从中位 3 降到 1
- 若包含度判据仍不足，下一个方向是让 `ui.anchor` 与链组成无关（见 10.6）

## 11.8 需要记录的方法论教训

改动 F 是在**没有实机验证**的情况下按推理实施的，实机证明无效。**推理正确的机制不等于有效的修复**——`metric==false` 这个前提条件没有被验证就假设了。后续任何关联/几何改动，都必须先确认它依赖的字段在实际触发帧上的取值。

---

# 12. 改动 G 实机验证

会话 `session_20261130_225830_60065`，2645 个塔帧，18 次全塔→部分塔转换（含多次前推/回退）。

## 12.1 结果

| 指标 | 改动 F | 改动 G |
|---|---|---|
| 转换次数 | 5 | 18 |
| **转换时 ID 变化** | 80% | **67%** |
| **掉层持续帧中位** | **3 帧（100 ms）** | **1 帧（33 ms）** |
| `NO_MEASURED_HISTORY` | 3/5 | 12（= ID 变化数） |
| `STANDARD` | — | 94.5% |

**闪烁时长从 3 帧降到 1 帧**，30 fps 下 33 ms 基本不可见。**ID 变化从 80% 降到 67%，未根治。**

## 12.2 包含度判据的有效性得到确认

| 分类 | 包含度范围 | 样本 |
|---|---|---|
| **保住 ID** | **0.971 – 0.997** | 6 次 |
| **换掉 ID** | **0.000 – 0.759** | 12 次 |

`0.80` 阈值把两类**完全分开，无一跨界**。判据按设计工作，不是阈值选错。

## 12.3 剩余 12 次失效的性质

- **10 / 12 是 `STANDARD→RR`**（顶块掉落），不是底层出画
- 2 次包含度 0.000（两框完全不重叠）
- 其余 0.42 – 0.76，说明框伴随横向位移

即：**这些是框本身大幅移动的真实关联失败**，不是"层被裁但位置不变"。包含度判据在原理上救不了它们。

## 12.4 下一步方向（未实施）

根因仍是 `tensorrt_box_pipeline_node.cpp:2505` 的 `identity_i` 取"最低可见块"，导致 `ui.anchor` 随链组成跳变，并连带 `anchor_valid` 在底层无 CAD 时变假。

要让 anchor 与链组成无关，需要能区分"350 mm 块是基块还是中段块"。两者类标相同（都是 cls 0），仅凭链无法识别，必须借助：
- anchor 的绝对高度（z）与已知层序比对
- 或箱体的 y 范围与画面下边界关系

这是一次真正的设计工作，不能用阈值调整代替。**在完成之前，全塔↔部分塔过渡仍会有约 2/3 的 ID 变化。**

---

# 13. 闪烁的真实来源：右侧文字，不是框

用户反馈「我还是能看到闪烁」。此前一直只统计"类型掉层"，方向错了。

## 13.1 全量可见变化统计（改前，改动 G 版本，2645 帧）

| 可见变化 | 帧数 | 占比 |
|---|---|---|
| 框颜色/类别变 | 39 | **1.5%** |
| 框类型文字变 | 37 | **1.4%** |
| ID 变（面板重置） | 31 | 1.2% |
| **action 文字变** | **332** | **12.6%** |
| `veto` 翻转 | 412 | 15.6% |
| **`metric_full` 翻转** | **604** | **22.8%** |

`action` 分布：`UNKNOWN` **2213（84%）**、`KEEP` 432（16%）。

**框本身几乎不动（1.4%）。闪烁来自右侧文字，以及它背后的 `metric_full` / `veto` / `action` 每帧翻转。**

## 13.2 面板闪烁机制

`b54_live_node.cpp`：

```cpp
panel_result_current = current_known && history_ok;
const auto status = panel_result_current ? "当前完整实测 · 仅预览" : ...;
```

`current_known` 要求 `metric_full_current && !veto && action∈{KEEP,QUARTER_TURN,HALF_TURN}`，实测只占 16% 的帧。因此副标题在两种状态间**每约 6 帧翻转一次（约 5 次/秒）**。

## 13.3 改动 H：面板确认状态短驻留（`b54_live_node.cpp`）

```cpp
int64_t last_result_stamp=0,last_identity_stamp=0,panel_confirm_stamp=0;   // 新增
...
if(current_known)panel_confirm_stamp=evidence_stamp;
const bool confirm_recent=panel_confirm_stamp>0&&evidence_stamp>=panel_confirm_stamp&&
  evidence_stamp-panel_confirm_stamp<=400000000LL;
panel_result_current=confirm_recent&&history_ok;
```

状态文字区分"当前帧"与"近期"，并标注时长上界，不假装当前帧：

```cpp
const auto status=panel_result_current?(current_known?"当前完整实测 · 仅预览":
    "近期完整实测（≤0.4s）· 仅预览"):
  structure_confirmed?"三层尺寸已实测 · 翻转方向未定":
  history_ok?"当前未确认 · 历史非建议":hint.state;
```

`contradiction` 与 `!history_ok` 时同步清零 `panel_confirm_stamp`，身份断裂立即失效。

## 13.4 实机结果（1834 帧）

| 指标 | 改前 | 改动 H 后 |
|---|---|---|
| 框颜色/类别变 | 1.5% | **0.8%** |
| 框类型文字变 | 1.4% | **0.8%** |
| ID 变 | 1.2% | **0.3%** |
| `action` 文字变 | 12.6% | **14.4%** |

**框与身份更稳了，但 `action` 翻转没有改善。**

## 13.5 必须承认的测量缺陷

`tower_display_action_current` 是**语义层的输出、面板的输入**，不是渲染出来的文字。**面板实际显示的文字没有被记录到日志里**，因此改动 H 对画面文字的效果**无法用日志证明**。

我不能声称"文字已经稳定"。要证明，必须先把 `panel_result_label` 和 `status` 写进 diag 日志。

## 13.6 真正的下一步

`action` 每 14% 的帧翻转 `UNKNOWN↔KEEP`，驱动链是：

```
pure_front_color 恒为 -1  →  action_full 依赖 stable[top_i].id==2 或 metric_top
metric_full 22.8% 帧翻转  →  action_full 跟着翻转
                          →  current_known 跟着翻转
                          →  面板文字跟着翻转
```

塔的翻转需求是**物理属性，不会每秒变 5 次**。因此正确做法是在语义层对 `action` 做时间一致性约束（在结构未变的前提下短期保持），而不是继续在面板层做显示补偿。同时应先补上 `panel_result_label` / `status` 的日志，让"文字是否稳定"变成可测量的事实。
