# B132 远景塔卡片帧间闪烁（card display flicker）

状态：根因定位 + 显示层时间稳定性规则 + 离线重放与单元测试记录。
只有**已录数据的离线重放**和**合成单元测试**，**没有**硬件/上车/相机测试结论，
也没有任何精度或成功率承诺。本文件里的所有数字都是同一次录制的观测计数，
不是真值；没有人工标注，不能据此计算识别准确率。

## 0. 复现命令

```bash
# 1. 会话级显示状态诊断（读该次调试包的全部 trace 环形缓冲，按 sequence 排序）
python3 scripts/b132_flicker_audit.py /home/yht/nvwa_b132_debug_20261221_223708_33427 \
        --out /tmp/flicker --cards /tmp/flicker/cards.tsv

# 2. 把该次会话的逐帧卡片行按 sequence 重放进真实的显示迟滞实现
bash scripts/b132.sh replay-card /tmp/flicker/cards.tsv \
        --appear 2 --disappear 4 --max-hold-ms 150 [--window 1882 1888]

# 3. 单元测试 + 全量 check
bash scripts/b132.sh check
```

`scripts/b132_flicker_audit.py` 只用 b53/frame 与 b54/trace/geometry 两行字段，
与 `scripts/b131_audit.py` 的 `塔卡片有无切换 / 当前塔数变化` 口径一致
（后者先被重跑复现，输出完全一致：`tower_transitions=170`、
`current_count_transitions=170`、`current_tower_frames=4961`）。

## 1. 闪烁量化（录制会话 2026-12-21 22:37:08，5644 帧几何帧）

几何帧序号 1846–7489 连续无缺号，帧周期实测 p50 = 33.348 ms、
p99 = 33.352 ms、max = 33.353 ms（≈30 Hz）。

### 1.1 卡片有无（诊断总结的 170 次）

| 量 | 值 |
|---|---|
| 有当帧塔卡的帧 | 4961 |
| 无塔卡的帧 | 683 |
| `tower_display_count` 0↔1 切换 | **170** |
| 缺卡连续段（off-run） | 86 段（含会话末尾 1 段） |
| 其中 1 帧缺卡 | **38 段** |
| 2 帧 / 3 帧 | 15 / 8 段 |
| 4 帧 / 5 帧 | 5 / 5 段 |
| ≥6 帧 | 15 段（6/7/8/11/11/15/16/18/24/26/30/33/36，最长 152 帧、153 帧 ≈ 5 s） |
| 卡片连续显示段（on-run） | 85 段，其中 23 段只有 1 帧、13 段 2 帧、7 段 3 帧 |

缺卡 683 帧的成因（逐帧判定）：

| 条件 | 帧数 |
|---|---|
| `seg_total == 0`（整帧没有分割掩膜） | 327 |
| 有掩膜但 `b132_observed_pair_count == 0`（`observeLayer` 深度/尺寸审计拒绝，或配对未成立） | 346 |
| 有掩膜且 `b132_observed_pair_count ≥ 1` 但卡片仍缺（配对被几何框位阻塞 / 新条目未确认） | 10 |
| 以上所有缺卡帧 `tower_current_chain_count == 0` | 683 / 683 |

卡片来源（4961 帧）：`observed_only == false`（CAD 链）2881 帧，
`observed_only == true`（`b132::observedTowerPreview` 的 YOLO+深度配对卡）2080 帧。

### 1.2 逐物体（display id）切换

`tower_card_current_<id>` 的 `<id>` 是显示身份。5644 帧里：

| 量 | 值 |
|---|---|
| 出现过的显示身份 | 46 个（全部都有出现+消失事件） |
| 相邻帧显示 id 集合发生变化的帧对 | **594 对** |
| 其中两侧都有卡片（数量不变、身份换人） | 424 对 |
| 逐物体 appear + disappear 事件 | 1018 次 |
| 同时有出现和消失的对象（闪烁对象） | 46 个 |

注意身份命名空间：显示身份是 `tower_card_current_<display id>`（本次 46 个）；
`tower_display_hold_<source id>` 用的是采集源 id 和保持原因值
（`NONE / INCOMPLETE_VETO`），两者不能混进同一个集合——混了会凭空多出
200 多个“对象”。`scripts/b132_flicker_audit.py` 已按此口径修正。

也就是说，用户看到的“闪”有两层：**卡片有无**（170 次）和**卡片身份/标签重置**
（594 次，其中 424 次数量不变但 id、历史结构、方向标签全部重置）。

### 1.3 逐帧轨迹（代表对象 14，seq 1882–1888）

```
seq  card  id   seg_total  b132_observed_depth_rejected  tower_current_chain_count
1882   1    14       3                 0                           1
1883   1    14       3                 0                           1
1884   1    14       3                 0                           1     <- upper L3 CURRENT_METRIC_MATERIAL
1885   0    -        4                 1                           0     <- upper L0 INFERENCE_NOT_SUPPORTED
1886   1    14       4                 0                           1
1887   1    14       4                 0                           1
1888   1    14       5                 1                           1
```

同一物体在相邻帧之间完整地消失一帧再回来，`id` 都没变。parents.csv 给出该帧
的闸门翻转：cls=2 的顶层掩膜在 1884 帧 `geom_cad_available=true`、
`coast_applied=false`、`upper_evidence_level=L3 CURRENT_METRIC_MATERIAL`；1885 帧
变成 `coast_applied=true`、`far_mask_reason=NEAR_LEGACY`、
`upper_evidence_level=L0 INFERENCE_NOT_SUPPORTED`，于是三层链没拼起来，
`tower_current_chain_count` 1→0，卡片当帧消失。**这不是几何理论错误，
是单帧供证掉线**——问题在于显示层把每一帧的供证当成唯一状态。

第二个代表对象：`id 33`，跨度 seq 4000–5289，1040 帧里出现 52 次、消失 52 次；
`id 53`，seq 6431–6845，264 帧里出现 46 次、消失 46 次（两段 152/153 帧的长时间
缺卡分别落在它们之前）。`id 41` 在 5515–6277 的 635 帧里出现 37 次。

## 2. 根因：预览塔卡片路径**没有**显示状态记忆

1. **显示列表 = 当帧供证的镜像。**
   `tensorrt_box_pipeline_node.cpp:7477-7478`
   ```cpp
   auto shown_towers=tower_semantic.update(tower_display_input,r.job->stamp_ns,single_slots,
     r.job->zoom_mode==7?&image_layers:nullptr,r.job->zoom_mode!=7);
   ```
   最后一个实参是 `allow_display_hold`，预览模式下 `zoom_mode==7`
   （`b131_mode=preview`，见 `:2490`），所以 `allow_display_hold == false`——
   **现有的“短顶层显示保持”在预览路径被整体关掉**。
2. **已有保持机制都进不了这条路径。** `TowerSemanticDisplay::update()` 里只有两条
   保持出口：`short_top_pending`（需要 `allow_display_hold` 且有
   `measuredPair` 的两层部分对）和单槽桥接（需要
   `input.empty() && single_slots` 且 `measured_cube` 覆盖率 ≥0.78）。本会话的
   预览卡片绝大部分来自 `observedTowerPreview` 或 CAD 链，两条出口都用不上。
3. **观测配对路径只输出“当帧有观测”的条目。**
   `nvwa_common/include/nvwa_common/b132_observed_preview.hpp:45-66` 只把
   `tracker.update()` 的结果整理成输出；
   `nvwa_common/include/nvwa_common/b132_observed_tower.hpp:188`
   明确写着 “Only a current observation is output. Predicted positions and
   unmatched tracks are association memory, never boxes.” ——
   `ObservationTracker` 不做任何显示保持。
4. **数量由 `shown_towers.size()` 直接决定**
   （`tensorrt_box_pipeline_node.cpp:7819`、`:8289`），GUI 的“当前 N 座塔”
   又是数 `tower_card_current_<id> == true` 的卡片
   （`nvwa_br/nvwa_br_tensorrt/src/b54_live_node.cpp:272-287`）。供证掉一帧，
   卡片和计数就一起掉一帧。
5. **身份反复重建**：`ObservationTracker::update()` 的关联要求同层码、
   深度差 ≤0.40 m、IoU ≥0.30（`b132_observed_tower.hpp:200-215`）。掩膜配对
   在 `RR ↔ RB ↔ RT` 之间切换时关联失败，`serial_++` 生成新身份，
   整张卡片的结构/历史/方向标签归零 —— 594 次身份变化就是这么来的。

结论：**不是几何理论错，也不是检测错；是显示层把一个 30 Hz 供证流的单帧抖动
当成了“物体消失”**。已有的迟滞/图像跟随保持机制覆盖不到这条远景卡片路径
（预关闭 + 出口条件过窄 + 配对路径无保持）。

## 3. 修复：显示状态迟滞（`b132_card_stability.hpp`）

新文件 `nvwa_common/include/nvwa_common/b132_card_stability.hpp`，
`nvwa::b132::CardDisplayStability`，在节点
`tensorrt_box_pipeline_node.cpp:7496-7504` 对预览模式应用：

```cpp
if(r.job->zoom_mode==7){
  shown_towers=card_stability.update(shown_towers,r.job->stamp_ns);
  add(task.status[0],"b132_card_display_hysteresis","B132_CARD_STABILITY_V1");
  add(task.status[0],"b132_card_raw_count",std::to_string(raw_card_count));
  add(task.status[0],"b132_card_rule", ...);
}
```

规则参数（写死在 `CardStabilityRule`，单测钉住）：

| 参数 | 值 | 依据 |
|---|---|---|
| `appear_frames` | 2 帧连续 | 只作用于 `observed_pair_only`（无 CAD 拟合、纯 YOLO+深度配对）卡。`ObservationTracker` 对新条目本来就要求 streak≥2，这里让“已确认条目偶发单帧”也享受同一规则，杜绝单帧闪卡。有当帧 CAD 拟合的卡片**不延迟**：那是实测，不是配对假设。 |
| `disappear_frames` | 4 帧连续缺证 | 丢弃前允许 3 帧（33/67/100 ms）缺证；第 4 帧（≈133 ms）才真正移除。对齐 `ObservationTracker` 的 2 帧确认与既有 120 ms coast 的惯性量级。 |
| `max_hold_ns` | 150 ms（≈4.5 帧 @30 Hz） | 硬性年龄上限，用**采集时间戳**算，不用墙钟；帧率变慢时按时间先过期。 |
| `stale_gap_ns` | 250 ms（≈7.5 帧） | 帧间隔超过它就丢弃全部投票记忆：停顿前的观测不得在停顿后被当成“最近连续观测”（STALE → UNKNOWN）。 |

取消（强反证立即撤销保持）：
- 同一 `id` 当帧有新鲜证据 → 直接用新结果，`card_hysteresis=CURRENT`、`card_hold_age_ms=0`；
- 另一个 `id` 的新鲜卡片与保持中的框重叠（IoU ≥0.30 或较小框覆盖率 ≥0.55）→
  当帧撤销保持，**不会出现两张卡**（并允许新卡立即显示，不受 `appear_frames` 延迟）；
- 同一 `id` 层码变化（结构矛盾）→ 新鲜卡片获胜；
- 保持超龄或被证伪 → 条目立即遗忘（内存上限 32 个身份）。

保持卡片的降级（`downgrade()`，全部写入证据，单测断言）：
`held=true`、`value.current=false`、`anchor_valid=false`、`metric_full_observed=false`、
`observed_slot_tracks={}`、`measured_slot_tracks={}`、`action=NO_ACT`、
`missing_slot_state=CARD_DISPLAY_HOLD`、
`raw_veto_sources=CARD_DISPLAY_HOLD,NOT_CURRENT,NOT_FULL_MEASURED`、
`visual_category=HISTORY`（灰 + 虚线）、`semantic_state/action=UNKNOWN`。
**没有新增任何“verified”晋升**：`tower_display_count` 里被保持的卡片
`tower_card_current_<id>` 恒为 `false`，`tower_pose_valid_count`、
`b56_upper_verified_count`、`tower_display_complete` 的判定路径一行都没改。

新增证据键（全部只在诊断行，不参与判定）：

| 键 | 含义 |
|---|---|
| `b132_card_display_hysteresis` | 规则协议号 `B132_CARD_STABILITY_V1` |
| `b132_card_raw_count` | 迟滞前的当帧卡片数（可审计“本来有几张”） |
| `b132_card_rule` | `appear/disappear/max_hold_ms/stale_gap_ms` 实际生效值 |
| `card_hysteresis_<id>` | `CURRENT` / `HELD` / `NOT_AUDITED` |
| `card_hold_age_ms_<id>` | 距最后一次新鲜观测的毫秒数（CURRENT 为 0） |
| `card_votes_<id>` | `fresh_streak/missing_streak` |
| `card_held_cards` / `card_held_max_age_ms` | 本帧保持卡片数与其最大年龄 |
| `b54/trace/tower_drawn` 行的 `card_hysteresis/card_hold_age_ms/card_votes` | 逐帧可回放证据 |

GUI（`b54_live_node.cpp:272-287`）：第一行从“当前 N 座塔”改成
“显示 N 座塔”，有保持卡片时追加“（当前 X）”；保持卡片按 `HISTORY` 画灰虚线，
卡片行文字是“缺帧显示保持 <age>ms / DISPLAY HOLD / NO CURRENT EVIDENCE”。
所以屏幕上的**塔数不再跳**，同时“当前 X”仍如实反映当帧新鲜观测数。

## 4. 修复前后（离线重放：5644 帧，规则 appear=2 / disappear=4 / 150 ms）

`bash scripts/b132.sh replay-card /tmp/flicker/cards.tsv --appear 2 --disappear 4 --max-hold-ms 150`

| 指标 | 修复前 | 修复后 |
|---|---|---|
| 显示塔卡 0↔1 切换（`tower_display_count`，诊断总结“塔卡片有无切换”） | **170** | **48**（−72%） |
| 逐物体 appear+disappear 事件 | 1018 | 916 |
| 有显示塔卡的帧 | 4961 | 5105（+144 = 保持延续的帧） |
| 保持帧（无当帧证据、标 `HELD`） | 0 | 157（占 2.8%），最大年龄 100 ms |
| 平均显示塔数 | 0.87899 | 0.90450 |
| 显示塔数标准差 | 0.32614 | 0.29390 |
| 被 appear 投票压掉的当帧观测卡 | – | 13（其中 11 张下一帧或同段内重新显示，2 张不再出现） |
| 显示连续段（on-run）总数 | 85 | 24 |
| 其中 ≤3 帧的“闪一下就没了”段 | **43**（1 帧 23 段、2 帧 13 段、3 帧 7 段） | **0** |
| 缺卡段（off-run）总数 | 86 | 25 |
| 其中 1 帧 / 2 帧 / 3 帧 | 38 / 15 / 8 | 7 / 5 / 0 |
| 其中 ≥4 帧（真实掉证） | 25 | 13 |
| 同时显示 2 张卡的帧 | 0 | 0 |

“显示段 ≤3 帧”是用户看到“一直在闪”的直接来源（43 段共 70 帧，平均每段只亮相 1.6 帧 ≈ 54 ms）；
修复后不再存在短于 4 帧的显示段：要么被保持在屏幕上，要么整段不显示。

参数敏感性（同一 5644 帧）：

| disappear / max_hold | 显示切换 | 保持帧 | 最大保持年龄 | 显示段 ≤3 帧 |
|---|---|---|---|---|
| 1 / 100–300 ms（= 无迟滞） | 170 | 0 | 0 | 43 |
| 3 / 150 ms | 64 | 132 | 66 ms | 0 |
| 4 / 150 ms（采用） | 48 | 157 | 100 ms | 0 |
| 5 / 150 ms | 38 | 193 | 133 ms | 0 |
| 6 / 200 ms | 24 | 205 | 166 ms | 0 |

更长的保持还能继续压低计数，但“屏幕上展示一个当帧没有证据的框”的时间也随之
变长，所以选了 4 帧 / 150 ms 这一档并把 `appear` 单独作为防闪卡规则。

`appear=1` 与 `appear=2` 在同一档下的实测差别（这也是选 `appear=2` 的原因）：

| 量 | appear=1 | appear=2（采用） |
|---|---|---|
| 显示切换 | 48 | 48 |
| 显示数标准差 | 0.289689 | 0.293904 |
| 显示帧数 | 5125 | 5105 |
| 逐物体 appear+disappear 事件 | 926 | 916 |
| 被压掉的观测卡 | 0 | 13 |
| 同时显示 2 张卡的帧 | **2**（seq 5448 的 id37+id38、seq 5474 的 id37+id39） | **0** |

`appear=1` 不压任何观测，但那两帧会在屏幕上多看出一张卡：保持中的旧卡在右
（id37 最后框 `[598.9,165.8,844.2,639.6]`），新出现的卡在左（seq 5448 的 id38
`[276.1,245.1,567.8,691.1]`），两者几乎不重叠，撤销保持的规则判不出矛盾，
于是数量从 1 跳 2 再跳回 1。`appear=2` 把新卡推迟一帧，不产生双卡，代价是
4.1 节列出的 13 帧。这里选“宁可晚一帧，不多出一张卡”。

### 4.1 现在会被延迟/隐藏的真实观测（不藏）

被 `appear_frames=2` 压掉的 13 帧，逐条（`observed_only` 卡）：

| seq | id | 后续 |
|---|---|---|
| 2953 | 21 | 2954 继续显示（延迟 1 帧） |
| 3640 | 27 | 3642 重新显示（延迟 2 帧） |
| 4336 | 33 | 4337 继续显示（延迟 1 帧） |
| 4754 | 33 | 4768 重新显示（延迟 14 帧，该段本身断续） |
| 5448 | 38 | 5449 继续显示（延迟 1 帧） |
| 5463 | 39 | 5471 重新显示（延迟 8 帧） |
| 5474 | 37 | **不再出现**：单帧卡片，同一位置 5475 起是新身份 id38 |
| 5475 | 38 | 5476 继续显示（延迟 1 帧） |
| 6431 | 53 | 6432 继续显示（延迟 1 帧） |
| 6810 | 53 | 6811 继续显示（延迟 1 帧） |
| 6845 | 53 | **不再出现**：孤立单帧卡片，下一次同位置是 6879 的 id57 |
| 6879 | 57 | 6880 继续显示（延迟 1 帧） |
| 6965 | 57 | 6966 继续显示（延迟 1 帧） |

两张“不再出现”的都是单帧卡片，所在位置随后由新身份继续，
**没有真实目标被永久隐藏**；上表把延迟帧数和延迟量都写出来了，不做汇总掩盖。

`appear=2` 还有一个副作用必须写出来：一个**只被观测到 1 帧**、随后连续 ≥4 帧没有
证据的物体，在无迟滞时会被显示 1 帧（并可能被保持到 4 帧），而现在整段不显示。
本会话有 3 个这样的出现段（seq 4754 id33、seq 5463 id39、seq 6845 id53，
各 4 帧显示窗口），它们属于“单帧配对假设”：`appear=1` 时会被保持成 4 帧
（其中 3 帧纯属保持），`appear=2` 时完全不显示。这 12 帧是本次改动**唯一**
真正少掉的屏幕时间，除此之外显示帧数是净增加（4961 → 5105）。

### 4.2 仍会掉卡的情况（真实掉证，不可掩盖）

- 24 段 ≥4 帧（≥133 ms）的连续缺证仍然隐藏卡片，其中两段 152、153 帧（≈5 s）
  是整段没有分割/几何，属于真的看不到目标。
- `tower_card_current_<id>`（诊断总结的“当前塔数变化”）**仍然会跳**：
  保持卡片 `card_current == false` 是刻意的——它不是当帧观测。会话
  “显示塔数”不再跳，而“当前 X / 历史 N”如实抖动。任何把 `current` 在保持期间
  置真的做法都会把推测当实测，这里没有这样做。
- 594 次显示身份变化（`ObservationTracker` 关联规则）**未修**：改关联会牵动
  多塔歧义和身份绑定，属于另一个议题；本规则只在保持与接管处避免“卡片消失 +
  两张卡”的复合抖动。

## 5. 测试与验收

- 单元测试 `nvwa_common/test/test_b132_card_stability.cpp`（已注册进
  `scripts/b132.sh` 的 `check` 列表，紧邻 `b132_observed_tower`）：
  appear 投票（配对卡 2 帧、CAD 卡不延迟）、保持 3 帧并在第 4 帧移除、
  保持年龄写入证据、慢帧率下按年龄过期、重叠新卡当帧撤销保持且不双卡、
  同 id 回归与层码结构矛盾、STALE 间隔清空投票且不复活保持、
  非法/回退时间戳→UNKNOWN、多物体按身份排序且有界、
  上游保持原样透传、规则数值钉死。
- 离线重放 `nvwa_common/test/b132_card_replay.cpp`
  （`bash scripts/b132.sh replay-card <cards.tsv>`）带不变式检查：
  任何 `HELD` 卡片若携带 `current/anchor/slot/metric_full/action` 立即报错退出。
- `bash scripts/b132.sh check`：全 PASS（含既有的
  `PASS tower hysteresis, image-followed partial hold, ambiguity, history and
  wrong/partial separation` 与
  `PASS B131 target, layer order, ambiguity, frame isolation, capture and drain`）。
- `bash scripts/b132.sh build`：见下节收据；`bash scripts/b132.sh engines`：
  三个引擎摘要不变（`ac140475…`、`a731bb7b…`、`3cdd7c73…`）。

## 6. Stop-loss

离线重放显示显示塔卡切换 170 → 48（−72%）、显示塔数标准差 0.326 → 0.294、
且不变式（保持卡片绝不携带当帧证据）成立，**保留该改动**，不回退。
若后续再有录制证明该规则导致漏显真实目标或把保持误当实测，用
`git revert` 撤回本仓的
`b132: card display hysteresis` 提交即可；离线重放工具和本文件应保留，
以便重测。
