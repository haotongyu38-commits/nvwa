# B128 远景恢复 任务书 v2（按 S1 实测与 928bd04 重新定位）

前置：本地 `yht_test1` @ `3260fc9`（S1 格分解放宽）；远端 `128test` @ `928bd04`
（米制平面矩形恢复），按 cherry-pick 合入，不重置本地历史。
本文档取代 v1 中"继续扩大格分解搜索空间"的方向。

---

## 0. 目标（已完成重定位）

v1 的目标是「把合并面拆成 N 块，让远景从 0 个立方体变成上百个」。
**S1 实测表明这个目标已经基本达成，而且形态与预测不同**：网格分解确实大量产出，
但产出几乎全是 2 块。因此**继续扩大块数搜索空间已无价值**。

v2 的主目标是：**提高 2–2.5 m 这一最大实例桶里「单块」的几何恢复质量**。
该桶有 1535 个实例，CAD 成功率只有 11.3%，失败不是"块数不够"，而是
四边形正交性、边界支持、立方体拟合这三类判定过不去。`928bd04` 正是针对这三类，
方向正确。

---

## 1. 实测基线（S1，`3260fc9`，963 几何帧 / 2774 实例）

| 距离 | CAD 成功 | 网格产出 |
|---|---|---|
| 1–1.5 m | 5/11（45.5%） | 0% |
| 1.5–2 m | 595/898（**66.3%**） | 14.3% |
| 2–2.5 m | 173/1535（**11.3%**） | 52.8% |
| 2.5–3 m | 26/132（19.7%） | 42.4% |

其他：网格共产出 1009 个实例，其中 **1000 个只产出 2 块**；几何 P95 10.14 ms；
ROI 结束帧龄 P95 47.32 ms / 最大 50.31 ms；200 条塔体候选，**完整三层塔 0**。

### 1.1 对 v1 预测的修正（重要）

v1 §1.1 用 870×770 的实测面推导出"远景主流应读出 4×4 = 16 块"。实测否决了这个预测：

- 1009 个网格产出中 1000 个是 **2 块**，4×4 形态基本不出现；
- 也就是说真正进入格分解的面是"约两块大小"的面，而不是 870×770 的大面。

**结论：不要再用 870×770→16 块作为设计前提。** 块数上限 16 已经足够，保持原样，
把力气放到 §2 的单块恢复上。

### 1.2 2–2.5 m 的真实失败分布（350 mm 拟合，本阶段靶心）

| 子判据 | 数量 | 含义 |
|---|---|---|
| `ORTHO` | **380** | 透视四边形正交性不足（图像空间判据） |
| `EDGE_LENGTH` | 221 | 边长不符 |
| `SIDE_SUPPORT` | 192 | 边界支持不足 |
| `CAD_FIT` | 103 | 立方体拟合失败 |

`ORTHO` 是最大单项，而且它**本质上是图像空间判据**——透视下的矩形在图像里不是矩形。
`928bd04` 把矩形放到米制平面坐标里找，正是绕开这一点。

---

## 2. 与 `928bd04` 的关系：互补，但必须写死整合规则

### 2.1 逐条对照（结论：不重合）

| | `928bd04` 米制矩形 | 现有格分解 |
|---|---|---|
| 目标对象 | **单块**（`width/height ≤ .40 m`） | 合并面拆多块 |
| 解决的失败 | `ORTHO` / `SIDE_SUPPORT` / `CAD_FIT` / 单块 `EDGE_LENGTH` | `SIZE_VETO` 类大合并面 |
| 判据空间 | 米制平面（`minAreaRect`）+ 重投影验证 | 面内 4×4 占用 + CAD 边长 |
| 距离 | `z ∈ [2, 4]` | 全距离 |
| 尺寸 | 200/350 分别验证 | 200/350 枚举 × N |
| 预算 | 2 次/帧、18 ms 门、24 ms 上限 | far-mask 6 次/帧、21 ms 门 |

**两者处理不同尺寸档的实例**：≤0.40 m 的面只能进米制矩形；0.40–0.78 m 的面只能进
far-mask/格分解。**代码上没有任何重叠**（`928bd04` 不修改 `span_lattice_cubes.hpp`）。

### 2.2 三个必须写死的整合冲突

**冲突 1：同一实例可能被两条通路各出一个立方体。**
`928bd04` 的准入是 `!base_cube && !top_cube && outline_m<=.40 && span<=.40`；
far-mask 的准入是 `outline_m<=.78 && span<=.78`。两者在 `.40` 以下**重叠**，
后执行的会把先执行的结果覆盖或并存。

要求：**同一实例最多一个恢复立方体。** 建议顺序（改动最小）：
米制矩形先试，成功则跳过 far-mask；失败再走 far-mask。证据里加互斥标记：

```
b128_metric_rect_reason / far_mask_reason 必须有且仅有一个是 NOT_ATTEMPTED
```

**冲突 2：预算互相饿死。**
米制矩形 2 次/帧 + 18 ms 门，far-mask 6 次/帧 + 21 ms 门，两者都在同一个 24 ms
几何截止内。当前各算各的计数，会出现一方吃光时间、另一方永远 `BUDGET`。

要求：**共享一个每帧总恢复尝试上限与一个截止时刻**（例如合计 ≤4 次、共用
`work_start+21 ms`），帧级证据记录两者尝试数与拒绝原因。

**冲突 3：来源标记必须保持一致。**
`b128MetricRect` 内部已正确设置 `q.inferred=true`、`size_status=NOT_MEASURED`，
节点把 `physical_source` 标为 `B128_METRIC_RECT_PREVIEW`、`ordered_gate` 置为
`NON_INDEPENDENT_MASK`。**这条不能退化**：米制矩形结果永不进入 verified/致动通道。

---

## 3. 验收标准（用 S1 同一场景重录，`B128_ZOOM=off B128_METRIC_RECT=preview`）

| 编号 | 指标 | S1 基线 | 验收线 |
|---|---|---|---|
| B1 | 2–2.5 m CAD 成功率 | 11.3%（173/1535） | **≥ 20%**（最大桶，优先） |
| B2 | 2–2.5 m `ORTHO` 数量 | 380 | **下降 ≥ 50%**，其中 ≥30% 转为成功或 `PREVIEW_SUPPORTED` |
| B3 | 同一实例双来源立方体 | 未统计 | **必须为 0**（冲突 1） |
| B4 | 1.5–2 m CAD 成功率 | 66.3% | **不低于 64%**（护栏） |
| B5 | 几何 P95 / 帧龄 P95 | 10.14 ms / 47.32 ms | ≤12 ms / ≤55 ms |
| B6 | 2.5–3 m 网格分母 | 42.4%（全量）/ 52.8%（无 CAD 实例） | 报告必须**写明分母** |
| B7 | 3 m 以上 / 1–1.5 m | 样本不足 | **禁止下结论** |
| B8 | 完整三层塔 | 0 | 不设目标（本阶段不承诺） |

B1/B2 用 `b128_metric_rect_reason` 与 `geom_fail_reason` 交叉统计；
B3 判定：同一 `(sequence, bbox)` 上 `b128_metric_rect_preview=true` 且
`physical_source` 含 FAR_MASK 的条数必须为 0。

---

## 4. 测试要求

`928bd04` 已带 `nvwa_common/test/test_b128_metric_rect.cpp`。本阶段需补：

1. **互斥**：≤0.40 m 面的实例，米制矩形成功时 far-mask 必须不产出；
2. **预算**：一帧内 3 个可用实例时，合计恢复尝试不超过共享上限；
3. **标记**：米制矩形产出的 cube 必须 `inferred=true`、`size_status=NOT_MEASURED`；
4. **回归**：`ctest --test-dir build/nvwa_common` 全过、`build/nvwa_br_tensorrt` 6/6；
5. **不得**为让 B1 达标而放宽 `spanCellsFromFace` 的 slack 或块数上限（见 §1.1）。

---

## 5. 开源与判据依据

1. **米制空间判定优于图像空间**：`ORTHO` 380 的本质是"透视下的矩形不是矩形"。在平面
   坐标用 `minAreaRect` 找主轴、再重投影校验轮廓，与
   [SAHI](https://ieeexplore.ieee.org/abstract/document/10930186) 一类工作
   "先变换再判定"的思路一致：**度量空间判几何，图像空间只做一致性校验**。
2. **SAHI 分块推理**：已实现（`zoom128_tiles.hpp`），本阶段不改。
3. **矩形分解（SUK 2012）**：仅作块数先验参考，不引入（v1 已论证）。
4. **唯一性靠目标函数**：`928bd04` 用 mask_iou ≥.82、mask_coverage ≥.90、轮廓 ≥.85
   作为接受条件，与 v1 §2.3 思路一致——但**本阶段不实现格分解覆盖率择优**，
   因为网格产出已足够（1000/1009 是 2 块）。

---

## 6. 阶段计划

| 阶段 | 内容 | 通过条件 |
|---|---|---|
| P0 | 编译 `928bd04` + `bash scripts/b123.sh build` | `VERIFIED BUILD <sha>` |
| **P1** | 录一轮 `B128_METRIC_RECT=preview`，量 B1–B8 | 拿到 `ORTHO` 变化与双来源计数 |
| P2 | 按数据做整合（冲突 1/2/3） | B3 = 0、B5 达标 |
| P3 | 若 `ORTHO` 降幅不足 → 查 `SIDE_SUPPORT`(192) 与 `CAD_FIT`(103) | 明确下一个子判据 |
| P4 | 塔级（三层）另立任务 | 不在本阶段 |

---

## 7. 红线

- 米制矩形与格分解的所有产出：`inferred=true`、`size_status=NOT_MEASURED`，
  **永不进入 verified 塔位、永不用于致动**。
- 不改 `pose_confidence` / `seg_confidence`（0.30 实验已证否：中景 43.3%→3.0%）。
- 不改近景路径（`previewFrontQuadCube` 的 `mask_boundary` 分支、`fitLocalCube`）。
- 不改 `nvwa_meic` / `nvwa_update` / vendored 上游；TR/BR 不交换运行时数据。
- 报数必须写分母。`2.5–3 m` 同时给 42.4%（全量）与 52.8%（无 CAD 实例）；
  1–1.5 m 与 3 m 以上写"样本不足"，不得宣称改善或未退化。

---

## 8. 登记项（本阶段不做）

1. **完整三层塔 = 0**：200 条塔候选没有一条成完整三层，属塔级组装问题，需单独任务。
2. **`outline_mm=0`**：远景深度轮廓大量为 0，`supportedFace`（≥3 边 ≥2 角）在 2.5 m
   外可能过严——先统计每条实例的 `side_supported/corner_supported` 再决定。
3. **帧龄**：S1 最大 50.31 ms，此前 ACTIVE 曾出现 226 ms 尖峰，需独立定位。

---

## 附录 A：量测命令

```bash
cd /data/workspace/nvwa_b123_audit
git switch 128test
git fetch origin refs/heads/128test:refs/remotes/origin/128test
git cherry-pick 928bd04
bash scripts/b123.sh build

B121_TRACKING=1 B123_SHADOW=1 B123_EDGE_SHADOW=1 B123_FAR_MASK=1 \
B54_JITTER_AUDIT=1 B128_ZOOM=off B128_METRIC_RECT=preview \
bash scripts/b123.sh run three

cp -L debug/b54/latest.jsonl.gz ~/128test_logs/METRIC_RECT.jsonl.gz
cp debug/b54/capture_status.log ~/128test_logs/METRIC_RECT_status.log
python3 scripts/b123_far_stats.py ~/128test_logs/METRIC_RECT.jsonl.gz
python3 scripts/b123_t1_check.py  ~/128test_logs/METRIC_RECT.jsonl.gz
```

B1/B2 交叉统计：

```python
import gzip,json,os
from collections import Counter,defaultdict
p=os.path.expanduser('~/128test_logs/METRIC_RECT.jsonl.gz')
rows={}
for line in gzip.open(p,'rt',errors='replace'):
    if 'b53_task_preview' not in line: continue
    r=json.loads(line)
    if r.get('topic')!='/br/diagnostics/b53_task_preview': continue
    rr=r.get('rows') or []
    if not rr: continue
    h={k:v for k,v in rr[0].get('values',[])}
    for x in rr[1:]:
        n=x.get('name','')
        if n.startswith('b53/instance/'):
            rows[(h.get('sequence'),n)]={k:v for k,v in x.get('values',[])}
tab=defaultdict(Counter)
for d in rows.values():
    try: z=float(d.get('size_audit_median_z_m'))
    except Exception: continue
    b='<1.5' if z<1.5 else ('1.5-2' if z<2 else ('2-2.5' if z<2.5 else ('2.5-3' if z<3 else '>=3')))
    tab[b][(d.get('geom_fail_reason'),d.get('b128_metric_rect_reason'))]+=1
for b in ('<1.5','1.5-2','2-2.5','2.5-3','>=3'): print(b, tab[b].most_common(6))
```

## 附录 B：可直接粘贴给编码 agent 的提示词

```
你是 nvwa 项目的 C++ 视觉/几何工程师，工作目录 /data/workspace/nvwa_b123_audit。
严格遵守仓库 AGENTS.md：不改 nvwa_meic / nvwa_update，不改 vendored 上游，
TR/BR 不交换运行时数据，合成测试不得声称硬件验证，任何部分检测的塔候选不得称 verified。

已确认的实测基线（S1，3260fc9，963 几何帧 / 2774 实例，不要重新论证）：
- 1.5–2 m CAD 66.3%；2–2.5 m 仅 11.3%（173/1535）；2.5–3 m 19.7%
- 网格分解共产出 1009 实例，其中 1000 个只产出 2 块 —— 4×4/16 块的形态基本不出现
- 2–2.5 m 单块失败的主子判据：ORTHO 380、EDGE_LENGTH 221、SIDE_SUPPORT 192、CAD_FIT 103
- 几何 P95 10.14 ms，帧龄 P95 47.32 ms，完整三层塔 0

任务：把已 cherry-pick 的 928bd04（米制平面矩形恢复）与既有恢复通路整合好，
不要扩大格分解搜索空间，不要改置信度。

要做三件事：
1) 互斥：同一实例最多一个恢复立方体。米制矩形（outline_m<=.40）与 far-mask
   （outline_m<=.78）在 .40 以下重叠。改为米制矩形先试，成功则跳过 far-mask，
   证据里两者必须有且仅有一个 NOT_ATTEMPTED。
2) 预算：两条通路共用每帧合计上限（建议 ≤4 次）与同一截止时刻
   （work_start+21ms），帧级证据记录两者尝试数与拒绝原因。
3) 标记不退化：米制矩形产出必须 inferred=true、size_status=NOT_MEASURED、
   physical_source=B128_METRIC_RECT_PREVIEW、ordered_gate=NON_INDEPENDENT_MASK。

测试：补互斥用例、预算用例、标记用例；ctest nvwa_common 全过、nvwa_br_tensorrt 6/6。

验收（必须给数字）：2–2.5 m CAD ≥20%；ORTHO 下降 ≥50%；同一实例双来源 = 0；
1.5–2 m ≥64%；几何 P95 ≤12 ms、帧龄 P95 ≤55 ms。
2.5–3 m 必须同时报 42.4%（全量分母）与 52.8%（无 CAD 分母）；
1–1.5 m 与 3 m 以上写"样本不足"，禁止宣称改善或未退化。

禁令：不得放宽 spanCellsFromFace 的 slack 或块数上限（实测已证明网格产出足够且以 2 块为主）；
不得改 pose_confidence / seg_confidence；不得改近景路径。
```
