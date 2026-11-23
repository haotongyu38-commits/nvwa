# 30、3、34 —— 三个数字，别再混用

审计里出现过"34 个塔结构类别"的说法。它来自数据集**采集 profile** 的数量，不是结构类别数。
三者关系如下：

| 数字 | 含义 | 权威来源 | 用法 |
| --- | --- | --- | --- |
| **30** | 塔结构类别 | `nvwa_br/nvwa_br_perception/tower_structure/tower_taxonomy.py`（R8 原模块） | 判定"这是哪一种塔"、计分口径 |
| **3** | YOLO 训练类别 | 同上（`YOLO_CLASSES`） | 只决定模型输出头，不决定塔结构 |
| **34** | 数据集采集 profile | `tower_pose_68k/metadata/split_manifest.csv`（34 个 profile_id，各 2000 帧，共 68000） | 只用于数据覆盖，不参与判定 |

## 30 是怎么来的

- 单层：`R`、`B` → 2
- 两层：`RR`、`RB`、`BR`、`BB` → 4
- 三层：4 种颜色顺序 × 6 种塔顶状态（`TOP_R`、`TOP_B`、`TOP_MIXED_RED_±X/±Y`）→ 24

合计 30。`tests/tower/test_tower_taxonomy_consistency.py` 逐项断言这 30 个名字齐全，
少一个就红。

## 34 − 30 = 4 是什么

`RR_SHIFT`、`RB_SHIFT`、`BR_SHIFT`、`BB_SHIFT` —— **两层层间水平偏移**的采集 profile
（例如 `shift_m [0.055, -0.025]`）。它们回答的是"上层相对下层偏了 5 cm 还能不能解出位姿"，
所以是**采集维度**，不是结构类别。

- 计分、塔顶判定、事件一律按 30 类；
- 训练/评估报告可以按 34 条 profile 分别统计覆盖率；
- **禁止**把 `*_SHIFT` 写进 `TOWER_CLASSES`：那会凭空多出 4 个不存在的塔结构。
  `tests/tower/` 里有一条专门的反向断言守这件事。

## 另一个容易混的 32

`tower_taxonomy.py --emit-profiles` 生成的采集 profile 是 32 条（30 结构 + `_EMPTY` + `_OCCLUDED`
两个负样本）。它与上面的 34 是**两套不同用途的 profile**，都不是结构类别数。

## 塔顶混合红的前提

`TOP_MIXED_RED_±X/±Y` 的方向必须由外部参考系确定：
`tower_frame_source ∈ {TABLE_EDGE, MAP, JIG}`；为 `UNKNOWN` 时方向类字段**一律不输出**。
R8 明确不使用 AprilTag / 任何视觉标记（旧值 `MARKER`、`ROBOT_START` 按 `UNKNOWN` 处理）。
