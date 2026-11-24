# 场地先验配置（A01）：格式、校验与 fail-closed 策略

## 为什么先做这一件事

定位（场地特征 → 全局修正）和八塔世界模型（塔位身份 → 目标位姿）**依赖同一份场地先验**。
这份配置如果"半填"——八个塔位只填了六个、`origin_xy` 忘了写——两个模块会各自用默认值
跑出互相矛盾的结果，赛场上表现为"车开到错的地方"，而且现场极难定位原因。

所以 A01 不是"填数据"，是**先把数据格式和校验方式定死**。

## 文件与工具

| 东西 | 位置 |
|---|---|
| 配置 | `field/field_geometry.yaml` |
| 校验器 | `field/generators/validate_field.py` |
| 回归测试 | `tests/localization/test_field_geometry_schema.py`（14 个用例） |

```bash
python3 field/generators/validate_field.py            # 人类可读报告
python3 field/generators/validate_field.py --json     # 机器可读（给 CI/节点用）
python3 field/generators/validate_field.py --strict   # 未填全即失败（发车前必跑）
```

## 三态状态（关键设计）

校验器只输出三种状态，**下游必须按状态决定能不能用**：

| 状态 | 含义 | 下游允许做什么 |
|---|---|---|
| `KNOWN` | 全部字段齐备且自洽 | 可以当观测事实用 |
| `UNKNOWN` | 结构合法但有段落留空 | **只能当"不知道"**，禁止用默认值顶上 |
| `INVALID` | 类型/数值/语义错误 | 一律拒绝加载 |

这条对应 AGENTS.md 的「unobservable or stale -> UNKNOWN」。

## 当前实测状态

```
$ python3 field/generators/validate_field.py
场地配置: field/field_geometry.yaml
状态: UNKNOWN

未填（下游只能当 UNKNOWN，禁止当已知事实）：
  · origin_xy（地图原点未标定）
  · bounds_polygon（场地边界未填）
  · elevation_zones（没有高度分区，定位无法判断在哪一层）
  · step_edges（没有台阶信息，Nav2 无法判断可通行性）
  · ramp_planes（没有坡道信息）
  · tower_sites（八个塔位坐标未填）
  · green_polygons
  · pillars
  · topological_edges
```

**这就是当前的真相：场地先验为零。** 定位精度、Nav2 可通行性判断目前都无从谈起。

## 校验规则（已实现）

| 段 | 必填字段 | 硬性检查 |
|---|---|---|
| 顶层 | `frame_id`、`resolution_m` | `frame_id` 非空；`resolution_m > 0` |
| `origin_xy` | `[x, y]` | 有限数；留空 → UNKNOWN |
| `bounds_polygon` | 点列 | ≥3 点、无重复相邻点、任一点有限 |
| `elevation_zones[]` | `id/min_z_m/max_z_m/polygon` | `min_z_m < max_z_m`；`id` 唯一 |
| `step_edges[]` | `id/p1/p2/rise_m` | `p1 != p2`；`rise_m` 有限（下台阶为负） |
| `ramp_planes[]` | `id/polygon/slope_deg` | `abs(slope_deg) < 90` |
| `tower_sites[]` | `site_id/xy` | **正好 8 个**、`site_id` 必须是 1..8 且不重不漏 |
| `green_polygons[]` | `id/polygon` | ≥3 点 |
| `pillars[]` | `id/xy/radius_m` | `radius_m > 0` |
| `topological_edges[]` | `from_zone/to_zone/kind` | 均为字符串 |

未识别的键只报警告（容忍前向兼容），不会静默接受。

## 刻意不做的事

**校验器不提供任何默认场地尺寸。**

但要区分两类数据，之前我把它们混为一谈了：

| 类别 | 来源 | 状态 |
|---|---|---|
| **标称几何**（平台高度、坡道尺寸、台阶尺寸、塔层数） | 官方规则常量 `rules_v3.yaml`（72 个） | ✅ **已知** |
| **场地摆放**（origin/bounds/八塔坐标/柱子位置） | 实测或先验点云对齐 | ❌ UNKNOWN |

标称几何由 `field/generators/gen_field_prior.py` 从官方常量**导出**到
`field/field_prior_nominal.yaml`，派生量（坡道角度、台阶总升高）一律算出来，
不手抄。导出时会做一致性检查并把不吻合的地方以告警暴露。

已知的官方常量不一致（**需要对照官方图纸确认，不许自行补齐**）：

- 台阶总升高 3 × 0.15 = **0.45 m**，既不等于一层高度 0.6 m，
  也不等于层间高差 0.3 m —— 级数或单级高度至少有一个要复核。

场地摆放仍然必须实测。`field/field_geometry.yaml` 在测绘完成前保持 UNKNOWN。
测试里那份"完整配置"用的是假坐标，只用于验证逻辑，**不能复制到实际配置**。

## 填数据的正确顺序（建议）

1. `origin_xy` + `bounds_polygon`：先把地图框定下来（决定所有坐标的含义）；
2. `elevation_zones`：分层是"在哪一层"的唯一依据，必须早于塔位；
3. `tower_sites`：八个塔位坐标（同时喂给八塔世界模型的 `site_id`）；
4. `step_edges` / `ramp_planes`：Nav2 可通行性；
5. `green_polygons` / `pillars` / `topological_edges`：细化避障与拓扑。

每填一段就跑一次 `--strict`，别一次填完再校验。

## 与后续任务的关系

- A03（Point-LIO 适配）、A05（台阶/直线特征提取）、A07（数据关联）
  都读这份配置；在它 `KNOWN` 之前，这些模块只能用合成数据做单元测试；
- B04（八塔世界模型）的 `site_id` 也必须来自这里，**不允许另一份塔位表**。
