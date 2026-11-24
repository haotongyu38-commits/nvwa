# R8 塔分类体系

两层命名，**必须分开**：

| 层 | 类数 | 用在哪 | 谁产生 |
| --- | --- | --- | --- |
| **训练类别** | **3** | CVAT 标注、YOLO-Pose 训练 | 人工标注 |
| **塔结构类别** | **30** | 最终输出、评测、报告 | 程序组合推理 |

**不要在 CVAT 里建 30 个类别。** 30 类是"实例 + 颜色自下而上 + 塔顶朝上面"算出来的，
训练一个 30 类模型只会让每类样本稀释到 1/10，且失去"颜色/顺序"这个可解释结构。

真源：`r8/taxonomy/tower_taxonomy.py`（30 类、对齐判定、状态码全在里面）。
`tower_classes.yaml`、`capture/profiles.yaml`、`annotations/cvat_pose_labels.json`
都是它生成的，**不要手改生成物**。

## 一、训练类别：3 类

| ID | 类名 | 含义 | 边长 |
| --- | --- | --- | --- |
| 0 | `block350_red` | 350 mm 红色方块 | 350 mm |
| 1 | `block350_blue` | 350 mm 蓝色方块 | 350 mm |
| 2 | `top200` | 200 mm 红蓝塔顶 | 200 mm |

```yaml
names: {0: block350_red, 1: block350_blue, 2: top200}
kpt_shape: [8, 3]
```

每个实例独立 bbox + 8 角点。角点编号、`v=0/1/2` 判据、降级规则见
`docs/keypoint_pose_spec.md`。CVAT 标签文件已生成：`annotations/cvat_pose_labels.json`
（3 个 skeleton × 8 点；按 CVAT 2.x label spec 生成，**未在真实例验证**，
导不进去就手动建 3 个 keypoints 标签、按顺序加 8 个点）。

## 二、塔结构类别：30 类

颜色顺序**统一自下而上**。单层/双层**没有** top200；三层 = 2 个 350 + top200。

### 单层（2）

| 类名 | 含义 |
| --- | --- |
| `R` | 一个红块 |
| `B` | 一个蓝块 |

### 双层（4）

`RR` `RB` `BR` `BB`（1 层红/蓝 + 2 层红/蓝）

### 三层（24）= 4 种底部组合 × 6 种塔顶状态

底部组合：`RR` `RB` `BR` `BB`
塔顶状态：`TOP_R`（纯红面朝上）、`TOP_B`（纯蓝面朝上）、
`TOP_MIXED_RED_{POS_X,NEG_X,POS_Y,NEG_Y}`（混色面朝上，红半面朝某方向）

完整 30 类：

```
R  B  RR  RB  BR  BB
RR_TOP_R  RR_TOP_B  RR_TOP_MIXED_RED_POS_X  RR_TOP_MIXED_RED_NEG_X  RR_TOP_MIXED_RED_POS_Y  RR_TOP_MIXED_RED_NEG_Y
RB_TOP_R  RB_TOP_B  RB_TOP_MIXED_RED_POS_X  RB_TOP_MIXED_RED_NEG_X  RB_TOP_MIXED_RED_POS_Y  RB_TOP_MIXED_RED_NEG_Y
BR_TOP_R  BR_TOP_B  BR_TOP_MIXED_RED_POS_X  BR_TOP_MIXED_RED_NEG_X  BR_TOP_MIXED_RED_POS_Y  BR_TOP_MIXED_RED_NEG_Y
BB_TOP_R  BB_TOP_B  BB_TOP_MIXED_RED_POS_X  BB_TOP_MIXED_RED_NEG_X  BB_TOP_MIXED_RED_POS_Y  BB_TOP_MIXED_RED_NEG_Y
```

查询：

```bash
python3 r8/taxonomy/tower_taxonomy.py --list      # 30 类表
python3 r8/taxonomy/tower_taxonomy.py --parse RB_TOP_R
```

### ⚠️ `TOP_MIXED_RED_±X/±Y` 必须有外部参考系

这是整套命名里**唯一一处容易变成假精度**的地方，必须写清楚：

纯色方块绕竖直轴 90° 对称，而 `POS_X` 与 `POS_Y` 恰好差 90°。**单看相机几何，
两者投影无法区分**——塔整体可以自由地在桌面上转到任意方位。所以：

- `tower_frame_source` 必须是 `TABLE_EDGE`（桌面/建塔区固定边缘，采集阶段）、
  `MAP`（雷达 map 坐标系 + 相机外参，比赛阶段）、`JIG`（夹具/限位块）之一；
  `UNKNOWN` 表示参考系不可靠 —— **此时方向类字段一律不输出**。
  R8 **不使用 AprilTag / 任何视觉标记**（旧值 `MARKER`、`ROBOT_START` 会按 `UNKNOWN` 处理）；
- 来源是 `UNKNOWN` 时，程序**禁止**输出 `TOP_MIXED_RED_*`，只输出
  `top_up_face="MIXED"` + `flags=["TOP_FACE_UNKNOWN"]`，`tower_class=null`，
  `tower_state` 降为 `PARTIALLY_VISIBLE`。

这不是保守，是诚实：与其给一个 1/4 概率正确的方向，不如说"混色面朝上，方向未知"。

## 三、对齐状态：不是类别，是带数值的属性

| 粗标签 | 说明 |
| --- | --- |
| `ALIGNED` | 各层都在容差内 |
| `MISALIGNED` | 至少一项超差 |
| `UNKNOWN` | 缺量测 |

细标记（**一座塔可以同时命中多个**）：`SHIFT_X_POS` `SHIFT_X_NEG` `SHIFT_Y_POS`
`SHIFT_Y_NEG` `YAW_POS` `YAW_NEG` `TILTED`

**必须同时存数值**：`dx_mm` `dy_mm` `yaw_deg` `tilt_deg`。
只给一个 `SHIFT_X_POS` 会丢掉一半信息——塔同时偏又歪时，下游要算纠正量就拿不到数。

容差是工程取舍，不是物理常数，默认在 `AlignmentConfig` 里：

```python
shift_tol_mm = 8.0
yaw_tol_deg = 2.0
tilt_tol_deg = 2.0
```

**每个相邻层对独立判。** 3 层塔有 `base_middle` 和 `middle_top` 两对，
这两对的错位可以完全不同——只报一个塔级 `MISALIGNED` 会掩盖"哪一层歪了"。

## 四、其他必须支持的状态

`OK` `EMPTY` `PARTIALLY_VISIBLE` `OCCLUDED` `INVALID_STRUCTURE` `UNKNOWN`

塔顶朝上面不可观测时：`top_up_face="UNKNOWN"` + `flags=["TOP_FACE_UNKNOWN"]`
（混色方向未知、塔顶被遮、俯拍看不到顶面都归这里）。

`INVALID_STRUCTURE` 专指**物理上不成立的组合**（3 个 350 块、两个 top200、
把 top200 放在地上）。注意区分：混色方向未知**不是**非法结构，那是
`PARTIALLY_VISIBLE`——判成非法会让下游以为塔坏了。

## 五、组合输出

```json
{
  "tower_class": "RB_TOP_R",
  "tower_state": "OK",
  "color_order": "RB",
  "top_present": true,
  "top_up_face": "RED",
  "mixed_red_axis": null,
  "tower_frame_source": "TABLE_EDGE",
  "alignment": "MISALIGNED",
  "alignment_flags": ["SHIFT_X_POS"],
  "pairs": {
    "base_middle": {"class": "MISALIGNED", "flags": ["SHIFT_X_POS"],
                    "dx_mm": 25.0, "dy_mm": 0.0, "yaw_deg": 1.0, "tilt_deg": 0.5},
    "middle_top":  {"class": "ALIGNED", "flags": [],
                    "dx_mm": 2.0, "dy_mm": -1.0, "yaw_deg": 0.2, "tilt_deg": 0.1}
  },
  "base_middle_dx_mm": 25.0,
  "base_middle_dy_mm": 0.0,
  "middle_top_dx_mm": 2.0,
  "middle_top_dy_mm": -1.0,
  "flags": []
}
```

`pairs` 里是完整记录，扁平那几个 `base_middle_dx_mm` 是为了兼容简表/Excel 导出，
两者同源、不会打架。

## 六、采集时怎么切换

30 个结构各有一条 profile，**一条命令切换**，不用改脚本、不用记前缀：

```bash
cd r8/capture

./capture.sh --list-profiles                  # 看 30 条 + 2 个负样本批次
./capture.sh --profile RR_TOP_R --count 120    # 直接开拍，命名自动配好
./capture.sh --profile RR_TOP_R --dry-run      # 先看名字对不对，不连相机
```

profile 决定三项：

| 项 | 例（`RR_TOP_MIXED_RED_POS_X`） |
| --- | --- |
| session 目录 | `RR_TOP_MIXED_RED_POS_X_001/` |
| 文件名前缀 | `rr_pos_x_00001.png` |
| label（写进 frames/manifest） | `RR_TOP_MIXED_RED_POS_X` |

命令行显式给的值优先，可以覆盖：

```bash
./capture.sh --profile RR_TOP_R --session RR_TOP_R_002 --prefix rrr_
```

`manifest.json` 里会记下 `tower_profile: {name, expected}`，所以**每个 session
都能自证当时拍的是什么结构**——不用靠目录名猜，也不会因为手滑把两批数据混一起。

负样本批次：`--profile _EMPTY`（空桌面）、`--profile _OCCLUDED`（部分遮挡），
不参与 30 类，但训练时必须有。

## 七、采集配额建议

首版 2,400 张的分配原则：**每个结构至少 60 张、至少 6 个机位/角度**，
且 30 类里**不能只挑好拍的**（俯拍看得到顶面的结构 vs 低机位看不到顶面的结构，
后者才是真实工况）。

| 批次 | 张数 | 说明 |
| --- | --- | --- |
| 30 个结构 × 60 | 1,800 | 每结构 6 个机位 × 10 张 |
| 负样本（空/遮挡/半塔） | 300 | 训练"不存在"和"看不见" |
| 极端机位（低机位/近距离/强反光） | 300 | 专攻 `v=0/1` 与关键点可见性 |

验收必须看**可见点数分布**（`v=1` 占比、3～5 点样本占比）和**每结构召回**，
不能只看整体 mAP——30 类里最差的那类才是产线会撞上的。
