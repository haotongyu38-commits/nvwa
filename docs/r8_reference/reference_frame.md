# 参考系方案：不用 AprilTag（R8 定案）

> **结论**：R8 用 **Azure Kinect RGB-D +激光雷达**，**不使用 AprilTag / 任何视觉标记**，
> 也不为采集临时加标记。塔参考系靠三类外部信息之一确定，定不出来就输出 `UNKNOWN`。

## 1. 为什么不能用"方块自己"定方向

350 方块是**正方形**，绕竖直轴有 90° 对称性。只看一个纯色方块：

- 能算出它相对相机的朝向，但**分不出 0° / 90° / 180° / 270°**；
- 混色塔顶（半红半蓝）能看出红半面在哪侧，但"哪侧是 +X"仍需要外部参考。

所以 30 类里的 8 个 `TOP_MIXED_*` 类，**不是几何测不出来，而是参考系没定义就无从命名**。
这正是必须写死参考系来源的原因，而不是加个标记。

## 2. 能判断 vs 不能判断

| 信息 | 无标记能否判断 | 依据 |
| --- | --- | --- |
| 红块 / 蓝块 / 塔顶 | ✅ | YOLO-Pose 3 类 |
| 上下颜色顺序 | ✅ | 实例类别 + 深度 |
| 整齐 / 错位 | ✅ | RGB-D 几何（dx / dy / yaw / tilt） |
| 相对 90° 对称的旋转误差 | ✅ | 角点拟合的 `yaw mod 90°` |
| 塔顶纯红 / 纯蓝朝上 | ✅ | 可见面颜色 |
| 混色面红半在哪一侧 | ✅ | 红蓝分界检测 |
| 混色方向 `±X / ±Y` | ❌ **需要参考系** | 见第 3 节 |
| 物体在场地中的绝对坐标 | ❌ 相机单独做不到 | 雷达 map 位姿 + 相机外参 |

## 3. 三种参考系来源

| `tower_frame_source` | 什么时候用 | 怎么建立 | 可复现性 |
| --- | --- | --- | --- |
| `TABLE_EDGE` | **采集阶段（默认）** | 桌面 / 建塔区的固定边缘当 +X，垂直边当 +Y；每次摆塔前把塔的一边贴齐同一条边 | 人可复现，够训练用 |
| `MAP` | **比赛阶段** | 激光雷达定位给出机器人在 `map` 下的位姿，叠加相机外参 | 全场一致，最可信 |
| `JIG` | 可选 | 建塔夹具 / 限位块本身定义了塔的朝向 | 机械保证 |
| `UNKNOWN` | 定不出来时 | —— | 不输出方向 |

约定：**+X = 塔的"正面"方向，逆时针为正**。`MANIFEST` 里的 `yaw_deg` 就是相机光轴相对 +X 的偏航角。

### 采集阶段（TABLE_EDGE）怎么做

1. 在桌面上用胶带贴一条直边当 +X（或直接用桌沿），在边上画一个 X 方向的箭头；
2. 每个场景摆塔时，把塔的一边**贴齐这条边**（这就是"四边对齐基准十字"）；
3. 拍的时候记下机位：

```bash
./capture.sh --scenario S09 --ref-frame table_edge \
             --camera-height 0.55 --standoff 1.2
```

`--view left30` 时偏航角会自动记成 `+30°`（`--ref-yaw-deg` 可覆盖）。

### 比赛阶段（MAP）怎么做

```bash
./capture.sh --scenario S09 --ref-frame map --map-pose "2.35,1.02,90"
```

物体在 `map` 下的位置（相机光学系 z 向前、x 向右、y 向下）：

```
p_map = T_map_base · T_base_camera · p_camera
yaw_map = yaw_base + yaw_camera + Δyaw(物体)
```

`--map-pose` 只是**记录**，真正的坐标变换在下游用外参算；本仓库不硬编码外参。

## 4. 不可靠时必须认输

`tower_taxonomy.build_observation()` 里已经写死这条规则：

```python
obs = build_observation(("R", "B"), top_face=TOP_MIXED,
                        mixed_red_axis="+X", tower_frame_source="UNKNOWN")
obs["tower_class"]        # None —— 不给名字，而不是猜一个
obs["tower_state"]        # PARTIALLY_VISIBLE
obs["flags"]              # ['TOP_FACE_UNKNOWN']
obs["direction_reliable"] # False
```

- 只有 `TABLE_EDGE` / `MAP` / `JIG` 且拿到了红蓝分界，才会输出 `RB_TOP_MIXED_RED_POS_X` 这种具体类名；
- 旧字段 `MARKER` / `ROBOT_START` 一律按 `UNKNOWN` 处理（R8 没有标记可用）；
- 2 层无塔顶、纯色塔顶这些结构**完全不受参考系影响**，该输出什么还是什么。

## 5. 采集记录里存了什么

`manifest.json` 新增 `camera_reference`：

```json
"camera_reference": {
  "ref_frame": "TABLE_EDGE",
  "yaw_deg": 30.0,
  "yaw_key": "left30",
  "pitch_key": "mid",
  "height_m": 0.55,
  "standoff_m": 1.2,
  "map_pose": null,
  "granularity": "session",
  "note": "手持走位无逐帧位姿；ref_frame=MAP 时以雷达 map 位姿为准"
}
```

**注意 `granularity: session`**：手持走位时逐帧位姿拿不到，这是会话级记录。
要逐帧真值，得靠雷达 + 外参在比赛阶段采，或者上转台/机械臂。

## 6. 雷达能做什么、不能做什么

| 能做 | 不能做 |
| --- | --- |
| 给出机器人在 `map` 下的位姿（参考系来源） | 分辨纯色方块的 90° 朝向 |
| 给出塔在场地中的绝对位置 | 给塔顶混色面定向（点云分辨率不够） |
| 多视角拼接时保持坐标一致 | 替代 RGB-D 做角点 |
