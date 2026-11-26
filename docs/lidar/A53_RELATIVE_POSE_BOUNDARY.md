# A53-04：T_BR_TR 的边界 —— 相对位姿不是定位证据

## 一句话

B 线给出的 `T_BR_TR`（BR 基座到 TR 基座）是**交接诊断**，
它可以告诉任务层"TR 在我前方 1.2 m、偏左 3 cm"，
但它**不能**让定位健康状态变成"可信"，也不能进 `map->odom`。

## 为什么这条必须写死

TR 是**会动的**。车载 AprilTag 测的是"一个移动目标相对我的位姿"，
和"我在场地里的绝对位置"是两件不同的事。混用会这样坏掉：

1. 系统认为"有全局位姿"，因为有一个看着很精确的相对位姿；
2. 一旦 TR 移动，`map->odom` 跟着漂，而系统认为这就是配准结果；
3. `mission` / `tower_clearance` / `usart` 全部按"定位可信"放行。

最要命的是它**看起来更准**。近距离 Tag 的相对位姿 P95 可能只有 20 mm，
比 GICP 好得多。越准，越容易被顺手接进定位链，也越难被发现。

## 规则

| 允许 | 不允许 |
|---|---|
| 告诉任务层 TR 在哪个方向、多远 | 发布成 `map->odom` |
| 作为交接候选的几何输入 | 让 `LocalizationHealth.state` 变成 2（GLOBAL_TRACKING） |
| 标定/诊断/可视化 | 让 `global_pose_valid` 变 true |
| 在 Tag 不可见时标 UNKNOWN | 用历史相对位姿继续"维持"定位 |

## 唯一例外

只有同时满足下面全部条件，Tag 才能作为**固定地标**参与定位评估：

1. 规则明确许可（当前规则只允许 BR 自主**观察**，没有授权把 Tag 当定位锚点）；
2. 该 Tag 是**物理固定在场地上的**，不是装车上随车移动的；
3. 它在 `map` 坐标系里的位置是**独立测量**得到的（卷尺/全站仪），不是从它自己算出来的；
4. 同一观测不能被重复计权（不能既当相对位姿又当地标约束）。

**当前这四条一条都不成立**：规则未授权、场上没有固定 Tag、
没有独立测量坐标。所以 Tag 现在只能做交接诊断。

即使将来四条都满足，它进的是"地标融合评估"，
仍然不能替代 GICP 的配准证据——证据门槛是 `RegistrationEvidence`，
不是"有没有一个看着挺准的位姿"。

## 代码里怎么守

`tests/localization/test_relative_pose_boundary.py`：

- 定位包（`nvwa_localization_watchdog` / `nvwa_localization_health`）
  的源码里不得出现 `RelativeTargetPose`、`/br/vision/`、`apriltag`、
  `MustikaPose`、`CuboidPose` 等相对观测符号；
- 定位包不得发布任何 TF（`TransformBroadcaster` / `sendTransform`）；
- 监视器只允许订阅 `nav_msgs::msg::Odometry` 与
  `nvwa_interfaces::msg::RegistrationEvidence` 两种类型；
- 聚合器只允许发布 `LocalizationHealth` 与 `DiagnosticArray`。

这些是静态检查，会在 `scripts/check.sh` 与 CI 里跑。
有人想加第三路输入，会先被这几条挡住，而不是等到实车上才发现。

## 和 A53-01 的关系

A53-01 说"没有真实配准证据就不能报可信"。
A53-04 说的是另一半：**有了一个看起来很准的位姿，也不能算证据**。
两条合起来才是完整的边界——可信的判据是"配准过程可证明成功"，
而不是"我们手上有一个数字"。
