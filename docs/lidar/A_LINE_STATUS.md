# A 线（定位导航）任务状态

对照 V5.1 任务书 A01–A12。**判据只有一条：本机跑出来的证据。**
没有实机验证的一律标"未验证"，不许写成"已完成"。

## 状态总览

| 编号 | 任务 | 状态 | 证据 / 阻塞 |
|---|---|---|---|
| A01 | 场地先验配置与校验 | 🟡 **标称几何已导出，摆放仍 UNKNOWN** | 校验器 14 用例；`gen_field_prior.py` 从官方 72 常量导出标称参数（坡道 9.7276°、台阶总升高 0.45 m），6 用例；发现官方台阶尺寸与平台高度不吻合，已告警待复核 |
| A02 | MID360 + Point-LIO 接入 | **完成（合成数据）** | `scripts/g1_odometry_check.sh` T1–T5 通过：`/aft_mapped_to_init` 10.005 Hz、`/lidar_odometry` 10.000 Hz、`/odometry` 10.009 Hz、静止漂移 3.2–4.5 mm/25–60 s。**实机未验证** |
| A02b | 开机归零（odometry zero） | **完成（端到端）** | 11 用例 + ROS 节点；实测 `t0=(2,1,yaw0.3)` 归零后 `odometry_zero` 输出 `frame_id=zero`、位置全 0、姿态为单位四元数 |
| A03 | 两种定位运行模式 | **完成（端到端）** | 12 用例 + ROS 节点；实测 `odom_only` → `health.state=1` 且 `velocity_cmd` 全 0；`prior_gicp` 无全局位姿 → `state=3 (DEGRADED)`、`global_pose_valid=false`、速度全 0（**未降级**） |
| A03 | 三维 TF 统一 | **部分** | URDF 生成 + `robot_state_publisher` 通路打通；`base_footprint→front_mid360` 实测 `[0.050, 0.094, 0.512]`；`gimbal_yaw_fake` 自变换已修。**多相机外参未标定** |
| A04 | 手工先验 PCD | ❌ **未做** | 生成工具不存在。**标称几何已可用**（不再被尺寸阻塞），但仍需场地摆放与先验图对齐 |
| A05 | 天花板/无效点云过滤 | **完成（端到端）** | 库 22 用例 + ROS 2 节点；真实 ROS 图实测：输入 3 点 → 输出 1 点，`removed_self=1`、`removed_height=1`、`ceiling_filter_active=1` |
| A06 | small_gicp 全局重定位 | **已在真实节点归因并调参达标** | 真实节点四段计时：P95 基线 317.1 ms → 调参后 **227.3 ms**（< 250 ms 预算，诊断从 WARN 转 OK）。主要收益在协方差估计（120.3→59.6）与 KdTree（23.6→11.4） |
| A07 | 定位健康状态 | **完成（端到端）** | `LocalizationHealthMonitor` 五态 + 滞回 + 单帧跳变拒绝，13 用例；节点已接入并实测：3 帧好帧进 TRACKING，5 m 跳变被拒（`POSITION_JUMP_REJECTED`）且基准未被污染，随后仍 `state=2 GLOBAL_TRACKING` |
| A08 | Nav2 + 四舵轮适配 | **链路通（有绕障证据）** | 补了 `br_nav2.launch.py` 启动层——之前我们的参数文件根本没有可用启动方式。真实图上：规划器给出 204 点、11.93 m 且绕开 x=5 处墙体的路径；控制器 vx≤1.07、**vy≤2.26 m/s**、wz≡0，与 `enable_rotation: false` 一致。**无实车，不能证明导航质量** |
| A09 | 地形/台阶/坡道 | **未开始** | 上游 `terrain_analysis` 已入库可编译；NVWA 侧阈值（最大越阶高度、坡度）需机械组给数据 |
| A10 | 多层平台拓扑规划 | **未开始** | 阻塞于 C02 |
| A11 | 可选场地特征融合 | **完成（算法）** | `field_localization.hpp`（Gauss-Newton + Huber + 部分可观测性）在上游 main，测试通过；**按 V5.1 降为可选增强，不再阻塞导航** |
| A12 | 定位导航回归测试 | **部分** | `scripts/test_all.sh`：colcon **1150** 用例（58 包）+ pytest **99** 用例，0 失败 0 error；**rosbag 回放未做**（无实车数据），故 A12 精度仍 UNKNOWN |
| A53-01 | GICP 配准证据消费 | **消费侧完成／生产侧缺件** | 消息 `RegistrationEvidence` 已落地；证据门 13 条拒绝判据 + 21 用例；核心 29 用例。上游不发布 → 实测 `REGISTRATION_EVIDENCE_MISSING` |
| A53-02 | 三量分离（周期／年龄／耗时） | **完成（外部侧）** | 新增 `/br/localization/gicp_timing`；计算耗时无证据时显式 `UNKNOWN`，不拿 TF 周期冒充 |
| A53-03 | 场地先验来源管理 | **校验器完成，数据缺件** | `scripts/check_prior_map.py` + 登记表 + 10 用例；仓内**零份**已登记赛场图，示例图任何用途都拒绝 |
| A53-04 | 相对位姿边界 | **完成** | `T_BR_TR` 只能当交接诊断；定位包禁止订阅视觉话题、禁止发 TF（5 条静态守卫） |
| A53-05 | 真机验收框架 | **框架完成，场景 NOT_RUN** | 12 场景矩阵 + ATE/RPE/偏航评测（16 用例）；实际状态：已评测 0、可执行 2、不具备条件 10，结论 `INCOMPLETE` |

## A00：分支已推送

- 分支：`origin/pr/migrate-r7-r8`
- PR 入口：https://github.com/haotongyu38-commits/nvwa/pull/new/pr/migrate-r7-r8
- 本地领先 main 6 个提交（含两次 origin/main 合并 + A01/A05 成果）

## 本轮新增（A05）

包：`nvwa_br/nvwa_br_localization/relocalization_cloud_filter/`

纯函数库 + ROS 2 节点 + 22 个 gtest 用例。节点 `relocalization_cloud_filter_node`：
订阅 `/cloud_registered`，按 TF 取平台高度与自车位置，发布 `/br/localization/cloud_filtered`
与 `/br/localization/filter_diagnostics`（含 P50/P95/P99 与逐项删除计数）。

**端到端实测**（真实 ROS 图 + 静态 TF `odom→base_link z=0.3`）：

| 项 | 值 |
|---|---|
| 输入点 | 3（自车 / 天花板 / 场地结构） |
| 输出点 | 1（只剩场地结构） |
| `removed_self` | 1 |
| `removed_height` | 1 |
| `ceiling_filter_active` | 1 |

设计上的三个硬约束：

1. **高度过滤相对当前平台**，不是绝对高度。机器人站上 0.5 m 平台时，
   绝对高度阈值会把整个上层结构当天花板切掉，定位会安静退化
   （GICP 照样收敛、残差还低，但位姿是错的）。
   → 用例 `KeepsUpperLevelStructureWhenStandingOnUpperPlatform` 守这一条。
2. **平台高度不可信时不做高度过滤**（`platformZUsable` 返回 false）。
   宁可用带天花板的点云，也不能用错的平台高度删掉有效结构。
   → 用例 `InvalidPlatformHeightDisablesHeightFiltering`。
3. **统计必须自洽**：`input = output + Σremoved`，否则诊断会骗人。
   → 用例 `StatsAccountForEveryInputPoint`。

还有一条反向用例 `AbsoluteCeilingWouldLoseUpperPlatform`，故意演示"平台高度用错"的后果，
把它当作文档而不是期望行为。

**接节点时发现并修掉的真缺陷**：原库假设"点云原点即雷达"，而数据链要求先转到重力系——
那时自车不在原点了。若不修，`self_radius` 会删掉场地、留下机器人自己。
现在 `FilterParams::self_center` 由节点用 TF 平移填入，并有 `SelfCenterFollowsRobotInGravityFrame` 用例守着。

## 明确没做的事（避免被误读）

- 没有任何实机验证。G1–G3 全部是合成数据/静态场地。
- 定位精度 **UNKNOWN**。合成房间与真实赛场的差异未量化。
- `field/field_geometry.yaml` 仍是空壳，状态 UNKNOWN。**这是 A04/A10 与 B 线世界模型共同的 P0 阻塞**，
  且尺寸只能来自官方图纸或实测，不能由我编造。
- 未接 `LocalizationHealth` 发布，导航失败时还没有"拒绝开新任务"的闸门。

## A06：真实节点内归因 + 调参达标

> 前提修正：所用 `data/prior_maps/pcd/reality/full_map.pcd` 是 **pb2025 上游示例数据**
> （与 `ros_ws123/src/pb2025_sentry_nav/.../pcd/reality/full_map.pcd` md5 一致），
> 是某实验室环境扫描，**不是比赛场地**。所以结论限定为"真实规模的室内点云"，
> 不能说成"在场地先验上达标"。

第一次答"663.9 ms 是什么"时我给的是错的（说成 9 次迭代 × 74 ms）。查了源码才发现
上游 `t_start` 在体素降采样**之前**（`small_gicp_relocalization.cpp:433`），
所以那个数字是「降采样 + 协方差 + KdTree + align」整条流水线。

### 隔离基准（合成源点云，只作下界）

`nvwa_gicp_benchmark` 用 1623712 点先验图分四段计时，400k 源点合计仅 **18.2 ms**。
而当初日志是 source=2653 / target=3370 —— 比最小档还小，同机却慢 500 倍。
**点云规模解释不了这个差距**，说明隔离基准测不出真实场景（源点云取自先验图本身，
对应点天然完美）。所以必须回真实节点测。

### 真实节点内四段计时（决定性数据）

给 `small_gicp_relocalization` 加了分段计时并发布 `/br/localization/gicp_timing`
（P50/P95/P99 + 预算判定）。两次实测（真实 ROS 图 + 真实先验 PCD）：

| 阶段（P95） | 基线（leaf 0.25 / 累积上限 400k） | 调参后（leaf 0.40 / 100k） | 变化 |
|---|---|---|---|
| 体素降采样 | 38.3 ms | 40.8 ms | +6% |
| **协方差估计** | **120.3 ms** | **59.6 ms** | **−50%** |
| KdTree 构建 | 23.6 ms | 11.4 ms | −52% |
| **GICP align** | **134.9 ms** | **115.5 ms** | −14% |
| 预处理小计 | 182.2 ms | 111.8 ms | −39% |
| **合计 P95** | **317.1 ms** | **227.3 ms** | **−28%** |

诊断消息也如实翻转：`P95 超出 2 Hz 预算（250 ms）` → `P95 在预算内`。

### 结论

1. **预处理占 57%（182.2 / 317.1）**，不是优化器。上轮的"压迭代次数"方向是错的；
2. 真正的杠杆是**源点云规模**：`registered_leaf_size` 0.25→0.40 与
   `max_accumulated_points` 400k→100k 就拿下 28%；
3. 协方差估计是单段最大头（P50 96 ms），它随点数近似线性，所以继续调体素收益明确。

### 必须说清的局限

**这 28% 是"用减少点数换来的"，精度代价没有测。** 本次数据里源点云与先验图同源，
对应点天然完美，看不出体素变粗对位姿精度的影响。真机必须复测：
体素 0.40 在缺少几何特征的区域可能让配准退化。

另外 `num_neighbors`、退化检测、配准超时、最新帧调度仍未做。

## A02 / A03：开机归零与两种模式（核心逻辑完成）

包：`nvwa_br/nvwa_br_localization/point_lio_adapter/`（纯 C++ + Eigen，**不依赖 rclcpp**，
离线回放 rosbag 时用的是同一份代码，不会出现"回放能过、上车不行"）。

### 为什么不"等 20 帧就归零"

开机时机器人可能还在被人推、在自转，或者 Point-LIO 正在收敛（前几秒位姿会跳）。
拿这种时刻的位姿当 $t_0$，等于把误差烧进整个比赛过程，而且事后无法区分"漂移"和"一开始就错了"。
所以必须先确认**静止**（线速度与角速度同时低于阈值），且位姿连续、时间戳连续。

实现的是 $T_{\mathrm{zero,base}}(t) = T_{\mathrm{odom,base}}(t_0)^{-1} \cdot T_{\mathrm{odom,base}}(t)$，
但加了四道闸门：未冻结 → UNKNOWN（不拿单位矩阵顶）、断流清零、时间倒流作废本帧、过期位姿拒用。

### 两种模式的规则表（已用用例钉死）

| 条件 | `pose_valid` | `velocity_cmd_valid` |
|---|---|---|
| `odom_only` | `odom_valid` | **永远 false** |
| `prior_gicp` + 全局失效 | false | false |
| `prior_gicp` + 全局有效 + 导航未激活 | true | false |
| `prior_gicp` + 全局有效 + 导航激活 + 新鲜 | true | true |
| 任意 + `fault` | false | false |

最关键一条：**`prior_gicp` 失效时禁止自动降级成 `odom_only` 的运动控制。**
降级会让下位机以为坐标系没变，而 map 已经不可信 —— 车会朝错误方向走。
正确行为是速度置无效、由上位机安全取消导航，并且**把上一帧速度清零**（不是保留）。

### 节点实测量化（真实 ROS 图）

| 场景 | 观测 |
|---|---|
| `odom_only` + `t0=(2,1,yaw0.3)` 静止 10 帧 | `odometry_zero`: `frame_id=zero`, position `(0,0,0)`, orientation 单位四元数 |
| `odom_only` 健康状态 | `state=1 (ODOM_ONLY)`, `odom_valid=true`, `velocity_cmd` 全 0 |
| `prior_gicp` 无全局位姿 | `state=3 (DEGRADED)`, `global_pose_valid=false`, `reason=GLOBAL_POSE_UNAVAILABLE`, `velocity_cmd` 全 0 |

最后一行是要点：重定位拿不到全局位姿时，节点**没有**退回纯里程计运动控制，
而是把速度全部置 0 并报 DEGRADED。

## A07：健康状态机与漂移拒绝

补在 `point_lio_adapter/localization_health.hpp`，13 个用例。

### 为什么"GICP 收敛"不等于"位姿对"

场地有大片对称结构（平台边缘、柱子阵列），**错误配准同样能收敛、残差同样很低**。
表现是"定位慢慢漂"或"某一帧突然跳到对面平台"。这类数据发给下位机，车就朝错误方向走。

所以判定必须放在配准之外，用**时序一致性**兜底：与上一次**可信**位姿比，
超阈值就丢弃这一帧。

关键细节：**被拒的帧绝不能更新可信基准**，否则错误位姿会把基准带偏，
后面每一帧都跟着错。用例 `RejectedJumpDoesNotPolluteBaseline` 专门守这一条。

### 状态机带滞回，不抖

| 条件 | 状态 |
|---|---|
| 还没收到里程计 | `UNINITIALIZED` |
| 里程计无效 | `LOST` |
| 有里程计、无全局位姿 | `ODOM_ONLY` |
| 连续 `bad ≥ 2` | `DEGRADED` |
| 连续 `bad ≥ 10` | `LOST` |
| 连续 `good ≥ 3` 且有可信位姿 | `GLOBAL_TRACKING` |

故障（急停/串口异常）必须显式 `clearFault`，且清除后**只回到 DEGRADED**，
要重新累积好帧才回 TRACKING——不允许"故障一清就算好了"。

### 节点实测（真实 ROS 图）

```
WARN 全局位姿被拒（POSITION_JUMP_REJECTED，跳变 5.00 m / 0.0°），保留上一次可信位姿
```
跳变后健康状态仍是 `state: 2`（GLOBAL_TRACKING）、`global_pose_valid: true`，
随后回到正确位置的帧被正常接受——证明基准没被污染。

## 外围监视器：不碰上游也能把链路盯住

上游 `small_gicp_relocalization` **只发布 map->odom 的 TF，不发布任何话题**，
信息矩阵 `H` 从外部拿不到。按项目规则不改写上游，所以做 `nvwa_localization_watchdog`
（自有包），从外部盯住三个可观测信号：

| 信号 | 故障含义 | 判定 |
|---|---|---|
| map->odom 停更 | 重定位链路死了 | `LOST` / `MAP_ODOM_STALE` |
| 单帧修正量突跳 | 错误配准 | `DEGRADED` / `CORRECTION_JUMP` |
| 静止时修正量持续累积 | **定位在慢慢漂**（最容易被忽略） | `DEGRADED` / `STATIC_DRIFT` |

### 一个真实踩到的坑

`lookupTransform(target, source, TimePointZero)` 取的是**缓冲区里最新的一帧**，
上游停发之后它照样返回同一个旧变换，**不会自己过期**。所以"能查到 TF"不等于
"TF 还新鲜"，必须比较变换自带的时间戳（`tf.header.stamp`）：没有更新才只刷新陈旧计时。

第一版就是按"查得到就算新鲜"写的，真实图里停发 TF 之后仍报 `OK`——只有跑起来才暴露。

### 真实 ROS 图三态实测

| 场景 | 期望 | 实测 |
|---|---|---|
| 恒定 map->odom + 里程计静止 | `state=2 OK` | ✅ |
| 车静止但 map->odom 每帧涨 2 cm | `state=3 STATIC_DRIFT` | ✅ |
| map->odom 停发 3 s（超时 1.5 s） | `state=4 MAP_ODOM_STALE`，诊断 level=ERROR | ✅ |

顺带说明：用 `static_transform_publisher` 测不出新鲜度——它发的是 `/tf_static`，
时间戳不变，会被正确判成"全局定位没在更新"。

## A08：Nav2 四舵轮全向（真实图验证 + 启动层）

### 之前缺的不是配置，是**启动方式**

我们的 `nav2_params_br.yaml` 里观测源写的是：

```yaml
topic: <robot_namespace>/terrain_map_ext
sensor_frame: front_mid360
```

`<robot_namespace>` 是上游约定的占位符，由 `pb2025_nav_bringup/bringup_launch.py`
里的 `ReplaceString` 替换。直接 `ros2 run nav2_planner planner_server --params-file`
会把它原样带进 costmap，configure 阶段硬报错：

```
Invalid topic name: topic name must not contain characters other than
alphanumerics, '_', '~', '{', or '}': '<robot_namespace>/terrain_map_ext'
```

RFC 允许 `~` `{}`、不允许 `<` `>`——所以这不是"看着别扭"，是硬错误。
**结论：我们的参数文件只能经上游 launch 启动。** 补了 `br_nav2.launch.py`
（薄包装，复用上游 `bringup_launch.py`，不复制节点、不改上游）。

### 真实 ROS 图验证

用一张 40×40 m 的地图，x=5 处放一段 y∈[2,6] 的墙，从 (0,0) 规划到 (8,8)：

| 检查项 | 结果 |
|---|---|
| 规划路径 | 204 点、11.93 m（直线 11.31 m，多出的 0.62 m 是绕墙） |
| 路径在 x≈5 处 | y=6.94（墙占 2..6）→ 确实绕开，不是穿墙 |
| 控制器输出 | 82 条 `/cmd_vel`，vx ≤ 1.07 m/s，**vy ≤ 2.26 m/s** |
| 横移判定 | 81/82 条样本 vy 非零 → 确实是全向底盘 |
| wz | 恒为 0，与 `enable_rotation: false` 一致 |

代价地图三个插件（`static_layer` / `IntensityVoxelLayer` / `inflation_layer`）
全部初始化成功，TF 自检通过（无自变换错误）。

### 两个上游的坑（不改，只记录）

1. **上游不安装 PCD**：`pcd/reality/full_map.pcd` 只存在于源码树，installed share 下
   是空目录。启动层默认值不能指向它，否则必然 `Couldn't read PCD file`。
   现在默认留空（`NVWA_ROOT` 存在时用本仓库 `data/prior_maps`）。
2. **插件日志自身不一致**：`pb_omni_pid_pursuit_controller` 创建时打印
   `pb_omni_pid_pursuit_controller::OmniPidPursuitController`，激活时打印
   `regulated_pure_pursuit_controller::OmniPidPursuitController`。纯日志字符串，
   功能正常，属上游代码。

### 回归测试

`tests/localization/test_nav2_config.py`（6 用例）守四件事：
`robot_base_frame` 必须是 `base_footprint_fake`（否则自变换）、控制器必须是全向插件
（换回差速不会报错，只会悄悄失去横移）、局部 `odom` / 全局 `map` 不能写反、
占位符必须经 launch 替换。

## 安全回归：底盘速度出口（A08 收尾）

阶段性验收通过后补的安全回归，**不重构 Nav2、不改上游算法、不动 STM32 协议**。

### 1. 自转速度默认归零

`fake_vel_transform::transformVelocity()` 对**每一条**角速度做加法：

```cpp
aft_tf_vel.angular.z = twist->angular.z + spin_speed_;
```

配置里 `init_spin_speed: 3.14` 意味着导航一给速度，底盘就额外自转 180°/s。
上游自己的 simulation 配置早就改成 0.0 并注明"车原地打转不走"。

**已改 0.0**，实测最终底盘角速度额外量 `+0.000000 rad/s`。

顺带修了**静默无效参数**：`use_relative_base_footprint` 在源码里不存在
（真名 `use_relative_gimbal_yaw`），一直被忽略。BR 无独立云台，已显式设 `false`，
不再每帧做 `base_footprint<-base_footprint` 自变换查询。

### 2 & 3. 零速闩锁与失效保护

上游 `fake_vel_transform` **有状态**：缓存最后一条非零速度、在 `odom+local_plan`
同步回调里反复重发，零速时只发一帧零、**不清缓存**。所以"车已停、导航已取消，
底盘却又走一下"是真实失效模式。

按规则不改上游源码，从外部加 `nvwa_chassis_velocity_gate`：
**放行权来自导航命令本身，数值来自变换结果**。

| 场景 | 期望 | 实测 |
|---|---|---|
| 非零命令 | 放行 | `vx=+0.600` ✅ |
| **上游重放历史非零速度** | **零** | 30 条样本全 `+0.000` ✅ |
| 导航取消 / 恢复 | 零 / 放行 | `NAV_CANCELED` → `PASS` ✅ |
| 定位 LOST / 无先验图 / 仅里程计 / 退化 | 零 | 四种原因分别拦截 ✅ |
| 导航命令超时 | 零 | `NAV_COMMAND_TIMEOUT` ✅ |
| 急停 / 解除 | 零 / 放行 | `ESTOP` → `PASS` ✅ |

**第一版写错过一次**：取消闩锁原本"来了新的非零命令就解除"。真实图上一测就露——
取消之后 Nav2 的在途命令还会到几帧，一看见非零就解锁，等于取消没生效。
现在改成**电平语义**：只有任务层显式发 `false` 才恢复。

另有**幅值守恒检查**：绕 z 旋转不改 `hypot(vx,vy)` 的模，`wz` 只差期望自转。
不满足说明拿到的不是当前命令的变换结果（历史重放），拒绝放行；自转参数配错也会
在这里被拦下——宁可停，也不能让底盘默默转起来。

### 4. 三个速度接口（已交接 C 线）

见 `docs/lidar/VELOCITY_INTERFACES.md`。核心结论：**三条通路有两条是断的**。

- `/br/controller/cmd_vel_requested` 原来**没有生产者**（`serial_node` 在空等）→
  本次由闸门补上；
- `/nvwa/br/cmd_vel` **没有消费者**（视觉对位请求到不了底盘）→ 待 C 线定。

### 5. 无先验 PCD 不得当成重定位成功

没有先验点云时，small_gicp 仍按固定频率发布 `map->odom`（值恒为 `init_pose`）。
TF 在更新、时间戳在走，看起来"活着"，实际一次配准都没发生。

`WatchdogCore` 增加两条硬约束（`prior_map_available` / `identity_correction_frames`）：

- `prior_map_available=false` → `state=0 UNINITIALIZED`，reason `PRIOR_MAP_MISSING`；
- `map->odom` 连续 40 帧恰好为单位阵 → `state=1 ODOM_ONLY`，reason `NO_GLOBAL_CORRECTION`。

两者都**永不放行 TRACKING**。闸门侧同步拦截：非 `GLOBAL_TRACKING` 一律零速。

## 缺陷审计修复（第二轮）

对照任务书与源码审计，A 线逐条处理。**不重构 Nav2、不改上游 vendored 源码、
不动 STM32 协议。**

### A-08：Livox SDK 让完整 CI 编译失败（P0，已修）

`.gitignore` 有全局 `*.so` 规则，而 `livox_ros_driver2` 的 CMakeLists 硬编码去
链接**仓库内**的 `Livox-SDK2/lib/<arch>/liblivox_lidar_sdk_shared.so`。结果：
本机碰巧有这份 .so 时能编过，**干净检出必然链接失败**。

按规则不改上游 CMakeLists，改成 `scripts/setup_livox_sdk.sh`：缺则从上游源码
（固定 `v1.3.1`）构建后放回它期望的路径，CI 里作为独立步骤调用。
已实测"移走 .so -> 脚本构建 -> 产物就位"整条路径。

### A-01：定位健康状态过期仍放行（P0，已修）

闸门记录了 `localization_stamp_s_`，但 `resolve()` 从来看它有多老。定位节点崩溃后
最后一条 `GLOBAL_TRACKING` 会一直留着，车在"以为自己知道在哪"的状态下继续跑。

补：健康状态超时（`LOCALIZATION_STALE`）、从未收到（`LOCALIZATION_UNKNOWN`）、
时间戳超前（`LOCALIZATION_TIMESTAMP_INVALID`）。第三条尤其关键——超前时间戳让
`now - stamp` 变负，"超时"判定永远不成立，等于把 dead-man 开关短路。

### A-02：历史指令无法完全识别（P0，已修）

幅值守恒抓不到 `v1=(1,0)` / `v2=(0,1)` 这种"同模长、不同方向"的重放。
补**旋转偏移连续性**：`offset = atan2(v_tf) - atan2(v_nav)` = 底盘世界朝向，
物理连续，一帧跳 > 0.8 rad 只可能是另一条命令的变换结果。

配套：控制权切换清历史、故障后重授权（`AWAITING_REAUTH`）、拒绝 NaN/Inf
与未来时间戳。

### A-03：定位健康没有统一出口（P0，已修）

Watchdog 的全局漂移判定发到 `/br/localization/wd_health`，而 12 个消费者订的是
`/br/localization/health`——**Watchdog 白算**。

新增 `nvwa_localization_health` 聚合器独占发布权威话题，Point-LIO 改发
`health_odom`。12 个消费者一行不用改。融合取更坏者、缺失即未知、
不确定性传播 NaN、越界状态归一化为 LOST。

### A-04：不确定性被错误填零（P0，已修）

`watchdog_node.cpp` 与 `point_lio_adapter/localization_node.cpp` 两处都写
`position_std_m = 0.0f`，注释还写"填 0 表示未知"。但下游判定是
`isfinite(std) && 0 <= std <= 0.05`——**0 = "完美精度"**，而实际从未测量。
两处改成 `quiet_NaN()`，并加静态回归（谁改回 0.0 就红）。

### A-05：GICP 成功判据不可靠（P0，部分修）

"map->odom 是否恰好为单位阵"是**代理指标**，无法区分"配准成功且恰在初始位姿"
与"从未配准"。真配准的 inlier 数 / 退化程度**只在配准器内部**，外围拿不到。

已做：
- identity 判据用**精确零**（1e-9 m / 1e-12 rad），并加测试证明 1e-6 m 的真实
  修正不会被误判；
- **连续错误配准**升级为 LOST（单次突跳只是 DEGRADED，可能只是重定位收敛；
  连续突跳说明配准一直在锁错）；
- 输出更新周期统计（均值/抖动）作诊断量。

**代码侧已按裁决修改**（A-05.1）：`identity_frames` 不再决定 `ODOM_ONLY`，
降为纯诊断量；没有配准证据时健康状态天花板是 `DEGRADED` + `REGISTRATION_EVIDENCE_MISSING`，
`GLOBAL_TRACKING` **不可达**（默认参数下）。

**仍缺（需要上游暴露，不是 A 线能自己补的）**：真实配准状态、inlier 数、
H 矩阵退化程度。这三项要由 C 线推动上游 `small_gicp_relocalization` 发布，
或在外部重写配准——后者违反"上游当教科书"的规则。

契约已经写好：`docs/lidar/registration_evidence_contract.md`。
里面定死了需要上游发布的字段（`converged` / `inliers` / `inlier_ratio` /
`pose_covariance` / `fitness_score` / `prior_map_id`）、本侧的验收阈值、
以及**为什么每个字段都不能省**（例如没有 `prior_map_id` 就无法发现"用错先验图"，
那会得到自洽但完全错误的位姿）。

> 如果 C 线决定不改上游，结论就是：
> **"配准是否成功"在系统层面不可判定，健康状态最多只能到"没有发现异常"，
> 绝不能声明 GLOBAL_TRACKING 意味着定位可信。**

### A-06：GICP 性能优化未达任务书（P1，部分）

现有优化是减少点云数量（体素 0.25→0.40、上限 40 万→10 万），
P95 从 317.1 ms 降到 227.3 ms（−28.3%）。这是**用信息量换速度**，精度代价未测。

任务书要求的独立线程、最新帧调度、配准超时、局部先验裁剪、GICP 不阻塞
Point-LIO——这些都在上游 `small_gicp_relocalization` 内部，按规则不能改。
**不能因为 227.3 ms 就认定 A06 完成。**

已做能做的部分：配准变慢**在外部可见**（`map->odom` 的更新周期被拉长）。
`WatchdogCore` 盯 `mean_period_s`：超过 `registration_period_degraded_s`
（0.5 s）且样本足够（≥10 次）就报 `REGISTRATION_SLOW`（DEGRADED）。

**统计口径已改**（A-06.1）：原来是**从启动以来累计平均**，前面 100 次快速更新
会把后面 10 次明显变慢的样本稀释掉，性能退化被历史数据掩盖。现在是固定长度
滑动窗口（`period_window`，默认 30），同时给出 `p95_period_s` 与 `max_period_s`。

**两种指标已分开**（A-06.2）：

| 指标 | 语义 | 来源 |
|---|---|---|
| `TF_UPDATE_PERIOD` | TF 输出更新周期 | 外部观测（源时间戳之差）✅ |
| `REGISTRATION_PROCESSING_TIME` | GICP 实际计算耗时 | **配准器内部，外部不可推算** |

同时 `tf_age_s`（源时间戳年龄）与 `tf_receipt_age_s`（接收年龄）分开记录：
用接收时间当采集时间的话，一份挂了两秒的旧位姿只要刚被读到就会看起来"刚刚更新"。

TF_UPDATE_PERIOD 只说明"配准跟不跟得上"，**不**说明配准是否算对——后者是 A-05。

### A-07：四舵轮约束（P1，部分）

`scripts/nav_constraints.py` 把配置算成可核对的数字：

| 量 | 值 |
|---|---|
| 最大线速度 | 2.50 m/s（vx/vy 对称） |
| 最大角速度 | 3.00 rad/s |
| 直线加速度 | 4.50 m/s² |
| **满速制动距离** | **0.694 m** |
| **停车净空需求** | **1.194 m**（含 0.2 s 反应时间） |

**关键结论**：`yaw_goal_tolerance = 6.28 rad` 且 `enable_rotation` /
`use_rotate_to_heading` 都是 `false`——**导航结束时的朝向是任意的**。
所以**不能**假设导航结束时车身朝向满足视觉对齐所需的观测角度；
若视觉需要特定朝向，必须由任务层显式下发转向。

实车动力学（舵轮转向延迟、打滑、侧偏）仍然 UNKNOWN。

## 纯里程计模式（没有先验图时的正确姿势）

比赛现场来不及建图 -> 不起 `small_gicp` -> 没有 `map->odom` -> **落地就是纯里程计**。
这条路径原本有个误报，已修：

| 环节 | 原行为 | 现在 |
|---|---|---|
| Watchdog | 没有 `map->odom` -> `NO_DATA`，`odom_valid=false` | 不变（它本来就只该管全局） |
| 聚合器 | 照常融合 -> 取更坏 -> **UNINITIALIZED**，`odom_valid=false` | `require_global_localization=false` 时 Watchdog 缺位算**预期** |
| 结果 | 里程计好用，系统却说"啥也不知道、里程计无效" | `ODOM_ONLY`，`odom_valid=true`，`global_pose_valid=false` |

**两条配置必须成对**：

```yaml
point_lio_adapter:      mode: odom_only
localization_health_aggregator:  require_global_localization: false
```

不开后者的话，纯里程计会被判成 UNINITIALIZED——把唯一可用的定位否掉。

融合规则（纯里程计分支）：

1. 状态取里程计来源；正常就是 `ODOM_ONLY`；
2. `odom_valid` 只由里程计来源决定（不再被 Watchdog 的 `has_tf` 拖死）；
3. `global_pose_valid` **恒为 false**——没有先验图就没有全局位姿，来源自称有也不放行；
4. 里程计来源自称 `GLOBAL_TRACKING` 时降成 `ODOM_ONLY`（reason
   `TRACKING_REQUIRES_PRIOR_MAP`）：模式配错了，不能让"有全局位姿"漏出去；
5. **例外**：Watchdog 确实在报 `DEGRADED`/`LOST` 时仍取更坏——那说明重定位
   真在跑且出了问题，不能被"模式"掩盖。

### 这对"发一个当前位置"意味着什么

`/Odometry`（Point-LIO 原样转发）与 `zero` 归零位姿照常发布，不依赖全局定位。
`global_pose_valid=false` 只影响**需要全局位姿**的消费者（任务编排、塔体认证、
五色石放置），不影响里程计本身的发布与消费。这正是"纯跑里程计、只发当前位置"
该有的语义。

## 操作后果：现在车不会自主移动（有意为之）

A-05.1 落地后，默认配置下整条链是**关闭**的：

```
watchdog: 没有收到 /br/localization/registration_evidence
  -> RegistrationEvidenceGate = MISSING
  -> state = 3 (DEGRADED), reason = REGISTRATION_EVIDENCE_MISSING
  -> global_pose_valid = (state == 2) = false
  -> 聚合器 global_pose_valid = odom && watchdog = false
  -> tower_clearance / material_task / mustika_shadow / usart 全部拒绝
  -> 底盘速度闸门 allow_degraded=false -> deny("LOCALIZATION_DEGRADED")
  -> Nav2 速度一条都发不出去
```

**这是裁决要求的直接后果，不是 bug。** "宁愿系统暂时不允许某些高风险任务，
也不能让一个实际上没有被证明成功的 GICP 配准结果获得 GLOBAL_TRACKING 的可信认证。"

两条恢复途径，都必须显式：

| 途径 | 做法 | 约束 |
|---|---|---|
| 接入配准证据 | 上游发 `RegistrationEvidence` 到 `/br/localization/registration_evidence` | 消费侧已就绪；发布侧需 C 线，见契约文档 |
| 临时放行 | 设 `allow_degraded: true` | **违反验收表第 I 节第 5 条**，不得用于比赛 |

**注意：已经没有"把开关打开"这条路了。** A53-01 删除了
`registration_evidence_available` 这个人工布尔量——凭"我说它可信"认证可信，
和"没发现异常"一样不构成证据。现在唯一途径是**真实采样连续合格**。

注意现有 1068 个用例仍在全部通过——因为下游用例是**直接注入** `state=2` 的健康
消息，不经过真实 Watchdog。所以"测试全绿"**不**代表闭环可用，这两件事要分开看。

注意上面这段只针对**重定位模式**（`require_global_localization=true`）。
纯里程计模式下状态是 `ODOM_ONLY`，同样到不了 `GLOBAL_TRACKING`，
底层闸门一样不放行 Nav2 速度。

`tests/localization/test_registration_boundary.py` 把这个边界钉在代码上：
谁重新引入人工开关、谁把证据缺失判成 TRACKING、谁把 `identity_frames`
接回状态分支、谁把 `global_pose_valid` 放宽成 `>= 2`，都会立刻红。

## 下一步

A 线能推进的项已基本做完，剩下都卡在**外部输入**：

1. **A04/A10**：等赛场先验点云 + 场地摆放（尺寸已有官方常量，缺的是摆放）；
2. **A09**：等机械组给越阶高度/坡度阈值；
3. **A12**：等实车 rosbag（现在只有合成数据，不能证明导航质量）；
4. **A08 实车**：配置链路已通，但"能规划"≠"导得好"，需实车验证。

## V5.3 A53 落地情况（本轮）

任务书 V5.3 给 A 线追加了 A53-00～05。逐项结果：

| 编号 | 事项 | 状态 | 说明 |
|---|---|---|---|
| A53-00 | 核对现状与 CI | **完成** | 分支 `A`，HEAD 与 `origin/A` 一致；两种定位模式、开机归零、健康聚合、速度所有权全部保留，门限未降 |
| A53-01 | GICP 配准证据消费 | **消费侧完成，生产侧缺件** | 消息已落地、证据门 21 用例、核心 29 用例；上游仍不发布，状态实测为 `REGISTRATION_EVIDENCE_MISSING` |
| A53-02 | 调度与性能三量分离 | **完成（外部侧）** | 新增 `/br/localization/gicp_timing`：TF 周期 / TF 年龄 / 计算耗时分开；计算耗时无证据时显式 `UNKNOWN` |
| A53-03 | 场地先验来源管理 | **完成校验器，数据缺件** | `scripts/check_prior_map.py` + 登记表；**仓内零份已登记赛场图**，示例图任何用途都拒绝 |
| A53-04 | 相对位姿边界 | **完成** | 定位包不得订阅视觉话题、不得发 TF；5 条静态守卫 |
| A53-05 | 真机验收框架 | **框架完成，场景全部 NOT_RUN** | 12 个场景矩阵 + ATE/RPE/偏航评测（16 用例）；无实车 → 10 项 NOT_RUN、2 项 READY，结论 `INCOMPLETE` |

### A53-01：证据门做了什么

新增 `RegistrationEvidenceGate`（纯逻辑，不依赖 rclcpp），13 条判据按序拒绝：

`MISSING` → `TIMESTAMP_INVALID` → `STALE` → `PRIOR_MAP_MISMATCH` →
`NOT_CONVERGED` → `TOO_FEW_CORRESPONDENCES` → `LOW_INLIER_RATIO` →
`POSE_COVARIANCE_UNKNOWN` → `POSITION_DEGENERATE` → `YAW_DEGENERATE` →
`EVIDENCE_TF_MISMATCH` → `ACQUIRING` → 只有全过才 `GLOBAL_TRACKING`。

三个刻意的选择：

1. **删掉人工开关**。原来的 `registration_evidence_available` 布尔量凭人手置 true 就放行，
   那和"没发现异常"一样不构成证据。已删除，唯一途径是真采样。
2. **未知协方差必须拒绝**。全 NaN 无法证明任何方向未退化；填 0 的语义是"完美精度"，
   下游会直接放行。
3. **证据必须绑定到实际使用的 TF**。`verdict(now, last_correction_source_s_)`
   比对证据里的 `tf_source_stamp`——「这次配准很好」和「位姿来自哪一帧」
   必须是同一帧，否则证明的是另一次配准。

### A53-02：三个时间量不能混成一个

`TF 更新周期` ≠ `GICP 计算耗时`。中间还有线程调度、队列、发布抖动。
把两者混成一个数，会让人误以为"周期短 = 配准快"，进而把减少点数带来的
耗时下降当成精度提高。

`/br/localization/gicp_timing` 现在分列：

| 量 | 来源 | 无数据时 |
|---|---|---|
| `tf_update_period_mean/p95/max_s` | 外部观测 TF 时间戳 | 正常输出 |
| `tf_source_age_s` / `tf_receipt_age_s` | 外部观测 | 正常输出 |
| `registration_processing_time_ms` | **只来自上游证据** | 字符串 `UNKNOWN` |

也就是说：**227.3 ms 那个数字是 TF 更新周期的外部观测，不是 GICP 内部耗时。**
它是真实测出来的，但不能用来证明"配准够快"。A06 的真实计算耗时仍是 UNKNOWN。

### A53-03：为什么先验图要登记

图错了，GICP 依然会收敛得很好，依然会给出漂亮的 inlier / 协方差 / fitness ——
只是位姿对的不是真实场地。下游没有任何指标会报警。

仓库里 `data/prior_maps/pcd/reality/*.pcd` 与上游 pb2025 示例（实验室楼）
md5 一致。它是别人的实验室，不是赛场。

`scripts/check_prior_map.py` 的规则：

| source_class | competition | lab | offline |
|---|---|---|---|
| `field_survey`（赛场实测） | 允许 | 允许 | 允许 |
| `lab_scan`（实验室） | **拒绝** | 允许 | 允许 |
| `synthetic`（合成） | **拒绝** | 允许 | 允许 |
| `upstream_sample`（上游示例） | **拒绝** | **拒绝** | **拒绝** |

当前 `field/prior_map_manifests/` **为空**，即没有任何可用的赛场图。
`--purpose competition` 对任何现有文件都会拒绝——这是正确行为，
不是待办事项被忘了。

### A53-04：T_BR_TR 不是定位证据

TR 是**会动的**。车载 Tag 测的是"移动目标相对我的位姿"，
和"我在场地里的绝对位置"是两件不同的事。混用会让车因为"有个很精确的
相对位姿"而认为自己有全局位姿；一旦 TR 移动，map->odom 跟着漂，
而系统认为这就是配准结果。

最要命的是它**看起来更准**（近距离 20 mm 级，比 GICP 好得多），越准越容易被误用。

守卫（`tests/localization/test_relative_pose_boundary.py`）：

- 定位包源码不得出现 `RelativeTargetPose` / `/br/vision/` / `apriltag` 等；
- 定位包不得发布任何 TF；
- 监视器只允许订阅 `Odometry` 与 `RegistrationEvidence`；
- 聚合器只允许发布 `LocalizationHealth` 与 `DiagnosticArray`。

详见 `docs/lidar/A53_RELATIVE_POSE_BOUNDARY.md`。

### A53-05：验收框架

`scripts/localization_acceptance.py`：12 个场景矩阵 + 轨迹指标评测。

指标部分是真的能跑的：ATE（含 Umeyama 刚性对齐）、RPE、偏航误差（±π 环绕），
16 个用例覆盖"恒定偏移必须被对齐消掉""真噪声必须被算出来"
"偏航在 ±π 附近不能出现 2π 假误差""时间倒退必须被拒绝"。

场景部分是诚实的：实车场景在没上实车前一律 `NOT_RUN`，报告结论 `INCOMPLETE`。
**没有任何一条路径会把"依赖具备"写成"通过"**——这是本仓库吃过一次的亏：
1068 个测试全绿，但下游是直接注入 `state=2` 的健康消息，真实 Watchdog 没参与。

现在的实际状态：

```
场景共 12 项：已评测 0，可执行未评测 2，不具备条件 10；结论 INCOMPLETE
```

### A53 之后仍然缺的东西

| 缺件 | 谁给 | 影响 |
|---|---|---|
| 上游发布 `RegistrationEvidence` | C 线 | A53-01 生产侧不通，状态上限 DEGRADED |
| 赛场先验点云 + 来源登记 | 现场采集 | A53-03 只能用实验室图；A04/A10 仍 UNKNOWN |
| 2D costmap / keepout / 多层拓扑 | 现场采集 | 无法做场地约束导航 |
| MID360 实际安装外参实测 | 机械组 | 现在用的是 URDF 默认值，未复核 |
| 实车 rosbag + 独立真值 | 实车 | A53-05 全部场景 NOT_RUN；A12 精度仍 UNKNOWN |
| 越阶高度 / 坡度阈值 | 机械组 | A09 未开始 |

## V5.3 源码审计缺陷修复（A53-F01～F10）

对 `55086ff` 做了一轮源码审计，确认 10 项真实缺陷。以下逐项说明根因、改法与回归测试。
**全部 10 项已修复**，唯 F07 的"总数"仍受一个物理缺件约束（见该条）。

### F01 协方差只比四个对角元 —— 负方差能通过

**根因**：判据写成 `var_x > max_position_var_m2 || ...`。`-100` 确实"没超过上限"，
于是三个轴的方差全填 `-100` 也能通过。此外只看 x/y/z/yaw，roll/pitch 与非对角
强相关项完全没检查。

**改法**：判据收敛到 `nvwa_registration_health::validateRosCovariance`，按
36 元素有限 → 6 个方差非负 → 对称 → 半正定 → 单轴上限 → 平移/旋转子块最大特征值
的顺序检查。证据门只调用它，不再自己写一套。

**回归**：`test_covariance.cpp` 20 例（含负方差、部分 NaN、非对称、非半正定、
强相关组合退化、roll/pitch 超限）；`test_registration_evidence_gate.cpp`
的 `NegativeVarianceIsRejected` 等 8 例。

### F02 采信消息自带的 inlier_ratio

**根因**：比例直接读消息字段。1000 个对应点、1 个内点、声称 `ratio=0.95`，能过。

**改法**：比例按 `inliers / correspondences` **现算**，消息值只用于交叉核对，
偏差超 `max_ratio_inconsistency` 判 `INLIER_RATIO_MISMATCH`。另加：
内点数不得大于对应点数（`INCONSISTENT_INLIER_COUNTS`）、绝对内点下限
（`TOO_FEW_INLIERS`，"比例达标但只有 95 个内点"同样不可信）。

### F03 同一条证据重发可累加可信帧数（含 epoch 会话隔离）

**根因**：每收到一条内容合格的采样就 `++consecutive_good_`，没查它是不是新的配准结果。
连发三次同一条结果 = "三次独立配准成功"，滞回被直接绕过。

**改法**：协议新增 `uint64 registration_sequence`（每次**尝试**递增，不论成败）。
- 序号相同 → `REGISTRATION_EVIDENCE_DUPLICATE`，不累加、**也不重置**
  （重置会让"重发三次"变成"三次都从头开始"，照样能骗过滞回）；
- 序号倒退 → `REGISTRATION_SEQUENCE_REGRESSION`，计数清零，必须重新累积；
- 没有序号时退化为"采集时间完全没变即视为同一条"；
- 过期、错图、TF 不匹配、换图之后，连续可信计数立即清零。

按裁决补充 `registration_epoch`（会话身份，每次配准器启动换新值）：
epoch 变化判 `REGISTRATION_EPOCH_CHANGED`，计数清零且序号重新起算——
新会话的第一个序号不论多小都合法，不会因为"比旧序号小"被误判成倒退。
`registration_sequence` 明确是**尝试**序号而非成功次数。

### F04 NaN 时间戳绕过 TF 绑定

**根因**：`std::abs(tf_stamp - current) > tol` —— NaN 参与比较恒为 false，
绑定检查被静默绕过。

**改法**：两个时间戳都显式判有限性，缺失即 `EVIDENCE_TF_MISMATCH`。
测试 `NaNTfStampCannotBypassBindingCheck` 直接钉住这一点。

### F05 退化分析对特征值取绝对值

**根因**：`std::abs(evals(i))`。`diag(-100,100,100,100,100,100)` 取绝对值后
所有 |λ| 都是 100，条件数 1、满秩 —— 判为"完全健康"。而它根本不是合法的
半正定信息矩阵。

**改法**：负特征值超相对容差判 `H_NOT_PSD`；补明显非对称（`H_ASYMMETRIC`）、
有效秩、非法参数（`BAD_DEGENERACY_PARAMS`）检查。同时把旋转/平移两块的
对角元分开返回 —— 条件数把 rad² 与 m² 混算，不能当绝对标准。

### F06 H→协方差换算（含源码级语义核对）

**根因**：契约里只写"求逆后重排"，既没有实现，也没说清 `H⁻¹` 本身没有米制单位。

**改法**：`covarianceFromInformation(H, residual_scale)`：
1. 先做退化分析，H 退化直接 UNKNOWN（不用伪逆、不加阻尼凑数）；
2. `Σ_gicp = σ² H⁻¹`，`σ` 必须显式给出，缺了就 `RESIDUAL_SCALE_UNKNOWN`；
3. `Σ_ROS = P Σ_GICP Pᵀ`，**行列同时重排**，交叉项一并搬家；
4. 换算结果再走一遍完整校验。

测试用显式 `P Σ Pᵀ` 作参考逐元素比对，并验证"只搬行不搬列"会被判 `COV_ASYMMETRIC`。

**按裁决做了源码级核对**（`/usr/local/include/small_gicp`，详见
`docs/lidar/F06_H_SEMANTICS.md`）：

| 问题 | 结论 | 依据 |
|---|---|---|
| 扰动模型 | **右扰动** `T ← T·exp(δ)` | `optimizer.hpp:53` |
| 左/右 | 右（δ 在 **source/局部系**，不在 map 系） | J 平移块为 `−T.linear()` |
| 切空间顺序 | `[rx, ry, rz, tx, ty, tz]` | `lie.hpp:77-78`、`gicp_factor.hpp:65-66` |
| 残差 | `q_target − T·p_source`，Mahalanobis 加权 | `gicp_factor.hpp:58-70` |
| 是否归一化 | **没有**额外标量归一化 | 同上 |
| σ 的单位与来源 | 权重 `Ω=(Σ_t+TΣ_sTᵀ)⁻¹` 已是噪声协方差逆，**再乘 σ² 是重复计入**；原版因子自洽取值 `σ=1` | 同上 |

**因此上一版"`Σ≈σ²H⁻¹`，σ 必须由配准器给出"的说法已修正**：
σ 仍强制显式给出（防止有人默认"乘个 σ 更保险"），但文档写明原版 GICP 的
自洽值是 1.0，其它取值是一个需要真实数据支撑的建模判断。

还发现一条实际限制：协方差在**局部系**，对角元随车体朝向变化，
所以 `max_position_var_m2` 只能在同量纲内作辅助提示；
真正旋转不变的是 `max_translation_eigenvalue_m2`（子块最大特征值）。

**仍未验证**（不能声称完成）：Σ 的实际来源、σ 的实测取值、
以及"协方差预测 vs 实际误差"的对照——三者都要 C 线与实车数据。

### F07 不确定度：三个量必须分开

**根因（两层）**：
1. `watchdog_node.cpp` 无条件填 NaN，证据通过也不给数；
2. `health_fusion.cpp` 规则是"任一来源 NaN 即 NaN，否则取 max"。
   而 `point_lio_adapter` 的局部不确定度恒为 NaN，于是**无论配准证据多好**，
   融合结果永远是 NaN，state 却是 GLOBAL_TRACKING —— 精确任务永远做不了。
   取 max 也不成立：两个来源报的不是同一个量。

**改法**：按物理关系拆开。全局位姿 = `map->odom ∘ odom->base`，
所以 `σ_total² ≈ σ_registration² + σ_odom²`。

`LocalizationHealth` 新增 `registration_position_std_m/yaw_std_rad`、
`odom_position_std_m/yaw_std_rad`、`uncertainty_complete`。
两个分量都有界才给总数；否则总数保持 NaN，`reason=GLOBAL_UNCERTAINTY_INCOMPLETE`，
**但分量照常发布** —— 下游能看出"配准已经测出来了，缺的是局部里程计界"。

**仍然缺的**：`point_lio_adapter` 给不出 Point-LIO 的漂移上界（未标定），
所以 `odom_*_std` 仍是 NaN、总数仍是 NaN、精确任务仍被拒。
这是**有意为之**，符合"在尚未获得可信误差时，仍然拒绝需要精确全局位姿的任务"。
补齐需要机械组/现场标定，不是软件侧能编的。

顺带修掉：`FusedHealth` 的 `position_std_m` 默认值曾是 `0.0F`（语义 = 完美精度），
改为 NaN；聚合器新增负标准差（`_UNCERTAINTY_INVALID`）与
"状态说 TRACKING 但有效位说无效"（`_STATE_VALIDITY_CONTRADICTION`）两项检查。

### F08 话题名不一致

契约文档写 `/br/localization/registration_evidence`，代码订 `/br/registration/evidence`。
两侧各自测各自的常量，本地全绿，一联调就是"发了没人收"。
已统一为 `/br/localization/registration_evidence`，并加守卫测试交叉核对代码与两份文档。

### F09 四舵轮静止判定只看 vx

纯横移（vx=0, vy=1 m/s）和原地旋转（v=0, wz=1 rad/s）都会被判成静止，
静止漂移检测于是在车真的在动时误报。

改为线速度**模长** + 角速度**模长**共同判定；非法速度不推出静止；
新增 `odom_timeout_s`，里程计断流后撤销静止结论（`report_.odom_stale`）。
`nav_msgs/Odometry` 的 `twist.angular` 是旋转向量（Vector3），直接取模长即可。

### F10 Livox SDK 入库可复现性

补 `docs/lidar/LIVOX_SDK_PROVENANCE.md` 与 `scripts/check_livox_sdk.py`：

| 项目 | 值 |
|---|---|
| 来源 | Livox ROS Driver 2 **v1.2.4**，SDK 头文件 **1.2.5** |
| 许可证 | MIT（`LICENSE.txt`），允许再分发 |
| 大小 | 1,210,128 字节 |
| SHA256 | `514ff1c1…726673d9` |
| 架构 | **仅 amd64** |
| ABI | `LivoxLidarSdkInit/Start/Uninit`、`SetLivoxLidarPointCloudCallBack` 均导出且有声明 |

脚本每次重算 SHA256 并比对版本宏，接进了 `scripts/check.sh`。

**明确限制**：仓库只跟踪 `amd64`。`CMakeLists.txt` 的 `aarch64` 分支指向
`lib/arm64/…`，该文件**不在版本控制里**，干净检出在 aarch64 上会链接失败。
所以 amd64 编译通过不能推广成"所有平台都支持"。

### 汇总

| 编号 | 问题 | 状态 |
|---|---|---|
| A53-F01 | 协方差只比对角元，负方差可通过 | 已修复 |
| A53-F02 | 采信消息 inlier_ratio | 已修复 |
| A53-F03 | 证据重放可累加可信帧数 | 已修复 |
| A53-F04 | NaN 时间戳绕过 TF 绑定 | 已修复 |
| A53-F05 | 退化分析取特征值绝对值 | 已修复 |
| A53-F06 | H→ROS 协方差换算缺失/说法不严 | 已修复 |
| A53-F07 | 证据通过仍输出 NaN 不确定度 | 已修复，总数仍受局部界缺件约束 |
| A53-F08 | 话题名代码与文档不一致 | 已修复 |
| A53-F09 | 静止判定只读 vx | 已修复 |
| A53-F10 | 预编译库来源与完整性无记录 | 已修复（仅 amd64） |

验证：`colcon build` 58 包通过；`colcon test` **1150 用例 0 失败 0 error**；
`pytest tests/localization tests/layering` 全过；`scripts/check.sh` 退出码 0。

**这些仍然只是软件侧结论。** A53-01 生产端仍是 `BLOCKED`（C 线），
赛场定位精度仍是 `UNKNOWN`，实车场景全部 `NOT_RUN`。
