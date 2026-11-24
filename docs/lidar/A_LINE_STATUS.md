# A 线（定位导航）任务状态

对照 V5.1 任务书 A01–A12。**判据只有一条：本机跑出来的证据。**
没有实机验证的一律标"未验证"，不许写成"已完成"。

## 状态总览

| 编号 | 任务 | 状态 | 证据 / 阻塞 |
|---|---|---|---|
| A01 | pb2025 依赖引入 + Humble 编译 | **完成** | 19 个上游包已入库并编译通过（point_lio / small_gicp / terrain_analysis / pb_nav2_plugins 等），52 包全绿 |
| A02 | MID360 + Point-LIO 接入 | **完成（合成数据）** | `scripts/g1_odometry_check.sh` T1–T5 通过：`/aft_mapped_to_init` 10.005 Hz、`/lidar_odometry` 10.000 Hz、`/odometry` 10.009 Hz、静止漂移 3.2–4.5 mm/25–60 s。**实机未验证** |
| A02b | 开机归零（odometry zero） | **完成（端到端）** | 11 用例 + ROS 节点；实测 `t0=(2,1,yaw0.3)` 归零后 `odometry_zero` 输出 `frame_id=zero`、位置全 0、姿态为单位四元数 |
| A03 | 两种定位运行模式 | **完成（端到端）** | 12 用例 + ROS 节点；实测 `odom_only` → `health.state=1` 且 `velocity_cmd` 全 0；`prior_gicp` 无全局位姿 → `state=3 (DEGRADED)`、`global_pose_valid=false`、速度全 0（**未降级**） |
| A03 | 三维 TF 统一 | **部分** | URDF 生成 + `robot_state_publisher` 通路打通；`base_footprint→front_mid360` 实测 `[0.050, 0.094, 0.512]`；`gimbal_yaw_fake` 自变换已修。**多相机外参未标定** |
| A04 | 手工先验 PCD 生成 | **未开始** | 阻塞于 C02：`field/field_geometry.yaml` 目前全空（状态 UNKNOWN），无尺寸可生成 |
| A05 | 天花板/无效点云过滤 | **完成（端到端）** | 库 22 用例 + ROS 2 节点；真实 ROS 图实测：输入 3 点 → 输出 1 点，`removed_self=1`、`removed_height=1`、`ceiling_filter_active=1` |
| A06 | small_gicp 全局重定位 | **已实测：663.9 ms 无法复现** | 同机分层实测 400k 源点合计 18.2 ms（预处理 16.6 / align 1.6）。原 663.9 ms 应在 CPU 争用或锁等待下测得，需在真实系统内重新归因 |
| A07 | 定位健康状态 | **未开始** | 依赖 A05 节点与 `LocalizationHealth` 填充 |
| A08 | Nav2 + 四舵轮适配 | **链路通** | `/planner_server`、`/controller_server`、`/map_server` 均 `active [3]`；目标 `(1.5, 0.0)` 触发 `/cmd_vel`。**无实车，不能证明导航质量** |
| A09 | 地形/台阶/坡道 | **未开始** | 上游 `terrain_analysis` 已入库可编译；NVWA 侧阈值（最大越阶高度、坡度）需机械组给数据 |
| A10 | 多层平台拓扑规划 | **未开始** | 阻塞于 C02 |
| A11 | 可选场地特征融合 | **完成（算法）** | `field_localization.hpp`（Gauss-Newton + Huber + 部分可观测性）在上游 main，测试通过；**按 V5.1 降为可选增强，不再阻塞导航** |
| A12 | 定位导航回归测试 | **部分** | `scripts/test_all.sh`：914 用例 + 12 个 CMake 包 + pytest 全过；**rosbag 回放未做**（无实车数据） |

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

## A06：663.9 ms 无法复现（重要）

任务书要求先核实"完整配准还是单次迭代"。核完了，结论比预期更关键：

**`t_start` 在体素降采样之前**（`small_gicp_relocalization.cpp:433`），所以 663.9 ms 是
「源点云降采样 + 协方差估计 + KdTree 构建 + align」整条流水线，**不是** `align()` 本身。

于是写了 `nvwa_gicp_benchmark` 用真实先验点云（`full_map.pcd`，1623712 点）分四段计时，
每档重复 12 次取 P50：

| 源点数 | 降采样 | 协方差 | KdTree | align | 合计 |
|---|---|---|---|---|---|
| 2k | 0.1 | 0.6 | 0.1 | 0.4 | **1.3 ms** |
| 20k | 0.5 | 1.9 | 0.3 | 0.8 | **3.5 ms** |
| 50k | 1.2 | 2.5 | 0.4 | 0.5 | **4.6 ms** |
| 100k | 2.4 | 2.8 | 0.5 | 1.1 | **6.8 ms** |
| **400k**（上游默认上限） | 11.8 | 4.2 | 0.6 | 1.6 | **18.2 ms** |
| 400k + 裁剪 6 m | 10.5 | 3.7 | 0.6 | 2.0 | 16.8 ms |
| 400k + 源降采样 0.5 | 10.0 | 1.0 | 0.2 | 0.5 | 11.6 ms |

而当初 663.9 ms 那次的日志是 **source=2653 / target=3370** —— 比表里最小的 2k 档还小，
同机却慢 500 倍。**这个差距不能靠点云规模解释。**

三个可能原因（未验证，不要当成结论）：
1. 那次运行同时跑着 point_lio + livox 驱动 + nav2，CPU 争用；
2. 计时包含等待 `result_mutex_` / 后台线程调度延迟；
3. 首次调用（冷启动、页错误、内存分配）。

**所以：A06 的优化方向要改。** 不是"压缩迭代次数"（align 只占 1.6 ms / 18.2 ms），
而是：
1. 先把**四段计时搬进真实节点**（`TimingStats` 已就绪），在真实系统里归因；
2. 预处理占 91%（16.6 / 18.2），可控杠杆是**源点云规模**——`max_accumulated_points`
   默认 400000 明显偏大，配合源体素 0.5 可把预处理压到 11.2 ms；
3. 目标侧只需启动时算一次，不在关键路径。

**明确没做到**：P95 ≤ 250 ms 的目标"看起来轻松满足"，但这个结论**不可信**——
基准里源点云取自先验图本身，对应点天然完美，只测出了求解器上限，测不出真实配准难度。
必须回到真实系统复测。

### 已落地

- `TimingStats`：定长环形缓冲 P50/P95/P99，8 用例，含"平均值会骗人"的尾延迟用例
  （99 帧 10 ms + 1 帧 2000 ms → 平均 30 ms，P99 必须暴露 2000 ms）
- 修掉 `+Inf` 漏网：原判断只挡 NaN 和负值，Inf 会毁掉 `max` 和 P99
- `nvwa_gicp_benchmark`：分层计时基准，可复现（见上表）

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

## 下一步

1. **A02/A03 接 ROS 节点**：订阅 `/Odometry`，发布 `/br/localization/odometry`、
   `/br/localization/odometry_zero`、`/br/localization/health`（核心逻辑已就绪）；
2. **A06 四段计时搬进真实节点**（`TimingStats` 已就绪），在真实系统里归因 663.9 ms；
3. **A07** 定位健康状态（依赖 1、2 落地）；
4. **A04/A10** 等 C02 场地数据（尺寸只能来自官方图纸或实测）。
