# A 线（定位导航）任务状态

对照 V5.1 任务书 A01–A12。**判据只有一条：本机跑出来的证据。**
没有实机验证的一律标"未验证"，不许写成"已完成"。

## 状态总览

| 编号 | 任务 | 状态 | 证据 / 阻塞 |
|---|---|---|---|
| A01 | pb2025 依赖引入 + Humble 编译 | **完成** | 19 个上游包已入库并编译通过（point_lio / small_gicp / terrain_analysis / pb_nav2_plugins 等），52 包全绿 |
| A02 | MID360 + Point-LIO 接入 | **完成（合成数据）** | `scripts/g1_odometry_check.sh` T1–T5 通过：`/aft_mapped_to_init` 10.005 Hz、`/lidar_odometry` 10.000 Hz、`/odometry` 10.009 Hz、静止漂移 3.2–4.5 mm/25–60 s。**实机未验证** |
| A03 | 三维 TF 统一 | **部分** | URDF 生成 + `robot_state_publisher` 通路打通；`base_footprint→front_mid360` 实测 `[0.050, 0.094, 0.512]`；`gimbal_yaw_fake` 自变换已修。**多相机外参未标定** |
| A04 | 手工先验 PCD 生成 | **未开始** | 阻塞于 C02：`field/field_geometry.yaml` 目前全空（状态 UNKNOWN），无尺寸可生成 |
| A05 | 天花板/无效点云过滤 | **完成（端到端）** | 库 22 用例 + ROS 2 节点；真实 ROS 图实测：输入 3 点 → 输出 1 点，`removed_self=1`、`removed_height=1`、`ceiling_filter_active=1` |
| A06 | small_gicp 全局重定位 | **口径已核实，性能未优化** | 663.9 ms 是**完整 `align()`**（source 2653 / target 3370 / 9 次迭代 ≈ 74 ms/迭代），不是单次迭代。已加 `TimingStats`（P50/P95/P99，8 用例）。优化项未做 |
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

## A06：663.9 ms 口径澄清

任务书要求先核实"这是一次完整配准还是单次优化迭代"。**结论：完整配准。**

```
source 2653 点 / target 3370 点 / 9 次迭代 / 合计 663.9 ms
=> 约 74 ms 每次迭代
```

所以不是"某一步慢"，而是 9 次迭代 × 74 ms。真正要压的是**迭代次数**和**每次迭代的规模**：
先验图 100933 点全量参与配准，是迭代成本的主因。

已落地：`TimingStats`（定长环形缓冲，P50/P95/P99，8 用例）。
其中一个用例专门证明"平均值会骗人"：99 帧 10 ms + 1 帧 2000 ms 时，
平均值只有 ~30 ms，但 P99 必须暴露 2000 ms。

未做（下一轮）：目标点云协方差/KD 树预处理缓存、按当前位姿裁剪局部先验子地图、
独立线程 + 最新帧优先、配准超时、P95 目标 ≤ 250 ms 的实测。

## 下一步

1. A06 性能：目标点云缓存 + 局部裁剪 + 最新帧优先（P95 ≤ 250 ms 为开发目标，非已达到）；
2. A02/A03：Point-LIO 开机归零 + 两种定位模式（`odom_only` / `prior_gicp`）；
3. A07 定位健康状态（依赖 A05 节点已落地）；
4. A04/A10 等 C02 场地数据（尺寸只能来自官方图纸或实测）。
