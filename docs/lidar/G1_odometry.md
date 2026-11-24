# BR 雷达链路：G1 里程计 → G2 先验点云 → G3 Nav2 闭环

> 本文按阶段追加，每一阶段都标注**实测证据**与**诚实边界**。
> 单一事实来源仍是 `docs/acceptance/acceptance_matrix.md`。

## 目标

不建图、不重定位、不开 Nav2，先证明**"我知道自己在哪"**：
MID-360 → LiDAR-惯性里程计 → 连续 odom + TF，并给出可量化的静止稳定性。

## 链路（原样复用 `ros_ws123` 的包，不改包名）

```
MID-360 (livox_ros_driver2, xfer_format=1 → CustomMsg)
        │  /livox/lidar  /livox/imu
        ▼
point_lio (LIO，IKFoM + ikd-Tree)      → /aft_mapped_to_init  (frame_id=camera_init, child=body)
        │
        ▼
loam_interface                        → /lidar_odometry       (+ /registered_scan)
        │
        ▼
sensor_scan_generation                → /odometry  /sensor_scan（导航真正消费的）
```

## 位置

`nvwa_br/nvwa_br_localization/`：`point_lio`、`livox_ros_driver2`、`loam_interface`、
`sensor_scan_generation`、`livox_cloud_converter`、`mid360_listener`、`odom_accuracy_test`、
`small_gicp_relocalization`、`pb2025_nav_bringup`。

**不改人家的命名**，只做两件必要的事：
1. 大文件不入库：`point_lio/PCD`（161 MB）、`pb2025_nav_bringup/pcd`（430 MB）→ `data/prior_maps/`（gitignore）；
2. `pb2025_nav_bringup` 的 `pcd` 安装改成"存在才装"。

## 重定位：保留，不重写

工作区里已有 **6 份先验点云**（`pcd/reality/`：slam / slam_test_final / full_map / yht_1 /
slam_testa / slam_test6，合计 233 MB）+ 对应 `.pgm/.yaml` 栅格图，**不需要现场建图**。
`point_lio` 自带 `prior_pcd.enable` / `prior_pcd_map_path` / `init_pose` 参数，
`small_gicp_relocalization` 做 GICP 局部配准 —— 两者都属于 G2，G1 不启用。

## 验收脚本

```bash
colcon build --packages-select livox_ros_driver2 point_lio loam_interface \
  sensor_scan_generation livox_cloud_converter odom_accuracy_test nvwa_lidar_sim_feed
./scripts/g1_odometry_check.sh 60        # 无实车也能跑
```

判据与最近一次实测：

| 编号 | 判据 | 结果 |
|---|---|---|
| T1 | `/aft_mapped_to_init` 8~12 Hz | **10.005 Hz** ✓ |
| T2 | `/lidar_odometry` 8~12 Hz | **10.000 Hz** ✓ |
| T3 | `/odometry` 8~12 Hz | **10.009 Hz** ✓ |
| T4 | TF `camera_init→aft_mapped` 连续 | ✓ |
| T5 | 静止 25~60 s 末位移 < 0.10 m | **3~5 mm** ✓ |

结论：**G1 PASS（链路 + 静止稳定性）**。

## 诚实边界（不许含糊）

- 上面用的是 `nvwa_lidar_sim_feed` 生成的**合成房间几何**，不是赛场，也不是真雷达；
- 因此只能证明"链路通、静止不发散"，**真实环境精度仍为 UNKNOWN**；
- 真实精度必须用实车或 rosbag 跑 `odom_accuracy_test` 才有数字；
- 手持/推车 2 m 直线、原地旋转 360°、闭环回原点三项实测未做。

## 下一步（G2）

1. 接上 `pb2025_robot_description` 的 `base_footprint↔livox_frame` 静态 TF（现在靠脚本临时发）；
2. `point_lio` 开 `prior_pcd.enable` + `init_pose`，验证 `map→odom` 修正量；
3. `small_gicp_relocalization` 对 `data/prior_maps/pcd/reality/*.pcd` 做配准，量化重定位误差；
4. 再往上接 Nav2（`pb2025_nav_bringup`，需要 `nav2_bringup` 未安装 → 先补依赖）。

---

# G2：先验点云与重定位（本阶段结果）

## G2.1 机器人 TF 来自上游模型，不是手搓的（PASS）

并入 `pb2025_robot_description` + `sdformat_tools` + `rmoss_gz_resources`（原样复用），
用 `nvwa_lidar_bringup/scripts/gen_robot_urdf.py` 走 **xmacro → SDF → URDF**，再交给
`robot_state_publisher` 发布：

```
base_footprint --0 0 0.077--> chassis --0.0496 0.0936 0.435--> front_mid360
```

实测 `ros2 run tf2_ros tf2_echo base_footprint front_mid360` = **[0.050, 0.094, 0.512]**
（= 0.077+0.435，与模型文件一致），`/odometry` 9.994 Hz。

> 注意雷达 link 名是 **`front_mid360`**，不是 `livox_frame`。上游 `nav2_params.yaml` 里
> `livox_ros_driver2.frame_id` 与 `lidar_frame` 都写的是 `front_mid360`。
> 用 `livox_frame` 会让整棵 TF 树断开（驱动默认值就是 `livox_frame`，必须覆盖）。

启动：

```bash
ros2 launch nvwa_lidar_bringup br_lidar_odometry.launch.py use_sim_feed:=true
```

## G2.2 `point_lio` 先验点云模式：机制通，精度不可评

```bash
ros2 launch nvwa_lidar_bringup br_lidar_odometry.launch.py \
  use_sim_feed:=true use_prior_pcd:=true \
  prior_pcd:=$PWD/data/prior_maps/pcd/reality/slam_test6.pcd
```

实测：`Loaded 100933 points` → `/odometry` 仍 9.998 Hz，point_lio RSS **120 MB**。

**诚实边界**：源扫描是合成立方体房间，目标图是真实赛场点云，两者几何无关，
所以这一轮**只能证明"先验图加载路径 + 时长 + 内存"，不能证明定位精度**。
精度必须在实车或回放真实 rosbag 时才成立。

## G2.3 `small_gicp_relocalization`：机制通，性能是主要风险

实测（`slam_test6.pcd` 100933 点，32 线程）：

| 指标 | 数值 |
|---|---|
| 加载先验图 | 100933 点 ✓ |
| 单次 GICP | **663.9 ms**（source 2653 / target 3370 / 9 次迭代） |
| 发布频率 | 2 Hz 触发、20 Hz `map→odom` |
| 首次修正 | 0.59 m / 5.1°（**数值本身无意义**，见下） |
| RSS | 77 MB |

值得肯定的实现细节：未收敛时**保留上一次 `map→odom`**、连续 3 次未收敛且从未成功过就
明确报警"机器人会被定位到错误位置，请给初始位姿" —— 这是 fail-safe，不是静默出错。

**风险**：单次 GICP 663.9 ms，而参数是 2 Hz 触发 —— **一次配准就吃掉 2 Hz 周期的 133%**。
真机上 MID-360 每帧点数远大于这里的合成数据，耗时会更高。上真机前必须做其中一项：
降低触发频率、加大 `global_leaf_size`、或对先验图先做体素降采样（现在 0.25 m 已经很粗，
说明瓶颈更多在目标点数 100k 而非 leaf）。

**诚实边界**：与 G2.2 相同 —— 源是合成房间、目标是真实场地，配准数值无几何意义。
本轮只验证"能否加载、能否发布 `map→odom`、未收敛时是否 fail-safe、耗时量级"。

## G2 结论

| 项 | 状态 |
|---|---|
| G2.1 TF 链（上游模型） | **PASS**（数值与模型一致，10 Hz 里程计） |
| G2.2 先验点云加载 | **机制 VERIFIED**，精度 UNKNOWN |
| G2.3 GICP 重定位 | **机制 VERIFIED**，精度 UNKNOWN；**耗时是风险** |

## G3 之前必须先解决

1. **真数据**：实车或真实 rosbag 回放 —— 没有它，G2.2/G2.3 的精度永远是 UNKNOWN；
2. **GICP 耗时**：663.9 ms/次不满足 2 Hz，需实测真机帧量后再调参；
3. `nav2_bringup` 本机未安装（`nav2_msgs`/`nav2_behavior_tree` 等在，缺 bringup 元包）；
4. `use_sim_time` 相关的超时时钟问题（远端 `nav2_owner.cpp` 用 `now()` 判超时）。

---

# G3：先验点云 + Nav2 导航闭环（本阶段结果）

## 结论先行

**跑通了**：先验栅格图 + 先验点云 → 规划器出路径 → 控制器出 `/cmd_vel`。
仍然**没有任何硬件参与**，所以是"链路与机制"证据，不是精度证据。

## 补进来的上游包（全部原样复用，未改一行代码）

`pb2025_nav_bringup` 的 launch 实际依赖这些包，缺一个就起不来：

| 包 | 用途 |
|---|---|
| `terrain_analysis` / `terrain_analysis_ext` | 点云地形分析（可通行区域） |
| `pb_nav2_plugins` | 上游 nav2 插件 |
| `pb_omni_pid_pursuit_controller` | 全向 PID 追踪控制器 |
| `fake_vel_transform` | `cmd_vel_nav2_result` → `cmd_vel`（云台补偿层） |
| `pointcloud_to_laserscan` | 点云转激光 |

## 实测证据

```
/bt_navigator        active [3]
/planner_server      active [3]
/controller_server   active [3]
global_costmap:      Resizing costmap to 334 X 249 at 0.050000 m/pix   ← 先验栅格图已加载
planner plugin:      GridBased = nav2_theta_star_planner/ThetaStarPlanner
controller plugin:   FollowPath = pb_omni_pid_pursuit_controller
```

下发 `NavigateToPose`（map 坐标 `(1.5, 0.0)`）后：

```
[controller_server] Passing new path to controller.      ← 规划出路径并按周期下发
/cmd_vel: linear.x = 0.755, linear.y = 0.655             ← 控制器产生速度指令
```

`/plan` 用 `ros2 topic echo --once` 抓不到是正常的（发布节奏与 QoS），
以 `Passing new path to controller` + `/cmd_vel` 有值为准。

## 关键坑：`gimbal_yaw_fake` 会导致自变换

直接套用上游 `nav2_params.yaml` 起不来，两个原因：

1. 上游 nav2 用 `robot_base_frame: gimbal_yaw_fake`，那套帧由 `fake_vel_transform`
   + 自研 `joint_state_publisher`（需要 `serial/gimbal_joint_state`）生成；
   我们没接云台关节，`gimbal_yaw_fake` 与 `odom` 不在同一棵树上，PI 直接卡在
   `Waiting on external lifecycle transitions to activate`。
2. 我第一次把 `gimbal_yaw_fake` 也映射成 `base_footprint`，结果 `fake_vel_transform`
   发布 **`base_footprint → base_footprint` 自变换**，`planner_server` 持续报
   `TF_SELF_TRANSFORM` 并丢弃变换，规划仍然失败。

**解法**：派生一份 `nvwa_lidar_bringup/config/nav2_params_br.yaml`（**不改上游文件**）：

```
gimbal_yaw      -> base_footprint
gimbal_yaw_fake -> base_footprint_fake      # 保留独立帧名，避免自变换
```

`fake_vel_transform` 在 `navigation_launch.py` 里**没有开关**（无条件启动），
所以只能给它一个没人消费的 fake 帧，而不是试着关掉它。

## 诚实边界

- 机器人是**静止的**（合成雷达数据，没有底盘），所以 `/cmd_vel` 有值但车不动，
  规划器会反复重规划 —— 这恰好证明闭环在跑，但**不能证明导航质量**；
- `small_gicp` 在这套合成数据上必然不收敛（合成房间 vs 真实赛场），
  `map→odom` 一直是初始值 —— **重定位精度 UNKNOWN**；
- 未验证：动态避障、`behavior_server` 恢复行为、多目标巡航、真实底盘跟踪误差。

## 下一步（G4 之前必须解决）

1. **真数据**：实车或真实 rosbag —— 没有它，上面前两项永远是 UNKNOWN；
2. `small_gicp` 单次 GICP 663.9 ms（G2.3），真机帧量更大，需调参或降采样；
3. 底盘跟踪：现在 `/cmd_vel` 无人消费，需要 BR 的底盘桥接（工作书允许做桥接，不做电机驱动）；
4. `use_sim_time` 下的超时时钟（远端 `nav2_owner.cpp` 用 `now()`）。
