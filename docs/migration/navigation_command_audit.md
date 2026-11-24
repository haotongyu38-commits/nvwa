# 导航速度出口审计：`fake_vel_transform` 自转偏置、`cmd_vel` 出口清单与新工程仲裁规则

> **摘要**：`fake_vel_transform` 的「默认自转偏置叠加」**确认存在且已定位**：
> `transformVelocity()` 无条件执行 `angular.z = twist.angular.z + spin_speed_`（`fake_vel_transform.cpp:152`），
> 而 `init_spin_speed` 在两份 `nav2_params.yaml` 里都被配成 **`3.14`（rad/s ≈ 180°/s）**（reality:162 / simulation:159）。
> 速度出口共找到 **11 处**（跨 pb2025 / legbot_3D_Nav / R7 视觉三套栈），其中 `behavior_server` 与 `pb_teleop_twist_joy`
> **绕过** `velocity_smoother` 与 `fake_vel_transform` 直写 `cmd_vel`。R7 已有 `VelocityArbiter` 类但**未接线**（`grep -i arbiter servo_node.cpp` 0 命中）。

---

## 0. 证据头与被审路径

| 项 | 值 |
| --- | --- |
| R7 HEAD / 未提交 | `7b176a05ff46d915628787916b7c2a8ff8da147c` / **196** 条 |
| R8 HEAD / 未提交 | `716dd040354c08a015f662d145b7059a557ed2c8` / **8** 条 |
| 旧导航 A（pb2025，Nuwa 的机器人栈） | `/data/workspace/nuwa_robotics/third_party/pb2025_ws/src/pb2025_sentry_nav/` |
| 旧导航 B（四足 GO2，ROS 1） | `/data/workspace/legbot_3D_Nav/src/` |
| 全新视觉/伺服（R7） | `/data/workspace/nvwa_vision/src/custom/` |
| R8 | **无任何 `cmd_vel` / `Twist`**：`grep -rn "cmd_vel\|Twist" r8/**/*.py r8/**/*.cpp r8/**/*.yaml` **0 命中**（R8 是纯数据/视觉仓） |
| 审计时间 | 2026-11-23T18:37:26+08:00 |
| 审计方式 | 只读 grep/read；**未运行 Nav2、未启动任何节点、未发速度** |

---

## 1. 核实 `fake_vel_transform` 的「默认自转偏置叠加」

### 1.1 结论：**确认存在**（`CONFIRMED`）

| 项 | 值 | 证据 |
| --- | --- | --- |
| 文件 | `nuwa_robotics/third_party/pb2025_ws/src/pb2025_sentry_nav/fake_vel_transform/src/fake_vel_transform.cpp` | 全文 163 行 |
| 函数 | `FakeVelTransform::transformVelocity(const Twist::SharedPtr & twist, float yaw_diff)` | `fake_vel_transform.cpp:148-156` |
| **叠加那一行** | `aft_tf_vel.angular.z = twist->angular.z + spin_speed_;` | **`fake_vel_transform.cpp:152`** |
| 叠加是否需要条件 | **不需要**。该行**没有任何 `if`**，只要 `transformVelocity()` 被调用就无条件相加 | 同文件 |
| 代码里的默认值 | `declare_parameter<float>("init_spin_speed", 0.0)` | `fake_vel_transform.cpp:38` |
| **配置里的实际值** | **`3.14`**（rad/s） | `pb2025_nav_bringup/config/reality/nav2_params.yaml:162`；`.../config/simulation/nav2_params.yaml:159` |
| 读取点 | `this->get_parameter("init_spin_speed", spin_speed_);` | `fake_vel_transform.cpp:47` |
| 成员声明 | `float spin_speed_;`（`fake_vel_transform.hpp:73`） | —— |
| 唯一能改它的入口 | `cmdSpinCallback()`：订阅 `cmd_spin`（`example_interfaces/Float32`）时**覆盖** `spin_speed_` | `fake_vel_transform.cpp:80-83`（订阅在 `:54-55`） |
| `cmd_spin` 话题名 | `"cmd_spin"` | `nav2_params.yaml:161` |

即：**只要 `cmd_spin` 上没有消息，`spin_speed_` 就永久是 3.14，而 `cmd_vel.angular.z` 每一帧都被加上 3.14 rad/s。**

### 1.2 什么条件下会叠加（四条触发路径，全部无条件加偏置）

`transformVelocity()` 只在两处被调用，两处都直接把 `spin_speed_` 加进去：

| # | 调用点 | 触发条件（`fake_vel_transform.cpp:93-107`） | 传入的 `yaw_diff` |
| --- | --- | --- | --- |
| **P1** | `cmdVelCallback` 内的 `cmd_vel_chassis_pub_->publish(aft_tf_vel)`，`:102-103` | 收到的 `cmd_vel` 是**零速**（`is_zero_vel`，`:96-97`，ε=1e-5）**或** 距上次收到 `local_plan` 已超过 `CONTROLLER_TIMEOUT = 0.5 s`（`:24,88,100`） | `current_robot_base_angle_` |
| **P2** | `syncCallback` 内的 `cmd_vel_chassis_pub_->publish(aft_tf_vel)`，`:131-133` | `odom` 与 `local_plan` 被 `ApproximateTime` 配对成功（`:70-73`），且 `latest_cmd_vel_` 非空（`:122-126`） | `current_robot_base_angle_`（刚从 odom 更新，`:129`） |

关键推论：
- **零速输入 → 输出非零自转**。`is_zero_vel` 分支是"直通"设计（注释 `:101` "If received velocity cannot be synchronized, publish it directly"），
  但直通时仍然加了 `spin_speed_`。于是 **Nav2 主动停车（发 `Twist()` 全 0）会让底盘以 3.14 rad/s 自转**。
  这是本条缺陷最危险的后果：**"停"这个指令被翻译成"转"**。
- `CONTROLLER_TIMEOUT = 0.5 s` 用 `rclcpp::Clock()`（系统时钟，`ROS_SYSTEM_TIME`）比较，
  而 TF 用 `this->get_clock()`（`:139`，受 `use_sim_time` 影响）。`simulation/nav2_params.yaml:152` 里 `use_sim_time: True`
  ⇒ **同一节点内两套时钟**：超时判定用系统钟、TF stamp 用仿真钟。此项本身是独立缺陷。

### 1.3 后果

| 后果 | 机理 | 证据 |
| --- | --- | --- |
| **停车指令变成自转** | 零速直通分支仍加 `spin_speed_` | `fake_vel_transform.cpp:96-103,152` |
| **航向指令被系统性偏置 3.14 rad/s** | 任何来自 Nav2 的 `angular.z` 都被加 3.14；`velocity_smoother` 的 `max_velocity: [2.5,2.5,3.0]`（`nav2_params.yaml:569`）是在**平滑器出口**限的，`fake_vel_transform` 在**它之后**，所以**限幅对偏置无效** | 链路顺序见 `navigation_launch.py:245-248`（smoother 出 `cmd_vel_nav2_result`）→ `nav2_params.yaml:159-160`（`fake_vel_transform` 进 `cmd_vel_nav2_result` 出 `cmd_vel`） |
| **控制器本身还关掉了旋转** | `FollowPath: enable_rotation: false`（`nav2_params.yaml:358`）——控制器不自转，但下游硬加 3.14 ⇒ **唯一被保证存在的角速度就是这 3.14** | `nav2_params.yaml:358` |
| 底盘侧把 `cmd_vel` 当最终指令 | 没有任何下游再减去 `spin_speed_`；`grep -rn "spin_speed" ` 在 pb2025 内只命中 `fake_vel_transform` 自身 | 由 §2 的出口清单可见 |
| 该设计的上游意图是"云台自旋扫描时让规划器看到稳定的 yaw" | `README.md:5`、`fake_vel_transform.cpp:162-163` 注释 | 意图合理，但实现把"参考系旋转"与"输出指令偏置"混成了一个量 |

### 1.4 同一文件里的三个附带缺陷（都已定位）

| # | 缺陷 | 位置 | 说明 |
| --- | --- | --- | --- |
| **D1** | `current_robot_base_angle_` **未初始化** | 声明 `fake_vel_transform.hpp:77`：`double current_robot_base_angle_;`（**无初值**）；首次使用 `fake_vel_transform.cpp:143`（50 Hz 定时器，`:76-77` 在构造函数里就创建）与 `:102` | 定时器可能在收到第一帧 odom 之前就触发 ⇒ 读**不确定值**，TF 里 `q.setRPY(0,0,-x)` 发布一个垃圾旋转。UB（未定义行为），不是"大概是 0" |
| **D2** | `latest_cmd_vel_` 是 `SharedPtr` **拷贝**，非值 | `hpp:76`、`cpp:105,126` | 跨回调持有共享指针；`ApproximateTime` 队列 100 会放大延迟，`syncCallback` 里用的可能是较旧的速度 |
| **D3** | `odometryCallback` 的赋值被超时门控 | `fake_vel_transform.cpp:88-90`（`if (now - last_controller_activate_time_ > 0.5) current_robot_base_angle_ = getYaw(...)`），注释 `:87` 自认 "NOTE: Haven't synced with local_plan" | 控制器活跃期间**拒绝更新** yaw ⇒ `publishTransform()` 用旧 yaw 发布 `gimbal_yaw → gimbal_yaw_fake`，与真实底盘脱节 |

### 1.5 证据等级说明

- §1.1–§1.4 的全部结论都是**代码级**（`CONFIRMED`）。**没有任何一行是推测。**
- **未被验证的是"这 3.14 在赛场上真的生效了"**：需要现场 `ros2 topic echo /cmd_spin`（确认无发布者）
  + `ros2 topic echo /cmd_vel_nav2_result` 与 `/cmd_vel` 的 `angular.z` 成对采样（确认差恒为 3.14）。
  这一项本轮**未做**（只读审计，未启动系统），状态 `NOT_VERIFIED`，缺的是**一份成对的 topic 采样记录**。
- 旧导航 B（`legbot_3D_Nav`）**没有** `fake_vel_transform`（`grep -rn fake_vel_transform /data/workspace/legbot_3D_Nav` 0 命中），
  该问题只存在于 pb2025 栈。

---

## 2. 「Nav2 不同运行模式下速度出口不统一」核实

### 2.1 结论：**确认存在**（`CONFIRMED`）。共 11 处速度出口，分布在三套栈。

### 2.2 出口清单

#### A. pb2025 / Nuwa 机器人栈（`nuwa_robotics/third_party/pb2025_ws/src/pb2025_sentry_nav/`）

| # | 出口 | 话题 | 消息 | 发布位置 | 是否经过 smoother / fake_vel_transform | 备注 |
| --- | --- | --- | --- | --- | --- | --- |
| A1 | `controller_server` | `cmd_vel_controller` | `Twist` | launch remap `navigation_launch.py:181`（非组合）/ `:292`（组合） | **经过**（→ smoother） | 控制器本体出口 |
| A2 | `velocity_smoother` | `cmd_vel_nav2_result` | `Twist` | launch remap `navigation_launch.py:246-247` / `:333-334` | **经过**（是链路中间件） | 唯一的限幅点：`max_velocity: [2.5,2.5,3.0]`、`velocity_timeout: 1.0`（`nav2_params.yaml:569-576`） |
| A3 | `fake_vel_transform` | `cmd_vel` | `Twist` | `fake_vel_transform.cpp:52`（publisher）+ `:103`（P1 直通）+ `:133`（P2 同步） | **它就是变换器** | 叠加 `spin_speed_`（§1） |
| A4 | **`behavior_server`（恢复行为）** | **`cmd_vel`（直写，无 remap）** | `Twist` | `navigation_launch.py:203-212` **无 `remappings=`** ⇒ 用 nav2 默认话题 `cmd_vel` | **绕过** smoother **和** fake_vel_transform | 事故点：恢复行为（`spin`/`backup`/`drive_on_heading`/`assisted_teleop`/`wait`，`nav2_params.yaml:528`）输出的速度是**在 `gimbal_yaw_fake` 系下**（`nav2_params.yaml:541 robot_base_frame: gimbal_yaw_fake`）却被直接当底盘指令；且**没有**自转偏置补偿，与 A3 的输出语义不一致 |
| A5 | `pb_nav2_behaviors/BackUpFreeSpace` 插件 | 同 A4 的 `vel_pub_` | `Twist` | `pb_nav2_plugins/src/behaviors/back_up_free_space.cpp:158` `vel_pub_->publish(...)`；`twist_x_` 在 `:94` 由 `cos(best_angle)*command->speed` 算 | 同 A4 | 自研插件，行为同 A4 |
| A6 | `pb_teleop_twist_joy`（遥控） | `cmd_vel`（可 remap 到 `joy_vel`） | `Twist` **或** `TwistStamped` | `pb_teleop_twist_joy.cpp:67`（Stamped）/ `:69`（Twist）创建；发布 `:169` / `:173`；remap 在 `joy_teleop_launch.py:107`、`pb_teleop_twist_joy_launch.py:80` | **绕过** | `robot_base_frame: gimbal_yaw`（`nav2_params.yaml:581`），与 A4 用的 `gimbal_yaw_fake` **不同帧**；`use_stamped` 分流（`Twist` 与 `TwistStamped` 二选一）意味着遥控侧**可能不带时间戳** |
| A7 | `bt_navigator` | `cmd_vel_nav2_result`（remap） | （声明了 remap，但 BT navigator 自身不发速度） | `navigation_launch.py:222-224` / `:312` | 名义经过 | **配置噪声**：这个 remap 无对应 publisher，属于"看起来有出口"的假象，会误导出口审计 |

#### B. legbot_3D_Nav / 四足 GO2（ROS 1，`legbot_3D_Nav/src/`）

| # | 出口 | 话题 | 发布位置 | 备注 |
| --- | --- | --- | --- | --- |
| B1 | `ego_planner/traj_server` | `/cmd_vel` | `ego_planner/algorithm/plan_manage/src/traj_server.cpp:387`（`advertise<Twist>("/cmd_vel", 50)`） | 轨迹跟随 |
| B2 | `scan_planner/scan_go2_cmd_adapter` | `/cmd_vel` | `scan_planner/algorithm/plan_manage/src/go2_cmd_adapter.cpp:569`（`advertise<Twist>("/cmd_vel", 20)`）；发布 `:196`（`publishStop`）、`:217`（`publishSmooth`） | 扫描规划器 |
| B3 | 两个 launch 都 remap 到**同一个** `/cmd_vel` | —— | `legbot_bringup/launch/ego.launch.py:42`（`('/cmd_vel', cmd_vel_topic)`，默认 `/cmd_vel`）；`legbot_bringup/launch/scan.launch.py:135`（`('/cmd_vel','/cmd_vel')`） | **B1 与 B2 若同时启动就在同一话题上抢写**，无仲裁 |
| B4 | 底盘/RL 侧的消费点 | `/cmd_vel` | **本仓库内未找到订阅者**（`grep -rn "Twist" rl_quadruped_controller/` 0 命中；`grep -rn cmd_vel gz_quadruped_hardware/` 0 命中） | `NOT_VERIFIED`：消费侧不在被审仓库内，见 §2.4 |
| B5 | 符号约定翻转的隐患 | —— | `go2_description/config/robot_lab/config.yaml:33-36`：注释说明导出策略的 yaw 约定与 REP-103 相反，用 `commands_scale: [2.0, 2.0, -0.25]` 的**负 scale** 在观测侧修正 | **唯一一处"负 yaw"**：一旦有别的路径跳过这个 scale，方向就反了 |

#### C. R7 视觉/伺服栈（`nvwa_vision/src/custom/`）

| # | 出口 | 话题 | 消息 | 发布位置 | 备注 |
| --- | --- | --- | --- | --- | --- |
| C1 | `meic_vision_servo` | `/nuwa/br/cmd_vel_logo` | `geometry_msgs/Twist` | publisher 创建 `servo_node.cpp:260`；发布 `servo_node.cpp:1015-1018` | yaml：`servo.yaml:55` `twist: /nuwa/br/cmd_vel_logo` |
| C2 | `meic_vision_servo` | `/nuwa/br/cmd_vel_servo` | `meic_vision_msgs/ServoVelocity`（含 `engaged`/`state`/`seq`） | publisher 创建 `servo_node.cpp:259`；发布 `servo_node.cpp:1000-1013` | yaml：`servo.yaml:54`；`header.frame_id = "base_link"`（`servo_node.cpp:1002`） |
| C3 | `meic_vision_servo` | **串口帧（struct 模式）** | 二进制 `SendData`，`magic = kSendMagic = 0x5A`（`usart.hpp:86`） | `servo_node.cpp:1027-1063`（`usart_.send(frame, ...)` 在 `:1055`） | **这一路完全绕过 ROS**，直接驱动下位机；`serial.mode` 默认 `struct` |
| C4 | `meic_vision_servo` | **串口帧（framed 模式）** | 二进制，帧头 `0xAA 0x55` + `CRC16`，`Cmd::kVelocity = 0x20` | `servo_node.cpp:1065-1085`（`serial::encode_velocity` 在 `:1083`）；协议文档在 `serial_protocol.hpp:1-18` | 与 C3 **互斥**（`:1026` 注释要求 struct 分支必须 `return`，否则两种格式混流） |
| C5 | `meic_logo_pnp/scripts/logo_target_pub.py` | `/nuwa/br/cmd_vel_logo`（**与 C1 同一话题**） | `geometry_msgs/Twist` | publisher 创建 `logo_target_pub.py:130`；发布 `:250-253` | 默认话题来自 `logo_control_logic.py:50`。文件头 `:13-16` 自称"发 proposal 不发 cmd_vel，直接发就是绕过仲裁器"，**但它确实在发 `Twist`，且与 C1 同话题** ⇒ 两个发布者抢同一出口 |
| C6 | `meic_vision_detector`（主感知节点） | **无** | —— | `grep -rn "create_publisher.*Twist\|cmd_vel" detector/src/` **0 命中** | ✅ 符合 AGENTS.md §4「视觉包不发速度」 |
| C7 | `nuwa_mission_runner`（任务层） | **无** | —— | 有专门的**反向**单测：`test_node_wiring.cpp:236-239` 断言 `/nuwa/br/cmd_vel_servo` 与 `/nuwa/br/cmd_vel_logo` **不在**该节点的订阅列表里 | ✅ 这是"用测试钉死边界"的正确做法，新工程应照抄 |

### 2.3 仲裁器存在吗？

**存在一个类，但没有接线。**

| 项 | 证据 |
| --- | --- |
| 接口与优先级定义 | `meic_vision_servo/include/meic_vision_servo/velocity_arbiter.hpp:1-66`：优先级 `ESTOP(0) > REMOTE(1) > ALIGN(2) > NAV(3)`（`:9,21-27`） |
| 实现 | `meic_vision_servo/src/velocity_arbiter.cpp`：`resolve()` 从高到低找第一条未过期请求（`:34-61`）；`estop` 直接零速（`:37-40`）；超时 `request_timeout_s = 0.5`（`hpp:61`） |
| 单测 | `test/test_velocity_arbiter.cpp`：`HigherPriorityWins`(:38)、`EstopOverridesEverything`(:52)、`StaleRequestFallsThrough`(:65)、`NoRequestMeansZeroSpeed`(:78) —— 4 例 |
| **是否被节点使用** | **否**。`grep -in arbiter servo_node.cpp servo_node.hpp` **0 命中**；全仓 `VelocityArbiter` 只出现在 `velocity_arbiter.hpp/.cpp`、`CMakeLists.txt:90,305-306`、`test_velocity_arbiter.cpp`、`chassis_align.hpp:3`（注释）、以及两份**路线图文档**（`docs/Nuwa_大小脑架构_个人设计与实施路线.md:189`、`docs/codex_task_prompt_m9_m11.md:96`） |
| **因此** | **R7 的"唯一速度出口"只存在于文档与单测里**，运行时并不存在。状态：`NOT_IMPLEMENTED`（有类无接线），不是 `MIGRATED` |

### 2.4 未找到的部分（`NOT_VERIFIED`）

| 缺什么 | 找过哪里 | 怎么补 |
| --- | --- | --- |
| legbot 四足底盘的 `cmd_vel` **消费者** | `legbot_3D_Nav/src/rl_quadruped_controller/**`（`grep Twist` 0 命中）、`gz_quadruped_hardware/**`、`hardware_unitree_sdk2/**`、`legbot_runtime/**`、`/data/workspace/stm32` 未纳入本轮 | 在实机上 `ros2 topic info /cmd_vel -v`（ROS1 用 `rostopic info`）列出订阅者；或在 MCU 侧确认串口速度帧的解析方 |
| pb2025 底盘侧是否还有第二个 `cmd_vel` 订阅者 | `pb2025_ws/src/` 全量 `grep cmd_vel`（结果见 §2.2 表 A） | 实机 `ros2 topic info /cmd_vel -v` |
| `cmd_spin` 是否真有发布者 | `pb2025_ws/src/` 全量 `grep cmd_spin` → 只有 `fake_vel_transform` 的订阅与 yaml 配置；**无发布者**（这也是 §1 的 3.14 无人覆盖的直接原因） | 实机 `ros2 topic info /cmd_spin` |
| 3.14 偏置是否在现场真的生效 | 未采样 | 成对采样 `/cmd_vel_nav2_result` 与 `/cmd_vel` 的 `angular.z`，见 §1.5 |

---

## 3. 新工程的仲裁规则建议（唯一出口）

### 3.1 唯一出口的定义

**唯一允许写速度的节点**：`nvwa_br/nvwa_br_navigation/velocity_arbiter`。

| 规则 | 内容 |
| --- | --- |
| **R0（结构性）** | 除该节点外，**任何**包不得出现 `create_publisher<Twist*>` / `advertise<Twist*>` / 直接写串口速度帧。用**编译期或 CI 期**的 grep 门禁守住：`grep -rn "create_publisher<geometry_msgs::msg::Twist" nvwa_* \| grep -v velocity_arbiter` 必须为空。R7 的 `test_node_wiring.cpp:236-239` 是这条的样板 |
| **R1（入口唯一）** | 所有速度源只能发**请求**消息 `VelocityRequest{speed_source, stamp, vx, vy, wz, ttl, seq}`，不得发 `Twist` |
| **R2（出口唯一）** | 只有 `velocity_arbiter` 发布 `/cmd_vel`（或底盘串口帧）。**其他话题名一律禁止**（R7 现状有 `cmd_vel_logo` + `cmd_vel_servo` + 两套串口帧，见 §2.2 表 C） |

### 3.2 优先级（数值越大越优先）

| 优先级 | 源 | 抢占行为 | 依据 |
| --- | --- | --- | --- |
| **100** | `safety`（急停 / 碰撞 / 失联） | **无条件**抢占，立即输出零速并锁定，直到显式 `release` | AGENTS.md §4「`safety` 优先级永远最高」 |
| **80** | `remote`（遥控） | 抢占 `align` / `nav`；需要 `enable` 按钮状态 | 人工介入优先于自主 |
| **60** | `align`（视觉伺服 / 对位） | 抢占 `nav`；只在对位 Action 处于 `RUNNING` 时有效 | AGENTS.md §4「视觉伺服只发请求」 |
| **40** | `nav`（Nav2） | 最低；只能在没有更高优先级有效请求时生效 | —— |
| **0** | 无请求 | 输出零速、`engaged=false` | 见 R4 |

- **优先级上限**：任何源不得声明 `> 100`；`safety` 由仲裁器内部产生，**不通过话题入口**（防伪造）。
- **同优先级冲突**：后到者覆盖先到者，但必须在日志里记 `preempted_by_same_priority`。

### 3.3 超时（TTL，逐源独立）

| 源 | `ttl` | 到期行为 | 理由 |
| --- | --- | --- | --- |
| `safety` | **无 TTL** | 只能显式 `release` | 急停不允许"自己过期解除" |
| `remote` | **0.3 s** | 立即降级给下一优先级 | 摇杆松手 300 ms 内必须停 |
| `align` | **0.5 s** | 降级；并上报 `ALIGN_STALE` | 与 R7 `request_timeout_s = 0.5`（`velocity_arbiter.hpp:61`）一致 |
| `nav` | **0.5 s** | 降级；并上报 `NAV_STALE` | Nav2 `velocity_timeout: 1.0`（`nav2_params.yaml:576`）在**上游**，仲裁器这层更紧是故意的：宁可停也不要旧速度 |

- 超时判定用**同一个时钟**（`node->get_clock()`），并显式记录 `use_sim_time` 的实际取值。
  **禁止**像 `fake_vel_transform` 那样混用 `rclcpp::Clock()` 与 `get_clock()`（§1.2）。
- 所有内部计时基于 `stamp`（源声明时刻），不是收到时刻；收到时刻另存 `received_at` 用于诊断。

### 3.4 显式释放（`release`）

| 规则 | 内容 |
| --- | --- |
| 每个源必须**主动**发 `release` 才能让出控制权 | 没发 `release` 就只靠 TTL ⇒ 记 `released_by_timeout=true`，区别于主动释放 |
| `safety` 的 `release` 必须是**显式、带原因、带日志**的服务调用 | 禁止"下一个请求自动覆盖急停"（R7 的 `VelocityArbiter::set_estop(false)` 只能由调用方显式调用，符合此规则） |
| `release` 后 | 该源的请求**必须从表中删除**，而不是置零——置零会让"零速请求"与"没有请求"不可区分 |

### 3.5 取消确认（`cancel ack`）

| 规则 | 内容 |
| --- | --- |
| 抢占发生时，被抢占的源必须收到**取消通知**并回 `ack` | 状态机：`PREEMPT_REQUESTED → CANCELLING → INTERRUPTED`（与 AGENTS.md §7 一致） |
| 仲裁器在收到 `ack` 前，**继续输出被抢占源的最后一帧速度**（而不是立刻跳变） | 给上层一个可预期的减速窗口；但**上限 100 ms**，超时则强制切换并记 `ACK_TIMEOUT` |
| `ack` 超时 ⇒ 记 `preempt_unconfirmed` 事件，**不阻塞**仲裁器 | 呼应 AGENTS.md §7「订阅回调里禁止等 Nav2 取消」 |
| 恢复（`RESUMING`）时恢复的是**任务目标与逻辑状态**，不是旧 `cmd_vel` | AGENTS.md §7 明文要求 |

### 3.6 `safety` 抢占（最高优先，独立通路）

| 规则 | 内容 |
| --- | --- |
| `safety` **不经过** `VelocityRequest` 话题，由仲裁器**直接订阅**硬件/看门狗信号，或由独立的安全节点**进程内**调用 | 防止任何 ROS 话题上的伪造 |
| 触发后**同一周期**输出零速（`vx=vy=wz=0`），**不走平滑、不走限幅、不做坐标变换** | 与 `fake_vel_transform` 的"零速也加 3.14"形成直接对比（§1.3） |
| 触发后**必须**同时向底盘发一条"制动/失能"标志（R7 的 `flags bit0 engaged` 机制，`servo_node.cpp:1034` 是正面样板） | 让下位机也能独立判断 |
| `safety` 生效期间，**所有**其他源请求被接受但**不生效**，并逐条记 `suppressed_by_safety` | 便于事后归因 |
| 看门狗：仲裁器自身 200 ms 内没有 `resolve()` 调用 ⇒ 内部产生 `safety` 触发 | 防仲裁器自己卡死 |

### 3.7 日志字段（每条输出一行，结构化）

| 字段 | 类型 | 含义 |
| --- | --- | --- |
| `t_stamp` / `t_received` / `t_processed` | float s | **三分离**时间戳（AGENTS.md §3.2），禁止用 `t_processed` 冒充满 `t_stamp` |
| `active_source` | enum | `safety` / `remote` / `align` / `nav` / `none` |
| `out_vx` / `out_vy` / `out_wz` | double | 最终输出 |
| `engaged` | bool | 是否有有效请求（`false` 时三速度必为 0） |
| `reason` | enum | `OK` / `ESTOP` / `TTL_EXPIRED` / `RELEASED` / `PREEMPTED` / `ACK_TIMEOUT` / `WATCHDOG` / `NO_REQUEST` |
| `preempted_source` | enum | 本次抢占的**被**抢占源（`none` 表示无） |
| `requests[]` | array | 每个源的 `{priority, age_s, ttl_s, valid, suppressed_reason}` —— **要能一眼看出"谁被谁压住了"** |
| `clamp` | object | `{limited: bool, before: (vx,vy,wz), after: (vx,vy,wz), limit_source}` —— 限幅必须留痕 |
| `tf_used` | object | 若做了坐标变换：`{source_frame, target_frame, tf_stamp, age_s}`（防"用最新 TF 转旧帧"） |
| `seq` | uint32 | 单调递增，便于对账漏帧 |
| `use_sim_time` | bool | 时钟模式，事故复盘第一问 |

**禁止的日志写法**：只打最终速度而不打 `active_source` 与 `preempted_source`（R7 的 `last_published_vx_/wz_` 只记了两个数，
`servo_node.cpp:1020-1021`，事后无法归因）。

### 3.8 与旧链路的对接（迁移期口径）

| 旧 | 新 | 状态 |
| --- | --- | --- |
| `cmd_vel_controller → velocity_smoother → cmd_vel_nav2_result` | 保留（Nav2 内部的限幅应由 smoother 负责） | `MIGRATED` |
| `fake_vel_transform`（`cmd_vel_nav2_result → cmd_vel`，含 `spin_speed_` 叠加） | **替换为** `velocity_arbiter` 的 `nav` 源入口；`spin_speed` 概念改为"参考系偏置"，由 `nav` 源在**进入仲裁器之前**自行换算，**不得**在出口处加 | 待迁移。**迁移前必须先把 `init_spin_speed` 置 0 并验证停车** |
| `behavior_server` 直写 `cmd_vel`（无 remap） | 必须 remap 到 `cmd_vel_nav2_result`（或新的 nav 源话题），并显式把 `robot_base_frame` 统一 | **必修**（§2.2 A4） |
| `pb_teleop_twist_joy` 直写 `cmd_vel` | 改为写 `remote` 源请求 | **必修**（§2.2 A6） |
| `cmd_vel_logo` / `cmd_vel_servo` / 两套串口帧 | 全部收口为 `align` 源请求；串口只由仲裁器发 | **必修**（§2.2 C1–C5） |

---

## 4. 必须用仿真或禁能硬件验证的用例

> 「禁能硬件」= 拔掉电机供电 / 抬离地面空转 / 串口回环、底盘驱动设为 `mock`。
> 每条都必须能在**不伤害人和设备**的前提下触发。判据一律给数值。

| # | 用例 | 目的 | 前置条件 | 判据 |
| --- | --- | --- | --- | --- |
| **U1** | **零速输入 → 零速输出**（回归 `fake_vel_transform` 的 `+3.14`） | 证明"停车指令不会被翻译成自转" | 仿真（`simulation/nav2_params.yaml`）或底盘抬离地面；`init_spin_speed` 从 3.14 改为 0 与保持 3.14 各跑一次 | 发 `Twist()` 全零：① 改 0 时 `/cmd_vel.angular.z` 恒为 **0 ± 1e-9**；② 保持 3.14 时**必须复现** `\|angular.z\| ≈ 3.14`。**只有 ② 复现了，才证明这条缺陷判断正确**；② 不复现则本审计的 §1 结论需修正 |
| **U2** | **自转偏置不越过限幅** | 证明 smoother 的 `max_velocity` 挡不住下游偏置 | 同 U1，`init_spin_speed=3.14` | 采 30 s：`/cmd_vel_nav2_result` 的 `\|angular.z\| ≤ 3.0`（`nav2_params.yaml:569`）**且** `/cmd_vel` 的 `\|angular.z\|` 出现 `> 3.0` 的样本 ⇒ 判"限幅失效"。若 `/cmd_vel` 从未超过 3.0，说明另有下游限幅，需重新定位 |
| **U3** | **恢复行为绕过的证明** | 证明 `behavior_server` 直写 `cmd_vel` | 仿真；构造一次必然触发恢复的导航（目标点在障碍内） | `ros2 topic echo /cmd_vel` 在恢复期间**有数据**，而同时 `/cmd_vel_nav2_result` **无对应数据**（时间窗内条数差 ≥ 1）⇒ 判"绕过成立" |
| **U4** | **遥控抢占必须优先于导航** | 证明人工介入能压住自主 | 仿真；Nav2 正在 `FollowPath` | 按遥控 `enable` 键发 `vx=0.2`：① `/cmd_vel` 在 **100 ms** 内切到遥控值；② 仲裁器日志 `active_source=remote`、`preempted_source=nav`；③ 松开 `enable` 后 **300 ms**（`remote` 的 TTL）内输出归零或降级到 nav |
| **U5** | **`safety` 抢占零延迟且不被覆盖** | 证明急停语义最强 | 仿真或禁能硬件；导航 + 遥控同时在发速度 | 触发急停：① `t_safety → t_zero` **≤ 20 ms**（一个 50 Hz 周期）；② 急停期间持续发 `nav`/`remote` 请求 5 s，输出**恒为 0**；③ 每个被压制的请求都出现在 `requests[]` 且 `suppressed_reason=ESTOP`；④ 只有显式 `release` 后才能恢复 |
| **U6** | **TTL 超时降级（逐源）** | 证明"失联就停"而不是"沿用旧速度" | 仿真；`align` 源在发速度 | 停发 `align` 请求：① 0.5 s 后输出不再来自 `align`；② 日志 `reason=TTL_EXPIRED`；③ 若此时无更高优先级请求，输出 `engaged=false` 且三速度全 0（**不是**沿用最后一帧） |
| **U7** | **取消确认不阻塞** | 证明抢占不需要等对端 ack | 仿真；让 `align` 源故意不回 ack | 抢占发生后：① 仲裁器**继续正常运行**（后续 1 s 内 `resolve()` 调用次数 ≈ 频率×1 s，无卡顿）；② **100 ms** 后强制切换并记 `ACK_TIMEOUT`；③ 记 `preempt_unconfirmed` |
| **U8** | **唯一出口门禁（静态）** | 证明结构上不可能有第二个出口 | 无需硬件，纯 CI | `grep -rn "create_publisher<geometry_msgs::msg::Twist\|advertise<Twist" nvwa_* \| grep -v velocity_arbiter` **输出为空**；`grep -rn "cmd_vel" nvwa_*/config nvwa_*/launch` 中除仲裁器外**无发布者** |
| **U9** | **帧一致性：速度请求的 frame 与输出 frame 相同** | 证明不会重演 `gimbal_yaw` vs `gimbal_yaw_fake` 的混用 | 仿真 | 每个源请求带 `frame` 字段；仲裁器拒绝 `frame != base_link` 的请求并记 `FRAME_MISMATCH`。判据：混合注入 `base_link` 与 `gimbal_yaw` 两种请求，**只有** `base_link` 的被放行 |
| **U10** | **`UNKNOWN` 不被当作 0** | 证明传感器/定位不可用时不会静默直行 | 仿真；故意让 `map→base_link` 停发 | ① `nav` 源请求必须被标 `valid=false` 或直接不发；② 仲裁器输出 `engaged=false` + `reason=NAV_STALE`；③ **禁止**出现"定位丢了但车继续按最后速度走" |

**U1 是本次审计最关键的一条**：它是唯一能**反过来证伪**本审计 §1 结论的实验，
必须在写进 `docs/acceptance/acceptance_matrix.md` 之前先跑。若 U1-② 没能复现 3.14 偏置，
说明 `nav2_params.yaml:162` 的 `3.14` 在实际启动路径上被覆盖了（例如 launch 传了别的 params 文件），
此时 §1 的结论应降级为 `NOT_VERIFIED` 并补充"实际生效参数值"的证据。

---

## 5. 结论

1. **`fake_vel_transform` 的默认自转偏置叠加 = `CONFIRMED`**：`fake_vel_transform.cpp:152` 无条件 `angular.z += spin_speed_`，
   而 `init_spin_speed` 在 reality/simulation 两份 `nav2_params.yaml` 里都是 **`3.14` rad/s**，
   `cmd_spin` 话题**没有任何发布者**，因此该偏置**永久生效**。最严重的后果是**零速直通分支（`:96-103`）把"停车"变成"以 3.14 rad/s 自转"**。
   附带三个缺陷：`current_robot_base_angle_` 未初始化（`hpp:77`，UB）、`latest_cmd_vel_` 跨回调共享指针、
   超时判定与 TF 用两套时钟。
2. **速度出口不统一 = `CONFIRMED`**：共 **11 处**出口。其中 `behavior_server`（`navigation_launch.py:203-212` **无 remap**）与
   `pb_teleop_twist_joy`（`pb_teleop_twist_joy.cpp:67,69`）**绕过** smoother 与 fake_vel_transform 直写 `cmd_vel`；
   R7 侧 `servo_node.cpp` 一个节点就有 **4 条**速度出口（`cmd_vel_logo` / `cmd_vel_servo` / struct 串口 / framed 串口），
   且 `logo_target_pub.py:130` 与 `servo_node.cpp:260` **同写 `/nuwa/br/cmd_vel_logo`**。
   legbot 侧 `traj_server.cpp:387` 与 `go2_cmd_adapter.cpp:569` **同写 `/cmd_vel`**，两个 launch 都指向同一话题。
3. **R7 的 `VelocityArbiter` 只有类、单测和文档，没有接线**（`grep -in arbiter servo_node.cpp` 0 命中）⇒
   AGENTS.md §4 写的"唯一 `cmd_vel` 出口是 `velocity_arbiter`"**当前不成立**。状态 `NOT_IMPLEMENTED`。
   新工程的第一件事是**把这个类接上**，第二件事是加 U8 的静态门禁把第二个出口堵死。
