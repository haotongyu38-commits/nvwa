# BR 速度接口梳理（交接 C 线）

> 本文只做**事实梳理与交接**，不改变上游导航算法，也不替 C 线做仲裁决定。
> 结论一句话：**BR 现在有三条速度通路，其中两条是断的。**

## 一、三条通路

| 话题 | 方向 | 生产者 | 消费者 | 帧 / 单位 |
|---|---|---|---|---|
| `/cmd_vel_nav2_result` | 上游 | `velocity_smoother`（Nav2 平滑后结果） | `fake_vel_transform` | `base_footprint_fake` / m·s⁻¹、rad·s⁻¹ |
| `/cmd_vel` | 中游 | `fake_vel_transform`（`output_cmd_vel_topic`） | `nvwa_br_usart` `usart_bridge` | `base_footprint` / m·s⁻¹、rad·s⁻¹ |
| `/nvwa/br/cmd_vel` | 旁路 | `nvwa_align_request_bridge`（仲裁器输出，20 Hz） | **无** | `base_footprint` / m·s⁻¹、rad·s⁻¹ |
| `/br/controller/cmd_vel_requested` | 下游 | **原来无**（本次由闸门补上） | `nvwa_br_serial` `serial_node` | `base_footprint` / m·s⁻¹、rad·s⁻¹ |

```
                    ┌──────────────────────────────┐
  Nav2 controller ──┤ /cmd_vel_nav2_result         │
                    └───────────┬──────────────────┘
                                │
                    ┌───────────▼──────────────┐
                    │ fake_vel_transform       │  帧修正 + 自转
                    │ (input→output)           │
                    └───────────┬──────────────┘
                                │ /cmd_vel
                    ┌───────────▼──────────────┐      ┌─────────────────────┐
                    │ nvwa_chassis_velocity_   │◀─────┤ /br/localization/   │
                    │ gate（本次新增）          │      │ health（聚合器发布） │
                    │ 零速闩锁/失效即零         │      └─────────────────────┘
                    └───────────┬──────────────┘
                    └───────────┬──────────────┘                 │
                                │ /br/controller/cmd_vel_requested│
                    ┌───────────▼──────────────┐                 │
                    │ nvwa_br_serial           │                 │
                    │ serial_node              │                 │
                    └───────────┬──────────────┘                 │
                                └──────────────┬─────────────────┘
                                               ▼
                                            STM32
```

## 二、发现的两个断点

### 断点 1：`/br/controller/cmd_vel_requested` 没有生产者

`serial_node` 订阅了它（`serial_node.cpp:67`），但**全仓库没有任何节点发布**。
也就是说这条通路一直是死的——`serial_node` 的 `telemetry_.vx/vy/wz` 永远来自默认值。

本次由 `nvwa_chassis_velocity_gate` 补上生产者，这条通路才真正通。

### 断点 2：`/nvwa/br/cmd_vel` 没有消费者

`nvwa_align_request_bridge` 以 20 Hz 把仲裁结果发布到 `/nvwa/br/cmd_vel`，
**全仓库没有任何节点订阅**。视觉对位请求（ALIGN 优先级）到不了底盘。

这说明"视觉不得绕开仲裁器抢方向盘"这条规定目前只做了一半：
请求确实进了仲裁器，但仲裁器的输出没人接。

## 三、`/cmd_vel` 上的两个真实缺陷（已修 / 已挡）

### 缺陷 1：自转速度 3.14 rad/s（已修）

`fake_vel_transform::transformVelocity()` 对**每一条**角速度做加法：

```cpp
aft_tf_vel.angular.z = twist->angular.z + spin_speed_;
```

配置里 `init_spin_speed: 3.14`，等于只要导航一给速度，底盘就额外自转 180°/s。
上游自己的 `simulation/nav2_params.yaml` 早就改成 `0.0` 并注明"车原地打转不走"。

**已改**：`nav2_params_br.yaml` 里 `init_spin_speed: 0.0`，并实测确认最终底盘
角速度与导航命令完全一致（额外自转 `+0.000000 rad/s`）。

顺带修了一个**静默无效参数**：配置里写的 `use_relative_base_footprint` 在源码中
不存在（真名 `use_relative_gimbal_yaw`），一直被忽略。BR 没有独立云台，
已显式设为 `false`，避免每帧 odom 都去做一次 `base_footprint <- base_footprint`
的自变换查询再抛异常兜底。

### 缺陷 2：历史非零速度重放（已挡）

`fake_vel_transform` 把最后一条非零速度缓存在 `latest_cmd_vel_`，在
`odom + local_plan` 同步回调里反复重发。**零速时只发一帧零，不清缓存**，
于是下一条同步回调把历史的非零速度又发一遍。

现场表现：车已经停了、导航已经取消了，底盘突然又走一下。

**已挡**：`nvwa_chassis_velocity_gate` 的放行权来自**导航命令本身**
（`/cmd_vel_nav2_result`），数值来自变换结果。导航命令为零就输出零，
无论上游重放什么。

## 四、闸门的安全语义（C 线需要知道的约定）

| 信号 | 语义 | 恢复条件 |
|---|---|---|
| `/nvwa/br/estop` (`Bool`) | `true` = 急停 | 显式 `false` |
| `/br/navigation/canceled` (`Bool`) | `true` = 导航已取消 | 显式 `false`（**电平语义**） |
| `/br/localization/health` (`LocalizationHealth`) | 只有 `state=2 GLOBAL_TRACKING` 才放行 | 状态回到 2 |
| 导航命令超时 | 300 ms 内没有新命令 | 新命令到达 |
| 变换超时 | 300 ms 内没有新变换 | 新变换到达 |

### 为什么取消用**电平**而不是"新命令自动解锁"

第一版写的是"取消之后来了新的非零命令就解锁"。真实图上一测就露：取消之后
Nav2 的在途命令还会继续到几帧，一看见非零就解锁，等于取消没生效。

现在只有任务层显式发 `false` 才恢复——它才知道"新目标已经受理"。
这与 AGENTS.md 的中断语义一致：**取消必须有异步 ack，恢复必须显式**。

### 幅值守恒检查

`fake_vel_transform` 只做绕 z 旋转，所以 `hypot(vx, vy)` 必须守恒、
`wz` 必须等于 `nav_wz + 期望自转`。不满足说明拿到的**不是当前这条命令**的
变换结果（多半是历史重放），一律拒绝（`TRANSFORM_MISMATCH` / `WZ_MISMATCH`）。

这条检查也会在自转参数配错时把车拦下——宁可停，也不能让底盘默默转起来。

## 五、交给 C 线的决定（未做，需要 C 线定）

1. **单一口径**：`usart_bridge`（吃 `/cmd_vel`）与 `serial_node`（吃
   `/br/controller/cmd_vel_requested`）**都在往 STM32 发速度**。哪一个是权威出口？
   两块板？还是同一块板的两个驱动？这决定闸门后面该接谁。
2. **`/nvwa/br/cmd_vel` 的消费者**：视觉对位输出目前无人订阅。C 线要么把它接进
   最终出口，要么明确"对位请求只走导航层"，二选一，不能悬着。
3. **仲裁位置**：`nvwa_velocity_arbiter`（ESTOP > REMOTE > ALIGN > NAV）已经实现，
   但只在 `nvwa_align_request_bridge` 内部生效。是否由 C 线把它提升为**全局唯一**
   仲裁点，决定上述三条通路如何收敛。
4. **STM32 协议**：本次不改二进制协议。若最终出口改了话题名，需要同步 C 线的
   固件侧约定。

## 六、本次验证（真实 ROS 图）

| 场景 | 期望 | 实测 |
|---|---|---|
| 自转速度为 0 时的底盘角速度 | 等于导航命令 | `+0.000000 rad/s` 额外量 ✅ |
| 非零命令 | 放行 | `vx=+0.600` ✅ |
| 导航取消 | 零 | `NAV_CANCELED`, `vx=+0.000` ✅ |
| 取消恢复 | 放行 | `PASS`, `vx=+0.600` ✅ |
| 定位 LOST / 无先验图 / 仅里程计 / 退化 | 零 | 四种原因分别拦截 ✅ |
| 导航命令超时 | 零 | `NAV_COMMAND_TIMEOUT` ✅ |
| 急停 / 急停解除 | 零 / 放行 | `ESTOP` → `PASS` ✅ |
| **上游重放历史非零速度** | **零** | 30 条样本全为 `+0.000` ✅ |

> 说明：零速命令发出后的第一条样本可能仍是上一条命令（闸门 20 Hz 定时器在途），
> 实测延迟 1 ms，远小于 300 ms 超时门限。这是发布周期固有延迟，不是漏放。

## 七、缺陷审计后的加固（A-01 / A-02 / A-03）

### A-01：健康状态本身会过期

第一版闸门只在**收到**健康状态时更新 `localization_state_`，`resolve()` 里却
从不看它有多老。后果：定位节点崩溃后，最后一条 `GLOBAL_TRACKING` 会一直留在
闸门里，Nav2 发多少就放多少——车在"以为自己知道在哪"的状态下继续跑。

现在补三条：

| 检查 | 拒绝原因 |
|---|---|
| 没收到过健康状态 | `LOCALIZATION_UNKNOWN` |
| 健康状态超过 `localization_timeout_s`（0.3 s） | `LOCALIZATION_STALE` |
| 时间戳超前于 now（> 50 ms） | `LOCALIZATION_TIMESTAMP_INVALID` |

第三条不是形式主义：超前时间戳会让 `now - stamp` 变负，"超时"判定**永远不成立**，
等于把 dead-man 开关短路。

### A-02：幅值守恒抓不到"同模长、不同方向"的重放

原来只检查 `hypot(vx, vy)` 守恒。但 `v1=(1,0)` 与 `v2=(0,1)` 模长都是 1，
运动方向却差 90°——若导航已切到 v2 而上游重放了 v1，幅值检查会放行一条
**方向完全错误**的速度。

补的是**旋转偏移连续性**：

```
offset = wrap(atan2(v_tf) - atan2(v_nav))     // = 底盘世界朝向
```

底盘朝向物理连续，20 Hz 下即使 3 rad/s 满速自转，一帧也才变 0.15 rad。
偏移一帧跳超过 `max_yaw_offset_jump_rad`（0.8 rad）只可能是拿到了另一条命令的
变换结果 -> `TRANSFORM_INCONSISTENT`。

配套还有三条：

- **控制权切换清历史**：急停/取消生效时清空导航与变换缓存，恢复后必须重新收命令；
- **故障后重授权**：任何安全故障解除后，必须在**解除之后**收到新的导航命令才放行
  （`AWAITING_REAUTH`），绝不拿故障前那条命令直接继续走；
- **拒绝非有限数与未来时间戳**：NaN/Inf 不写入状态（写入会让"零速"和"超时"
  检查同时失效），未来时间戳判 `*_TIMESTAMP_INVALID`。

### A-03：健康状态原来没有统一出口

| 节点 | 原来发到 | 谁在看 |
|---|---|---|
| `point_lio_adapter` | `/br/localization/health` | 12 个消费者 |
| `localization_watchdog` | `/br/localization/wd_health` | **只有自己** |

于是 Watchdog 明明从 TF 上看到全局定位漂了，它的结论**到不了**底盘速度闸门。

现在新增 `nvwa_localization_health` 聚合器，独占发布权威出口：

```
point_lio_adapter   -> /br/localization/health_odom ─┐
                                                       ├─> 聚合器 -> /br/localization/health
localization_watchdog -> /br/localization/wd_health ─┘
```

12 个消费者**一行都不用改**，自动拿到融合结论。融合规则：

1. 任一来源缺失/过期/时间戳非法 -> `UNINITIALIZED`（不知道 = 不可动）；
   少一个来源就下结论，等于自己骗自己；
2. 否则取**更坏**的那个状态（严重度 `GLOBAL_TRACKING < DEGRADED < ODOM_ONLY
   < UNINITIALIZED < LOST`），越界状态归一化为 `LOST`；
3. 不确定性：任一来源是 NaN 就传播 NaN，否则取较大值——未知不能被"另一条
   看着还行"平均掉。

### A-04：未知不确定性不得填零

两处生产者在拿不到协方差时都写了 `0.0f`，注释还写着"填 0 表示未知"。
但下游（`mission_generator` / `tower_clearance_node`）的判定是
`isfinite(std) && 0 <= std <= 0.05`——**0 会被当成"完美精度"放行**，
而实际是"从未测量"。

现在两处都改成 `quiet_NaN()`，下游的 `isfinite` 检查自然拒掉，
`tests/localization/test_health_uncertainty.py` 静态守住这条（谁改回 0.0 就红）。
