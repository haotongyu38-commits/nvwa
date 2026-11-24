# 远端协作者工作审查（main @ 3f55169）

> 审查时间：2026-11-23　审查范围：`origin/main` 全部 14 次提交、4 个包、6 个测试文件、2 条 CI。
> 结论口径：**保留 / 需改 / 冲突** 三档，全部给证据行号。不用"看起来没问题"。

## 0. 总评

远端是一份**诚实的最小实现**：4 个包（`nvwa_common` / `nvwa_interfaces` / `nvwa_br_monitor` / `nvwa_tr_assist`），
纯 Python 算法 + ROS 2 节点，612 行实现 / 172 行测试，2 条 CI。

值得肯定的三件事（先说好的）：
1. `docs/STATUS.md` 明确写"GitHub CI success does NOT prove ROS Humble colcon build or hardware timing" —— 没有把 CI 绿当成硬件可用，符合 AGENTS.md §0。
2. 测试全是真断言，**没有一个 `assert True`**（`tests/test_core.py:8-22`、`tests/test_advanced.py:10-39`）。
3. 失效安全做得对：`site_tf.py:16-22` 在场地 YAML 缺失时**不发任何假坐标**；`field_geometry.yaml` 的 `tower_sites: []` 是诚实的空占位。

## 1. 保留（不改）

| 项 | 证据 | 说明 |
|---|---|---|
| 中断的异步取消语义 | `interrupt.py:37-44` | `cancelled_and_stopped()` 只允许在取消确认后调用，且明确"old Nav2 goals and velocities are discarded"——与工作书 §7 一致 |
| 修复失败 fail-closed | `interrupt.py:64-70` | `repair_failed()` → `FAULT` 且 `task=None`，绝不带病恢复原目标 |
| 多事件排队顺序 | `interrupt.py:46-53` + `tests/test_interrupt_queue.py:5-18` | 先处理完所有待处理变更再恢复原任务，用例覆盖 |
| 塔事件滞回 | `tower.py:56-65` | 连续 N 帧确认 + `latched` 抑制事件风暴，用例 `test_advanced.py:28-39` |
| 参考快照只在验证完成后写 | `tower.py:31-37` | `finish()` 注释明确"Call only once a human/BT verifies placement success" |
| 观测帧/静态帧分离 | `tower_monitor.py:53-54,69,78-79` | 固定塔位走 `/tf_static`，观测走动态 TF——符合 AGENTS"Tower fixed sites -> /tf_static; detected -> dynamic" |
| 只发事实不发指令 | `tower_monitor.py:2-5` | 文件头明确"never sends a chassis/motor/arm command" |
| 场地先验校验 | `site_frames.py:8-19` | 站点数≠8、id 越界、id 重复、非有限值全部抛错 |

## 2. 需改（我已在合并分支上改，逐条可追）

### R-01【必须】`tower_NN_reference` 被改成 `tower_%02d_reference_v%d`，frame 名带版本号

- 证据：`tower_monitor.py:68` `immutable_frame="tower_%02d_reference_v%d" % (msg.tower_id,version)`
- 问题：每完成一次建塔就多一个 frame（`tower_03_reference_v1`、`_v2`…）。TF 树只增不减，
  下游（行为树/标定/录制回放）无法静态引用，且老 frame 永远留在树里 = 内存与排查负担。
- 工作书规定身份名是 `tower_NN_reference`（固定）。
- 处理：frame 名固定为 `tower_NN_reference`，版本号进消息字段（`TowerEvent.current_version` 已有）。
  见 `nvwa_common/nvwa_tracking/include/nvwa_tracking/tower_registry.hpp:20-25`。

### R-02【必须】事件通道只有 ID 去重，缺工作书 §7 的三道保护

- 证据：`interrupt.py:29-35` 只做 `if event_id in self.seen`，没有滞回/冷却/优先级。
- 问题：单帧噪声事件会立刻触发取消（塔注册表有 `required_frames` 滞回，事件通道没有）；
  修复后立刻再抖会形成"取消—修复—再取消"循环；两个事件同时到达时按 FIFO，低优先级会挡高优先级。
- 处理：新增 `nvwa_br/nvwa_br_mission/nvwa_event_manager`（纯 C++17，10 用例）：
  去重窗口 / 滞回 N 帧 / 修复冷却 / 优先级上限四道保护，且区分"去重窗口"与"过期窗口"
  （混用会让正常连续帧被清零，这个坑已经踩过并写进 `NVWA-NEW-004` 的踩坑记录）。

### R-03【必须】`FAULT` 状态下仍接受新事件，且队列无上限

- 证据：`interrupt.py:29-35` 没有 mode 检查，`self.events` 无 `maxlen`。
- 问题：故障后调用方仍在 `event()` 入队，永远没有消费者 → 内存缓慢泄漏，且掩盖"故障已发生"。
- 处理：`EventInterruptManager` 对非 RUNNING 状态只计数不入队，`max_pending` 上限 + 按优先级淘汰最低项。

### R-04【应改】`repair_verified()` 里 `self.mode="READY"` 是不可达死状态

- 证据：`interrupt.py:54-62`，`READY` 之后立刻被 `RUNNING`/`IDLE` 覆盖。
- 问题：`start()` 允许从 `READY` 启动（`interrupt.py:24`），但没有任何路径能停在 `READY`——
  看似有个状态实际不存在，读代码的人会以为有"就绪"语义。
- 处理：状态机收敛为 `RUNNING→PREEMPT_REQUESTED→CANCELLING→INTERRUPTED→RESUMING→RUNNING`，
  每个迁移都有用例（`test_event_interrupt_manager.cpp:StateMachineTransitionsAreStrict`）。

### R-05【应改】两份 `TowerObservation` 模型字段不一致

- 证据：Python 侧 `tower.py:10-17`（`tower_id/stamp/layers/top_orientation/confidence/pose_xyyaw`）
  vs C++ 侧 `tower_registry.hpp:52-64`（`valid/pose/observed_at_s/confidence/source_level/n_layers/color_order/top_face`）。
- 问题：同名不同义，ROS 适配层要写两套转换，最容易出现"层数/颜色顺序"漏转。
- 处理：C++ 版为权威（多出 `valid`/`source_level` 三值语义），Python 侧改为薄适配；
  不在本分支删他们的 Python 实现（保留可运行），只在 `docs/` 与测试里标注对应关系。

### R-06【小】日志硬编码"Published 8 immutable tower-site frames"

- 证据：`site_tf.py:37`。虽然 `parse_sites` 强制 8 个站点，但日志应写 `len(transforms)`，
  否则将来放宽站点数时日志会说谎。

### R-07【硬冲突，已修】`nvwa_common/package.xml` 让 colcon 不再下钻，工作书布局的 4 个包全部隐形

- 证据：`colcon list` 只列出 16 个包，`nvwa_common/nvwa_facts`、`nvwa_common/nvwa_tracking`
  **完全没出现**；`nvwa_br_perception_core` 因此报 `Findnvwa_facts.cmake` 找不到。
- 原因：`nvwa_common/` 本身是 `ament_python` 包（`package.xml` + `setup.py`），
  colcon 把"包根目录"下的子树当成配方/附属物，**不递归发现嵌套包**。
- 处理：把远端 Python 包整体搬到 `python/nvwa_common/`——
  包名 `nvwa_common`、模块名 `nvwa_common.*`、所有 `from nvwa_common.x import y` **一行未改**；
  只挪目录 + 在 `scripts/check.sh` 里补 `PYTHONPATH=python`。
  这样 `nvwa_common/` 腾给工作书规定的 C++ 库（`nvwa_facts` / `nvwa_tracking` / …）。
- 验证：`colcon list` 现在 18 个包，全部构建通过；远端 21 个 unittest 与我的 147 个 pytest 同时绿。

## 3. 冲突（需要裁决，不是谁对谁错）

### C-01 `nvwa_interfaces` 包名重复

- 远端：`nvwa_interfaces/`（根部，5 msg + 2 action）
- 我的迁移：`nvwa_common/nvwa_interfaces/`（R7 的 28 msg + 1 srv + 2 action）
- 裁决：**合并成一个包**，路径用远端的 `nvwa_interfaces/`，把 R7 消息并入；
  删除我这边嵌套副本（colcon 不允许同名包，会直接报 duplicate package name）。
- 消息名无碰撞：远端 `TowerState/TowerEvent/FeatureObservation/LocalizationHealth/LogoCorners`，
  R7 侧 `Tower/TowerArray/TowerAffiliation/SlotRecord/...`。

### C-02 场地事实源两份

- 远端：`field/field_geometry.yaml`（`tower_sites: []` 待填模板）
- 我的迁移：`field/official_reference/field_v3.yaml`（R8 快照，含 `block350_side_m` 等真实尺寸）
- 裁决：`field/official_reference/` 为**权威**（单一事实源），`field/field_geometry.yaml` 保留为
  "待人工测量填写"的模板，并在文件头注明它不参与任何计算。**绝不能出现两份都能被当真的场地数据。**

### C-03 TR/BR 运行时数据交换

- AGENTS.md 明确："TR and BR must not exchange runtime data."
- 我的 `nvwa_align_request_bridge` 订阅话题默认在 `/br/` 命名空间下，**TR 侧不得订阅任何 `/br/*`**：
  TR 的视觉伺服只走 TR 自己的 arbiter 实例（同包代码，进程内实例化）。
  这条写进 `docs/interfaces/ros_topics.md`，并在测试里用 topic 名白名单校验（见 E06 待办）。

## 4. 合并动作清单

1. `nvwa_interfaces`：并入 R7 消息，删除 `nvwa_common/nvwa_interfaces` 副本（C-01）。
2. 远端 4 个包、6 个测试、2 条 CI、`research/` 16 个基线文件：**全部原样保留**。
3. 我的迁移包按工作书嵌套布局叠加，不覆盖远端任何文件（`rsync --ignore-existing`）。
4. 远端 `tests/test_*.py` 与我的 `tests/{rules,tower,layering}/` 并存；
   `pytest.ini` 只收集我的目录，避免两套测试互相污染（远端的由 `scripts/check.sh` + CI 跑）。

---

# 第二轮审查（origin/main 追加 12 提交，C++ 化）

远端在 `3f55169..fe91cf1` 之间把**整个共享层改写成 C++**（`nvwa_common` 单包 + 5 个测试可执行 + C++ CI），
与我这边已迁移的 R7/R8 工作产生重叠。已按你的裁决处理：**以远端已测实现为基线，我的 PnP 策略合入**。

## 已完成的归一化（工作区，未提交）

| 动作 | 结果 |
|---|---|
| 拆掉 `nvwa_common` 单包 | 按工作书拆成 `nvwa_geometry`（6 头 + 6 测试）、`nvwa_inference`（2 头 + 2 测试）、`nvwa_tracking`（塔事件）、`nvwa_route_planner`（路网）、`nvwa_event_manager`（任务检查点） |
| 重名符号 | `TowerRegistry`→`TowerEventRegistry`、`TowerObservation`→`TowerEventObservation`、`TowerChange`→`TowerChangeEvent`、`InterruptManager`→`MissionCheckpointManager`，避免与已有的三身份注册表 / 事件中断管理器同名冲突 |
| 我的重复实现 | `camera_model`/`cuboid_model`/`plane_fitter`/`edge_intersection`/`pose_refiner`/`sphere_fitter`（头 + 源）删除，以远端已测版本为准 |
| 我的 PnP 策略 | `pnp_solver.{hpp,cpp}`（534 行，多解枚举 + 深度证伪 + 分级）暂存 `nvwa_geometry/reference/se3_pnp_policy/`，**未接线**——见 NVWA-DEBT-009 |
| 命名空间 | 按域划分：`nvwa::geometry` / `nvwa::inference` / `nvwa::tracking` / `nvwa::navigation` / `nvwa::mission` |

## 本轮新发现的缺陷（已修）

### R-08【真 bug】`pose_fusion.hpp` 在 Eigen 3.4 下编译不过

- 证据：`pose_fusion.hpp:89` `auto step=(H+…).ldlt().solve(-g); ... step*=scale;`
- 问题：`.solve()` 返回**惰性表达式**，不是左值；`auto` 捕获后做 `*=` 触发
  `static assertion failed: THIS_EXPRESSION_IS_NOT_A_LVALUE__IT_IS_READ_ONLY`。
  远端 CI 的 `cpp-build.yml` 没有暴露这个坑（说明它没真正构建 `nvwa_common` 的测试目标）。
- 处理：显式声明为 `Eigen::Matrix<double,6,1>` 物化。

### R-09【测试可移植性】测试里 `truth.translation()={.05,-.04,1.5};` 编不过

- 证据：`test_pose_fusion.cpp:10`、`test_corner_matcher.cpp:9`
- 处理：改成 `Eigen::Vector3d(...)` 显式构造。

### R-10【依赖声明】`nvwa_inference` 用了几何层的 `CameraIntrinsics` 但没转发

- 处理：`rgbd.hpp` 加 `using nvwa::geometry::CameraIntrinsics;`，
  避免将来出现第二份内参模型定义（两份内参 = 最常见的系统性偏差来源）。

### C-04【记录】同一份 R8 几何被两个 agent 各移植一遍

- 我的：2756 行（7 头 + 7 源），**零测试、未接线**
- 远端：840 行（header-only），**6 个测试可执行、已构建**
- 裁决：以远端为基线；我的 PnP 策略作为增量合入（NVWA-DEBT-009）。
  理由：按 AGENTS.md §0，没有测试的 2756 行不能算"完成"；
  而 8 点 PnP 的多解枚举 + 深度证伪是工作书主链要求，必须补进来。

## 合并后实测（20 个包）

| 项 | 结果 |
|---|---|
| `colcon build` | **20 包全部通过** |
| `colcon test-result --all` | **1226 用例，0 失败** |
| 纯 CMake 包 `ctest` | 6 包 10 个可执行，全过 |
| `python3 -m pytest` | **147 passed** |

---

# 第三轮审查（`911badfa` MEIC LOGO 归属修正 + `bf3d22ac` BR 视觉定位链路）

新增 23 个提交：MEIC LOGO PnP 从 TR 移到 BR（`nvwa_br/nvwa_br_meic_logo/`）、
新增 `nvwa_br_pose_fusion` 节点、`nvwa_field_localization`（SE(2) 场地定位）、
`nvwa_field_tools`（C++ 场地地图生成器）、YOLO 解码 / RGB-D ROI / 平面 RANSAC 等
全部并入工作书要求的包结构。**归属修正本身是对的**：TR 保持遥控、BR 用自己相机观测 TR 上的 LOGO，
不靠两车通信，与 AGENTS.md 的"TR and BR must not exchange runtime data"一致。

## 必须修（我已修，逐条给证据）

### P-01【崩溃风险】`pose_fusion_node.cpp` 未校验 `msg.corners` 长度 → `logo_pose.cpp` 更严重

- 证据：`nvwa_br/nvwa_br_meic_logo/src/logo_pose.cpp:48-52`
  ```cpp
  for(const auto& p:msg.corners) { ... uv.emplace_back(p.x,p.y); }
  ...
  int count=cv::solvePnPGeneric(xyz,uv,K_,D_,rotations,translations,false,cv::SOLVEPNP_IPPE);
  ```
- 问题：`xyz` 固定 4 个点，`uv` 是消息里实际给的点数。上游若给 3 点或 5 点，
  `solvePnPGeneric` 直接断言/抛异常（OpenCV 对输入点数不等会 `CV_Assert`），
  后面 `for(int k=0;k<4;++k) uv[k]` 还会越界读。
- 修法：进函数先 `if (msg.corners.size()!=4) { status("INVALID_CORNER_COUNT"); return; }`，
  并把 `error/4` 改成 `error/uv.size()`。

### P-02【违反 R8 规范】长方体 PnP 只取单解，没有镜像二义性检查

- 证据：`nvwa_br/nvwa_br_pose_fusion/src/pose_fusion_node.cpp:112-116`
  `cv::solvePnPRansac(..., cv::SOLVEPNP_EPNP)` + `solvePnPRefineLM`，只得到一组解。
- 问题：**同一份 R8 规范，两处实现不一致**——MEIC LOGO 节点
  （`logo_pose.cpp:44-68`）做了多解枚举 + 可见性判定 + 重投影差 margin 检查，
  而长方体这条更关键的链路上反而没有。共面 4 点时 EPnP 会给出
  "重投影很小、但位姿差半个塔"的解，这正是 R8 文档里点名的镜像二义性。
- 修法：改 `solvePnPGeneric` + 逐解可见性 + 重投影差 margin（与 logo 节点一致），
  二义性未消解时输出 `AMBIGUOUS` 状态而不是发布位姿。

### P-03【阈值偏离规范】重投影阈值 6.0 px，规范是 3.0 px

- 证据：`pose_fusion_node.cpp:31` `max_reproj_=declare_parameter<double>("max_reprojection_rmse_px",6.0);`
- 问题：R8 `docs/keypoint_pose_spec.md` 规定 `rms_px>3.0` 降级为 PARTIAL/UNKNOWN。
  6.0 会把本该降级的解放行，属于"把不可靠测量当可靠"。
- 修法：默认改 3.0，并在文档里说明这是**降级阈值**不是"可用阈值"。

## 应改（记录在案，未改）

| 编号 | 位置 | 问题 | 建议 |
|---|---|---|---|
| P-04 | `pose_fusion_node.cpp:186-187`、`logo_pose.cpp:85` | 协方差全部填 `1.0`（1 m²），注释虽诚实说明"未标定"，但下游 EKF 会当成 1 m 标准差 | 用 `NaN`（明确"未知"）或按重投影误差换算 |
| P-05 | `pose_fusion_node.cpp:41,125` | `last_depth_` 跨回调共享无锁；单线程 executor 下安全，换 `MultiThreadedExecutor` 即数据竞争 | 加 `std::mutex` 或注明仅支持单线程 |
| P-06 | `pose_fusion_node.cpp:123-126` | 深度只做 `abs(dt)<=55 ms` 陈旧检查，没有 `message_filters` 近似时间同步；两路相机不同源时会静默错配 | 用 `message_filters::sync_policies::ApproximateTime` |
| P-07 | `pose_fusion_node.cpp:96` | `m.class_id==2?0.20:0.35` 硬编码塔顶/塔基边长 | 引用 `field/official_reference/field_v3.yaml` 生成的常量，或参数化 |
| L-01 | `logo_pose.cpp:70-72` | 二义性拒解时**静默 return**，没有状态话题；下游无法区分"没检测到"与"二义性拒解" | 像 pose_fusion 一样加 quality 话题 |
| L-02 | `logo_pose.cpp:44` | `msg.label!="MEIC_LOGO"` 硬编码标签 | 参数化 |
| L-03 | `logo_pose.cpp:59` | `std::sqrt(error/4.)` 硬编码分母 | 改 `uv.size()` |

## 架构层面

### A-01【重要】TR/BR 运行时数据交换的边界必须固化

AGENTS.md：「TR and BR must not exchange runtime data.」MEIC LOGO 归属修正后，
**BR 观测的是 TR 上的实体标志**，这是"看"不是"通信"，允许；但我的
`nvwa_align_request_bridge` 订阅 `/br/...`，必须确保 TR 侧不出现任何 `/br/*` 订阅。
待办：在 `tests/layering/` 加 topic 白名单校验（TR 包内禁止出现 `/br/` 字面量）。

### A-02【诚实性】CI 绿 ≠ 硬件可用

远端 `docs/STATUS.md` 已写明"GitHub CI success does NOT prove ROS Humble colcon build
or hardware timing"，本地 24 包 1227 用例全绿也只证明**合成数据**跑通。
TensorRT 实推理、相机驱动、BoT-SORT 追踪、Nav2/行为树动作客户端仍未实现（与远端说法一致）。

## 合并后实测

| 项 | 结果 |
|---|---|
| `colcon build` | **24 个包全部通过** |
| `colcon test-result --all` | **1227 用例，0 失败** |
| 纯 CMake 包 `ctest` | 7 包 / 11 个可执行，全过 |
| `python3 -m pytest` | 通过 |

## 修复后验证（工作区，未提交）

三处「必须修」已落地，24 包重新构建 + 全量测试：

| 项 | 结果 |
|---|---|
| `colcon build` | 24 包通过 |
| `colcon test-result --all` | 1227 用例，0 失败 |
| 纯 CMake 包 `ctest` | 7 包 / 11 可执行全过 |
| `python3 -m pytest` | 通过 |

具体改动：
- `logo_pose.cpp`：4 点校验（`INVALID_CORNER_COUNT`）、二义性显式上报（`AMBIGUOUS_TWO_SOLUTIONS` + 新话题
  `/br/vision/meic_logo_quality`）、重投影分母改 `uv.size()`、协方差改 NaN。
- `pose_fusion_node.cpp`：默认阈值 6.0→**3.0 px**（R8 规范）、新增 **90° 对称二义性检查**
  （两解重投影差 < `symmetry_margin_px` 且深度无法消解时输出 `AMBIGUOUS_YAW_SYMMETRY` 拒发位姿）、
  新增**深度证伪**（残差 > `max_depth_residual_m`=50 mm 时降级为 `PNP_ONLY_DEPTH_REJECTED`，不做融合）、
  协方差改 NaN。

---

# 第四轮审查（`81d688d` 塔顶语义 + Nav2 Action 拿权 + 事件抢占全链）

本轮远端新增 126 个文件：`nvwa_br_tensorrt`（TensorRT 推理节点）、`nvwa_br_top_face`（顶面红蓝方向）、
`nvwa_br_world`（八塔候选世界模型）、`nvwa_br_mission/{nav2_owner,event_dispatcher}`（Nav2 Action 拿权 +
事件抢占 ACK 链）、`top_face.hpp` / `top_consensus.hpp` / `tower_tracks.hpp`。

**架构方向是对的**：把"取消 Nav2 Goal ≠ 底盘安全停止"拆成两个独立 ACK，
`NO_OWNED_ACTIVE_GOAL` 明确拒绝对"别人的 goal"背书，`RESUME_REPLAN` 只重用几何目标不重用旧路径 ——
这几条与 AGENTS.md 完全一致。

## 阻断构建的问题（我已修，逐条证据）

### C-01【Humble 编不过】`nav2_owner.cpp` 用了 Rolling 的 Action 回调签名

- 证据：`nvwa_br/nvwa_br_mission/src/nav2_owner.cpp:160`
  ```cpp
  opts.goal_response_callback=[this,reply,version](std::shared_future<GoalHandle::SharedPtr> future){ ... };
  ```
- 实测编译错误：`no match for 'operator=' (operand types are GoalResponseCallback aka
  std::function<void(std::shared_ptr<ClientGoalHandle<NavigateToPose>>)> and lambda(std::shared_future<...>))`
- 结论：`std::shared_future<GoalHandle::SharedPtr>` 是 **Jazzy/Rolling** 的签名，Humble 是
  `std::shared_ptr<GoalHandle>`。这也解释了作者自己说"最后几个 Nav2 提交仍在构建中"。
- 修法：改 Humble 签名并去掉 `future.get()`。

### C-02【结构冲突】三个新 `package.xml` 会遮挡我这边已迁移的同名目录

| 他们的包 | 位置 | 被遮挡的包 |
|---|---|---|
| `nvwa_br_world` | `nvwa_br/nvwa_br_world/` | `nvwa_br_world/nvwa_change_detector` |
| `nvwa_br_mission` | `nvwa_br/nvwa_br_mission/` | `nvwa_br_mission/{nvwa_br_mission_runner,nvwa_event_manager}` |

colcon 不进入"另一个包的根目录"以下找包。修法：把他们的包**下沉一层**
（`nvwa_br/nvwa_br_world/nvwa_br_world/`、`nvwa_br/nvwa_br_mission/nvwa_br_mission/`），
**包名不变**，路径符合工作书分组。

### C-03【缺导出】`nvwa_event_manager` 没有 CMake Config

`install(EXPORT ...)` + 手写 `npmConfig.cmake` 缺失 → ament 包 `find_package(nvwa_event_manager)` 直接失败。
已补齐（与 `nvwa_tracking` 同款）。

### C-04【数据不入库】`pb2025_nav_bringup` 无条件安装 `pcd/`

430 MB 先验点云不入库，装它直接失败。已改为**存在才装**，并把数据放到 `data/prior_maps/`（gitignore）。

### C-05【我自己的失误】一条 `git show` 把源文件清空了

`git show HEAD:path > path` 在 path 不存在于该版本时，**重定向先截断文件**再失败 →
`mission_checkpoint.hpp` 变成 0 字节。已从远端 `interrupt.hpp` 重新生成并加注释。
教训：恢复文件前先确认该路径在当前 revision 存在。

## 应修但未动（记录在案）

| 编号 | 位置 | 问题 | 建议 |
|---|---|---|---|
| N-01 | `nav2_owner.cpp:checkTimeout` | 用 `now()-started` 判超时；`use_sim_time` 下仿真暂停会让取消超时永不触发 | 用 `std::chrono::steady_clock` |
| N-02 | `nav2_owner.cpp:catalog_` | 每来一个 target 就存一份，无上限 | 按 task 覆盖 + 上限淘汰 |
| N-03 | `nav2_owner.cpp:onTarget` | 只校验 `frame_id` 非空，没校验必须是 `map`；上游发错坐标系会开到错误位置 | 白名单校验 frame |
| N-04 | 全链 | `CONFIRM_SAFE_HOLD` / `REPAIR_TOWER` 当前**没有实现者** → 任何真实事件都会在 `ack_timeout_s=10` 后锁死任务 | 先实现驻停 owner，或把这两个 operation 显式登记为 UNIMPLEMENTED 并降级为人工确认 |
| E-01 | `event_dispatcher.cpp:fault()` | 故障锁存后**没有任何复位通道**，只能重启节点 | 增加需人工确认的 `CLEAR_FAULT` 指令/服务 |
| E-02 | `event_dispatcher.cpp:onAck` | `cancellationAndStopAcknowledged()` / `repairVerified()` 会抛 `std::logic_error`，异常从 ROS 回调冒出会**终止安全节点** | 回调内 try/catch → 转 fault，绝不抛 |
| E-03 | 同上 | `repairVerified(m.world_version)` 直接信任适配器回传版本，无单调性校验；伪造/回绕会让世界模型回退 | 校验 `new_version > old_version` |
| E-04 | 同上 | `CONFIRM_SAFE_HOLD` 的 `world_version` 传 `0`，可能被下游当"版本 0" | 透传当前版本 |

## 测试口径的一个坑（已固化进脚本）

第三方雷达包（`livox_ros_driver2` 等）的 `ament_lint` 在 rapidjson 等第三方头文件上报 **643 项风格问题**。
我们承诺"不改人家的代码"，所以 `scripts/test_all.sh` 显式排除它们的 lint，但**构建失败仍是硬错误**。

另外一个坑：`colcon test --packages-skip` 是 `nargs='+'`，**重复写同名选项只保留最后一个**，
我第一版写成 9 个 `--packages-skip`，结果只跳过了最后一个包，第三方 lint 失败混进汇总（2058 用例/655 失败）。
改成单个选项+空格列表后：**1231 用例、0 失败**。

## 合并后实测（38 个包）

| 项 | 结果 |
|---|---|
| `colcon build` | **38 包全部通过** |
| `scripts/test_all.sh`（自有包） | **1231 用例，0 errors，0 failures** |
| 纯 CMake 包 `ctest` | 7 包 / 15 个用例全过 |
| `pytest` | 通过 |
