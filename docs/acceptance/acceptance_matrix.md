# 验收表（唯一可信来源）

> **规则**：本文件是完成度的唯一来源。README、commit message、口头汇报都不得与它冲突。
> 状态枚举：
> - `VERIFIED` —— 在本项目内跑过并获得证据（构建日志 / 测试结果 / 生成物可复现）
> - `MIGRATED` —— 代码已在新布局下编译通过，但缺现场或下游证据
> - `NOT_VERIFIED` —— 有代码或有计划，但没有证据
> - `NOT_IMPLEMENTED` —— 没有
> - `BLOCKED_*` —— 外部条件缺失（硬件 / 依赖 / 规则澄清）
>
> 最近一次全量证据（**42 个包**：自有 C++ 工程 + 原样复用的雷达/导航包，工作区未提交）：
> * 自有包 `colcon test-result` = **1231 tests, 0 errors, 0 failures**
>   （第三方雷达包的 lint 不计入质量门，构建失败仍是硬错误）
> * 纯 CMake 包（colcon 不收集其 ctest 结果）= **6 包 / 10 个 ctest 可执行全过**
>   （tracking / event_manager / change_detector / route_planner / geometry / inference）
> * `python3 -m pytest` = **147 passed**（我这一侧）
> * 合并审查：`docs/migration/remote_collaborator_review.md`（保留 8 / 需改 7 / 裁决 3）

## A. 迁移与工程骨架

| ID | 要求（工作书） | 状态 | 证据 |
| --- | --- | --- | --- |
| A01 | R7 十个包迁入新布局且编译通过 | `VERIFIED` | 12 个包 `colcon build` 全绿；映射见 `docs/migration/migration_manifest.yaml` |
| A02 | R7 原有测试一个不删、全绿 | `VERIFIED` | 1220 用例，0 失败（迁移前后用例数只增不减） |
| A03 | R8 Python 资产迁入（采集/位姿/分类/评估/文档） | `VERIFIED` | `scripts/migrate_r8.py` 复制 22 个文件；`pytest` 146 通过 |
| A04 | 旧仓库全程只读 | `VERIFIED` | `scripts/audit_legacy.sh` 只做 `git rev-parse/status`；迁移脚本拒绝写入源目录 |
| A05 | 迁移可复现（不是手工粘贴） | `VERIFIED` | `scripts/migrate_all_r7.sh` / `migrate_r8.py` 幂等可重跑 |
| A06 | 顶层工程文件（README/Makefile/脚本/依赖声明） | `MIGRATED` | 文件已建；`dependencies.repos` 未在干净机器上验证 |

## B. 规则与场地

| ID | 要求 | 状态 | 证据 |
| --- | --- | --- | --- |
| B01 | 规则常量单一来源，不许手改生成物 | `VERIFIED` | `field/official_reference/rules_v3.yaml`（72 条）+ `gen_rules.py --check` + `tests/rules/` |
| B02 | V2→V3 变更（五色石 207~213 mm/260~280 g、托座 ≥60 mm、编号前移）落地 | `VERIFIED` | `tests/rules/test_rules_single_source.py` 断言关键值 |
| B03 | 规则歧义显式标注（塔顶重量正文 vs 附录） | `VERIFIED` | 镜像中 `TOP.mass_g.ambiguous=true` 且有 reason；反向断言塔基不被误标 |
| B04 | 塔结构类别 30 / 训练类 3 / 采集 profile 34 三者分开 | `VERIFIED` | `field/official_reference/tower_classes_official.yaml` + `tests/tower/` |
| B05 | 场地几何（L1 0.600 / L2 0.900 / cap inset 0.075） | `VERIFIED` | `field/official_reference/field_v3.yaml`（R8 采集快照原样带入） |
| B06 | 规则正文图片页（附录 3 分区计数）核对 | `BLOCKED_RULES_IMAGE_ONLY` | 该页只有图片，文本层无法提取；见 `docs/migration/rules_v3_migration.md` |

## C. 分层与事实纪律

| ID | 要求 | 状态 | 证据 |
| --- | --- | --- | --- |
| C01 | 纯算法层不出现 ROS 头文件 | `VERIFIED` | `tests/layering/test_no_ros_in_pure_libs.py` + grep 结果 0 命中 |
| C02 | `TruthValue::UNKNOWN` 一等输出、`to_bool` 被 delete | `VERIFIED` | R7 原测试 `test_rules` / `test_fact` 保留 |
| C03 | 三时间戳分离、禁止冻结时间戳 | `VERIFIED`（事实层） | `test_observation_time`（8 用例）；追踪器侧的冻结检测见 D05 |
| C04 | 置信度由残差解析导出 | `VERIFIED` | `test_geometry_evidence` 等；`confidence = exp(-(r/r0)^2)` |
| C05 | 纯算法层可在无 ROS 环境独立构建与测试 | `VERIFIED`（新增三个纯包） | `nvwa_tracking`/`nvwa_event_manager`/`nvwa_change_detector` 用普通 CMake + gtest，`cmake -S . -B build && ctest` 直接可跑，共 34 用例 |
| C05b | R7 迁入的纯库（`nvwa_facts` 等）仍依赖 `ament_cmake` | `MIGRATED` | 与 R7 保持一致，未改造；登记为 NVWA-DEBT-005 |

## D. 视觉主链（工作书 R8 YOLO + R7 几何 + 新增优化）

| ID | 要求 | 状态 | 证据 |
| --- | --- | --- | --- |
| D01 | R7 RGB-D 几何验证、TTL 世界模型、事实契约 | `VERIFIED` | `nvwa_facts` + `nvwa_br_perception_core` 共 443 用例 |
| D02 | R8 8 点 PnP（多解 + 深度证伪 + 歧义消解）参考实现可用 | `VERIFIED`（Python） | `nvwa_common/nvwa_geometry/reference/pose_solver.py` + 其原测试 |
| D03 | 8 点 PnP 的 C++ 版接入（ROS 侧零依赖 Python 进程） | `NOT_IMPLEMENTED` | 计划：`nvwa_geometry` 纯 C++ 包（多解 + 深度证伪 + C4 角点匹配） |
| D04 | 新增点云平面/棱角优化（在 R7 面拟合之上） | `NOT_IMPLEMENTED` | 计划：平面 RANSAC + 三面交角 + 残差驱动置信度 |
| D05 | 追踪器不得输出冻结时间戳 | `NOT_IMPLEMENTED` | 需在 `nvwa_tracking` 实现并加测试 |
| D06 | 塔顶混合红（TOP_MIXED_RED_±X/±Y）需可靠参考系 | `MIGRATED` | 规格与 30 类模型已带入；运行期 `tower_frame_source` 判定未接 |

## E. 世界模型与事件系统

| ID | 要求 | 状态 | 证据 |
| --- | --- | --- | --- |
| E01 | 三种塔身份 `tower_site_NN` / `tower_NN_reference` / `tower_NN_observed` 不混用 | `VERIFIED` | `nvwa_common/nvwa_tracking`：12 用例（命名、反查、参考不可改写、时间戳倒灌拒绝） |
| E02 | 塔变化检测：结构/位置/塔顶朝向三项分别判定 | `VERIFIED` | `nvwa_br/nvwa_br_world/nvwa_change_detector`：12 用例（含"看不见 ≠ 没变"） |
| E03 | 事件调度状态机 `RUNNING→PREEMPT_REQUESTED→CANCELLING→INTERRUPTED→RESUMING→RUNNING` | `VERIFIED` | `nvwa_br/nvwa_br_mission/nvwa_event_manager`：10 用例（含跳步被拒） |
| E04 | 四道保护：去重 / 滞回 N 帧 / 修复冷却 / 优先级上限 | `VERIFIED` | 同上（去重窗口与过期窗口分离，各有用例） |
| E05 | 回调不阻塞、恢复不重放旧 cmd_vel/路径/轨迹 | `VERIFIED`（类型层面） | `LogicalState` 结构体不含速度/路径/轨迹字段；状态机用例验证恢复只带逻辑状态 |
| E06 | 上述三个纯库接入 ROS 节点（订阅/发布/行为树动作） | `NOT_IMPLEMENTED` | 纯库已完成，ROS 适配层下一步 |
| E07 | 追踪器冻结时间戳检测接入真实追踪器 | `PARTIAL`（`MIGRATED`） | 注册表 `audit()` 已能报 `FROZEN_TIMESTAMP`；尚未接 R7 tracking 输出 |

## F. 速度出口

| ID | 要求 | 状态 | 证据 |
| --- | --- | --- | --- |
| F01 | 唯一 `cmd_vel` 出口 = `nvwa_velocity_arbiter` | `VERIFIED`（代码） | 全仓 grep：只有 `nvwa_align_request_bridge` 发布 cmd_vel |
| F02 | 优先级 ESTOP > REMOTE > ALIGN > NAV，过期回落零速 | `VERIFIED` | `nvwa_velocity_arbiter` 7 用例（R7 原 4 + 新增 3） |
| F03 | 视觉伺服不再直接发速度 | `MIGRATED` | `servo_node.cpp` 已删 `geometry_msgs/Twist` 发布；**尚未实车验证** |
| F04 | 对位请求经桥接进入仲裁器 | `MIGRATED` | `nvwa_align_request_bridge`（4 用例），需与真实 Nav2 联调 |

## G. 现场与集成

| ID | 要求 | 状态 | 证据 |
| --- | --- | --- | --- |
| G01 | 真实 Kinect/相机采集链路 | `BLOCKED_NO_HARDWARE` | 采集脚本已迁移；本机无相机 |
| G02 | Nav2 联调 | `BLOCKED_MISSING_DEPENDENCY` | 本机缺 `nav2_bringup`（`nav2_msgs` 有） |
| G03 | 机械臂抓取/交接实车验证 | `BLOCKED_NO_HARDWARE` | — |
| G04 | TF 树实机校验（`base_link`/`*_optical_frame`/`map`） | `BLOCKED_NO_HARDWARE` | 审计见 `docs/migration/tf_frame_audit.md` |

## H. 已知缺陷登记（不修完不许标完成）

| ID | 缺陷 | 状态 | 去向 |
| --- | --- | --- | --- |
| H01 | 视觉节点曾直接发 `geometry_msgs/Twist`，与 Nav2/遥控抢方向盘 | `MIGRATED`（已去除发布，待实测） | 见 F03/F04 |
| H02 | `vision.yaml` 环境变量仍叫 `MEIC_VISION_CONFIG` | `MIGRATED`（保留兼容，未改名） | `docs/migration/migration_manifest.yaml` |
| H03 | `nvwa_facts` 仍同时容纳几何/颜色/标定（未拆到 `nvwa_geometry`） | `MIGRATED`（记录待拆） | `docs/migration/migration_manifest.yaml` |
| H04 | 塔顶重量规则冲突 | `BLOCKED_RULES_CLARIFICATION` | 镜像已标 `ambiguous`，禁止用作品类判据 |
| H05 | 定位不确定性曾被填 `0.0f`（`watchdog_node` / `point_lio_adapter` 两处），下游把"未测量"当成"完美精度" | `FIXED` | 改为 `quiet_NaN()`；`tests/localization/test_health_uncertainty.py` 静态守 |
| H06 | 底盘速度闸门未检查定位健康状态时效，定位节点崩溃后最后一条 `GLOBAL_TRACKING` 会一直放行 | `FIXED` | `LOCALIZATION_STALE` / `_UNKNOWN` / `_TIMESTAMP_INVALID`，见 `docs/lidar/VELOCITY_INTERFACES.md` |
| H07 | 幅值守恒抓不到"同模长、不同方向"的历史速度重放 | `FIXED` | 旋转偏移连续性 `TRANSFORM_INCONSISTENT` |
| H08 | 定位健康有两条通路，Watchdog 的全局漂移判定到不了消费者 | `FIXED` | `nvwa_localization_health` 聚合器独占权威出口 |
| H09 | `identity_frames` 曾直接判定 `ODOM_ONLY`，把不可判定的指标当结论 | `FIXED` | 降为诊断量；无配准证据时天花板 = `DEGRADED` + `REGISTRATION_EVIDENCE_MISSING` |
| H12 | 曾用人工布尔量 `registration_evidence_available` 开启"可信"，凭人手置 true 就放行 | `FIXED` | 开关**已删除**；唯一途径是 `RegistrationEvidence` 连续合格采样（`RegistrationEvidenceGate`） |
| H13 | 证据与位姿可能不同源：一句"这次配准很好"证明不了"位姿来自那一帧" | `FIXED` | `verdict(now, last_correction_source_s_)` 比对 `tf_source_stamp`，不符判 `EVIDENCE_TF_MISMATCH` |
| H14 | 拿不到协方差时可能被填 0（语义 = 完美精度），从而"证明"未退化 | `FIXED` | 缺失/NaN 一律判 `POSE_COVARIANCE_UNKNOWN`，不得当作"没有退化" |
| H15 | 先验点云来源无记录，仓库里只有与上游示例（实验室楼）md5 一致的 PCD | `OPEN` | `scripts/check_prior_map.py` + `field/prior_map_manifests/`；当前登记数为 0，赛场图仍缺 |
| H16 | `TF 更新周期` 曾被当作 `GICP 计算耗时` 使用 | `FIXED` | 三量分列于 `/br/localization/gicp_timing`；计算耗时无证据时输出 `UNKNOWN` |
| H17 | B 线 `T_BR_TR` 存在被误用为定位证据的风险（TR 会移动） | `FIXED` | 定位包禁止订阅视觉话题/发布 TF；见 `docs/lidar/A53_RELATIVE_POSE_BOUNDARY.md` |
| H18 | 协方差只比 x/y/z/yaw 四个对角元的上限：负方差（`-100`）与强相关造成的组合退化都能通过（A53-F01） | `FIXED` | 数学判据统一进 `nvwa_registration_health::validateRosCovariance`：36 元素有限 → 方差非负 → 对称 → 半正定 → 单轴上限 → 平移/旋转子块最大特征值 |
| H19 | 直接采信消息里的 `inlier_ratio`：1000 个对应点里 1 个内点、声称 0.95 也能过（A53-F02） | `FIXED` | 比例按 `inliers/correspondences` **现算**；消息值只用于交叉核对，偏差超限判 `INLIER_RATIO_MISMATCH`；另加内点数≤对应点数与绝对内点下限 |
| H20 | 同一条证据重复发送即可累加连续可信帧数，重放绕过滞回（A53-F03） | `FIXED` | 契约新增 `registration_sequence`；重复不累加也不重置，序号倒退清空重来；过期/错图/TF 不匹配/换图后计数立即清零 |
| H21 | NaN 时间戳可绕过 TF 绑定比较（`std::abs(NaN - x) > tol` 恒为 false） | `FIXED` | 比较前显式判有限性，缺失即 `EVIDENCE_TF_MISMATCH` |
| H22 | `analyzeDegeneracy` 对特征值取绝对值，`diag(-100,100,…)` 被判"条件数 1、满秩、完全健康"（A53-F05） | `FIXED` | 负特征值超容差判 `H_NOT_PSD`；补非有限、明显非对称、有效秩、非法参数检查；旋转/平移块对角元分开给出 |
| H23 | H→ROS 协方差换算既无实现也没说清 `H⁻¹` 需要乘残差尺度 σ（A53-F06） | `FIXED` | `covarianceFromInformation(H, σ)`：求逆 → `P Σ Pᵀ` 行列同时重排 → 换算结果复检；无 σ / 退化 H 一律 UNKNOWN，不加阻尼 |
| H24 | 证据全部通过时 Watchdog 仍无条件发 NaN 不确定度；融合又"任一 NaN 即 NaN"，精确任务永远做不了（A53-F07） | `FIXED`（仍受局部界缺件约束） | 拆成配准分量 / 里程计分量 / 总数量；总数在缺分量时保持 NaN 且 `reason=GLOBAL_UNCERTAINTY_INCOMPLETE`，分量照常发布 |
| H25 | 契约文档写 `/br/localization/registration_evidence`，代码订 `/br/registration/evidence`（A53-F08） | `FIXED` | 统一为 `/br/localization/registration_evidence`；加代码↔文档交叉核对守卫 |
| H26 | 静止判定只读 `twist.linear.x`：纯横移、原地旋转都被误判静止（A53-F09） | `FIXED` | 线速度模长 + 角速度模长共同判定；非法速度不推出静止；里程计断流 `odom_timeout_s` 后撤销静止 |
| H27 | 厂商预编译 `.so` 入库无来源/完整性记录，且 amd64 通过易被当成全平台支持（A53-F10） | `FIXED`（仅 amd64） | `docs/lidar/LIVOX_SDK_PROVENANCE.md` 记录来源/版本/MIT/大小/SHA256/ABI；`scripts/check_livox_sdk.py` 每次重算比对 |
| H10 | 配准周期用累计平均，历史快速样本会掩盖近期性能退化 | `FIXED` | 滑动窗口 + P95 + 最大值 |
| H11 | Watchdog 用接收时间当采集时间，旧 TF 刚被读到就算"新鲜" | `FIXED` | 源时间戳年龄与接收年龄分开记录 |

## I. 能力边界（不可绕过）

> 以下不是待办事项，是**系统当前能力的边界**。
> 不得通过修改阈值、增加代理指标或调整状态名称绕过。

### A-05：全局配准可信度限制

如果 C 线决定不修改上游配准器，不引入真实配准证据接口，那么：

**配准是否成功在系统层面不可判定。**

现有 Watchdog 只能通过 TF 更新、时间戳、修正量突变和静止漂移等外围指标发现部分异常。

这些指标只能证明：

- 没有发现明显的 TF 停发。
- 没有发现超过阈值的位姿突跳。
- 没有发现已观测到的静止漂移。
- TF 更新周期没有超过当前诊断阈值。

这些指标不能证明：

- GICP 确实执行并成功收敛。
- 当前配准结果具有足够的有效对应点。
- 当前位姿不存在退化方向。
- 使用的是正确版本的场地先验地图。
- 当前全局位姿符合真实场地坐标。

因此，在没有真实 RegistrationEvidence 的情况下：

1. 不得仅凭 map->odom 持续更新声明 GLOBAL_TRACKING。
2. 不得仅凭 map->odom 为单位阵认定配准失败。
3. 不得将没有发现异常等价为定位可信。
4. 健康状态最多只能表达为未发现外围异常，但配准可信度仍为 UNKNOWN。
5. 不得允许依赖 GLOBAL_TRACKING 认证的高风险任务仅凭外围代理指标放行。
6. A12 真实定位精度必须保持 UNKNOWN，直到获得真实场地真值数据。

该限制属于系统能力边界，不得通过修改阈值、增加代理指标或调整状态名称绕过。

**代码落点**：`WatchdogParams::registration_evidence_available`（默认 `false`）——
未接入配准证据时，监视器天花板是 `DEGRADED` + `REGISTRATION_EVIDENCE_MISSING`，
`GLOBAL_TRACKING` 不可达。接口契约见
`docs/lidar/registration_evidence_contract.md`。

## J. V5.3 A53 追加任务的验收口径

| 编号 | 验收证据 | 当前状态 |
|---|---|---|
| A53-01 | `test_registration_evidence_gate` 21 用例 + `test_watchdog_core` 29 用例；证据缺失时 `reason=REGISTRATION_EVIDENCE_MISSING` | `UNIT_PASS`，生产侧 `BLOCKED`（上游不发布消息） |
| A53-02 | `/br/localization/gicp_timing` 三量分列；无证据时 `registration_processing_time_ms=UNKNOWN` | `IMPLEMENTED`；真实计算耗时 `UNKNOWN` |
| A53-03 | `test_prior_map` 10 用例；`check_prior_map.py` 对示例图在所有用途下拒绝 | `UNIT_PASS`；赛场图 `UNKNOWN`（登记数 0） |
| A53-04 | `test_relative_pose_boundary` 5 条静态守卫 | `UNIT_PASS` |
| A53-05 | `test_acceptance_metrics` 16 用例；报告结论 `INCOMPLETE`，10 项 `NOT_RUN` | `IMPLEMENTED`；`HARDWARE_PASS` / `FIELD_PASS` 全未取得 |

**证据分级说明**：以上 `UNIT_PASS` 只表示单元测试通过。
没有任何一项达到 `REPLAY_PASS`（需要 rosbag）、`HARDWARE_PASS`（需要实车）
或 `FIELD_PASS`（需要赛场）。合成测试只能证明代码路径通，不能证明定位可信。
