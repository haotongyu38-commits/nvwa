# 验收表（唯一可信来源）

> **规则**：本文件是完成度的唯一来源。README、commit message、口头汇报都不得与它冲突。
> 状态枚举：
> - `VERIFIED` —— 在本项目内跑过并获得证据（构建日志 / 测试结果 / 生成物可复现）
> - `MIGRATED` —— 代码已在新布局下编译通过，但缺现场或下游证据
> - `NOT_VERIFIED` —— 有代码或有计划，但没有证据
> - `NOT_IMPLEMENTED` —— 没有
> - `BLOCKED_*` —— 外部条件缺失（硬件 / 依赖 / 规则澄清）
>
> 最近一次全量证据（合并远端协作者实现后，分支 `pr/migrate-r7-r8`，18 个包）：
> * `colcon test-result --all` = **1219 tests, 0 errors, 0 failures**
> * 纯 CMake 包（colcon 不收集其 ctest 结果，`scripts/test_all.sh` 单独跑）= **34 个用例全过**
>   （`nvwa_tracking` 12 / `nvwa_event_manager` 10 / `nvwa_change_detector` 12）
> * `python3 -m pytest` = **147 passed**（我这一侧）
> * `scripts/check.sh`（远端协作包）= **21 个 unittest 全过**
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
