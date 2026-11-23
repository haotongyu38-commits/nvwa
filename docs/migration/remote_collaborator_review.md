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
