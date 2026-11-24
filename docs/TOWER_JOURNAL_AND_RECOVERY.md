# 八塔持久化与操作权：现场使用说明

## 现在新增的东西

- **算法层**：`nvwa_common/include/nvwa_common/tower_journal.hpp`。最多 8 个塔位；必须有非零递增版本、合法层序、可信色面 `RED_UP` / `BLUE_UP`。写盘采用同目录临时文件 + 原子重命名；坏文件拒绝载入。
- **ROS2 节点**：`nvwa_br_world/br_tower_journal`。只消费 `/br/tower/finished_reference`，将记录写到磁盘，状态输出为 `/br/tower/journal_status`。它**不会**根据一个 YOLO 检测结果创建真实建成塔参考，更不会自行宣布操作成功。
- **回归测试**：`nvwa_common/test/test_tower_journal.cpp` 覆盖重复版本、版本回退、非法颜色、损坏文件及重启后失去可信状态。

## 启动（不控制任何电机）

```bash
cd /data/workspace/nvwa
source /opt/ros/humble/setup.bash
colcon build --packages-up-to nvwa_br_world
source install/setup.bash
ros2 launch nvwa_br_world br_tower_journal.launch.xml \
  journal_path:=/data/workspace/nvwa_runtime/towers/journal.txt
```

需要先为当前普通 Linux 用户创建 `/data/workspace/nvwa_runtime/towers` 可写目录。默认的 `/tmp` 仅供调试；持久路径必须保存到可靠磁盘中。**不要求 sudo，不触碰 CUDA/TensorRT。**

## 可恢复数据不等于可直接执行修塔

**运行中**的已完成参考必须由实际机械操作完成 + 当次视觉复核的可信生产者发布，且 `state_version>0`。本存档节点无法验证发布者身份，只提供单调版本/格式校验，故必须在系统架构上限制谁可以发布这条话题。

**重启后**文件中已记录的八塔状态自动视为历史，不恢复 `verified=true`；绝对不能拿它直接给修塔 BT 发送机械动作。比赛期间对手可能在机器人重启时翻塔顶。下一次使用必须重新采集视觉证据，将其与经审批的已建塔参考和现实场景核对。

`br_tower_world` 负责 **短时检测候选**，`br_evidence_gate` 负责 **完整层测量的几何审核**，`br_tower_verifier` 负责 **规则一致性/三帧确认**，`br_tower_journal` 只负责 **历史快照**，`tower_monitor` 负责 **当前变化事件**。不能让存档节点、普通检测节点直接修改 `/br/tower/observed`。

## 修塔执行节点必须二选一

目前仓库包含两个替代实现：
- `nvwa_br_mission/br_repair_manager`：安全状态机，可选 BTCPP v4。
- `nvwa_br_repair_bt/br_repair_bt`：ROS2 Humble 对应 BTCPP v3 子树，带反馈和视觉复核。

**禁止同时启动两者**。都可能订阅 `REPAIR_TOWER` 并发布 `/br/controller/command`，引发重复实际机械操作；`br_mission_control.launch.xml` 已优先选择其中一个。任何执行节点必须默认关闭。

底层反馈流程：`/br/controller/command` → 5 ms MEIC USART `SendData` → STM32 → 实际 `ReceiveData` → `/br/controller/feedback`。旧版缺失 `TRT/include/types.h`，目前仍需要 STM32 字段字节级对齐，**不得假定临时协议可直接开电机**。

## 仍未真正完成

真正的 RGB-D 全部塔层实测生产者、层间接触/遮挡可靠判断、顶面纯色面向上测量，以及建成参考事件的可信发布者，需要在真实相机标定与操作反馈具备之后实现/实测。现在不允许把候选或存档中的旧数据伪装成完成结果。

原子重命名不意味着完整断电持久化：尚未实现 fsync 文件 + 目录；出现突发掉电时需允许存档不可用，不能进入信任模式。
