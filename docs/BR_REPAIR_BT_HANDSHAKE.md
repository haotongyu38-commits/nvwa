# BehaviorTree.CPP 修塔闭环（默认禁用）

真实 ROS2 BT 节点：`nvwa_br_repair_bt/src/repair_executor.cpp`，树结构 `trees/repair.xml`。
BR 仅在 EventDispatcher 收到对手塔变化，原任务 Nav2 CANCEL 已收到 Action CANCELED，以及独立 STM32 STOP_HOLD 反馈 ACK 后，才发 `MissionDirective(REPAIR_TOWER)`。

Tree:
1. CheckTrustedReference：必须已有 verified /br/tower/finished_reference，对应 tower_id 且已知层序+顶面；
2. RequestRepairAndWaitForHardware：发布 ControllerCommand(REPAIR_TOWER, sequence = MissionDirective.sequence)；通过 USART 从 STM32 **ReceiveData** 解析 ControllerFeedback，且 command_received=true、controller_healthy=true、operation_completed=true、physical_result_verified=true，同序号同 tower_id 才进入下一步；默认 12 秒超时；
3. VerifyVisualRecovery：只接受动作完成**之后**新到的 /br/tower/observed VERIFIED，三帧以上不同 stamp、与可信建成参考同层序同顶面方向。不能用下位机 ACK 替代视觉。

成功后发布 MissionAck 供 EventDispatcher 重新规划此前的逻辑任务；任何超时、NACK 或设备异常停止推进。BT 节点默认 enable_repair_execution=false。**注意该程序只发请求，不生成机械路径，不提供急停硬件能力**。

依赖 BehaviorTree.CPP v3（Nav2 Humble 常用版本），在 BR 编译前需安装与 Humble ABI 对应的开发包。CMake 在没有 BTCPP 时跳过 executable 并明确 WARN；此时需要提供该库，不能声称完整修塔 BT 已编译。

原先 usart.zip 的 TRT/include/types.h 不在包中：旧 ReceiveData 二进制布局未核对。当前仅按 NVWA serial_protocol.hpp 的 Feedback wire 解码，若 STM32 继续使用旧结构体，必须先进行结构体字段逐项映射。

修塔结果不是简单上位机发完串口包就成功：真实电控 + 新鲜视觉匹配两者缺一不可。
