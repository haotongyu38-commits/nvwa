# ReceiveData → C++ 修塔行为树（电控自定义结构体）

你之前的 `usart.zip` 有原版 `usart.h`/`usart.cpp`，但它引用的 `TRT/include/types.h` 不在 ZIP，故旧 `ReceiveData` 字段排列/大小**目前无法验证**。不能假设旧结构体和新 `nvwa::serial::Feedback` 二进制兼容。

目前 NVWA 发送端保留 5 ms 一帧，帧头四个独立字符 `'M' 'E' 'I' 'C'`，**无 CRC**。正式电控协议由你决定。C++ 上位机适配方向是：

```
STM32 自定义 ReceiveData → UART 字节流分帧 → 结构体字段映射
 → nvwa_interfaces/ControllerFeedback
 → br_hold_bridge / br_repair_bt (等本轮模块)
 → MissionAck (同 sequence / operation / world_version)
 → EventDispatcher (只有动作+视觉复核成功，才 RESUME_REPLAN)
```

`ControllerFeedback` 包含 `sequence`、`operation`、`tower_id`、`command_received`、`actuator_stopped`、`controller_healthy`、`operation_completed`、`physical_result_verified`、`fault`。

务必区分：
- `command_received`：控制板收到了命令，不等于已执行；
- `operation_completed`：电控认为机械动作已经执行完毕，不等于物理物品已正确归位；
- `physical_result_verified`：电控物理反馈（如果有），仍然要 BR 视觉重新确认塔顶属于同一塔且朝上颜色正确；
- `actuator_stopped`：底盘停止必须来自真实速度/电控安全反馈；不能因为上位机发了 0 cmd_vel 就当作安全驻停；
- `sequence`：必须和当前 ControllerCommand 对应，旧序号直接拒绝。

上位机**不实现电机控制**，只通过唯一串口出口输出请求、解析真实 ReceiveData 回复。不能凭空生成 success。无 CRC 的串口协议需严格帧头/长度/超时/指令序号约束，仍存在噪声误判风险；涉及实际安全停机必须有独立硬件保障。

见 `docs/SERIAL_WIRE_FORMAT.md`，协议最终对照你的 `types.h` 再锁定。
