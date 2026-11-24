# 合并记录：`origin/main` → 分支 `A`

- 合并提交：`9d34cda`
- 合并基线：`639d2a7`（A） + `751fbd1`（origin/main，10 个提交 / 196 个文件）
- 验证：`colcon build` 56 包通过 · `colcon test` **1005 用例 0 失败** · `pytest` 全过

## 冲突 1：`nvwa_interfaces/CMakeLists.txt`

两边都重新生成过接口清单。这类冲突**不能手工挑条目**：漏一个接口 CMake 不一定报错，
要到运行期才发现消息类型不存在。

处理方式：丢弃两边清单，从文件系统重新生成 `rosidl_generate_interfaces` 的全部条目
（msg/srv/action 共 **84** 个），依赖取两边并集：

```
builtin_interfaces std_msgs geometry_msgs sensor_msgs action_msgs
```

合并后必须实测构建，`Summary: 56 packages finished` 才算过。

## 冲突 2：`nvwa_br_pose_fusion/src/pose_fusion_node.cpp`

对方重写 143 / −87 行（联合双相机 RGBD 优化、可见面角点拟合、采集缓存、PnP 假设筛选），
我在同一文件加过 R8 闸门。逐条核对结果：

| 我方闸门 | `origin/main` 实现 | 结论 |
|---|---|---|
| `max_reprojection_rmse_px` 默认 3.0 | 默认已是 3.0 | 等价 |
| 未标定填 NaN 协方差 | `covariance.fill(quiet_NaN())` | 等价 |
| 深度反证 → `PNP_ONLY_DEPTH_REJECTED` | 同名质量标记 + `corner_rmse_m<=0.015` + `checkDepthSurface` | 对方**更严** |
| 90° yaw 对称歧义拒绝 | `equivalentCubeGeometry` 判"同一位姿的对称重标号" | **策略分歧** |

前三项合并后保留，且判定比原来的 50 mm 单角点阈值更严（1.5 cm 角点残差 + 表面一致）。

### 第四项：策略分歧，取对方版本

- **我方原做法**：两个假设相差 90°，重投影几乎一样，若深度也无法消解 → 拒绝
  （`AMBIGUOUS_YAW_SYMMETRY`），不输出位姿。
- **对方做法**：立方体的符号轴重标号不算新位姿，直接采纳最优候选，方向语义交给颜色层。

选择对方版本，理由：

1. 对方重构了整段融合逻辑，硬塞我方检查会破坏其任务链；
2. "几何无法区分时由语义层定方向"与项目既有规定一致
   （对手塔顶翻转必须靠语义颜色 + 物理验证，而不是几何猜测）。

**这不是悄悄丢掉。** 若之后确实需要，应加一道**独立的歧义诊断**（只发诊断、不改变
采纳行为），而不是把拒绝逻辑塞回融合主路径。当前状态：不诊断、不拒绝，按对方语义。

## 已确认不受影响的本次改动

- `nvwa_registration_health`、`nvwa_localization_watchdog`、`point_lio_adapter`
- `field/generators/*`、`nvwa_facts/`、`scripts/test_all.sh` 的动态 CTest 发现
- 上游 `small_gicp_relocalization` 保持基线，未参与冲突
