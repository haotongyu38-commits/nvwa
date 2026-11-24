// RelativeTargetPose 消息的装配（R3.1.1）。
//
// 为什么把这段从节点里抽出来：装配逻辑内联在 `publish_relative_pose()` 里时，
// 只有把节点跑起来才看得见结果 —— "姿态不可观测却发了单位矩阵"这种缺陷
// 纯函数测试根本抓不到。抽成纯函数后可以对**消息内容本身**做回归。
#pragma once

#include "nvwa_interfaces/msg/relative_target_pose.hpp"
#include "nvwa_tr_servo/logo_pose_fact.hpp"
#include "nvwa_tr_servo/pose_transform.hpp"

namespace nvwa::servo
{
// 关键约定：
//   valid          = 参考点平移可用（**不**代表姿态可用）
//   rotation_valid = rotation_target 是 frame_id 下的真实测量
// 姿态不可观测时 rotation_target 九个数全是 NaN，绝不发单位矩阵。
nvwa_interfaces::msg::RelativeTargetPose make_relative_pose_message(
  const LogoPoseFact & fact, const PoseTransformResult & pose);

// 丢失/停车：所有测量字段显式失效（含 rotation_target 全 NaN）。
nvwa_interfaces::msg::RelativeTargetPose make_lost_relative_pose();
}  // namespace nvwa::servo
