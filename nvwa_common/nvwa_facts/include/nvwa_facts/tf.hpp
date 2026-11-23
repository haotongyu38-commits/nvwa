// 刚体变换与帧图。
//
// 职责边界（重要）
// ----------------
// 本包**不拥有** base_link 这棵完整的 TF 树。视觉只做两件事：
// 1. 头部相机的**静态外参**（底盘固定）—— 可以写死，由标定脚本产出；
// 2. 腕部相机的**动态链** base_link -> arm_base -> ee_link -> wrist_camera_link ——
//    **必须运行时向 tf2 查询**，绝不能写死。腕部相机的位姿随臂运动，写死的外参在臂一动的
//    瞬间就变成系统性误差（可达 100 mm 量级）。
//
// FrameGraph 是给离线单测与回放用的**轻量 TF 替身**：接口与 tf2 一一对应，
// 因此同一份 pipeline 代码在无 ROS 环境下也能跑通，不需要 mock 掉整棵 TF 树。
#pragma once

#include <array>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "nvwa_facts/types.hpp"

namespace nvwa::facts
{
namespace tf
{
class FrameMismatch : public std::runtime_error
{
public:
  explicit FrameMismatch(const std::string & message);
};

class FrameGraphError : public std::runtime_error
{
public:
  explicit FrameGraphError(const std::string & message);
};

struct Transform {
  Vec3 translation;
  Matrix3 rotation{{
    {1.0, 0.0, 0.0},
    {0.0, 1.0, 0.0},
    {0.0, 0.0, 1.0},
  }};

  static Transform from_rpy(
    const Vec3 & translation, double roll, double pitch, double yaw);
  static Transform identity();
  static Transform from_quaternion(
    const Vec3 & translation, double x, double y, double z, double w);

  Vec3 apply(const Vec3 & point) const;
  std::vector<Vec3> apply_array(const std::vector<Vec3> & points) const;
  Vec3 apply_direction(const Vec3 & direction) const;
  Transform compose(const Transform & source_to_intermediate) const;
  Transform inverse() const;
  std::array<double, 4> to_quaternion() const;
  Matrix4 to_matrix() const;
};

class FrameGraph
{
public:
  void broadcast(
    const std::string & parent_frame, const std::string & child_frame,
    const Transform & parent_from_child);

  Transform lookup(const std::string & target_frame, const std::string & source_frame) const;

  bool known(const std::string & frame) const;

  Pose3 transform_pose(const Pose3 & pose, const std::string & target_frame) const;

private:
  std::map<std::string, std::vector<std::pair<std::string, Transform>>> edges_;
};

std::array<double, 3> rpy_from_matrix(const Matrix3 & rotation);

void require_frame(const std::string & actual, const std::string & expected, const std::string & what);
}  // namespace tf
}  // namespace nvwa::facts
