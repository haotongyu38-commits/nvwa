#include "nvwa_facts/tf.hpp"

#include <cmath>
#include <deque>
#include <set>

namespace nvwa::facts
{
namespace tf
{
namespace
{
Vec3 mat_vec(const Matrix3 & matrix, const Vec3 & vector)
{
  return Vec3(
    matrix[0][0] * vector.x + matrix[0][1] * vector.y + matrix[0][2] * vector.z,
    matrix[1][0] * vector.x + matrix[1][1] * vector.y + matrix[1][2] * vector.z,
    matrix[2][0] * vector.x + matrix[2][1] * vector.y + matrix[2][2] * vector.z);
}

Matrix3 mat_mul(const Matrix3 & left, const Matrix3 & right)
{
  Matrix3 product{};
  for (std::size_t row = 0; row < 3; ++row) {
    for (std::size_t column = 0; column < 3; ++column) {
      double sum = 0.0;
      for (std::size_t k = 0; k < 3; ++k) {
        sum += left[row][k] * right[k][column];
      }
      product[row][column] = sum;
    }
  }
  return product;
}

Matrix3 transpose(const Matrix3 & matrix)
{
  Matrix3 result{};
  for (std::size_t row = 0; row < 3; ++row) {
    for (std::size_t column = 0; column < 3; ++column) {
      result[row][column] = matrix[column][row];
    }
  }
  return result;
}
}  // namespace

FrameMismatch::FrameMismatch(const std::string & message)
: std::runtime_error(message)
{
}

FrameGraphError::FrameGraphError(const std::string & message)
: std::runtime_error(message)
{
}

Transform Transform::from_rpy(const Vec3 & translation, double roll, double pitch, double yaw)
{
  const double cos_roll = std::cos(roll);
  const double sin_roll = std::sin(roll);
  const double cos_pitch = std::cos(pitch);
  const double sin_pitch = std::sin(pitch);
  const double cos_yaw = std::cos(yaw);
  const double sin_yaw = std::sin(yaw);
  Transform transform;
  transform.translation = translation;
  transform.rotation = Matrix3{{
    {cos_yaw* cos_pitch, cos_yaw* sin_pitch* sin_roll - sin_yaw* cos_roll,
      cos_yaw* sin_pitch* cos_roll + sin_yaw* sin_roll},
    {sin_yaw* cos_pitch, sin_yaw* sin_pitch* sin_roll + cos_yaw* cos_roll,
      sin_yaw* sin_pitch* cos_roll - cos_yaw* sin_roll},
    {-sin_pitch, cos_pitch* sin_roll, cos_pitch* cos_roll},
  }};
  return transform;
}

Transform Transform::identity()
{
  return Transform{};
}

Transform Transform::from_quaternion(
  const Vec3 & translation, double x, double y, double z, double w)
{
  Transform transform;
  transform.translation = translation;
  transform.rotation = Matrix3{{
    {1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)},
    {2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)},
    {2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)},
  }};
  return transform;
}

Vec3 Transform::apply(const Vec3 & point) const
{
  return mat_vec(rotation, point) + translation;
}

std::vector<Vec3> Transform::apply_array(const std::vector<Vec3> & points) const
{
  std::vector<Vec3> transformed;
  transformed.reserve(points.size());
  for (const Vec3 & point : points) {
    transformed.push_back(apply(point));
  }
  return transformed;
}

Vec3 Transform::apply_direction(const Vec3 & direction) const
{
  return mat_vec(rotation, direction);
}

Transform Transform::compose(const Transform & source_to_intermediate) const
{
  Transform result;
  result.translation = apply(source_to_intermediate.translation);
  result.rotation = mat_mul(rotation, source_to_intermediate.rotation);
  return result;
}

Transform Transform::inverse() const
{
  const Matrix3 inverse_rotation = transpose(rotation);
  Transform result;
  result.rotation = inverse_rotation;
  result.translation = mat_vec(inverse_rotation, translation.scale(-1.0));
  return result;
}

std::array<double, 4> Transform::to_quaternion() const
{
  const Matrix3 & matrix = rotation;
  const double trace = matrix[0][0] + matrix[1][1] + matrix[2][2];
  if (trace > 0.0) {
    const double scale = 0.5 / std::sqrt(trace + 1.0);
    return {{
      (matrix[2][1] - matrix[1][2]) * scale, (matrix[0][2] - matrix[2][0]) * scale,
      (matrix[1][0] - matrix[0][1]) * scale, 0.25 / scale}};
  }
  if (matrix[0][0] > matrix[1][1] && matrix[0][0] > matrix[2][2]) {
    const double scale = 2.0 * std::sqrt(1.0 + matrix[0][0] - matrix[1][1] - matrix[2][2]);
    return {{
      0.25 * scale, (matrix[0][1] + matrix[1][0]) / scale, (matrix[0][2] + matrix[2][0]) / scale,
      (matrix[2][1] - matrix[1][2]) / scale}};
  }
  if (matrix[1][1] > matrix[2][2]) {
    const double scale = 2.0 * std::sqrt(1.0 + matrix[1][1] - matrix[0][0] - matrix[2][2]);
    return {{
      (matrix[0][1] + matrix[1][0]) / scale, 0.25 * scale, (matrix[1][2] + matrix[2][1]) / scale,
      (matrix[0][2] - matrix[2][0]) / scale}};
  }
  const double scale = 2.0 * std::sqrt(1.0 + matrix[2][2] - matrix[0][0] - matrix[1][1]);
  return {{
    (matrix[0][2] + matrix[2][0]) / scale, (matrix[1][2] + matrix[2][1]) / scale,
    0.25 * scale, (matrix[1][0] - matrix[0][1]) / scale}};
}

Matrix4 Transform::to_matrix() const
{
  Matrix4 matrix{};
  for (std::size_t row = 0; row < 3; ++row) {
    for (std::size_t column = 0; column < 3; ++column) {
      matrix[row][column] = rotation[row][column];
    }
    matrix[row][3] = (row == 0) ? translation.x : ((row == 1) ? translation.y : translation.z);
  }
  matrix[3][3] = 1.0;
  return matrix;
}

void FrameGraph::broadcast(
  const std::string & parent_frame, const std::string & child_frame,
  const Transform & parent_from_child)
{
  edges_[child_frame].emplace_back(parent_frame, parent_from_child);
  edges_[parent_frame].emplace_back(child_frame, parent_from_child.inverse());
}

Transform FrameGraph::lookup(const std::string & target_frame, const std::string & source_frame) const
{
  if (source_frame == target_frame) {
    return Transform::identity();
  }
  std::deque<std::pair<std::string, Transform>> queue;
  queue.emplace_back(source_frame, Transform::identity());
  std::set<std::string> visited{source_frame};
  while (!queue.empty()) {
    const std::string frame = queue.front().first;
    const Transform accumulated = queue.front().second;
    queue.pop_front();
    const auto iterator = edges_.find(frame);
    if (iterator == edges_.end()) {
      continue;
    }
    for (const auto & edge : iterator->second) {
      const std::string & next_frame = edge.first;
      if (visited.count(next_frame) != 0U) {
        continue;
      }
      // next_from_current(target<-当前) 复合 accumulated(当前<-source)
      const Transform result = edge.second.compose(accumulated);
      if (next_frame == target_frame) {
        return result;
      }
      visited.insert(next_frame);
      queue.emplace_back(next_frame, result);
    }
  }
  throw FrameGraphError(
    "TF 不连通：" + source_frame + " -> " + target_frame + "（检查 frames 配置与广播顺序）");
}

bool FrameGraph::known(const std::string & frame) const
{
  return edges_.find(frame) != edges_.end();
}

Pose3 FrameGraph::transform_pose(const Pose3 & pose, const std::string & target_frame) const
{
  const Transform transform = lookup(target_frame, pose.frame_id);
  const Matrix3 source_rotation =
    Transform::from_rpy(Vec3(0.0, 0.0, 0.0), pose.roll, pose.pitch, pose.yaw).rotation;
  const std::array<double, 3> rpy = rpy_from_matrix(mat_mul(transform.rotation, source_rotation));
  return Pose3(transform.apply(pose.position), rpy[0], rpy[1], rpy[2], target_frame);
}

std::array<double, 3> rpy_from_matrix(const Matrix3 & rotation)
{
  const double pitch = std::asin(std::max(-1.0, std::min(1.0, -rotation[2][0])));
  const double roll = std::atan2(rotation[2][1], rotation[2][2]);
  const double yaw = std::atan2(rotation[1][0], rotation[0][0]);
  return {{roll, pitch, yaw}};
}

void require_frame(
  const std::string & actual, const std::string & expected, const std::string & what)
{
  if (actual != expected) {
    throw FrameMismatch(
      what + " 的 frame_id 是 '" + actual + "'，但本算子要求 '" + expected + "'。" +
      "点云/位姿必须由上游统一转到 base_link（见 pipeline.ingest_* 的说明）");
  }
}
}  // namespace tf
}  // namespace nvwa::facts
