#include "nvwa_br_detector/node.hpp"

#include "nvwa_br_detector/logo_source_merge.hpp"
#include "nvwa_br_detector/bench_blob_split.hpp"
#include <algorithm>
#include <fstream>
#include <sstream>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include <opencv2/imgproc.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/time.h>
#include "nvwa_facts/rules.hpp"
#include "nvwa_facts/terminal.hpp"
#include "nvwa_br_perception_core/layer_alignment.hpp"
#include "nvwa_br_perception_core/operators.hpp"
#include "nvwa_br_perception_core/rgbd_face_sampling.hpp"
#include "nvwa_br_perception_core/transfer.hpp"

namespace nvwa::detector
{
namespace {
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

// 组装单条阶段诊断（T4 只读调试流）。
nvwa_interfaces::msg::VisionDiagnostic make_diag(
  const std::string & stage, const std::string & status, const std::string & reason,
  int candidate_id = -1)
{
  nvwa_interfaces::msg::VisionDiagnostic diag;
  diag.stage = stage;
  diag.status = status;
  diag.reason = reason;
  diag.candidate_id = candidate_id;
  return diag;
}
}  // namespace

namespace
{
constexpr double kPi = 3.14159265358979323846;

// P1/8：轻量 RAII steady_clock 计时器。**只测墙钟耗时、只做性能诊断**，
// 绝不参与 ROS clock / 采集时刻 / 龄期判据（那些判据只认 now() 与 header.stamp）。
class ScopedTimer
{
public:
  explicit ScopedTimer(double & out_ms)
  : out_ms_(out_ms), start_(std::chrono::steady_clock::now())
  {
  }
  ~ScopedTimer()
  {
    const auto end = std::chrono::steady_clock::now();
    out_ms_ += std::chrono::duration<double, std::milli>(end - start_).count();
  }
  ScopedTimer(const ScopedTimer &) = delete;
  ScopedTimer & operator=(const ScopedTimer &) = delete;

private:
  double & out_ms_;
  std::chrono::steady_clock::time_point start_;
};

std::string format_ms(double ms)
{
  std::ostringstream stream;
  stream << std::fixed << std::setprecision(1) << ms;
  return stream.str();
}

std::vector<common::Vec3> within_box(
  const std::vector<common::Vec3> & points, const common::Vec3 & center,
  const std::array<double, 3> & half)
{
  std::vector<common::Vec3> kept;
  kept.reserve(points.size());
  for (const auto & point : points) {
    if (
      std::fabs(point.x - center.x) <= half[0] && std::fabs(point.y - center.y) <= half[1] &&
      std::fabs(point.z - center.z) <= half[2]) {
      kept.push_back(point);
    }
  }
  return kept;
}

std::vector<common::Vec3> within_box_z(
  const std::vector<common::Vec3> & points, const common::Vec3 & center,
  const std::array<double, 3> & half, double z_min, double z_max)
{
  std::vector<common::Vec3> kept;
  kept.reserve(points.size());
  for (const auto & point : points) {
    if (
      std::fabs(point.x - center.x) <= half[0] && std::fabs(point.y - center.y) <= half[1] &&
      point.z >= z_min && point.z <= z_max) {
      kept.push_back(point);
    }
  }
  return kept;
}

std::optional<double> view_angle_deg(
  const common::Vec3 & camera_position, const std::vector<common::Vec3> & points)
{
  if (points.empty()) {
    return std::nullopt;
  }
  common::Vec3 centroid;
  for (const auto & point : points) {
    centroid = centroid + point;
  }
  centroid = centroid * (1.0 / static_cast<double>(points.size()));
  const common::Vec3 ray = camera_position - centroid;
  const double length = ray.norm();
  if (length < 1e-9) {
    return std::nullopt;
  }
  const double cosine = std::max(-1.0, std::min(1.0, ray.z / length));
  return std::acos(cosine) * 180.0 / kPi;
}

double yaw_from_quaternion(double x, double y, double z, double w)
{
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

std::array<double, 4> quaternion_from_yaw(double yaw)
{
  return {{0.0, 0.0, std::sin(yaw * 0.5), std::cos(yaw * 0.5)}};
}

std_msgs::msg::Header make_header(const std::string & frame_id, double stamp_s)
{
  const StampParts parts = stamp_to_parts(stamp_s);
  std_msgs::msg::Header header;
  header.frame_id = frame_id;
  header.stamp.sec = parts.sec;
  header.stamp.nanosec = parts.nanosec;
  return header;
}

void fill_pose(geometry_msgs::msg::Pose & pose, const PoseFacts & data)
{
  pose.position.x = data.x;
  pose.position.y = data.y;
  pose.position.z = data.z;
  const std::array<double, 4> quaternion = quaternion_from_yaw(data.yaw);
  pose.orientation.x = quaternion[0];
  pose.orientation.y = quaternion[1];
  pose.orientation.z = quaternion[2];
  pose.orientation.w = quaternion[3];
}

nvwa_interfaces::msg::Block to_block_msg(const PieceFacts & data)
{
  nvwa_interfaces::msg::Block message;
  message.header = make_header(data.frame_id, data.stamp_s);
  message.slot_id = data.slot_id;
  message.track_id = data.track_id;
  message.kind = data.kind;
  message.color = data.color;
  message.up_face = data.up_face;
  message.source_level = data.source_level;
  message.confidence = static_cast<float>(data.confidence);
  message.graspable = data.graspable;
  message.stack_index = static_cast<std::uint8_t>(std::max(0, data.stack_index));
  fill_pose(message.pose, PoseFacts{data.pose.x, data.pose.y, data.pose.z, data.pose.roll, data.pose.pitch, data.pose.yaw});
  PoseFacts top_pose;
  top_pose.x = data.top_pose.x;
  top_pose.y = data.top_pose.y;
  top_pose.z = data.top_pose.z;
  top_pose.yaw = data.top_pose.yaw;
  fill_pose(message.top_pose, top_pose);
  message.dimensions.x = data.dimensions.x;
  message.dimensions.y = data.dimensions.y;
  message.dimensions.z = data.dimensions.z;
  message.flip.needed = data.flip.needed;
  message.flip.target_color = data.flip.target_color;
  message.flip.axis.x = data.flip.axis[0];
  message.flip.axis.y = data.flip.axis[1];
  message.flip.axis.z = data.flip.axis[2];
  message.flip.angle_deg = data.flip.angle_deg;
  message.flip.flip_required = data.flip.flip_required;
  message.flip.flip_plan_valid = data.flip.flip_plan_valid;
  message.flip.orientation_observable = data.flip.orientation_observable;
  for (std::size_t index = 0; index < 4; ++index) {
    message.image_bbox[index] = data.image_bbox[index];
  }
  message.image_bbox_valid = data.image_bbox_valid;
  return message;
}

nvwa_interfaces::msg::Tower to_tower_msg(const TowerFacts & data)
{
  nvwa_interfaces::msg::Tower message;
  message.header = make_header("base_link", data.stamp_s);
  message.slot_id = data.slot_id;
  message.level = data.level;
  message.is_public_build_zone = data.is_public_build_zone;
  message.state = data.state;
  message.height_m = static_cast<float>(data.height_m);
  message.top_edge_m = static_cast<float>(data.top_edge_m);
  message.footprint_m = static_cast<float>(data.footprint_m);
  // 垂直度不可测时发 NaN 而不是 0：0 会被读成"很直、可以继续叠"，而实际是"没量"。
  message.verticality_deg =
    data.verticality_valid ? data.verticality_deg : std::numeric_limits<double>::quiet_NaN();
  message.verticality_valid = data.verticality_valid;
  message.top_face = data.top_face;
  message.scoring_team = data.scoring_team;
  message.layers = data.layers;
  message.confidence = static_cast<float>(data.confidence);
  message.source_level = data.source_level;
  message.structurally_complete = data.structurally_complete;
  message.alignment_verified = data.alignment_verified;
  message.alignment_pair_count = data.alignment_pair_count;
  message.alignment_pair_verified = data.alignment_pair_verified;
  message.alignment_precise = data.alignment_precise;
  message.alignment_requires_edges = data.alignment_requires_edges;
  message.alignment_reason = data.alignment_reason;
  message.foundation_team = data.foundation_team;
  message.middle_team = data.middle_team;
  message.top_face_team = data.top_face_team;
  return message;
}

nvwa_interfaces::msg::SlotRecord to_slot_msg(const SlotFacts & data)
{
  nvwa_interfaces::msg::SlotRecord message;
  message.header = make_header("base_link", data.observed_at_s);
  message.group = data.group;
  message.slot_id = data.slot_id;
  message.state = data.state;
  message.confidence = static_cast<float>(data.confidence);
  message.observed_at_s = data.observed_at_s;
  message.source_level = data.source_level;
  message.ttl_s = data.ttl_s;
  message.detail = data.detail;
  return message;
}

nvwa_interfaces::msg::VisionEvent to_event_msg(const EventFacts & data)
{
  nvwa_interfaces::msg::VisionEvent message;
  message.header = make_header("base_link", data.stamp_s);
  message.code = data.code;
  message.source_id = data.source_id;
  message.confidence = static_cast<float>(data.confidence);
  message.detail = data.detail;
  message.stamp_s = data.stamp_s;
  return message;
}

nvwa_interfaces::msg::CuboidObservation to_cuboid_msg(const CuboidFacts & data)
{
  nvwa_interfaces::msg::CuboidObservation message;
  message.header = make_header("base_link", data.stamp_s);
  message.track_id = data.track_id;
  message.slot_id = data.slot_id;
  message.kind = data.kind;
  message.team_color = data.team_color;
  message.pose = geometry_msgs::msg::Pose{};
  message.pose.position.x = data.pose.x;
  message.pose.position.y = data.pose.y;
  message.pose.position.z = data.pose.z;
  const std::array<double, 4> q = quaternion_from_yaw(data.pose.yaw);
  message.pose.orientation.x = q[0];
  message.pose.orientation.y = q[1];
  message.pose.orientation.z = q[2];
  message.pose.orientation.w = q[3];
  message.dimensions.x = data.dimensions.x;
  message.dimensions.y = data.dimensions.y;
  message.dimensions.z = data.dimensions.z;
  message.pose_covariance = data.pose_covariance;
  message.visible_edge_count = static_cast<std::uint32_t>(data.visible_edge_count);
  message.visible_faces = data.visible_faces;
  message.measured_edge_long_m = data.measured_edge_long_m;
  message.measured_edge_short_m = data.measured_edge_short_m;
  message.top_visible_ratio = data.top_visible_ratio;
  message.center_constraints = data.center_constraints;
  message.edges_3d.reserve(data.edges_3d.size());
  for (const auto & edge : data.edges_3d) {
    nvwa_interfaces::msg::CuboidEdge3D item;
    item.start.x = edge.start[0];
    item.start.y = edge.start[1];
    item.start.z = edge.start[2];
    item.end.x = edge.end[0];
    item.end.y = edge.end[1];
    item.end.z = edge.end[2];
    item.length_m = edge.length_m;
    item.observable = edge.observable;
    item.confidence = static_cast<float>(edge.confidence);
    item.edge_index = edge.edge_index;
    item.cuboid_id = edge.cuboid_id;
    item.direction_axis = edge.direction_axis;
    item.side_sign = edge.side_sign;
    item.obb_residual_m = edge.obb_residual_m;
    item.reason = edge.reason;
    message.edges_3d.push_back(item);
  }
  message.confidence = static_cast<float>(data.confidence);
  message.valid = data.valid;
  message.reason = data.reason;
  return message;
}

nvwa_interfaces::msg::LayerAlignment to_layer_alignment_msg(const LayerAlignmentFacts & data)
{
  nvwa_interfaces::msg::LayerAlignment message;
  message.header = make_header("base_link", data.stamp_s);
  message.tower_slot = data.tower_slot;
  message.lower_id = data.lower_id;
  message.upper_id = data.upper_id;
  message.dx_m = data.dx_m;
  message.dy_m = data.dy_m;
  message.delta_yaw_rad = data.delta_yaw_rad;
  message.tilt_deg = data.tilt_deg;
  message.support_overlap_ratio = data.support_overlap_ratio;
  message.max_extent_m = data.max_extent_m;
  message.valid = data.valid;
  message.confidence = static_cast<float>(data.confidence);
  message.reason = data.reason;
  message.edge_match_count = data.edge_match_count;
  message.edge_max_error_m = data.edge_max_error_m;
  message.edge_angle_error_deg = data.edge_angle_error_deg;
  message.edge_alignment_valid = data.edge_alignment_valid;
  message.edge_evidence_conflict = data.edge_evidence_conflict;
  message.correction_x_m = data.correction_x_m;
  message.correction_y_m = data.correction_y_m;
  message.center_uncertainty_m = data.center_uncertainty_m;
  message.edge_pairs.reserve(data.edge_pairs.size());
  for (const auto & pair : data.edge_pairs) {
    nvwa_interfaces::msg::EdgePairError item;
    item.lower_edge_index = pair.lower_edge_index;
    item.upper_edge_index = pair.upper_edge_index;
    item.direction_axis = pair.direction_axis;
    item.distance_m = pair.distance_m;
    item.angle_deg = pair.angle_deg;
    item.offset_x_m = pair.offset_x_m;
    item.offset_y_m = pair.offset_y_m;
    item.endpoint_gap_m = pair.endpoint_gap_m;
    item.observable = pair.observable;
    message.edge_pairs.push_back(item);
  }
  return message;
}

nvwa_interfaces::msg::TopOrientation to_top_orientation_msg(const TopOrientationFacts & data)
{
  nvwa_interfaces::msg::TopOrientation message;
  message.header = make_header("base_link", data.stamp_s);
  message.slot_id = data.slot_id;
  message.up_face = data.up_face;
  message.mixed_face_red_direction_3d.x = data.red_direction[0];
  message.mixed_face_red_direction_3d.y = data.red_direction[1];
  message.mixed_face_red_direction_3d.z = data.red_direction[2];
  message.red_pure_normal.x = data.red_normal[0];
  message.red_pure_normal.y = data.red_normal[1];
  message.red_pure_normal.z = data.red_normal[2];
  message.blue_pure_normal.x = data.blue_normal[0];
  message.blue_pure_normal.y = data.blue_normal[1];
  message.blue_pure_normal.z = data.blue_normal[2];
  message.orientation_valid = data.orientation_valid;
  message.flip_plan_valid = data.flip_plan_valid;
  message.flip_axis.x = data.flip_axis[0];
  message.flip_axis.y = data.flip_axis[1];
  message.flip_axis.z = data.flip_axis[2];
  message.flip_angle_deg = data.flip_angle_deg;
  message.confidence = static_cast<float>(data.confidence);
  message.reason = data.reason;
  return message;
}

nvwa_interfaces::msg::TowerAffiliation to_tower_affiliation_msg(const TowerAffiliationFacts & data)
{
  nvwa_interfaces::msg::TowerAffiliation message;
  message.header = make_header("base_link", data.stamp_s);
  message.slot_id = data.slot_id;
  message.foundation_team = data.foundation_team;
  message.middle_team = data.middle_team;
  message.top_face_team = data.top_face_team;
  message.scoring_team = data.scoring_team;
  message.is_opponent_base = data.is_opponent_base;
  message.is_opponent_scoring = data.is_opponent_scoring;
  message.valid = data.valid;
  message.confidence = static_cast<float>(data.confidence);
  message.reason = data.reason;
  return message;
}

int bytes_per_pixel(const std::string & encoding)
{
  if (encoding.rfind("16U", 0) == 0 || encoding.rfind("16S", 0) == 0) {
    return 2;
  }
  if (encoding.rfind("32F", 0) == 0) {
    return 4;
  }
  return 0;
}
}  // namespace

// ---------------------------------------------------------------------------
// 限频告警
// ---------------------------------------------------------------------------
void ThrottledWarn::warn(
  const rclcpp::Logger & logger, const std::string & key, const std::string & message,
  double now_s)
{
  const auto found = last_s_.find(key);
  // 时刻倒退（时钟跳变、仿真时间重置）时也放一条：否则"时间一旦回退，告警就永久静默"，
  // 而时钟回退本身往往正是故障的一部分。
  const bool due = found == last_s_.end() || now_s < found->second ||
                   (now_s - found->second) >= period_s;
  if (!due) {
    return;
  }
  last_s_[key] = now_s;
  RCLCPP_WARN(logger, "%s", message.c_str());
}

// ---------------------------------------------------------------------------
// 图像消息 <-> cv::Mat
// ---------------------------------------------------------------------------
namespace
{
bool validate_image_layout(
  std::size_t width, std::size_t height, std::size_t step, std::size_t data_size,
  std::size_t bytes_per_pixel, std::string & detail)
{
  if (width == 0 || height == 0) {
    detail = "width/height 为 0（没有像素可读）";
    return false;
  }
  if (bytes_per_pixel == 0) {
    detail = "每像素字节数为 0（编码无法识别）";
    return false;
  }
  if (step == 0) {
    detail = "step 为 0（缺少每行字节数）";
    return false;
  }
  if (width > (std::numeric_limits<std::size_t>::max() / bytes_per_pixel)) {
    detail = "width 过大，宽度*每像素字节数会溢出";
    return false;
  }
  const std::size_t min_row_bytes = width * bytes_per_pixel;
  if (step < min_row_bytes) {
    char buffer[192];
    std::snprintf(
      buffer, sizeof(buffer), "step=%zu 小于每行真实字节数 %zu（宽 %zu x 每像素 %zu 字节）",
      step, min_row_bytes, width, bytes_per_pixel);
    detail = buffer;
    return false;
  }
  if (height - 1 > (std::numeric_limits<std::size_t>::max() / step)) {
    detail = "height/step 过大，缓冲区需求计算会溢出";
    return false;
  }
  const std::size_t min_buffer = step * (height - 1) + min_row_bytes;
  if (data_size < min_buffer) {
    char buffer[192];
    std::snprintf(
      buffer, sizeof(buffer), "data=%zu 字节，至少要 %zu 字节（%zux%zu，step=%zu）", data_size,
      min_buffer, width, height, step);
    detail = buffer;
    return false;
  }
  return true;
}
}  // namespace

bool image_to_bgr(
  const sensor_msgs::msg::Image & message, cv::Mat & out, ThrottledWarn & warner, double now_s)
{
  const rclcpp::Logger logger = rclcpp::get_logger("nvwa_br_detector.image");
  const std::string & encoding = message.encoding;
  // 按 encoding 算每像素通道数。未知编码**直接丢帧**：猜一个通道数的后果是整幅图错位，
  // 而错位不会报错，只会表现成"抓空"。
  const std::size_t channels =
    (encoding == "bgr8" || encoding == "rgb8") ? 3U
    : (encoding == "bgra8" || encoding == "rgba8") ? 4U
    : (encoding == "mono8") ? 1U
                             : 0U;
  if (channels == 0) {
    warner.warn(
      logger, "image_encoding",
      "不支持的图像编码 encoding=" + encoding + "（需要 bgr8/rgb8/bgra8/rgba8/mono8）——丢弃本帧",
      now_s);
    return false;
  }
  std::string detail;
  if (!validate_image_layout(
        message.width, message.height, message.step, message.data.size(), channels, detail)) {
    warner.warn(logger, "image_layout", "图像字段不自洽：" + detail + " ——丢弃本帧", now_s);
    return false;
  }
  const int rows = static_cast<int>(message.height);
  const int cols = static_cast<int>(message.width);
  // 校验通过后 step 必然 >= 每行真实字节数，转 int 不会溢出（校验里已放过 width 溢出检查）。
  const std::size_t step = message.step;
  std::uint8_t * data = const_cast<std::uint8_t *>(message.data.data());
  // ROS 的 Image 约定 step 是"每行字节数"，padding 必须带上，否则图像会错行。
  if (encoding == "bgr8") {
    // 零拷贝视图：生命周期到 message 结束（见头文件 @warning）。
    out = cv::Mat(rows, cols, CV_8UC3, data, step);
    return true;
  }
  if (encoding == "rgb8") {
    const cv::Mat view(rows, cols, CV_8UC3, data, step);
    cv::cvtColor(view, out, cv::COLOR_RGB2BGR);
    return true;
  }
  if (encoding == "bgra8" || encoding == "rgba8") {
    const cv::Mat view(rows, cols, CV_8UC4, data, step);
    cv::cvtColor(view, out, encoding == "bgra8" ? cv::COLOR_BGRA2BGR : cv::COLOR_RGBA2BGR);
    return true;
  }
  const cv::Mat view(rows, cols, CV_8UC1, data, step);
  cv::cvtColor(view, out, cv::COLOR_GRAY2BGR);
  return true;
}

bool depth_to_meters(
  const sensor_msgs::msg::Image & message, cv::Mat & out, ThrottledWarn & warner, double now_s)
{
  const rclcpp::Logger logger = rclcpp::get_logger("nvwa_br_detector.depth");
  // 只接受 16U（毫米）与 32F（米）。其它编码拒绝而不是猜单位：
  // 猜错的后果是点云整体缩放 1000 倍，而拟合残差依然"看起来正常"。
  const std::size_t bytes = static_cast<std::size_t>(bytes_per_pixel(message.encoding));
  if (bytes == 0) {
    warner.warn(
      logger, "depth_encoding",
      "不支持的深度编码 encoding=" + message.encoding + "（需要 16UC1 毫米或 32FC1 米）——丢弃本帧",
      now_s);
    return false;
  }
  // 深度图与彩色图走同一套字段自洽校验：截断/错步长的深度包同样会读越界。
  std::string detail;
  if (!validate_image_layout(
        message.width, message.height, message.step, message.data.size(), bytes, detail)) {
    warner.warn(logger, "depth_layout", "深度字段不自洽：" + detail + " ——丢弃本帧", now_s);
    return false;
  }
  const int rows = static_cast<int>(message.height);
  const int cols = static_cast<int>(message.width);
  const std::size_t step = message.step;
  std::uint8_t * data = const_cast<std::uint8_t *>(message.data.data());
  if (bytes == 2U) {
    const cv::Mat view(rows, cols, CV_16UC1, data, step);
    // 16UC1 是**毫米**：只在这一点上乘 0.001，下游一律是米。
    // convertTo 会分配新矩阵，因此返回值不别名消息缓冲区（可以安全留存）。
    view.convertTo(out, CV_32FC1, 0.001);
    return true;
  }
  const cv::Mat view(rows, cols, CV_32FC1, data, step);
  // copyTo 同样是新分配：32FC1 的深度值在 ROS 侧常由驱动复用缓冲区，
  // 直接别名会让"下一帧覆盖上一帧"，表现为位姿莫名其妙地跟着相机抖动。
  view.copyTo(out);
  return true;
}

namespace
{
bool find_float32_field(
  const sensor_msgs::msg::PointCloud2 & message, const std::string & name, std::size_t & offset,
  std::string & detail)
{
  for (const auto & field : message.fields) {
    if (field.name != name) {
      continue;
    }
    if (field.datatype != sensor_msgs::msg::PointField::FLOAT32) {
      detail = "字段 " + name + " 的类型不是 FLOAT32（datatype=" +
               std::to_string(static_cast<int>(field.datatype)) + "）";
      return false;
    }
    offset = field.offset;
    // offset+4 必须落在 point_step 内：否则每读一个点就会越过本点、读到相邻字段，
    // 得到的是"看起来像坐标的垃圾"，比直接失败更难查。
    if (offset + sizeof(float) > message.point_step) {
      detail = "字段 " + name + " 的偏移 " + std::to_string(offset) +
               " 超出 point_step=" + std::to_string(message.point_step);
      return false;
    }
    return true;
  }
  detail = "缺少字段 " + name;
  return false;
}
}  // namespace

bool point_cloud_to_points(
  const sensor_msgs::msg::PointCloud2 & message, std::vector<common::Vec3> & out,
  ThrottledWarn & warner, double now_s)
{
  out.clear();
  const rclcpp::Logger logger = rclcpp::get_logger("nvwa_br_detector.point_cloud");
  if (message.width == 0 || message.height == 0 || message.point_step == 0) {
    warner.warn(
      logger, "cloud_shape",
      "点云不可用：width/height/point_step 有 0（width=" + std::to_string(message.width) +
        " height=" + std::to_string(message.height) +
        " point_step=" + std::to_string(message.point_step) + "）——丢弃本帧",
      now_s);
    return false;
  }
  // ---- 1) 三个坐标字段必须在 point_step 内 ----
  std::size_t offset_x = 0;
  std::size_t offset_y = 0;
  std::size_t offset_z = 0;
  std::string detail;
  if (!find_float32_field(message, "x", offset_x, detail) ||
      !find_float32_field(message, "y", offset_y, detail) ||
      !find_float32_field(message, "z", offset_z, detail)) {
    warner.warn(logger, "cloud_fields", "点云字段不可用：" + detail + " ——丢弃本帧", now_s);
    return false;
  }
  // ---- 2) row_step >= width*point_step，且 3) data.size() 必须覆盖到最后一行 ----
  const std::size_t width = message.width;
  const std::size_t height = message.height;
  const std::size_t point_step = message.point_step;
  if (width > (std::numeric_limits<std::size_t>::max() / point_step)) {
    warner.warn(logger, "cloud_shape", "点云 width*point_step 会溢出——丢弃本帧", now_s);
    return false;
  }
  const std::size_t min_row_bytes = width * point_step;
  if (message.row_step < min_row_bytes) {
    warner.warn(
      logger, "cloud_row_step",
      "点云 row_step=" + std::to_string(message.row_step) + " 小于每行真实字节数 " +
        std::to_string(min_row_bytes) + " ——丢弃本帧",
      now_s);
    return false;
  }
  if (height - 1 > (std::numeric_limits<std::size_t>::max() / message.row_step)) {
    warner.warn(logger, "cloud_shape", "点云 height*row_step 会溢出——丢弃本帧", now_s);
    return false;
  }
  const std::size_t min_buffer = message.row_step * (height - 1) + min_row_bytes;
  if (message.data.size() < min_buffer) {
    warner.warn(
      logger, "cloud_data",
      "点云 data=" + std::to_string(message.data.size()) + " 字节，至少要 " +
        std::to_string(min_buffer) + " 字节（" + std::to_string(width) + "x" +
        std::to_string(height) + "，point_step=" + std::to_string(point_step) +
        ", row_step=" + std::to_string(message.row_step) + "）——丢弃本帧",
      now_s);
    return false;
  }

  // 三层校验都过了才允许逐点读：迭代器内部就是按 point_step 前进的裸指针，
  // 一旦字段截断/步长不符就会读越界。
  try {
    sensor_msgs::PointCloud2ConstIterator<float> iter_x(message, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(message, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(message, "z");
    out.reserve(width * height);
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
      const float x = *iter_x;
      const float y = *iter_y;
      const float z = *iter_z;
      // skip_nans：NaN 会让后面的平面/圆拟合得到 NaN 残差，而 NaN 与任何数比较都是
      // false，所有门限会被静默跳过并返回"通过"。
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }
      out.emplace_back(x, y, z);
    }
  } catch (const std::exception & error) {
    // 迭代器仍可能在极端布局下抛（例如 is_dense=false 且行宽不一致），
    // 这里兜底：宁可这一帧没有点，也不能让异常穿出回调。
    out.clear();
    warner.warn(logger, "cloud_iterate", std::string("点云遍历失败：") + error.what(), now_s);
    return false;
  }
  return true;
}

// ---------------------------------------------------------------------------
// 消息 -> 事实
// ---------------------------------------------------------------------------
PieceFacts piece_facts_from_msg(const nvwa_interfaces::msg::Block & item)
{
  PieceFacts facts;
  facts.slot_id = item.slot_id;
  facts.track_id = item.track_id;
  facts.kind = item.kind;
  facts.color = item.color;
  facts.up_face = item.up_face;
  facts.source_level = item.source_level;
  facts.confidence = item.confidence;
  facts.graspable = item.graspable;
  facts.stack_index = item.stack_index;
  facts.pose.x = item.pose.position.x;
  facts.pose.y = item.pose.position.y;
  facts.pose.z = item.pose.position.z;
  // 消息里是四元数，调试窗口只需要偏航；roll/pitch 不显示，因此不反解（少一处歧义）。
  facts.pose.yaw =
    yaw_from_quaternion(item.pose.orientation.x, item.pose.orientation.y, item.pose.orientation.z, item.pose.orientation.w);
  facts.top_pose.x = item.top_pose.position.x;
  facts.top_pose.y = item.top_pose.position.y;
  facts.top_pose.z = item.top_pose.position.z;
  facts.top_pose.yaw = yaw_from_quaternion(
    item.top_pose.orientation.x, item.top_pose.orientation.y, item.top_pose.orientation.z,
    item.top_pose.orientation.w);
  facts.dimensions.x = item.dimensions.x;
  facts.dimensions.y = item.dimensions.y;
  facts.dimensions.z = item.dimensions.z;
  facts.flip.needed = item.flip.needed;
  facts.flip.target_color = item.flip.target_color;
  facts.flip.axis = {{item.flip.axis.x, item.flip.axis.y, item.flip.axis.z}};
  facts.flip.angle_deg = item.flip.angle_deg;
  facts.stamp_s = static_cast<double>(item.header.stamp.sec) + static_cast<double>(item.header.stamp.nanosec) * 1e-9;
  facts.frame_id = item.header.frame_id;
  for (std::size_t index = 0; index < 4; ++index) {
    facts.image_bbox[index] = item.image_bbox[index];
  }
  facts.image_bbox_valid = item.image_bbox_valid;
  return facts;
}

TowerFacts tower_facts_from_msg(const nvwa_interfaces::msg::Tower & item)
{
  TowerFacts facts;
  facts.slot_id = item.slot_id;
  facts.level = item.level;
  facts.is_public_build_zone = item.is_public_build_zone;
  facts.state = item.state;
  facts.height_m = item.height_m;
  facts.top_edge_m = item.top_edge_m;
  facts.footprint_m = item.footprint_m;
  facts.verticality_deg = item.verticality_deg;
  facts.verticality_valid = item.verticality_valid;
  facts.top_face = item.top_face;
  facts.scoring_team = item.scoring_team;
  facts.layers = item.layers;
  facts.confidence = item.confidence;
  facts.source_level = item.source_level;
  facts.stamp_s = static_cast<double>(item.header.stamp.sec) + static_cast<double>(item.header.stamp.nanosec) * 1e-9;
  return facts;
}

SlotFacts slot_facts_from_msg(const nvwa_interfaces::msg::SlotRecord & item)
{
  SlotFacts facts;
  facts.group = item.group;
  facts.slot_id = item.slot_id;
  facts.state = item.state;
  facts.confidence = item.confidence;
  facts.observed_at_s = item.observed_at_s;
  facts.source_level = item.source_level;
  facts.ttl_s = item.ttl_s;
  facts.detail = item.detail;
  return facts;
}

EventFacts event_facts_from_msg(const nvwa_interfaces::msg::VisionEvent & item)
{
  EventFacts facts;
  facts.code = item.code;
  facts.source_id = item.source_id;
  facts.confidence = item.confidence;
  facts.detail = item.detail;
  facts.stamp_s = item.stamp_s;
  return facts;
}

// ---------------------------------------------------------------------------
// 节点
// ---------------------------------------------------------------------------
MeicVisionNode::MeicVisionNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("meic_vision_node", options),
  tf_buffer_(this->get_clock()),
  tf_listener_(tf_buffer_),
  limiter_(15, 1.0)
{
  declare_parameters();
  load_config();

  pipeline_ = std::make_unique<core::VisionPipeline>(config_, config_.team);
  // 2D 预处理的 ROI 与最小连通域像素来自配置；颜色判据只在 color.hpp 里定义一次。
  const std::vector<double> roi(
    config_.cameras.roi_normalized.begin(), config_.cameras.roi_normalized.end());
  image_processor_ = std::make_unique<core::ImagePreprocessor>(
    pipeline_->color(), roi, config_.cameras.min_component_pixels);

  head_intrinsics_ = config_.cameras.head.intrinsics;
  wrist_intrinsics_ = config_.cameras.wrist.intrinsics;
  // 头部相机静态外参：TF 未就绪时的**唯一**兜底来源（腕部绝不兜底）。
  try {
    head_to_base_ = pipeline_->frames().lookup(base_frame_, head_frame_);
  } catch (const std::exception & error) {
    // 配置里没给 head_camera_to_base 时 FrameGraph 会不连通。这不是致命错：
    // 节点仍能跑，只是"TF 未就绪"那一刻会没有兜底（届时会如实报 TF 不可用）。
    RCLCPP_WARN(
      get_logger(), "配置里取不到头部静态外参（%s）：TF 缺失时将没有兜底", error.what());
    head_to_base_ = common::tf::Transform::identity();
  }

  allowed_zones_ = allowed_zones_from_config(config_);

  // ---- 发布器 ----
  stone_enabled_ = declare_parameter<bool>("stone_enabled", false);
  if (camera_only_preview_ && stone_enabled_) {
    throw std::runtime_error(
      "camera_only_preview=true requires stone_enabled=false");
  }
  stone_model_sha_ = declare_parameter<std::string>("stone_sha256",
    "19c554956bdfaad1fca6989d13962e8153b8b2b5a0fd2c9c5feaf49d3c560179");
  // 证据化门控（P0）：原来 `stone_calibrated` / `stone_domain_validated` 两个布尔
  // 参数一旦被配错就直接点亮 `grasp_ready`，等于"没标定也能抓"。布尔现在是**必要
  // 不充分**条件：还必须有证据文件，且文件里的序列号/模型 SHA 与当前一致。
  {
    const bool want_calibrated = declare_parameter<bool>("stone_calibrated", false);
    const bool want_domain = declare_parameter<bool>("stone_domain_validated", false);
    const auto calibration_path =
      declare_parameter<std::string>("stone_calibration_evidence", "");
    const auto domain_path =
      declare_parameter<std::string>("stone_validation_evidence", "");
    const auto serial = declare_parameter<std::string>("stone_camera_serial", "");

    const auto check = [](const std::string & path, const std::string & needles,
                          const std::string & prefix) -> std::string {
      if (path.empty()) {
        return prefix + "_EVIDENCE_MISSING";
      }
      std::ifstream in(path);
      if (!in) {
        return prefix + "_EVIDENCE_MISSING";
      }
      std::stringstream buffer;
      buffer << in.rdbuf();
      const std::string text = buffer.str();
      if (text.size() < 16) {
        return prefix + "_EVIDENCE_EMPTY";
      }
      if (!needles.empty() && text.find(needles) == std::string::npos) {
        return prefix + "_EVIDENCE_MISMATCH";
      }
      return prefix + "_VERIFIED";
    };
    stone_calibration_reason_ = want_calibrated
      ? check(calibration_path, serial, "CALIBRATION")
      : "CALIBRATION_NOT_DECLARED";
    stone_domain_reason_ = want_domain
      ? check(domain_path, stone_model_sha_, "DOMAIN")
      : "DOMAIN_NOT_DECLARED";
    stone_calibrated_ = stone_calibration_reason_ == "CALIBRATION_VERIFIED";
    stone_domain_validated_ = stone_domain_reason_ == "DOMAIN_VERIFIED";
    if (want_calibrated && !stone_calibrated_) {
      RCLCPP_WARN(get_logger(),
        "五色石标定被降级为未验证：%s（需要 stone_calibration_evidence 文件且含序列号 %s）",
        stone_calibration_reason_.c_str(), serial.c_str());
    }
    if (want_domain && !stone_domain_validated_) {
      RCLCPP_WARN(get_logger(),
        "五色石域验证被降级为未验证：%s（需要 stone_validation_evidence 文件且含模型 SHA %s）",
        stone_domain_reason_.c_str(), stone_model_sha_.c_str());
    }
  }
  if (stone_enabled_) {
    stone_pub_ = create_publisher<StoneObservations>("/nuwa/vision/stone/observations", 1);
    stone_sub_ = create_subscription<StoneDetections>("/nuwa/vision/stone/detections", 1,
      [this](StoneDetections::ConstSharedPtr msg) {
        if (msg->camera_id == "head") stone_proposal_ = msg;
      });
  }
  blocks_pub_ = create_publisher<nvwa_interfaces::msg::BlockArray>("/nuwa/vision/blocks", 10);
  towers_pub_ = create_publisher<nvwa_interfaces::msg::TowerArray>("/nuwa/vision/towers", 10);
  world_pub_ = create_publisher<nvwa_interfaces::msg::SlotRecordArray>("/nuwa/vision/world_state", 10);
  events_pub_ = create_publisher<nvwa_interfaces::msg::VisionEventArray>("/nuwa/vision/events", 10);
  cuboids_pub_ =
    create_publisher<nvwa_interfaces::msg::CuboidObservation>("/nuwa/vision/cuboids", 10);
  layer_alignment_pub_ =
    create_publisher<nvwa_interfaces::msg::LayerAlignment>("/nuwa/vision/layer_alignment", 10);
  top_orientation_pub_ =
    create_publisher<nvwa_interfaces::msg::TopOrientation>("/nuwa/vision/top_orientation", 10);
  tower_affiliation_pub_ =
    create_publisher<nvwa_interfaces::msg::TowerAffiliation>("/nuwa/vision/tower_affiliation", 10);
  // T4：只读调试流（候选+阶段诊断）。有界队列 keep_last(2)，生产默认 2 Hz 限流。
  debug_candidates_pub_ = create_publisher<nvwa_interfaces::msg::ColorCandidateDebugArray>(
    "/nuwa/vision/debug/candidates", rclcpp::QoS(2));
  debug_diagnostics_pub_ = create_publisher<nvwa_interfaces::msg::VisionDiagnosticArray>(
    "/nuwa/vision/debug/diagnostics", rclcpp::QoS(2));
  // 1 Hz 输入实况：常驻发布，不依赖是否收到请求 ——
  // "相机有画面、视觉没结果"时最先要回答的就是这张表。
  input_rate_pub_ = create_publisher<nvwa_interfaces::msg::VisionInputRate>(
    "/nuwa/vision/debug/input_rate", rclcpp::QoS(2));
  if (publish_json_) {
    for (const char * name : {"blocks", "towers", "world_state", "events"}) {
      json_pubs_[name] =
        create_publisher<std_msgs::msg::String>(std::string("/nuwa/vision/") + name + "_json", 10);
    }
  }

  // ---- 请求入口（服务 = 推荐；String JSON = 调试/兼容）----
  request_service_ = create_service<nvwa_interfaces::srv::RequestScan>(
    "/nuwa/vision/request_scan",
    [this](
      const std::shared_ptr<nvwa_interfaces::srv::RequestScan::Request> request,
      std::shared_ptr<nvwa_interfaces::srv::RequestScan::Response> response) {
      on_request_scan(request, response);
    });
  subscriptions_.push_back(create_subscription<std_msgs::msg::String>(
    "/nuwa/vision/request", 10,
    [this](std_msgs::msg::String::ConstSharedPtr message) { on_request(message); }));

  // ---- logo 对齐事实（由 nvwa_tr_servo 发布）----
  // 只订阅、不重跑检测：对齐的权威在伺服节点，两端各跑一份必然漂移。
  subscriptions_.push_back(create_subscription<nvwa_interfaces::msg::LogoOffset>(
    logo_offset_topic_, rclcpp::QoS(10),
    [this](nvwa_interfaces::msg::LogoOffset::ConstSharedPtr message) {
      on_logo_offset(message);
    }));

  // ---- logo 单目位姿事实（由 meic_logo_pnp 发布）----
  subscriptions_.push_back(create_subscription<geometry_msgs::msg::PoseStamped>(
    logo_pose_topic_, rclcpp::QoS(10),
    [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
      on_logo_pose(message);
    }));

  // ---- 图像/深度/内参/点云/里程计 ----
  // 图像用 SensorDataQoS（best effort）：相机驱动绝大多数是 best effort，
  // 用可靠的默认 QoS 会一条都收不到，表现成"话题有数据但节点不动"。
  //
  // 队列深度必须是 1（只留最新帧）。这里踩过一个具体的坑：2048x1536 的 bgra8 彩色
  // 每帧 12.6 MB，keep_last(5) 意味着队列里能堆 60 MB / 1 秒的画面。单线程执行器
  // 处理不过来时，回调取到的是**队列最老的那帧**，于是 head_image_ 落后实时
  // 数个帧周期，D3 同步判据（60 ms）必然失败、整帧被丢——现场表现就是
  // "相机好好的、每帧都在丢"，却看不出丢在哪。实时感知里过期帧比缺帧更坏。
  const auto image_qos = rclcpp::SensorDataQoS().keep_last(1);
  subscriptions_.push_back(create_subscription<sensor_msgs::msg::Image>(
    head_rgb_topic_, image_qos,
    [this](sensor_msgs::msg::Image::ConstSharedPtr message) { on_head_image(message); }));
  subscriptions_.push_back(create_subscription<sensor_msgs::msg::Image>(
    head_depth_topic_, image_qos,
    [this](sensor_msgs::msg::Image::ConstSharedPtr message) { on_head_depth(message); }));
  subscriptions_.push_back(create_subscription<sensor_msgs::msg::CameraInfo>(
    head_info_topic_, rclcpp::SensorDataQoS().keep_last(5),
    [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr message) { on_head_info(message); }));
  subscriptions_.push_back(create_subscription<sensor_msgs::msg::PointCloud2>(
    head_points_topic_, image_qos,
    [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) { on_head_cloud(message); }));
  subscriptions_.push_back(create_subscription<sensor_msgs::msg::Image>(
    wrist_rgb_topic_, image_qos,
    [this](sensor_msgs::msg::Image::ConstSharedPtr message) { on_wrist_image(message); }));
  subscriptions_.push_back(create_subscription<sensor_msgs::msg::Image>(
    wrist_depth_topic_, image_qos,
    [this](sensor_msgs::msg::Image::ConstSharedPtr message) { on_wrist_depth(message); }));
  subscriptions_.push_back(create_subscription<sensor_msgs::msg::CameraInfo>(
    wrist_info_topic_, rclcpp::SensorDataQoS().keep_last(5),
    [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr message) { on_wrist_info(message); }));
  subscriptions_.push_back(create_subscription<nav_msgs::msg::Odometry>(
    odom_topic_, 20,
    [this](nav_msgs::msg::Odometry::ConstSharedPtr message) { on_odometry(message); }));

  // 20 ms 一拍：空闲 5 Hz / 被请求 20 Hz 由 tick() 内的节拍控制决定，
  // 定时器只负责"到点看一眼"。用**节点时钟**（不是墙钟）：仿真里 use_sim_time 时
  // 墙钟定时器会让节拍与 header.stamp 完全脱节。
  tick_timer_ = rclcpp::create_timer(
    this, get_clock(), rclcpp::Duration::from_seconds(0.02), [this]() { tick(); });

  // ---- 启动自检：每一项都是**真实检测**的结果，不是写死的勾 ----
  common::terminal::StartupInputs inputs;
  inputs.config_ok = true;
  inputs.backend = image_processor_->backend();
  inputs.slot_count = static_cast<int>(allowed_zones_.size());
  // 冷启动必然 false -> 显示为"等待"（黄圈），而不是红叉：还没收到数据不是故障。
  inputs.depth_ready = head_depth_.has_value();
  inputs.odom_ready = odom_seen_;
  inputs.tf_map_ready = lookup(base_frame_, map_frame_).has_value();
  inputs.team = common::to_string(config_.team);
  common::terminal::TerminalDashboard(true).play_startup(common::terminal::startup_checks(inputs));

  // ---- 帧率 / 龄期预算一致性检查（只告警，不改判据）----
  // 帧龄在 [0, 1/帧率] 上近似均匀分布，所以 1/帧率 一旦超过 pose_max_age_s，
  // 就有相当比例的帧天生超出预算：龄期门控会把这些事实降级成 conf=0 / L3_PRIOR
  // （不可抓）。表现是"能识别到方块，但永远不可抓"——正是最难查的一类现象。
  // 这里必须**说出来**：调帧率和调预算都是现场决策，不能让代码偷偷改判据。
  const double frame_period_s =
    1.0 / static_cast<double>(std::max(1, config_.tracking.frame_rate));
  if (frame_period_s > config_.pose_max_age_s) {
    const double degraded_ratio = 1.0 - config_.pose_max_age_s / frame_period_s;
    RCLCPP_WARN(
      get_logger(),
      "帧率与龄期预算冲突：tracking.frame_rate=%d（周期 %.0f ms）> pose_max_age_s=%.0f ms，"
      "约 %.0f%% 的事实会因帧龄超限被降级为 conf=0/L3_PRIOR（不可抓）。"
      "处理：把相机与 frame_rate 提到 >= %d FPS，或按现场需求重新确定 pose_max_age_s。",
      config_.tracking.frame_rate, frame_period_s * 1000.0, config_.pose_max_age_s * 1000.0,
      degraded_ratio * 100.0, static_cast<int>(std::ceil(1.0 / config_.pose_max_age_s)));
  }

  RCLCPP_INFO(
    get_logger(),
    "meic_vision 已启动：只发布事实；2D 后端=%s；输入=%s；允许槽位 %zu 个",
    image_processor_->backend().c_str(), use_depth_image_ ? "深度图" : "PointCloud2",
    allowed_zones_.size());
}

void MeicVisionNode::declare_parameters()
{
  // 空字符串 = 交给 resolve_config_path() 级联回退（显式 -> 环境变量 -> ament share -> 源码树）
  declare_parameter<std::string>("config_path", "");
  // 帧名覆盖：空 = 沿用配置文件 frames.* 的值。
  // 存在的理由：frames 是配置常量而不是 ROS 参数，现场换相机（例如台架上用
  // Azure Kinect，帧名是 rgb_camera_link 而非 head_camera_link）时无法热改，
  // 只能被迫改配置文件。而 pipeline 对帧名做的是**字符串相等断言**
  // （common::tf::require_frame），帧名不符会整帧判无效、世界状态永远 UNKNOWN。
  declare_parameter<std::string>("head_frame", "");
  declare_parameter<std::string>("wrist_frame", "");
  declare_parameter<std::string>("base_frame", "");
  declare_parameter<std::string>("team", "red");
  declare_parameter<std::string>("odom_topic", "/nuwa/br/odometry");
  declare_parameter<std::string>("map_frame", "map");
  // 相机话题默认**留空**：以 vision.yaml 的 cameras.{head,wrist}.* 为单一来源。
  // 非空 = launch 参数显式覆盖（例如实机话题名与部署默认不同时）。
  declare_parameter<std::string>("head_rgb_topic", "");
  declare_parameter<std::string>("head_depth_topic", "");
  declare_parameter<std::string>("head_info_topic", "");
  declare_parameter<std::string>("head_points_topic", "");
  declare_parameter<std::string>("wrist_rgb_topic", "");
  declare_parameter<std::string>("wrist_depth_topic", "");
  declare_parameter<std::string>("wrist_info_topic", "");
  declare_parameter<std::string>("wrist_points_topic", "");
  // 由 GPU logo_servo_node 发布的事实；此节点消费同一份结果，不重复跑定位算法。
  declare_parameter<std::string>("logo_offset_topic", "/nuwa/vision/logo_offset");

  declare_parameter<std::string>("logo_pose_topic", "/nuwa/logo/pose");
  // 主路径是深度图；只有明确想用点云回退时才置 false。
  declare_parameter<bool>("use_depth_image", true);
  declare_parameter<double>("scan_idle_hz", 5.0);
  declare_parameter<double>("scan_boost_hz", 20.0);
  // 默认只发自定义消息；置 true 时额外在 *_json 上发 JSON（给还没迁过来的消费者/调试用）
  declare_parameter<bool>("publish_json", false);
  // 几何闸门（T3/T6a）：默认开。颜色连通域必须切出可用三维实例，
  // 且几何证据可用（有稳定平面 / 不是退化），才允许进入生产事实。
  declare_parameter<bool>("require_geometry", true);
  declare_parameter<bool>("camera_only_preview", false);
  declare_parameter<bool>("publish_debug", true);  // 只读调试流，默认开但 2 Hz 限流
  declare_parameter<double>("log_period_s", 5.0);
}

void MeicVisionNode::load_config()
{
  team_name_ = get_parameter("team").as_string();
  std::string lower = team_name_;
  for (char & character : lower) {
    character = static_cast<char>(std::tolower(static_cast<unsigned char>(character)));
  }
  const common::TeamColor team =
    (lower == "red") ? common::TeamColor::RED : common::TeamColor::BLUE;

  const std::string explicit_path = get_parameter("config_path").as_string();
  const std::optional<std::string> path =
    explicit_path.empty() ? std::nullopt : std::optional<std::string>(explicit_path);
  config_ = common::config::VisionConfig::from_yaml(path, team);

  odom_topic_ = get_parameter("odom_topic").as_string();
  map_frame_ = get_parameter("map_frame").as_string();
  // 相机话题：vision.yaml 为单一来源，launch 参数非空时显式覆盖。
  const auto topic_or_param = [this](const char * parameter, const std::string & from_config) {
    const std::string value = get_parameter(parameter).as_string();
    return value.empty() ? from_config : value;
  };
  head_rgb_topic_ = topic_or_param("head_rgb_topic", config_.cameras.head.rgb_topic);
  head_depth_topic_ = topic_or_param("head_depth_topic", config_.cameras.head.depth_topic);
  head_info_topic_ = topic_or_param("head_info_topic", config_.cameras.head.info_topic);
  head_points_topic_ = topic_or_param("head_points_topic", config_.cameras.head.points_topic);
  wrist_rgb_topic_ = topic_or_param("wrist_rgb_topic", config_.cameras.wrist.rgb_topic);
  wrist_depth_topic_ = topic_or_param("wrist_depth_topic", config_.cameras.wrist.depth_topic);
  wrist_info_topic_ = topic_or_param("wrist_info_topic", config_.cameras.wrist.info_topic);
  wrist_points_topic_ = topic_or_param("wrist_points_topic", config_.cameras.wrist.points_topic);
  logo_offset_topic_ = get_parameter("logo_offset_topic").as_string();
  logo_pose_topic_ = get_parameter("logo_pose_topic").as_string();
  use_depth_image_ = get_parameter("use_depth_image").as_bool();
  scan_idle_hz_ = get_parameter("scan_idle_hz").as_double();
  scan_boost_hz_ = get_parameter("scan_boost_hz").as_double();
  publish_json_ = get_parameter("publish_json").as_bool();
  require_geometry_ = get_parameter("require_geometry").as_bool();
  if (!require_geometry_) {
    RCLCPP_WARN(
      get_logger(),
      "require_geometry=false：颜色候选不再要求三维几何验证。"
      "这只用于 A/B 对照（比较假框数量），**不得用于验收或比赛**");
  }
  publish_debug_ = get_parameter("publish_debug").as_bool();
  log_period_s_ = get_parameter("log_period_s").as_double();

  base_frame_ = config_.base_frame;
  head_frame_ = config_.head_frame;
  wrist_frame_ = config_.wrist_frame;

  // 参数覆盖优先（见 declare_parameters 里的说明）。覆盖时打一条 INFO，
  // 否则"配置写的 head_camera_link、实际用 rgb_camera_link"这件事无法从日志看出。
  const auto apply_frame_override = [this](
                                      const char * parameter, const char * what,
                                      std::string & target) {
    const std::string value = get_parameter(parameter).as_string();
    if (value.empty() || value == target) {
      return;
    }
    RCLCPP_INFO(
      get_logger(), "%s 帧名被参数覆盖：'%s' -> '%s'", what, target.c_str(), value.c_str());
    target = value;
  };
  apply_frame_override("base_frame", "base", base_frame_);
  apply_frame_override("head_frame", "head_camera", head_frame_);
  apply_frame_override("wrist_frame", "wrist_camera", wrist_frame_);

  // Fail closed: an explicitly enabled handheld preview may only use the same
  // optical frame for both source and destination. It is not a robot pose.
  camera_only_preview_ = get_parameter("camera_only_preview").as_bool();
  const CameraOnlyPreviewConfig preview_check = check_camera_only_preview(
    camera_only_preview_, base_frame_, head_frame_, require_geometry_);
  if (preview_check == CameraOnlyPreviewConfig::FRAME_MISMATCH) {
    throw std::runtime_error(
      "camera_only_preview=true requires base_frame == head_frame (camera optical frame)");
  }
  if (preview_check == CameraOnlyPreviewConfig::GEOMETRY_DISABLED) {
    throw std::runtime_error(
      "camera_only_preview=true requires require_geometry=true");
  }
  if (camera_only_preview_) {
    RCLCPP_WARN(get_logger(),
      "CAMERA_ONLY_PREVIEW: camera-frame RGB-D geometry ONLY; "
      "no BLOCK/TOWER facts or grasp authorization; robot/odom stationarity is NOT claimed");
  }

  // 异构双相机声明：型号只进日志/诊断，不改算法；话题以各自 config 为准。
  const auto type_of = [](const std::string & type) { return type.empty() ? "unknown" : type; };
  RCLCPP_INFO(
    get_logger(), "相机架构：head=%s (rgb=%s depth=%s)  wrist=%s (rgb=%s depth=%s)",
    type_of(config_.cameras.head.type).c_str(), head_rgb_topic_.c_str(), head_depth_topic_.c_str(),
    type_of(config_.cameras.wrist.type).c_str(), wrist_rgb_topic_.c_str(),
    wrist_depth_topic_.c_str());
}

// ---------------------------------------------------------------------------
// 时间
// ---------------------------------------------------------------------------
double MeicVisionNode::stamp_of(const std_msgs::msg::Header & header)
{
  return static_cast<double>(header.stamp.sec) + static_cast<double>(header.stamp.nanosec) * 1e-9;
}

// ---------------------------------------------------------------------------
// 图像回调
// ---------------------------------------------------------------------------
std::optional<MeicVisionNode::ImageSlot> MeicVisionNode::to_image_slot(
  const sensor_msgs::msg::Image & message)
{
  cv::Mat bgr_image;
  if (!image_to_bgr(message, bgr_image, warner_, now_s())) {
    return std::nullopt;
  }
  cv::Mat rgb_image;
  cv::cvtColor(bgr_image, rgb_image, cv::COLOR_BGR2RGB);
  if (!rgb_image.isContinuous()) {
    rgb_image = rgb_image.clone();
  }
  ImageSlot slot;
  slot.frame.width = static_cast<int>(message.width);
  slot.frame.height = static_cast<int>(message.height);
  slot.frame.rgb.assign(rgb_image.data, rgb_image.data + rgb_image.total() * rgb_image.elemSize());
  // 时间戳用 header.stamp，不是处理时刻：用处理时刻会让 TTL 与静止判定整体偏晚，
  // 最新鲜的观测看起来像是旧的，I2 的龄期判据会因此误杀。
  slot.frame.stamp_s = stamp_of(message.header);
  slot.frame.frame_id = message.header.frame_id;
  slot.stamp_s = slot.frame.stamp_s;
  slot.received_s = now_s();
  try {
    // 尺寸自检：长度与 width*height*3 不符时读越界比抛异常危险得多。
    slot.frame.validate();
  } catch (const std::exception & error) {
    warner_.warn(
      get_logger(), "rgb_validate", std::string("RGB 尺寸自检失败：") + error.what(), now_s());
    return std::nullopt;
  }
  return slot;
}

std::optional<MeicVisionNode::DepthSlot> MeicVisionNode::to_depth_slot(
  const sensor_msgs::msg::Image & message)
{
  cv::Mat meters;
  if (!depth_to_meters(message, meters, warner_, now_s())) {
    return std::nullopt;
  }
  DepthSlot slot;
  slot.capture_stamp = message.header.stamp;
  slot.meters = meters;
  slot.stamp_s = stamp_of(message.header);
  slot.received_s = now_s();
  slot.frame_id = message.header.frame_id;
  // 与 meters 同帧的 core::DepthImage：这里构建一次，全帧候选共享，不再每候选复制整幅深度。
  slot.image.width = meters.cols;
  slot.image.height = meters.rows;
  slot.image.frame_id = slot.frame_id;
  slot.image.values.resize(
    static_cast<std::size_t>(meters.cols) * static_cast<std::size_t>(meters.rows));
  for (int row = 0; row < meters.rows; ++row) {
    const float * line = meters.ptr<float>(row);
    for (int column = 0; column < meters.cols; ++column) {
      slot.image.values[static_cast<std::size_t>(row) * static_cast<std::size_t>(meters.cols) +
                        static_cast<std::size_t>(column)] = line[column];
    }
  }
  return slot;
}

void MeicVisionNode::record_sync_events(const std::vector<core::PairEvent> & events)
{
  for (const auto & event : events) {
    if (event.result == core::PairResult::MATCHED) {
      input_rate_.on_frame_synced(event.rgb_stamp_s, event.depth_stamp_s, now_s());
    } else {
      input_rate_.on_frame_unsynced(now_s());
    }
  }
}

void MeicVisionNode::attempt_sync_pairing()
{
  std::vector<double> stamps;
  stamps.reserve(head_depth_history_.size());
  for (const DepthSlot & depth : head_depth_history_) {
    stamps.push_back(depth.stamp_s);
  }
  record_sync_events(sync_pairing_.reconcile(stamps, now_s()));
}

void MeicVisionNode::on_head_image(const sensor_msgs::msg::Image::ConstSharedPtr & message)
{
  guard("head_image", [this, &message]() {
    const auto start = std::chrono::steady_clock::now();
    auto slot = to_image_slot(*message);
    const double decode_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - start).count();
    if (decode_ms > 40.0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "RGB 回调解码/复制耗时 %.1f ms", decode_ms);
    }
    if (slot.has_value()) {
      // T8：节点侧收到帧的统计口径。必须用**收到时刻**，不能用采集时刻 ——
      // 两者之差（帧龄）本身就是诊断量。这里 settles 的是"收到几帧"。
      input_rate_.on_rgb(slot->stamp_s, now_s());
      // 帧级同步判定：挂起本次 RGB，等深度流覆盖其 ±60ms 窗口后再判（深度可能晚到，
      // 立即在 RGB 回调里判"最近深度"会把还没到的同帧深度误判成失配 —— P0 阻塞点）。
      record_sync_events(sync_pairing_.push_rgb(slot->stamp_s, now_s()));
      attempt_sync_pairing();
      if (stone_enabled_) {
        stone_rgb_.push_back({message->header, message->width, message->height});
        if (stone_rgb_.size() > DEPTH_HISTORY_SIZE) stone_rgb_.pop_front();
      }
      head_image_ = std::move(slot);
    }
  });
}

void MeicVisionNode::on_wrist_image(const sensor_msgs::msg::Image::ConstSharedPtr & message)
{
  // 腕部 RGB 真的被用到：O_top 的逐面颜色统计靠它（纯色 vs 半红半蓝）。
  guard("wrist_image", [this, &message]() {
    auto slot = to_image_slot(*message);
    if (slot.has_value()) {
      wrist_image_ = std::move(slot);
    }
  });
}

void MeicVisionNode::on_head_depth(const sensor_msgs::msg::Image::ConstSharedPtr & message)
{
  guard("head_depth", [this, &message]() {
    // 入口计数：只有它能区分"订阅层根本没收到"和"收到但解码失败"。
    if (++head_depth_rx_ == 1) {
      RCLCPP_INFO(get_logger(), "头部深度帧首次到达（%ux%u %s）", message->width,
                  message->height, message->encoding.c_str());
    }
    const auto start = std::chrono::steady_clock::now();
    auto slot = to_depth_slot(*message);
    const double decode_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - start).count();
    if (decode_ms > 40.0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Depth 回调解码/复制耗时 %.1f ms", decode_ms);
    }
    if (!slot.has_value()) {
      // 这里以前是**静默 return**：解码失败既不计数也不报警，于是 head_depth_ 永远为空，
      // 上层只能在 node.cpp:2791 兜底成 NO_DEPTH_FRAME —— 一个原因码吞掉了所有真实原因，
      // 现场看起来就是"深度话题明明在发，却说没有深度帧"。
      // 现在把失败次数和帧的原始字段打出来（5 s 限频，不刷屏），
      // 一眼就能区分：编码不支持 / step 异常 / 宽高为 0 / 时间戳为 0。
      ++head_depth_decode_fail_;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "头部深度帧解码失败（累计 %ld 帧）：encoding=%s step=%u %ux%u stamp=%.3f frame=%s ——"
        " 深度话题有数据但进不了 head_depth_，上层会兜底报 NO_DEPTH_FRAME",
        head_depth_decode_fail_, message->encoding.c_str(), message->step,
        message->width, message->height,
        message->header.stamp.sec + message->header.stamp.nanosec * 1e-9,
        message->header.frame_id.c_str());
      return;
    }
    {
      input_rate_.on_depth(slot->stamp_s, now_s());
      head_depth_ = slot;
      // 同时存入历史：请求处理比采集慢时，最新一帧未必与本次彩色帧同帧，
      // 需要回退到 stamp 最接近的那一帧（见 roi_points_camera_frame）。
      head_depth_history_.push_back(std::move(*slot));
      while (head_depth_history_.size() > DEPTH_HISTORY_SIZE) {
        head_depth_history_.pop_front();
      }
      // 深度流更新后再判一次：可能正好覆盖了某个挂起 RGB 的 ±60ms 窗口。
      attempt_sync_pairing();
    }
  });
}

void MeicVisionNode::on_wrist_depth(const sensor_msgs::msg::Image::ConstSharedPtr & message)
{
  // 腕部深度是"举臂精测"（塔顶六面、座孔、五色石）的唯一输入。
  guard("wrist_depth", [this, &message]() {
    auto slot = to_depth_slot(*message);
    if (slot.has_value()) {
      wrist_depth_ = std::move(slot);
    }
  });
}

void MeicVisionNode::on_head_cloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & message)
{
  // PointCloud2 回退路径。只在 use_depth_image:=false 时才真正被用到。
  guard("head_cloud", [this, &message]() {
    CloudSlot slot;
    // 校验/解码失败的日志在 point_cloud_to_points 内部已按 5 s 限频打印（含具体字段）。
    if (!point_cloud_to_points(*message, slot.points, warner_, now_s())) {
      return;
    }
    input_rate_.on_points(now_s());
    slot.stamp_s = stamp_of(message->header);
    slot.frame_id = message->header.frame_id;
    head_cloud_ = std::move(slot);
  });
}

void MeicVisionNode::on_odometry(const nav_msgs::msg::Odometry::ConstSharedPtr & message)
{
  guard("odometry", [this, &message]() {
    if (!odom_seen_) {
      odom_seen_ = true;
      // 只报一次：I1 依赖里程计，缺了它所有事实都会是"不静止"。
      // 现场排查"为什么全是 UNKNOWN/不可抓"时，这一行能立刻排除话题名写错。
      RCLCPP_INFO(
        get_logger(), "里程计已接入（%s）：此后静止时长由视觉自测", odom_topic_.c_str());
    }
    stone_odom_s_ = stamp_of(message->header);
    const auto & pose = message->pose.pose;
    const double yaw = yaw_from_quaternion(
      pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);
    // D4：静止判定由 StationarityMonitor 自己量（只比较相对位移），不接受调用方自报。
    pipeline_->update_base_pose(
      common::Pose3(
        common::Vec3(pose.position.x, pose.position.y, pose.position.z), 0.0, 0.0, yaw,
        message->header.frame_id),
      stamp_of(message->header));
  });
}

common::CameraIntrinsics MeicVisionNode::apply_info(
  const sensor_msgs::msg::CameraInfo & message, const common::CameraIntrinsics & previous,
  const char * tag)
{
  // D2：用 camera_info 覆盖硬编码内参。硬编码内参的典型事故是"换了分辨率没改配置"，
  // 投影错 2 倍而毫无报错。
  common::CameraIntrinsics updated;
  updated.fx = message.k[0];
  updated.fy = message.k[4];
  updated.cx = message.k[2];
  updated.cy = message.k[5];
  updated.width = static_cast<int>(message.width);
  updated.height = static_cast<int>(message.height);
  if (previous.width != 0 && (updated.width != previous.width || updated.height != previous.height)) {
    RCLCPP_WARN(
      get_logger(), "%s 分辨率 %dx%d -> %dx%d：已用 camera_info 覆盖配置内参", tag,
      previous.width, previous.height, updated.width, updated.height);
  }
  return updated;
}

void MeicVisionNode::on_head_info(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & message)
{
  guard("head_info", [this, &message]() {
    if (stone_enabled_) {
      stone_info_.push_back(message);
      if (stone_info_.size() > DEPTH_HISTORY_SIZE) stone_info_.pop_front();
    }
    input_rate_.on_info(now_s());
    head_intrinsics_ = apply_info(*message, head_intrinsics_, "head");
  });
}

void MeicVisionNode::on_wrist_info(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & message)
{
  guard("wrist_info", [this, &message]() {
    wrist_intrinsics_ = apply_info(*message, wrist_intrinsics_, "wrist");
  });
}

// ---------------------------------------------------------------------------
// 请求
// ---------------------------------------------------------------------------
void MeicVisionNode::on_request_scan(
  const std::shared_ptr<nvwa_interfaces::srv::RequestScan::Request> request,
  std::shared_ptr<nvwa_interfaces::srv::RequestScan::Response> response)
{
  guard("request_scan", [this, &request, &response]() {
    // 服务入口把类型化字段包成与 JSON 入口**完全相同**的 payload，再走同一套校验：
    // 两份规则各写一遍，一定会慢慢漂移。
    const auto admitted = admit(
      service_payload(request->kind, request->zone, request->timeout_ms), "service");
    if (!admitted.has_value()) {
      response->accepted = false;
      response->message = "未通过准入校验（zone 白名单 / 有限数值 / 限流），详见节点日志";
      return;
    }
    if (admitted->kind == "STONE_TRANSFER") next_scan_at_ = now_s();
    request_ = *admitted;
    last_request_at_ = now_s();
    request_deadline_ = now_s() + admitted->timeout_s();
    // 用 std::string 拼接而不是 snprintf 到定长缓冲：zone 最长 64 字符、kind 最长 16，
    // 定长缓冲一旦估小就会静默截断（截断的受理回执比没有回执更难查）。
    char timeout_text[32];
    std::snprintf(timeout_text, sizeof(timeout_text), "%.0f", admitted->timeout_ms);
    response->accepted = true;
    response->message = "已受理 " + admitted->kind + ":" + admitted->zone + "（" +
                        std::string(timeout_text) + " ms）";
  });
}

void MeicVisionNode::on_request(const std_msgs::msg::String::ConstSharedPtr & message)
{
  guard("request", [this, &message]() {
    JsonValue payload;
    std::string error;
    if (!parse_json(message->data, payload, error)) {
      ++rejected_requests_;
      RCLCPP_WARN(
        get_logger(), "[topic] 无效 JSON：%s（累计拒绝 %zu）", error.c_str(), rejected_requests_);
      return;
    }
    const auto admitted = admit(payload, "topic");
    if (!admitted.has_value()) {
      return;
    }
    if (admitted->kind == "STONE_TRANSFER") next_scan_at_ = now_s();
    request_ = *admitted;
    last_request_at_ = now_s();
    request_deadline_ = now_s() + admitted->timeout_s();
  });
}

std::optional<ScanRequest> MeicVisionNode::admit(const JsonValue & payload, const char * source)
{
  const double current = now_s();
  if (!limiter_.allow(current)) {
    ++rejected_requests_;
    RCLCPP_WARN(
      get_logger(), "[%s] 请求被限流（>15 条/秒），累计拒绝 %zu", source, rejected_requests_);
    return std::nullopt;
  }
  Admission admission = parse_request(payload, allowed_zones_);
  if (!admission.accepted()) {
    ++rejected_requests_;
    const Rejection & rejection = admission.rejection.value();
    RCLCPP_WARN(
      get_logger(), "[%s] 请求被拒绝：%s（累计拒绝 %zu）", source, rejection.to_string().c_str(),
      rejected_requests_);
    return std::nullopt;
  }
  if (admission.request->kind == "STONE_TRANSFER") {
    const auto zones = config_.world_slots.find("transfer");
    if (!stone_enabled_ || zones == config_.world_slots.end() ||
        std::find(zones->second.begin(), zones->second.end(), admission.request->zone) == zones->second.end()) {
      ++rejected_requests_;
      RCLCPP_WARN(get_logger(), "STONE_TRANSFER disabled or invalid zone: %s", admission.request->zone.c_str());
      return std::nullopt;
    }
  }
  return admission.request;
}

void MeicVisionNode::handle_request(const ScanRequest & request)
{
  // The test bench must never execute other operators while using a camera
  // optical frame as its base frame. Reject instead of manufacturing facts.
  if (camera_only_preview_ && request.kind != "TRANSFER" && request.kind != "BOX") {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
      "CAMERA_ONLY_PREVIEW only accepts TRANSFER/BOX geometry requests (got %s)",
      request.kind.c_str());
    return;
  }
  switch (request_kind(request.kind)) {
    case RequestKind::STONE_TRANSFER:
      observe_stone_transfer(request);
      return;
    case RequestKind::TRANSFER: {
      // camera-only 路径原先没有任何分段计时（TIMING 那行在这条路径上到不了），
      // 导致"框跟不住"到底是算法慢还是显示节流，完全靠猜。这里量单轮墙钟耗时，
      // 只做观测，不改任何门控。
      const auto camera_only_t0 = std::chrono::steady_clock::now();
      observe_transfer(request);
      const double camera_only_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - camera_only_t0).count();
      RCLCPP_INFO(
        get_logger(), "camera-only 单轮耗时 %.1f ms（对应上限 %.1f Hz）",
        camera_only_ms, camera_only_ms > 0.0 ? 1000.0 / camera_only_ms : 0.0);
      return;
    }
    case RequestKind::BOX:
      // BOX 与 TRANSFER 同一条链路：都是"350/200 散件判类"。
      observe_transfer(request);
      return;
    case RequestKind::SLOT:
      observe_slot(request);
      return;
    case RequestKind::TOP:
      observe_top(request);
      return;
    case RequestKind::HOLE:
      observe_hole(request);
      return;
    case RequestKind::BALL:
      observe_ball(request);
      return;
    case RequestKind::TAG:
      observe_logo(request);
      return;
    case RequestKind::TOWER_TOP:
      observe_tower_top(request);
      return;
    case RequestKind::UNKNOWN:
      break;
  }
  // parse_request 已挡过未知 kind，这里是防御：静默丢请求是最难查的一种。
  RCLCPP_ERROR(get_logger(), "未实现的 kind=%s", request.kind.c_str());
}

void MeicVisionNode::observe_transfer(const ScanRequest & request)
{
  // T4：只读调试流的阶段结果与候选。**只追加，不改事实准入语义。**
  std::vector<nvwa_interfaces::msg::VisionDiagnostic> stages;
  std::vector<nvwa_interfaces::msg::ColorCandidateDebug> debug_candidates;
  const std::string frame_id = head_image_.has_value() ? head_image_->frame.frame_id : "";
  const double image_stamp = head_image_.has_value() ? head_image_->stamp_s : 0.0;
  const auto emit = [&]() {
    publish_transfer_debug(request.zone, image_stamp, frame_id, debug_candidates, stages);
  };

  // P1/8：分段计时（只做性能诊断，不改任何判据）。total 用起点时刻在发诊断时现算。
  double scan_ms = 0.0;
  double roi_ms = 0.0;
  double semantic_ms = 0.0;
  const auto request_start = std::chrono::steady_clock::now();

  // INPUT
  stages.push_back(
    make_diag("INPUT", head_image_.has_value() ? "OK" : "FAIL", head_image_.has_value() ? "" : "NO_IMAGE"));
  if (!head_image_.has_value()) {
    emit();
    return;
  }

  const common::ImageFrame & frame = head_image_->frame;
  // 用 scan() 而非 components()：T3/M2 需要用真实颜色掩膜约束深度取点，
  // 而 components() 丢掉 mask（只回传 ColorComponent）。scan 的掩膜是 bbox 相对、
  // 每候选最多 box_width*box_height 字节，成本可忽略。
  const core::ColorScanResult scan = [&]() {
    const ScopedTimer timer(scan_ms);
    return image_processor_->scan(frame, config_.operators.transfer.max_components, "head");
  }();
  // R7.6: only the handheld bench is allowed to suggest two sub-components
  // from a tall, color-connected stack. A confirmed horizontal mask valley
  // is REQUIRED. This creates geometry proposals, never tower/cube facts.
  std::vector<core::ColorCandidate> preview_proposals;
  if (camera_only_preview_) {
    preview_proposals.reserve(scan.candidates.size() * 2U);
    for (const auto & raw : scan.candidates) {
      bench_blob_split::Decision split;
      const auto children = bench_blob_split::split_if_supported(raw, &split);
      if (split.split) {
        stages.push_back(make_diag("BENCH_SEAM", "PROPOSED",
          "MASK_VALLEY_CONFIRMED (not a cube/tower fact)", raw.candidate_id));
      } else if (split.reason != nullptr &&
                 std::string(split.reason) == "NO_VERIFIED_SEAM") {
        stages.push_back(make_diag("BENCH_SEAM", "WAIT",
          "NO_VERIFIED_SEAM", raw.candidate_id));
      }
      // Cap expansion to avoid turning a debugging improvement into a
      // heavy computation loop when colored clutter fills the image.
      if (preview_proposals.size() + children.size() > 24U) {
        stages.push_back(make_diag("BENCH_SEAM", "WAIT", "PROPOSAL_BUDGET_EXCEEDED"));
        break;
      }
      for (auto child : children) {
        child.candidate_id = static_cast<int>(preview_proposals.size());
        preview_proposals.push_back(std::move(child));
      }
    }
  }
  const std::vector<core::ColorCandidate> & color_candidates =
    camera_only_preview_ ? preview_proposals : scan.candidates;

  // COLOR
  stages.push_back(make_diag(
    "COLOR", color_candidates.empty() ? "FAIL" : "OK",
    color_candidates.empty() ? "NO_COLOR_COMPONENT" : ""));
  if (color_candidates.empty()) {
    // 注意：**不写 EMPTY**。"没看到颜色"不等于"槽位是空的"——EMPTY 是强断言。
    emit();
    return;
  }

  std::vector<core::PieceCandidate> candidates;
  candidates.reserve(color_candidates.size());
  // slot_id -> debug_candidates 下标（P0-4 修复）：不能拿 candidates 下标去索引
  // debug_candidates —— 前面一旦有被拒绝的颜色候选，两个数组下标就错位，
  // 拒绝项会被回填成 ACCEPTED。这里单独记 debug 下标，与生产候选下标彻底分开。
  std::map<std::string, int> slot_to_debug_index;
  int accepted = 0;              // 已产出的候选数：一个颜色连通域可能切出多个实例
  int next_production_id = 0;    // 本帧内唯一的生产候选编号（P0-4）
  {
    // ROI+分割+几何证据 的逐候选耗时合计（P1/8）。
    const ScopedTimer roi_timer(roi_ms);
    for (std::size_t index = 0; index < color_candidates.size(); ++index) {
      const core::ColorCandidate & color_candidate = color_candidates[index];
    const core::ColorComponent & component = color_candidate.component;

    nvwa_interfaces::msg::ColorCandidateDebug dc;
    dc.candidate_id = static_cast<int>(index);
    dc.color_candidate_id = static_cast<int>(index);
    dc.instance_id = -1;
    dc.production_candidate_id = -1;
    dc.capture_stamp = image_stamp;
    dc.instance_bbox = {component.bbox[0], component.bbox[1], component.bbox[2], component.bbox[3]};
    dc.mask_valid = false;
    dc.camera_id = "head";
    dc.request_id = request.zone;
    dc.color = component.color == common::TeamColor::RED ? 1U : 2U;
    dc.bbox = {component.bbox[0], component.bbox[1], component.bbox[2], component.bbox[3]};
    dc.pixel_count = component.pixel_count;
    dc.fill_ratio = component.fill_ratio;
    dc.stage = "COLOR_CANDIDATE";

    // 外扩 10%：2D 轮廓与深度图之间有一两个像素的系统偏差（去畸变/对齐插值）。
    // 但取点时用真实颜色掩膜约束（T3/M2）：膨胀只是搜索窗，掩膜才是"块本身"。
    const std::array<int, 4> bbox = component.expanded(0.10, frame.width, frame.height);
    dc.expanded_roi_bbox = {bbox[0], bbox[1], bbox[2], bbox[3]};
    const core::ColorComponentMask * mask =
      color_candidate.mask.data.empty() ? nullptr : &color_candidate.mask;
    const auto roi = roi_points_camera_frame(bbox, image_stamp, mask);
    // 注意：这里**不**统计 input_rate 的 sync_ok/sync_fail。
    // 那是帧级指标（每来一帧彩色记一次），放在彩色回调里；同帧多个候选在这里累加
    // 会把"同步成功率"变成"候选数加权值"，失去诊断意义。
    if (!roi.ok) {
      // 拆分后的具体原因：RGB_DEPTH_TIME_MISMATCH / DEPTH_FRAME_MISMATCH /
      // INVALID_INTRINSICS / NO_DEPTH_FRAME / EMPTY_ROI / ROI_NO_VALID_DEPTH。
      dc.stage = "ROI_DEPTH_FAIL";
      dc.reason = roi.reason;
      dc.depth_valid_ratio = roi.depth_stats.valid_ratio;
      dc.depth_point_count = roi.depth_stats.sample_count;
      stages.push_back(make_diag("ROI_DEPTH", "FAIL", roi.reason, static_cast<int>(index)));
      debug_candidates.push_back(dc);
      continue;
    }
    // 用图像采集时刻的 TF 转 base_link（P0）：不用"最新 TF"去转换这一帧的深度点。
    const auto transform = lookup(base_frame_, head_frame_, roi.stamp_s);
    if (!transform.has_value()) {
      dc.stage = "TF_FAIL";
      dc.reason = "NO_TF";
      stages.push_back(make_diag("TF", "FAIL", "NO_TF", static_cast<int>(index)));
      debug_candidates.push_back(dc);
      emit();
      return;
    }
    stages.push_back(make_diag("ROI_DEPTH", "OK", "", static_cast<int>(index)));
    stages.push_back(make_diag("TF", "OK", "", static_cast<int>(index)));

    dc.depth_valid_ratio = roi.depth_stats.valid_ratio;
    dc.depth_point_count = roi.depth_stats.sample_count;

    // ---- 几何闸门（T3/T6a）：颜色连通域不是方块 ----
    //
    // 现场截图里背景红色横幅被连通成 1081x648 的"候选"，桌面、显示器、杂物同理。
    // 这些区域**没有可观测的三维几何**，却会被下游当成方块去做尺寸/位姿/可抓判定。
    // 所以生产链在这里就把"只有颜色、没有几何"的候选拦下来：
    //   instance_count == 0        -> 切不出任何三维实例
    //   evidence 不可用            -> 没有稳定平面 / 只见单面以外的东西 / 退化
    // 拦下来**不写任何事实**（UNKNOWN 仍然是 UNKNOWN），但把原因完整带进诊断。
    dc.segment_status = roi.segmentation.status;
    dc.instance_count = roi.instance_count;
    dc.color_mask_pixels = roi.segmentation.trace.color_mask_pixels;
    dc.valid_seed_pixels = roi.segmentation.trace.seed_pixels;
    dc.grown_pixels = roi.segmentation.trace.grown_pixels;
    dc.stored_points = roi.segmentation.trace.stored_points;
    dc.outside_color_pixels = roi.segmentation.trace.outside_color_pixels;
    dc.growth_ratio = roi.segmentation.trace.growth_ratio;
    dc.outside_color_ratio = roi.segmentation.trace.outside_color_ratio;
    dc.segment_state = roi.segmentation.trace.status;
    dc.segment_reason = roi.segmentation.trace.reason;
    dc.depth_min_m = roi.segmentation.trace.depth_min_m;
    dc.depth_max_m = roi.segmentation.trace.depth_max_m;
    dc.depth_span_m = roi.segmentation.trace.depth_span_m;
    dc.extent_m = roi.segmentation.trace.extent_m;
    dc.instance_inside_roi = roi.segmentation.trace.instance_inside_roi;

    // 没有可用三维实例 = 只有颜色、没有几何。默认直接拦掉，**不写任何事实**。
    if (require_geometry_ && roi.instances.empty()) {
      std::string reason = roi.segmentation.status;
      for (const auto & object : roi.segmentation.objects) {
        if (!object.reason.empty()) {
          reason += "：" + object.reason;
          break;
        }
      }
      dc.stage = "GEOMETRY_REJECT";
      dc.reason = reason;
      stages.push_back(make_diag("GEOMETRY", "FAIL", reason, static_cast<int>(index)));
      debug_candidates.push_back(dc);
      continue;
    }
    stages.push_back(
      make_diag("GEOMETRY", require_geometry_ ? "OK" : "OFF", "", static_cast<int>(index)));

    // 一个颜色连通域 -> N 个三维实例 -> N 个候选。
    // 同色横幅+前景块、两个同色件叠放，都必须在这里分开：
    // 只取"最大实例"会让前景块被横幅吃掉，等于永远测不到它。
    const std::size_t instance_total = roi.instances.empty() ? 1U : roi.instances.size();
    for (std::size_t k = 0; k < instance_total; ++k) {
      nvwa_interfaces::msg::ColorCandidateDebug instance_dc = dc;
      std::vector<common::Vec3> camera_points;
      std::array<int, 4> pixel_bbox = component.bbox;
      int top_pixels = component.pixel_count;
      if (!roi.instances.empty()) {
        const RoiDepthResult::Instance & instance = roi.instances[k];
        const core::GeometryEvidence & evidence = instance.evidence;
        // 优先用主导平面（顶面）的点：斜视时实例里还含侧面，
        // 整块点做顶面拟合会让残差变大，最后被尺寸判据误判成"不合格"。
        camera_points = evidence.dominant_plane_points.empty() ?
          instance.points : evidence.dominant_plane_points;
        pixel_bbox = instance.bbox;
        top_pixels = instance.color_hit_count;
        // bbox 永远保留原始颜色连通域语义；三维实例范围只写 instance_bbox。
        // 两者混用会让生产日志把实例框错误标成“颜色框”。
        instance_dc.bbox = {
          component.bbox[0], component.bbox[1], component.bbox[2], component.bbox[3]};
        instance_dc.geometry_status = evidence.status;
        instance_dc.size_evidence = core::to_string(evidence.size_evidence);
        instance_dc.measured_valid =
          std::isfinite(evidence.measured_long_m) && std::isfinite(evidence.measured_short_m);
        instance_dc.measured_long_m =
          instance_dc.measured_valid ? evidence.measured_long_m : 0.0;
        instance_dc.measured_short_m =
          instance_dc.measured_valid ? evidence.measured_short_m : 0.0;
        // P0-4 收尾：真实实例像素掩膜（bbox 相对），供 GUI 画实例而非源颜色 blob。
        instance_dc.instance_mask = instance.mask;
        instance_dc.mask_valid = !instance.mask.empty();
        instance_dc.valid_seed_pixels = instance.trace.seed_pixels;
        instance_dc.grown_pixels = instance.trace.grown_pixels;
        instance_dc.stored_points = instance.trace.stored_points;
        instance_dc.outside_color_pixels = instance.trace.outside_color_pixels;
        instance_dc.growth_ratio = instance.trace.growth_ratio;
        instance_dc.outside_color_ratio = instance.trace.outside_color_ratio;
        instance_dc.depth_min_m = instance.trace.depth_min_m;
        instance_dc.depth_max_m = instance.trace.depth_max_m;
        instance_dc.depth_span_m = instance.trace.depth_span_m;
        instance_dc.extent_m = instance.trace.extent_m;
        instance_dc.segment_state = instance.trace.status;
        instance_dc.segment_reason = instance.trace.reason;
        instance_dc.instance_inside_roi = instance.trace.instance_inside_roi;
      } else {
        camera_points = roi.points;
      }

      // P0-4：每个生产候选有独立身份。实例层字段只有真正来自三维实例时才填，
      // 纯颜色候选（require_geometry_=false 兜底）保持 instance_id=-1。
      instance_dc.instance_id = roi.instances.empty() ? -1 : static_cast<int>(k);
      instance_dc.production_candidate_id = next_production_id++;
      instance_dc.instance_bbox = {pixel_bbox[0], pixel_bbox[1], pixel_bbox[2], pixel_bbox[3]};

      // 用**实例点**而不是整个 ROI 点集：ROI 里还混着桌面与背景，
      // 拿它拟合出来的位姿在真机上会偏出几十毫米，而画面上看不出来。
      std::vector<common::Vec3> points_base = transform->apply_array(camera_points);
      core::PieceCandidate candidate;
      // 第一个候选占用请求里的 zone，其余按 zone_2/zone_3… 派生：join 键必须稳定可预测。
      candidate.slot_id = (accepted == 0) ? request.zone :
        request.zone + "_" + std::to_string(accepted + 1);
      ++accepted;
      candidate.color = component.color;
      candidate.view_angle_deg = view_angle_deg(transform->translation, points_base);
      candidate.top_pixels = top_pixels;
      candidate.stamp_s = roi.stamp_s;
      candidate.image_bbox = pixel_bbox;
      candidate.points = std::move(points_base);
      // color_probe 留空：逐面采样需要腕部高分辨率图（见 docs/ros_interfaces.md）。
      slot_to_debug_index[candidate.slot_id] = static_cast<int>(debug_candidates.size());
      candidates.push_back(std::move(candidate));
      debug_candidates.push_back(instance_dc);
    }
  }
  }  // roi_timer 块结束：roi_ms = 逐候选 ROI+分割+几何证据 合计
  if (candidates.empty()) {
    emit();
    return;
  }

  // CAMERA_ONLY_PREVIEW: stop before StationarityMonitor, semantic admission,
  // PieceTracker, piece_cache and any formal fact publisher. Explicitly emit
  // only read-only geometry candidates. All robotics safety gates remain intact
  // when camera_only_preview=false.
  if (camera_only_preview_) {
    std::size_t preview_count = 0;
    for (auto & dc : debug_candidates) {
      const bool eligible = dc.production_candidate_id >= 0 &&
        camera_only_preview_eligible(
          "CAMERA_ONLY_PREVIEW", dc.geometry_status, dc.instance_count,
          dc.instance_id, dc.instance_inside_roi);
      if (!eligible) {
        continue;  // preserve the original reject/status reason
      }
      dc.stage = dc.geometry_status == "OK" ?
        "CAMERA_ONLY_PREVIEW" : "CAMERA_ONLY_PARTIAL";
      dc.reason = "NOT_A_ROBOT_FACT";
      ++preview_count;
    }
    stages.push_back(make_diag("CAMERA_ONLY",
      preview_count > 0 ? "PREVIEW" : "WAIT",
      preview_count > 0 ? "NOT_A_ROBOT_FACT" : "NO_VALIDATED_GEOMETRY"));
    emit();
    return;
  }

  auto observed = [&]() {
    const ScopedTimer timer(semantic_ms);
    return pipeline_->observe_transfer(candidates, now_s());
  }();
  // 缓存事实，供后续 TOP 请求按 zone 找到目标件的位姿（见 piece_cache_ 的说明）。
  for (const auto & piece : observed.first) {
    piece_cache_[piece.id] = piece;
  }

  // SEMANTIC / TRACK / FACT：用 observed.second（**逐候选算子结果**，与 candidates 同序）
  // 回填真实原因。绝不用 observed.first（多帧确认后的稳定目标）反推"语义拒绝"——
  // 那会把 NOT_STATIC（未停稳）和"算子过但跟踪未确认"都误报成 SEMANTIC_REJECTED。
  for (std::size_t i = 0; i < observed.second.size() && i < candidates.size(); ++i) {
    const core::OperatorResult & result = observed.second[i];
    const std::string slot_id = candidates[i].slot_id;
    const auto found = slot_to_debug_index.find(slot_id);
    const int candidate_id = found != slot_to_debug_index.end() ? found->second : -1;

    // 未停稳：是测量前置条件不满足，不是物体语义/几何错误。状态用 WAIT（等待停稳），
    // 不用 FAIL，避免现场误以为要改阈值/模型。
    if (result.reason.has_value() && result.reason->code == "NOT_STATIC") {
      if (candidate_id >= 0) {
        debug_candidates[static_cast<std::size_t>(candidate_id)].stage = "NOT_STATIC";
        debug_candidates[static_cast<std::size_t>(candidate_id)].reason = "NOT_STATIC";
      }
      stages.push_back(make_diag("SEMANTIC", "WAIT", "NOT_STATIC", candidate_id));
      continue;
    }

    if (result.truth == common::TruthValue::TRUE) {
      // 算子通过：是否已被跟踪确认成稳定事实？
      const common::PieceObservation * stable_piece = [&]() -> const common::PieceObservation * {
        for (const auto & piece : observed.first) {
          if (piece.id == slot_id) {
            return &piece;
          }
        }
        return nullptr;
      }();
      const bool in_stable = stable_piece != nullptr;
      if (candidate_id >= 0) {
        auto & debug = debug_candidates[static_cast<std::size_t>(candidate_id)];
        debug.stage =
          in_stable ? "ACCEPTED" : "TRACK_PENDING";
        debug.reason =
          in_stable ? "" : "TRACK_NOT_STABLE";
        if (stable_piece != nullptr) {
          debug.track_id = stable_piece->track_id;
          debug.confirmed_kind = static_cast<std::uint8_t>(stable_piece->kind);
        }
      }
      stages.push_back(make_diag("SEMANTIC", "OK", "", candidate_id));
      // 算子通过但跟踪未确认：WAIT（等待多帧确认），不是 FAIL。
      stages.push_back(make_diag(
        "TRACK", in_stable ? "OK" : "WAIT", in_stable ? "" : "TRACK_NOT_STABLE", candidate_id));
    } else {
      const std::string reason = result.reason.has_value() ? result.reason->code : "FIT_REJECTED";
      if (candidate_id >= 0) {
        debug_candidates[static_cast<std::size_t>(candidate_id)].stage = "REJECTED";
        debug_candidates[static_cast<std::size_t>(candidate_id)].reason = reason;
      }
      stages.push_back(make_diag("SEMANTIC", "FAIL", reason, candidate_id));
    }
  }
  // GEOMETRY：对每个被接受的件跑 fit_cuboid（M2 方块三维重建），把 valid/reason 写进诊断，
  // 同时照旧发布 CuboidObservation 与层间对齐。顶面被遮挡/深度缺失时 fit_cuboid 返回
  // valid=false + 原因码，**不猜**。
  if (head_image_.has_value() && !observed.first.empty()) {
    const common::ImageFrame & image = head_image_->frame;
    cv::Mat gray;
    {
      cv::Mat rgb(image.height, image.width, CV_8UC3,
                 const_cast<std::uint8_t *>(image.rgb.data()));
      cv::cvtColor(rgb, gray, cv::COLOR_RGB2GRAY);
    }
    const core::DepthSampler sampler = make_depth_sampler();
    std::vector<common::ObservedCuboid> cuboids;
    cuboids.reserve(observed.first.size());
    for (const auto & piece : observed.first) {
      // 找回该件的候选（取 ROI 点与 2D 框）。
      const core::PieceCandidate * candidate = nullptr;
      for (const auto & item : candidates) {
        if (item.slot_id == piece.id) {
          candidate = &item;
          break;
        }
      }
      if (candidate == nullptr) {
        continue;
      }
      const std::array<int, 4> bbox = candidate->image_bbox.value_or(
        std::array<int, 4>{{0, 0, image.width, image.height}});
      const std::vector<core::Edge2D> edges =
        core::extract_edges_2d(gray, bbox, config_.operators.cuboid);
      common::ObservedCuboid cuboid = core::fit_cuboid(
        candidate->points, edges, sampler, piece.kind, config_.operators.cuboid, piece.stamp_s);
      cuboid.track_id = piece.track_id;
      cuboid.team_color = piece.color;
      CuboidFacts facts = cuboid_facts(cuboid);
      facts.slot_id = piece.id;
      cuboids_pub_->publish(to_cuboid_msg(facts));
      cuboids.push_back(cuboid);

      // GEOMETRY 阶段诊断（关联候选 id）。
      const auto found = slot_to_debug_index.find(piece.id);
      const int candidate_id = found != slot_to_debug_index.end() ? found->second : -1;
      stages.push_back(make_diag(
        "GEOMETRY", cuboid.valid ? "OK" : "FAIL", cuboid.valid ? "" : cuboid.reason, candidate_id));
    }
    // 传递区只有散件：tower_slot 传空串，表示"不做塔位校验，但仍要求
    // 竖直半高和 + 水平同列"两条空间关联（见 publish_layer_alignments 的注释）。
    publish_layer_alignments(cuboids, /*tower_slot=*/"");
  }

  // TIMING：分段耗时（ms）。p50/p95 由外部测量工具聚合，这里只发本次请求的分段值。
  const double total_ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - request_start)
      .count();
  stages.push_back(make_diag(
    "TIMING", "OK",
    "scan=" + format_ms(scan_ms) + " roi=" + format_ms(roi_ms) +
      " semantic=" + format_ms(semantic_ms) + " total=" + format_ms(total_ms),
    -1));
  // 分段耗时同时打控制台：只走话题的话，现场排查必须另开终端 echo 才看得见，
  // 而"框跟不住"这类问题的第一手数据恰恰就是这个。只做观测，不改任何门控。
  RCLCPP_INFO(
    get_logger(), "分段耗时 scan=%.1fms roi=%.1fms semantic=%.1fms total=%.1fms",
    scan_ms, roi_ms, semantic_ms, total_ms);

  // FACT：本次是否实际更新了世界状态（没更新不代表世界状态不存在，可能仍保留旧事实）。
  stages.push_back(make_diag(
    "FACT", observed.first.empty() ? "SKIP" : "OK",
    observed.first.empty() ? "NOT_UPDATED" : "", -1));
  emit();
}

void MeicVisionNode::publish_transfer_debug(
  const std::string & request_id, double stamp_s, const std::string & frame_id,
  const std::vector<nvwa_interfaces::msg::ColorCandidateDebug> & candidates,
  const std::vector<nvwa_interfaces::msg::VisionDiagnostic> & stages)
{
  if (!publish_debug_) {
    return;
  }
  // 2 Hz 限流：调试流只做观测，不阻塞处理线程；上限避免高请求频率下刷爆带宽。
  const double now = now_s();
  // 原为 0.5 s（2 Hz）。实测 camera-only 单轮 63~74 ms（上限 ~15 Hz），
  // 2 Hz 节流成了"框跟不住块"的唯一瓶颈：GUI 拿到的框位置每秒最多更新 2 次，
  // 手持 0.5 s 的移动就是 100~200 px 错位。
  // 这里只放开**调试流**的发布频率，不影响任何正式事实、门控或时效判据。
  if (now - debug_publish_at_ < 0.05) {
    return;
  }
  debug_publish_at_ = now;

  // ---------------------------------------------------------------------
  // 生产链摘要（P0-1）：pieces=0 时最需要知道的是"卡在哪一级"。
  //
  // 以前这些信息只走 /nuwa/vision/debug/diagnostics 话题，必须另开一个终端
  // echo 才看得见；现场表现就是"窗口里什么都没有，日志里也什么都没有"。
  // 这里每次调试流（2 Hz 限流后）顺手打一行，Console 里就能直接读出裁决。
  //
  // 只做观测：不改任何状态、不改任何阈值。
  // ---------------------------------------------------------------------
  {
    std::string passed;
    for (const auto & stage : stages) {
      if (stage.status != "OK" || stage.candidate_id >= 0) {
        continue;
      }
      if (!passed.empty()) {
        passed += "→";
      }
      passed += stage.stage;
    }
    std::string verdicts;
    for (const auto & item : candidates) {
      if (!verdicts.empty()) {
        verdicts += ", ";
      }
      verdicts += "c" + std::to_string(item.candidate_id) + "=" + item.stage;
      if (!item.reason.empty()) {
        verdicts += "(" + item.reason + ")";
      }
      // 几何已经量出来但没进事实时，把实测尺寸一起打出来：
      // 这是判断"是没看见"还是"看见了但不达标"的唯一依据。
      if (item.measured_valid) {
        char size[64];
        std::snprintf(
          size, sizeof(size), " %.0fx%.0fmm", item.measured_long_m * 1000.0,
          item.measured_short_m * 1000.0);
        verdicts += size;
      }
      RCLCPP_DEBUG(
        get_logger(),
        "关联报告 stamp=%.9f camera=%s request=%s color_candidate=%d instance=%d production=%d "
        "color_bbox=[%d,%d,%d,%d] roi=[%d,%d,%d,%d] instance_bbox=[%d,%d,%d,%d] "
        "color_pixels=%d mask_pixels=%lu seeds=%lu grown=%lu stored=%lu outside=%lu "
        "growth=%.3f outside_ratio=%.3f segment=%s/%s geometry=%s semantic=%s inside_roi=%s",
        item.capture_stamp, item.camera_id.c_str(), item.request_id.c_str(),
        item.color_candidate_id, item.instance_id, item.production_candidate_id,
        item.bbox[0], item.bbox[1], item.bbox[2], item.bbox[3],
        item.expanded_roi_bbox[0], item.expanded_roi_bbox[1],
        item.expanded_roi_bbox[2], item.expanded_roi_bbox[3],
        item.instance_bbox[0], item.instance_bbox[1], item.instance_bbox[2], item.instance_bbox[3],
        item.pixel_count, static_cast<unsigned long>(item.color_mask_pixels),
        static_cast<unsigned long>(item.valid_seed_pixels),
        static_cast<unsigned long>(item.grown_pixels),
        static_cast<unsigned long>(item.stored_points),
        static_cast<unsigned long>(item.outside_color_pixels), item.growth_ratio,
        item.outside_color_ratio, item.segment_state.c_str(), item.segment_reason.c_str(),
        item.geometry_status.c_str(), item.stage.c_str(), item.instance_inside_roi ? "true" : "false");
    }
    RCLCPP_INFO(
      get_logger(), "生产链 %s：候选 %zu 个 | 通过 %s | %s", request_id.c_str(),
      candidates.size(), passed.empty() ? "（无）" : passed.c_str(),
      verdicts.empty() ? "无候选" : verdicts.c_str());
  }

  {
    nvwa_interfaces::msg::ColorCandidateDebugArray message;
    message.header = make_header(frame_id, stamp_s);
    message.request_id = request_id;
    message.items = candidates;
    debug_candidates_pub_->publish(message);
  }
  // 已在本函数做过 2Hz 限流，诊断不要再限一次（否则 transfer 诊断一条都发不出）。
  publish_debug_diagnostics(request_id, stamp_s, frame_id, stages, /*already_throttled=*/true);
}

void MeicVisionNode::publish_debug_diagnostics(
  const std::string & request_id, double stamp_s, const std::string & frame_id,
  const std::vector<nvwa_interfaces::msg::VisionDiagnostic> & stages, bool already_throttled)
{
  if (!publish_debug_) {
    return;
  }
  const double now = now_s();
  if (!already_throttled) {
    if (now - debug_publish_at_ < 0.5) {
      return;
    }
    debug_publish_at_ = now;
  }
  nvwa_interfaces::msg::VisionDiagnosticArray message;
  message.header = make_header(frame_id, stamp_s);
  message.request_id = request_id;
  message.items = stages;
  debug_diagnostics_pub_->publish(message);
}

void MeicVisionNode::publish_layer_alignments(
  const std::vector<common::ObservedCuboid> & cuboids, const std::string & tower_slot,
  int required_pairs, double stamp_s)
{
  // 配对逻辑在 nvwa::perception::pair_layers()（纯函数、可单测）。
  // 这里负责"配对 -> 对齐 -> 发布 -> 聚合进塔事实"。
  const auto & config = config_.operators.layer_alignment;
  std::vector<common::LayerPairAlignment> collected;

  for (const core::LayerPair & pair : core::pair_layers(cuboids, config)) {
    const common::ObservedCuboid & lower = cuboids[pair.lower_index];
    const common::ObservedCuboid & upper = cuboids[pair.upper_index];
    const std::string slot = tower_slot.empty() ? pair.tower_slot : tower_slot;
    common::LayerAlignment alignment = core::align_layers(lower, upper, config, slot);
    layer_alignment_pub_->publish(to_layer_alignment_msg(layer_alignment_facts(alignment)));

    // 收集进整塔快照：**只有建塔场景**才需要（传递区散件没有层号语义）。
    if (!slot.empty()) {
      common::LayerPairAlignment item;
      item.lower_layer = lower.layer_index;
      item.upper_layer = upper.layer_index;
      item.observable = lower.valid && upper.valid;
      item.alignment = alignment;
      collected.push_back(item);
    } else {
      // 传递区：保留最近一条，供后续复检/调试取用，不参与塔事实聚合。
      last_transfer_alignment_ = alignment;
    }
  }

  if (tower_slot.empty()) {
    return;  // 传递区：不写塔事实
  }

  // ---- S0：把"看不到的层对"也写成结论 ----
  //
  // 这是本次修正的核心。旧实现只记录**配对成功**的层对，于是：
  // 1. 这一轮只看到 0 层 -> 没有任何配对 -> 不发任何事实 -> 上一轮的 true 留着；
  // 2. 三层塔只配到 0→1 -> 1→2 的旧结论没人覆盖。
  // 两种都表现为"视觉说对齐合格，实际没测"，是最危险的静默错误。
  //
  // 现在的做法：按 required_pairs 声明应有的层对（0→1、1→2），逐个检查本轮是否
  // 有结论；没有的显式生成 observable=false 的条目，原因是哪一层没看清。
  const int expected = required_pairs > 0 ? required_pairs
                                          : static_cast<int>(collected.size());
  for (int index = 0; index < expected; ++index) {
    const int lower_layer = index;
    const int upper_layer = index + 1;
    bool present = false;
    for (const auto & item : collected) {
      if (item.lower_layer == lower_layer && item.upper_layer == upper_layer) {
        present = true;
        break;
      }
    }
    if (present) {
      continue;
    }
    // 找出是哪一层没造出来，把原因写具体：
    // "没看到上层"和"没看到下层"对行为树是不同的指令（前者该换个角度，
    // 后者可能要先确认塔基还在）。
    const common::ObservedCuboid * lower = nullptr;
    const common::ObservedCuboid * upper = nullptr;
    for (const auto & cuboid : cuboids) {
      if (cuboid.layer_index == lower_layer) {
        lower = &cuboid;
      } else if (cuboid.layer_index == upper_layer) {
        upper = &cuboid;
      }
    }
    common::LayerPairAlignment missing;
    missing.lower_layer = lower_layer;
    missing.upper_layer = upper_layer;
    missing.observable = false;
    missing.alignment.tower_slot = tower_slot;
    missing.alignment.frame_id = "base_link";
    missing.alignment.stamp_s = stamp_s;
    if (lower == nullptr || !lower->valid) {
      missing.alignment.reason = "LOWER_UNOBSERVABLE";
    } else if (upper == nullptr || !upper->valid) {
      missing.alignment.reason = "UPPER_UNOBSERVABLE";
    } else {
      // 两层都有效却没配上：几何关联（半高和/同列半径）不成立。
      // 典型原因：中间层缺失（0 与 2 直接相邻）或某层中心解错了。
      missing.alignment.reason = "PAIR_ASSOCIATION_FAILED";
    }
    collected.push_back(missing);
  }

  // ---- 聚合 + 原子写入 ----
  const common::TowerAlignmentSnapshot snapshot = core::aggregate_tower_alignment(
    collected, expected, config.require_edge_evidence, tower_slot, stamp_s);
  common::TowerAlignmentSnapshot stamped = snapshot;
  // generation 每轮递增：消费方据此区分"这一轮的结论"与"上一轮残留"。
  std::uint64_t & generation = tower_alignment_generation_[tower_slot];
  ++generation;
  stamped.generation = generation;
  tower_alignments_[tower_slot] = stamped;
  pipeline_->update_tower_alignment(stamped);
}

common::ObservationTime MeicVisionNode::make_observation_time(
  double observed_s, double received_s) const
{
  return common::make_observation_time(observed_s, received_s, now_s(), wrist_frame_);
}

void MeicVisionNode::publish_top_orientation(
  const core::OperatorResult & result, const std::string & slot_id,
  double geometry_observed_at_s)
{
  // 只对"混色面朝上"的 200 件做方向推断。纯色朝上走既有 flip 路径；UNKNOWN 不猜。
  if (!result.ok()) {
    publish_top_orientation_invalid(slot_id, "TOP_RESULT_INVALID");
    return;
  }
  if (result.payload.up_face.value_or(common::UpFace::UNKNOWN) != common::UpFace::MIXED) {
    // 非混色朝上不是本话题的观测对象，静默返回是正确语义（不是"没观测到"）。
    return;
  }
  const common::FaceObservation * up_face = nullptr;
  for (const common::FaceObservation & face : result.payload.faces) {
    if (face.name == "UP") {
      up_face = &face;
      break;
    }
  }
  if (up_face == nullptr) {
    publish_top_orientation_invalid(slot_id, "UP_FACE_MISSING");
    return;
  }
  if (!wrist_image_.has_value() || !wrist_depth_.has_value()) {
    publish_top_orientation_invalid(slot_id, "RGBD_MISSING");
    return;
  }
  if (!(wrist_intrinsics_.fx > 0.0) || !(wrist_intrinsics_.fy > 0.0)) {
    publish_top_orientation_invalid(slot_id, "INTRINSICS_INVALID");
    return;
  }

  // ---- 1. 必须是同一次采集 ----
  // 原实现一侧用 rgb 时间查 TF、另一侧用 depth 时间查 TF，时差一大红蓝分类就和
  // 深度点错位。这里先同步，再统一用 rgb 采集时刻、同一份快照。
  const core::RgbdSyncCheck sync = core::check_rgbd_sync(
    wrist_image_->stamp_s, wrist_image_->frame.width, wrist_image_->frame.height,
    wrist_depth_->stamp_s, wrist_depth_->meters.cols, wrist_depth_->meters.rows,
    config_.operators.top_orientation);
  if (!sync.ok) {
    publish_top_orientation_invalid(slot_id, sync.reason);
    return;
  }
  // ---- 1.5 几何帧必须与着色帧同源（R3.2）----
  // 真实缺陷：拟合平面用的是 observe_top() 那一刻的深度（geometry_observed_at_s），
  // 着色用的是**现在**的 wrist_image_/wrist_depth_ 快照。两次回调之间若又来了新帧，
  // 几何和颜色就不是同一帧，红蓝质心算出来的方向毫无意义 —— 而原来没有任何检查。
  const core::RgbdSyncCheck geometry_sync = core::check_face_geometry_sync(
    geometry_observed_at_s, wrist_image_->stamp_s, wrist_depth_->stamp_s,
    config_.operators.top_orientation.rgbd_sync_tolerance_s);
  if (!geometry_sync.ok) {
    publish_top_orientation_invalid(slot_id, geometry_sync.reason);
    return;
  }

  const double capture_s = wrist_image_->stamp_s;
  const auto wrist_in_base = lookup(base_frame_, wrist_frame_, capture_s);
  const auto base_in_wrist = lookup(wrist_frame_, base_frame_, capture_s);
  if (!wrist_in_base.has_value() || !base_in_wrist.has_value()) {
    publish_top_orientation_invalid(slot_id, "TF_UNAVAILABLE");
    return;
  }

  // ---- 2. 像素窗口只是"候选采样区"，不是证据边界 ----
  const common::Vec3 local = base_in_wrist->apply(up_face->centroid);
  const auto pixel = wrist_intrinsics_.pixel_of(local);
  if (!pixel.has_value()) {
    publish_top_orientation_invalid(slot_id, "FACE_OUT_OF_VIEW");
    return;
  }
  const double depth = std::max(local.z, 0.10);
  const int half_px = std::max(
    4, static_cast<int>(std::lround(wrist_intrinsics_.fx * 0.20 / depth / 2.0)));
  const common::ImageFrame & frame = wrist_image_->frame;
  const int u = static_cast<int>((*pixel)[0]);
  const int v = static_cast<int>((*pixel)[1]);
  const int x0 = std::max(0, u - half_px);
  const int x1 = std::min(frame.width, u + half_px);
  const int y0 = std::max(0, v - half_px);
  const int y1 = std::min(frame.height, v + half_px);

  // ---- 3. 采样：颜色来自 RGB，位置来自 Depth，逐点投影回 base_link ----
  std::vector<core::ColoredPoint> samples;
  for (int row = y0; row < y1; ++row) {
    for (int column = x0; column < x1; ++column) {
      const std::size_t rgb_index =
        (static_cast<std::size_t>(row) * static_cast<std::size_t>(frame.width) +
         static_cast<std::size_t>(column)) *
        3U;
      if (rgb_index + 2U >= frame.rgb.size()) {
        continue;
      }
      const common::color::Rgb rgb{{
        frame.rgb[rgb_index], frame.rgb[rgb_index + 1], frame.rgb[rgb_index + 2]}};
      // 颜色未定（UNKNOWN）的像素**不能在这里丢掉**：它可能只是反光/阴影/过渡带，
      // 但几何是好的。丢掉会让顶面可用点数与覆盖率的**分母**一起缩水，
      // 于是明明看见整个面却报 FACE_TOO_FEW_POINTS —— 而且样本集被静默偏向
      // "颜色最饱和的那一小块"，平面/半径统计也随之偏。UNKNOWN 交给
      // collect_face_samples：计入几何与覆盖率分母，但不进红/蓝统计。
      const common::TeamColor color = pipeline_->color().classify(rgb);
      // 深度矩阵边界与 RGB 分开判断：同步只保证尺寸一致，不能假设索引合法。
      if (row >= wrist_depth_->meters.rows || column >= wrist_depth_->meters.cols) {
        continue;
      }
      const float z = wrist_depth_->meters.at<float>(row, column);
      if (!(z > 0.0f) || !std::isfinite(z)) {
        continue;
      }
      const common::Vec3 camera_point(
        (column - wrist_intrinsics_.cx) * z / wrist_intrinsics_.fx,
        (row - wrist_intrinsics_.cy) * z / wrist_intrinsics_.fy, z);
      samples.push_back(core::ColoredPoint{wrist_in_base->apply(camera_point), color});
    }
  }

  // ---- 4. 证据边界：点必须在顶面平面带内且在顶面半径内 ----
  const core::FaceSampleOutcome sampled = core::collect_face_samples(
    up_face->normal, up_face->centroid, samples, config_.operators.top_orientation);
  if (!sampled.ok) {
    publish_top_orientation_invalid(slot_id, sampled.reason);
    return;
  }

  const auto direction = core::estimate_red_blue_direction(
    sampled.red_points, sampled.blue_points, config_.operators.top_orientation);
  common::TopOrientation orientation = core::infer_top_orientation(
    up_face->normal, direction, config_.operators.top_orientation, config_.team);
  orientation.slot_id = slot_id;
  orientation.stamp_s = capture_s;
  top_orientation_pub_->publish(
    to_top_orientation_msg(top_orientation_facts(orientation)));
}

void MeicVisionNode::publish_top_orientation_invalid(
  const std::string & slot_id, const std::string & reason)
{
  // 采样失败必须**明确说出原因**，不能靠"没发消息"让下游自己去猜。
  common::TopOrientation orientation;
  orientation.slot_id = slot_id;
  orientation.up_face = common::UpFace::UNKNOWN;
  orientation.orientation_valid = false;
  orientation.flip_plan_valid = false;
  orientation.reason = reason;
  orientation.frame_id = base_frame_;
  orientation.stamp_s = wrist_image_.has_value() ? wrist_image_->stamp_s : now_s();
  top_orientation_pub_->publish(
    to_top_orientation_msg(top_orientation_facts(orientation)));
}

std::vector<common::ObservedCuboid> MeicVisionNode::rebuild_tower_layers(
  const std::string & tower_slot, const common::Vec3 & tower_center_base,
  const std::vector<common::Vec3> & tower_points, double base_z, double stamp_s)
{
  // 把一座塔的柱体点云按**已知层高**切成层，再对每层做独立的三维重建。
  //
  // 为什么按已知层高切，而不是按点云 z 直方图的峰切
  // ------------------------------------------------
  // 层高是规则给定的真值（350/350/200），用它切层是**先验约束**，比从被遮挡、被遮挡后
  // 只剩一条缝的点云里找峰稳得多。峰值法在两件紧贴时会连成一片，在缺一层时会凭空
  // 多出一个峰。用先验层高切，切错的时候会表现为"某层点太少 -> 该层不可观测"，
  // 这是**可见的失败**；峰值法切错则给出一个看起来正常的错误中心。
  //
  // 每层的 z 区间取 [层底, 层顶]，并在上下各留一点余量把层间接缝包进去 ——
  // 接缝处两层都有点，谁多谁少不影响侧面的水平法向拟合（侧面是竖直的，
  // 上下多点不改变它的 (nx, ny)）。
  const auto & tower_rules = common::rules::TOWER;
  std::vector<common::ObservedCuboid> layers;
  layers.reserve(3);

  // 层序号必须由**该层实际点云高度**判定，不能只看"有没有点"：
  // 缺中间层时会看到 0 层和 2 层同时存在，这时不能把它们当作相邻层配对。
  double layer_bottom = base_z;
  for (int layer_index = 0; layer_index < 3; ++layer_index)
  {
    const double height = tower_rules.layer_heights_m[static_cast<std::size_t>(layer_index)];
    const common::PieceKind kind = (layer_index == 2) ? common::PieceKind::TOP_200
                                                      : common::PieceKind::HEAVY_350;
    const double seam = 0.015;  // 层间接缝余量：只为让侧面拟合看到完整一面
    const double z_min = layer_bottom - seam;
    const double z_max = layer_bottom + height + seam;
    // XY 半边长必须**不超过建塔区**（0.500/2 = 0.25）加大一点余量：
    // 用 0.35 会圈进隔壁塔的侧面点，于是两层的侧面法向来自不同的件，
    // 中心解在一个不存在的角上 —— 这种错误不会报任何 reason，只会给个错数。
    const double xy_half = nvwa::facts::rules::FIELD.build_zone_edge_m / 2.0 + 0.05;
    const std::vector<common::Vec3> layer_points = within_box_z(
      tower_points, tower_center_base, {{xy_half, xy_half, 0.0}}, z_min, z_max);
    layer_bottom += height;  // 无论本层成败都要推进：层高是规则真值，不随观测改变

    const std::string cuboid_id = tower_slot + "_L" + std::to_string(layer_index);
    common::ObservedCuboid cuboid = core::fit_cuboid_from_visible_faces(
      layer_points, kind, config_.operators.cuboid, stamp_s, cuboid_id, tower_slot, layer_index);
    cuboid.track_id = cuboid_id;
    cuboid.tower_slot = tower_slot;
    cuboid.layer_index = layer_index;
    // 侧面观测无法单独定 yaw 的符号与层间朝向关系时，用塔的共享 yaw 做一致性检查：
    // 三层塔的三个方块理应朝向一致，某一层明显不同即说明该层观测有问题。
    if (!cuboid.valid)
    {
      RCLCPP_DEBUG(
        get_logger(), "SLOT %s L%d：%s（点数 %zu）", tower_slot.c_str(), layer_index,
        cuboid.reason.c_str(), layer_points.size());
    }
    CuboidFacts facts = cuboid_facts(cuboid);
    facts.slot_id = cuboid_id;
    cuboids_pub_->publish(to_cuboid_msg(facts));
    layers.push_back(cuboid);
  }

  // 同一座塔的层间配对：只允许**相邻 layer_index**，且两层都可观测。
  // 这是"两座塔绝不交叉配对"的结构性保证 —— 它们根本不在同一个 tower_slot 里。
  //
  // required_pairs 由**结构的层数**推出，不由"这一帧看到几层"推出：
  // 若用后者，缺中层时 expected 会缩成 1，于是"只有 0 和 2"也被当成"够了对数"，
  // 缺口就被静默吃掉了。层数来自 observe_tower 的结构事实（总高+顶层宽）。
  int layer_count = 3;
  const auto tower_fact = pipeline_->tower(tower_slot);
  if (tower_fact.has_value()) {
    layer_count = static_cast<int>(tower_fact->layers.size());
  }
  publish_layer_alignments(
    layers, tower_slot, core::required_pair_count(layer_count), stamp_s);
  return layers;
}

void MeicVisionNode::observe_slot(const ScanRequest & request)
{
  // T5：阶段诊断（与 observe_transfer 同套，但 SLOT 走点云、无颜色候选）。
  std::vector<nvwa_interfaces::msg::VisionDiagnostic> stages;
  double stamp = 0.0;
  const std::string frame_id = base_frame_;
  const auto emit = [&]() {
    publish_debug_diagnostics(request.zone, stamp, frame_id, stages);
  };

  const common::TowerSlot * tower = nullptr;
  for (const auto & item : config_.towers) {
    if (item.id == request.zone) {
      tower = &item;
      break;
    }
  }
  if (tower == nullptr) {
    stages.push_back(make_diag("INPUT", "FAIL", "INVALID_ZONE"));
    emit();
    RCLCPP_WARN(get_logger(), "SLOT: zone=%s 不是建塔处", request.zone.c_str());
    return;
  }
  stages.push_back(make_diag("INPUT", "OK", ""));

  auto points = base_points("head", &stamp);
  if (!points.has_value() || points->empty()) {
    stages.push_back(make_diag("POINTS", "FAIL", "NO_POINTS"));
    emit();
    return;
  }
  stages.push_back(make_diag("POINTS", "OK", ""));

  // 塔位底面中心也要在同一采集时刻转成 base_link：否则 map->base 用"最新 TF"而点云
  // 用"深度时刻 TF"，机器人在动时两者对不上（P0）。
  const auto center_base = map_point_to_base(tower->center_map, stamp);
  if (!center_base.has_value()) {
    stages.push_back(make_diag("TF", "FAIL", "NO_TF"));
    emit();
    return;
  }
  stages.push_back(make_diag("TF", "OK", ""));

  // Z ROI 必须以塔位底面为基准取**单侧区间**：底面以下留余量，向上覆盖完整三层塔
  // 0.90 m + 余量。旧实现以建塔底面为中心 ±0.75 m，会把 0.75–0.90 m 的塔上部裁掉，
  // 三层塔被误判成两层。XY 仍按 500×500 建塔处 + 余量裁剪。
  const double margin = 0.10;
  const double base_z = center_base->z;  // base_link 系底面高度（已随 TF 转换）
  const double z_min = base_z - margin;
  const double z_max = base_z + nvwa::facts::rules::TOWER.total_height_m() + margin;
  const std::vector<common::Vec3> roi = within_box_z(
    *points, *center_base, {{0.45, 0.45, 0.0}}, z_min, z_max);
  if (static_cast<int>(roi.size()) < config_.operators.slot.min_points) {
    stages.push_back(make_diag("ROI", "FAIL", "TOO_FEW_POINTS"));
    emit();
    RCLCPP_DEBUG(
      get_logger(), "SLOT %s：柱体内仅 %zu 点，换视角或走近", request.zone.c_str(), roi.size());
    return;
  }
  stages.push_back(make_diag("ROI", "OK", ""));
  // 用头部相机看侧面轮廓：塔的层数/层序/垂直度只需要侧面轮廓，不需要顶面
  // （顶面在 1.5 m 以上，头部 1.28 m 本来也看不到）。
  const auto camera = lookup(base_frame_, head_frame_, stamp);
  std::optional<double> angle;
  if (camera.has_value()) {
    angle = view_angle_deg(camera->translation, roi);
  }
  // **本轮扫描开始前先让上一轮的对齐结论失效**（S0）。
  //
  // 为什么不能等新结果覆盖：这一轮可能完全看不到任何层（换角度、遮挡、断流），
  // 那就没有新结果可写，上一轮的 alignment_verified=true 会一直留着 ——
  // 表现为"塔已经歪了/没看清，视觉还说合格"，行为树会继续往上叠。
  // 失效之后再由 rebuild_tower_layers 写入本轮结论：写到什么就是什么，
  // 没写到的层对在 publish_layer_alignments 里也会被显式补成 UNOBSERVABLE。
  pipeline_->invalidate_tower_alignment(request.zone, "ALIGNMENT_STALE");

  // 底面高度显式传 base_link 系（P0：与 points 同系），不再依赖 config 的 map 绝对高度。
  //
  // 时间戳用**采集时刻 stamp**，不是处理时刻 now_s()：now_s() 是"处理到这里的时间"，
  // 它永远晚于传感器实际采样时刻，写进事实里就让"这条观测有多旧"变成假的。
  // 把塔位中心（base_link）一起传下去，算子层才能判"水平投影是否落在 ±250mm 建塔处内"。
  const core::OperatorResult result =
    pipeline_->observe_tower(
      request.zone, roi, angle, stamp, common::UpFace::UNKNOWN, base_z, *center_base);
  // SEMANTIC：结构事实（几层/层序/竖直度）的算子结果。
  stages.push_back(make_diag(
    "SEMANTIC",
    result.truth == common::TruthValue::TRUE
      ? "OK"
      : (result.truth == common::TruthValue::UNKNOWN ? "WAIT" : "FAIL"),
    result.reason.has_value() ? result.reason->code : ""));

  // M9：逐层三维重建 + 层间精确对齐。
  //
  // 这是 M9 的核心接入点。**必须**在 observe_tower 之后做：
  // 1. observe_tower 负责"结构完整性"（几层、层序、竖直度）——它用点云切片质心，
  //    够判结构，但质心在被上层遮挡后不是几何中心，不能当毫米级对齐证据；
  // 2. rebuild_tower_layers 负责"精确层间几何"——按已知层高切层、逐层由**可见侧面**
  //    恢复中心与竖直棱线、再用对应棱线比较上下层。
  // 两者职责不重叠，谁都不替对方下结论。
  const std::vector<common::ObservedCuboid> layers =
    rebuild_tower_layers(request.zone, *center_base, roi, base_z, stamp);

  // M5：结构事实更新后，发布敌我塔归属（顶面非纯色时 scoring_team=UNKNOWN）。
  const auto tower_obs = pipeline_->tower(request.zone);
  if (tower_obs.has_value()) {
    publish_tower_affiliation(*tower_obs);
  }
  // 层重建全部失败时不要静默：留一条日志说明"这帧没看清塔的几何"，
  // 行为树会据此换角度重测，而不是拿上一条陈旧的对齐事实继续叠塔。
  int observable_layers = 0;
  for (const auto & layer : layers) {
    if (layer.valid) {
      ++observable_layers;
    }
  }
  stages.push_back(make_diag(
    "GEOMETRY", observable_layers >= 2 ? "OK" : "WAIT",
    observable_layers >= 2 ? "" : "FEW_OBSERVABLE_LAYERS"));
  stages.push_back(make_diag(
    "FACT", result.truth == common::TruthValue::TRUE ? "OK" : "SKIP",
    result.truth == common::TruthValue::TRUE ? "" : "NOT_UPDATED"));
  emit();
  if (observable_layers < 2) {
    RCLCPP_DEBUG(
      get_logger(), "SLOT %s：仅 %d 层可观测，本帧不做层间精确对齐", request.zone.c_str(),
      observable_layers);
  }
}

void MeicVisionNode::observe_top(const ScanRequest & request)
{
  std::vector<nvwa_interfaces::msg::VisionDiagnostic> stages;
  double stamp = 0.0;
  const auto emit = [&]() { publish_debug_diagnostics(request.zone, stamp, base_frame_, stages); };

  // 位置来自"上一次 TRANSFER 建立的事实"：视觉不选目标，所以请求顺序上应先生成
  // 传递区事实，再用 TOP 精测朝向。
  //
  // 严格关联（P0）：**只**按 request.zone 精确匹配，且要求 kind==TOP_200、事实足够新鲜、
  // 空间门控（其位姿必须在腕部相机前方可及范围内）。绝不允许"精确 zone 找不到就退回
  // 缓存里第一个 TOP_200"——那会把 A 件的翻转方案算到 B 件头上，翻错颜色等于送分。
  const auto exact = piece_cache_.find(request.zone);
  if (exact == piece_cache_.end() || exact->second.kind != common::PieceKind::TOP_200) {
    stages.push_back(make_diag("SEMANTIC", "FAIL", "NO_TOP_PIECE_FACT"));
    emit();
    RCLCPP_WARN(
      get_logger(),
      "TOP %s：无该槽位的 200 件事实（kind 不符或未先请求 TRANSFER），拒绝从缓存任取", 
      request.zone.c_str());
    return;
  }
  const common::PieceObservation & piece = exact->second;
  stages.push_back(make_diag("INPUT", "OK", ""));

  // 新鲜度门控：用陈旧位姿算 ROI，腕部举臂到位后件早就不在原地。
  const double now = now_s();
  const double age_s = now - piece.stamp_s;
  if (age_s > config_.ttls.at("transfer")) {
    stages.push_back(make_diag("SEMANTIC", "FAIL", "FACT_STALE"));
    emit();
    RCLCPP_WARN(
      get_logger(), "TOP %s：事实已陈旧 %.1f s（TTL %.1f s），请重新 TRANSFER 再精测",
      request.zone.c_str(), age_s, config_.ttls.at("transfer"));
    return;
  }

  auto points = base_points("wrist", &stamp);
  if (!points.has_value()) {
    stages.push_back(make_diag("POINTS", "FAIL", "NO_POINTS"));
    emit();
    RCLCPP_DEBUG(get_logger(), "TOP：腕部深度不可用（相机未开或 TF 未就绪）");
    return;
  }
  stages.push_back(make_diag("POINTS", "OK", ""));

  // 空间门控：件位姿必须在腕部相机前方、且在机械臂可及半径内；超出则不可能观测。
  const auto wrist_in_base = lookup(base_frame_, wrist_frame_, stamp);
  if (!wrist_in_base.has_value()) {
    stages.push_back(make_diag("TF", "FAIL", "NO_TF"));
    emit();
    return;
  }
  stages.push_back(make_diag("TF", "OK", ""));

  const common::Vec3 camera_pos = wrist_in_base->translation;
  const double distance = (piece.top_pose.position - camera_pos).norm();
  if (distance > config_.view.arm_reach_m * 1.5) {
    stages.push_back(make_diag("GEOMETRY", "FAIL", "OUT_OF_REACH"));
    emit();
    RCLCPP_WARN(
      get_logger(), "TOP %s：件距腕部相机 %.2f m，超出可及半径 %.2f m，无法观测",
      request.zone.c_str(), distance, config_.view.arm_reach_m * 1.5);
    return;
  }

  // 半边长 0.20/0.20/0.15：塔顶 200 见方，留出对位误差与举臂抖动。
  const std::vector<common::Vec3> roi =
    within_box(*points, piece.top_pose.position, {{0.20, 0.20, 0.15}});
  if (static_cast<int>(roi.size()) < config_.operators.top.min_points_per_face) {
    stages.push_back(make_diag("ROI", "FAIL", "TOO_FEW_POINTS"));
    emit();
    RCLCPP_DEBUG(
      get_logger(), "TOP：腕部 ROI 仅 %zu 点，需举臂靠近", roi.size());
    return;
  }
  stages.push_back(make_diag("ROI", "OK", ""));

  std::optional<double> angle;
  if (wrist_in_base.has_value()) {
    angle = view_angle_deg(wrist_in_base->translation, roi);
  }
  core::ColorProbe probe;
  if (wrist_image_.has_value()) {
    probe = make_color_probe();
  }
  // R3.2：事实时刻必须用**采集**时刻。改造前这里传的是处理时刻 now，
  // 于是事实永远显示"刚刚采集"，处理延迟被掩盖，也无法和 TF / 动作后观测对齐。
  const common::ObservationTime time =
    make_observation_time(stamp, wrist_depth_.has_value() ? wrist_depth_->received_s : kNaN);
  const core::OperatorResult result = pipeline_->observe_top_face(piece.id, roi, angle, time, probe);
  stages.push_back(make_diag(
    "SEMANTIC",
    result.truth == common::TruthValue::TRUE
      ? "OK"
      : (result.truth == common::TruthValue::UNKNOWN ? "WAIT" : "FAIL"),
    result.reason.has_value() ? result.reason->code : ""));
  stages.push_back(make_diag(
    "FACT", result.truth == common::TruthValue::TRUE ? "OK" : "SKIP",
    result.truth == common::TruthValue::TRUE ? "" : "NOT_UPDATED"));
  emit();
  // M4：混色面朝上时，从红蓝区域 3D 方向推断纯色面法向与翻转方案（拓扑未校验则保守 UNKNOWN）。
  publish_top_orientation(result, piece.id, stamp);
}

void MeicVisionNode::observe_hole(const ScanRequest & request)
{
  std::vector<nvwa_interfaces::msg::VisionDiagnostic> stages;
  double stamp = 0.0;
  const auto emit = [&]() { publish_debug_diagnostics(request.zone, stamp, base_frame_, stages); };

  const common::config::PedestalConfig * pedestal = nullptr;
  try {
    pedestal = &config_.pedestal(request.zone);
  } catch (const std::exception &) {
    stages.push_back(make_diag("INPUT", "FAIL", "INVALID_ZONE"));
    emit();
    RCLCPP_WARN(get_logger(), "HOLE: zone=%s 不是基座", request.zone.c_str());
    return;
  }
  stages.push_back(make_diag("INPUT", "OK", ""));

  auto points = base_points("wrist", &stamp);
  if (!points.has_value()) {
    stages.push_back(make_diag("POINTS", "FAIL", "NO_POINTS"));
    emit();
    return;
  }
  stages.push_back(make_diag("POINTS", "OK", ""));

  // 孔位中心也按采集时刻转 base_link（腕部随臂运动，不能用最新 TF）。
  const auto center_base = map_point_to_base(pedestal->center_map, stamp);
  if (!center_base.has_value()) {
    stages.push_back(make_diag("TF", "FAIL", "NO_TF"));
    emit();
    return;
  }
  stages.push_back(make_diag("TF", "OK", ""));

  // 半边长 0.25/0.25/0.10：孔口外沿 270，z 只取座面附近（孔深 100 mm）。
  const std::vector<common::Vec3> rim = within_box(*points, *center_base, {{0.25, 0.25, 0.10}});
  const auto camera = lookup(base_frame_, wrist_frame_, stamp);
  std::optional<double> angle;
  if (camera.has_value() && !rim.empty()) {
    angle = view_angle_deg(camera->translation, rim);
  }
  const core::OperatorResult result = pipeline_->observe_hole(
    request.zone, rim, angle,
    make_observation_time(stamp, wrist_depth_.has_value() ? wrist_depth_->received_s : kNaN));
  stages.push_back(make_diag(
    "SEMANTIC",
    result.truth == common::TruthValue::TRUE
      ? "OK"
      : (result.truth == common::TruthValue::UNKNOWN ? "WAIT" : "FAIL"),
    result.reason.has_value() ? result.reason->code : ""));
  stages.push_back(make_diag(
    "FACT", result.truth == common::TruthValue::TRUE ? "OK" : "SKIP",
    result.truth == common::TruthValue::TRUE ? "" : "NOT_UPDATED"));
  emit();
}

void MeicVisionNode::observe_ball(const ScanRequest & request)
{
  std::vector<nvwa_interfaces::msg::VisionDiagnostic> stages;
  double stamp = 0.0;
  const auto emit = [&]() { publish_debug_diagnostics(request.zone, stamp, base_frame_, stages); };

  const common::config::PedestalConfig * pedestal = nullptr;
  try {
    pedestal = &config_.pedestal(request.zone);
  } catch (const std::exception &) {
    stages.push_back(make_diag("INPUT", "FAIL", "INVALID_ZONE"));
    emit();
    RCLCPP_WARN(get_logger(), "BALL: zone=%s 不是基座", request.zone.c_str());
    return;
  }
  stages.push_back(make_diag("INPUT", "OK", ""));

  auto points = base_points("wrist", &stamp);
  if (!points.has_value()) {
    stages.push_back(make_diag("POINTS", "FAIL", "NO_POINTS"));
    emit();
    return;
  }
  stages.push_back(make_diag("POINTS", "OK", ""));

  const auto center_base = map_point_to_base(pedestal->center_map, stamp);
  if (!center_base.has_value()) {
    stages.push_back(make_diag("TF", "FAIL", "NO_TF"));
    emit();
    return;
  }
  stages.push_back(make_diag("TF", "OK", ""));

  // 看座面上方 100 mm：球心在座面上时正好落在这个高度带里。
  const common::Vec3 target(center_base->x, center_base->y, pedestal->rim_z_m + 0.10);
  const std::vector<common::Vec3> surface = within_box(*points, target, {{0.20, 0.20, 0.20}});
  // 落座判据（3.6.4）要拿孔心做参考：没有 O_hole 结果时算子只报球心、不报 seated。
  const core::OperatorResult result = pipeline_->observe_ball_placed(
    request.zone, surface,
    make_observation_time(stamp, wrist_depth_.has_value() ? wrist_depth_->received_s : kNaN),
    pipeline_->last_result("pedestal:" + request.zone));
  stages.push_back(make_diag(
    "SEMANTIC",
    result.truth == common::TruthValue::TRUE
      ? "OK"
      : (result.truth == common::TruthValue::UNKNOWN ? "WAIT" : "FAIL"),
    result.reason.has_value() ? result.reason->code : ""));
  stages.push_back(make_diag(
    "FACT", result.truth == common::TruthValue::TRUE ? "OK" : "SKIP",
    result.truth == common::TruthValue::TRUE ? "" : "NOT_UPDATED"));
  emit();
}

void MeicVisionNode::on_logo_offset(
  const nvwa_interfaces::msg::LogoOffset::ConstSharedPtr & message)
{
  // 只保存**快照**：回调返回后 ROS 的消息缓冲区可能被复用，存裸指针是经典悬垂引用。
  LogoSlot slot;
  slot.valid = message->valid;
  slot.class_name = message->class_name;
  slot.score = static_cast<double>(message->score);
  slot.yaw_err_rad = static_cast<double>(message->yaw_err_rad);
  slot.pitch_err_rad = static_cast<double>(message->pitch_err_rad);
  slot.range_m = static_cast<double>(message->range_m);
  slot.state = message->state;
  slot.stamp_s = static_cast<double>(message->header.stamp.sec) +
    static_cast<double>(message->header.stamp.nanosec) * 1e-9;
  slot.frame_id = message->header.frame_id;
  logo_ = slot;
}

namespace
{
constexpr double kLogoSourceRelativeTolerance = 0.10;
}  // namespace

nvwa::detector::LogoSourceSample MeicVisionNode::source_sample_of(
  const std::optional<LogoSlot> & slot) const
{
  nvwa::detector::LogoSourceSample sample;
  if (!slot.has_value()) {return sample;}
  sample.present = true;
  sample.valid = slot->valid;
  sample.stamp_s = slot->stamp_s;
  sample.range_m = slot->range_m;
  sample.yaw_err_rad = slot->yaw_err_rad;
  sample.score = slot->score;
  return sample;
}

void MeicVisionNode::on_logo_pose(
  const geometry_msgs::msg::PoseStamped::ConstSharedPtr & message)
{
  LogoSlot slot;
  const double x = message->pose.position.x;
  const double y = message->pose.position.y;
  const double z = message->pose.position.z;
  // 单目 pnp 给的是 logo 原点在相机系下的平移。距离用模长（直线距离），
  // 横向误差用 atan2(x, z)：和 2D 链路的 yaw_err 同一口径，才能互相校验。
  slot.range_m = std::sqrt(x * x + y * y + z * z);
  slot.yaw_err_rad = (std::abs(z) > 1e-6) ? std::atan2(x, z) : std::nan("");
  slot.valid = std::isfinite(x) && std::isfinite(y) && std::isfinite(z) &&
    std::isfinite(slot.range_m) && slot.range_m > 0.0;
  slot.score = 1.0;
  slot.stamp_s = static_cast<double>(message->header.stamp.sec) +
    static_cast<double>(message->header.stamp.nanosec) * 1e-9;
  slot.frame_id = message->header.frame_id;
  logo_pose_ = slot;
}

void MeicVisionNode::observe_logo(const ScanRequest & request)
{
  // 缺陷 A4：龄期上限**只允许一个权威来源**。旧实现把 100.0 硬编码在这里，
  // 与 vision.yaml 的 pose_max_age_s（0.10）重复；改一处不会改另一处，
  // 两份真值源迟早会漂移。这里直接读配置。
  const double max_age_ms = config_.pose_max_age_s * 1000.0;
  const double now = now_s();
  // 双源：伺服节点的 2D 对齐事实 + meic_logo_pnp 的单目位姿。
  // 两边都新鲜但距离差超过 10% -> CONFLICT，谁都不用（挑一个信就是拿错误当事实）。
  const auto merge = nvwa::detector::merge_logo_sources(
    source_sample_of(logo_), source_sample_of(logo_pose_), now, config_.pose_max_age_s,
    kLogoSourceRelativeTolerance);
  if (merge.pick == nvwa::detector::LogoSourcePick::NONE) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "TAG %s：还没有收到 logo 事实（%s / %s）——两个源都没起或话题未通",
      request.zone.c_str(), logo_offset_topic_.c_str(), logo_pose_topic_.c_str());
    return;
  }
  if (merge.pick == nvwa::detector::LogoSourcePick::CONFLICT) {
    common::VisionEvent event;
    event.code = common::EventCode::LOW_CONFIDENCE;
    event.stamp_s = now;
    event.source_id = request.zone;
    event.confidence = 0.0;
    event.detail = std::string("LOGO_SOURCE_CONFLICT rel=") +
      std::to_string(merge.relative_range_difference);
    pending_request_events_.push_back(event);
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "TAG %s：logo 双源分歧 %.1f%%，本次不作数",
      request.zone.c_str(), merge.relative_range_difference * 100.0);
    return;
  }
  const LogoSlot & slot = (merge.pick == nvwa::detector::LogoSourcePick::POSE_3D)
    ? *logo_pose_ : *logo_;
  const double age_ms = (now - slot.stamp_s) * 1000.0;
  // P0-4：五档判定由纯函数给出，节点层只负责压事件。
  // 旧实现只对"过期"发事件，MISSING/INVALID 只写日志 —— 行为树看不到。
  const LogoFactState fact_state = classify_logo_fact(age_ms, max_age_ms, slot.valid);
  if (fact_state != LogoFactState::FRESH) {
    // 过期必须产生**消费者可识别**的事实，而不只是一行日志：行为树要能据此
    // 决定"重测"，而这与"看到了但看不清"（LOW_CONFIDENCE）是两件事。
    common::VisionEvent event;
    event.code = fact_state == LogoFactState::CLOCK_SKEW
      ? common::EventCode::CLOCK_SKEW
      : (fact_state == LogoFactState::STALE
           ? common::EventCode::POST_OBSERVATION_STALE
           : common::EventCode::LOW_CONFIDENCE);
    event.stamp_s = now;
    event.source_id = request.zone;
    event.confidence = 1.0;
    event.detail = std::string("LOGO_FACT_") + logo_fact_state_name(fact_state) + " age_ms=" + std::to_string(static_cast<long long>(age_ms)) +
      " max_age_ms=" + std::to_string(static_cast<long long>(max_age_ms));
    pending_request_events_.push_back(event);
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 5000, "TAG %s：logo 事实已过期 %.0f ms（阈值 %.0f ms）",
      request.zone.c_str(), age_ms, max_age_ms);
    return;
  }
  if (!slot.valid) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 5000, "TAG %s：logo 事实有效位为假（state=%u）",
      request.zone.c_str(), static_cast<unsigned>(slot.state));
    return;
  }
  RCLCPP_INFO(
    get_logger(), "TAG %s：logo 对齐事实 yaw_err=%.2f° range=%.2f m conf=%.2f state=%u age=%.0f ms",
    request.zone.c_str(), slot.yaw_err_rad * 180.0 / M_PI, slot.range_m, slot.score,
    static_cast<unsigned>(slot.state), age_ms);
}

void MeicVisionNode::observe_tower_top(const ScanRequest & request)
{
  // 在位塔顶观测（M5）：用该塔的结构事实（高度）定位塔顶 ROI，**不依赖传递区
  // piece_cache_**。先请求 SLOT 建立结构，再请求 TOWER_TOP 精测顶面朝向。
  const auto tower = pipeline_->tower(request.zone);
  if (!tower.has_value()) {
    RCLCPP_WARN(
      get_logger(), "TOWER_TOP %s：无结构事实，先请求 SLOT", request.zone.c_str());
    return;
  }
  // **获取顺序不能颠倒**（P0）：先取腕部深度帧并拿到它的采集时刻 stamp，再用
  // **同一时刻**的 TF 把塔位中心从 map 转到 base_link。
  //
  // 旧实现先用"最新 TF"算塔位中心、再去取深度帧。机器人在动时，最新 TF 对应的是
  // 现在的底盘位姿，而深度点云是过去某一时刻的 —— 两者相差一次底盘位移。
  // 在 0.3 m/s 下 100 ms 就是 30 mm，正好是层间对齐门限的 3 倍，
  // 表现为"明明对齐了却报超限"。
  double stamp = 0.0;
  auto points = base_points("wrist", &stamp);
  if (!points.has_value()) {
    RCLCPP_DEBUG(get_logger(), "TOWER_TOP：腕部深度不可用");
    return;
  }
  // 塔顶中心：建塔处底面（用**深度采集时刻**的 TF）+ 实测塔高。
  const auto center_base = map_point_to_base(tower->slot.center_map, stamp);
  if (!center_base.has_value()) {
    return;
  }
  const double base_z = center_base->z;
  const common::Vec3 top_center(
    center_base->x, center_base->y, base_z + tower->height_m);
  // 半边长 0.20/0.20/0.15：塔顶 200 见方，留对位误差与举臂抖动。
  const std::vector<common::Vec3> roi =
    within_box(*points, top_center, {{0.20, 0.20, 0.15}});
  if (static_cast<int>(roi.size()) < config_.operators.top.min_points_per_face) {
    RCLCPP_DEBUG(get_logger(), "TOWER_TOP：腕部 ROI 仅 %zu 点，需举臂靠近", roi.size());
    return;
  }
  const auto wrist_in_base = lookup(base_frame_, wrist_frame_, stamp);
  std::optional<double> angle;
  if (wrist_in_base.has_value()) {
    angle = view_angle_deg(wrist_in_base->translation, roi);
  }
  core::ColorProbe probe;
  if (wrist_image_.has_value()) {
    probe = make_color_probe();
  }
  // 时间戳用**采集时刻**：now_s() 是处理时刻，写进事实会让"这条观测有多新"变成假的。
  const core::OperatorResult result =
    pipeline_->observe_tower_top_face(
      request.zone, roi, angle,
      make_observation_time(stamp, wrist_depth_.has_value() ? wrist_depth_->received_s : kNaN),
      probe);
  // 在位塔顶也要做红蓝方向推断（M10）：旧实现只有传递区的 observe_top() 调用它，
  // 于是"传递区塔顶能推出方向、搭好的塔顶不能"，而真正要翻转的恰恰是搭好的塔顶。
  // 这里补上调用点；pure_red_normal_sign 未实物标定时它内部会返回 UNKNOWN，
  // 不会凭空给出翻转方案。
  publish_top_orientation(result, request.zone, stamp);
  // 归属事实随塔顶观测更新（结构未完整 / 顶面非纯色时 valid=false + reason）。
  const auto updated = pipeline_->tower(request.zone);
  if (updated.has_value()) {
    publish_tower_affiliation(*updated);
  }
}

void MeicVisionNode::publish_tower_affiliation(const common::TowerObservation & tower)
{
  const common::TowerAffiliation affiliation = core::derive_affiliation(tower, config_.team);
  tower_affiliation_pub_->publish(
    to_tower_affiliation_msg(tower_affiliation_facts(affiliation)));
}

bool MeicVisionNode::check_aligned(const char * which, const cv::Mat & depth)
{
  const bool is_head = std::string(which) == "head";
  const std::optional<ImageSlot> & image = is_head ? head_image_ : wrist_image_;
  if (!image.has_value()) {
    return true;
  }
  if (depth.cols == image->frame.width && depth.rows == image->frame.height) {
    return true;
  }
  RCLCPP_ERROR(
    get_logger(),
    "%s 深度 %dx%d 与彩色 %dx%d 分辨率不一致：2D 框套到深度图上会整体错位。"
    "修法：把彩色与深度流设成**同一个分辨率**（推荐 848x480），并开 align_depth。",
    which, depth.cols, depth.rows, image->frame.width, image->frame.height);
  return false;
}

std::optional<std::vector<common::Vec3>> MeicVisionNode::base_points(
  const char * which, double * stamp_out)
{
  const bool is_head = std::string(which) == "head";
  const std::optional<DepthSlot> & slot = is_head ? head_depth_ : wrist_depth_;
  const std::string & camera_frame = is_head ? head_frame_ : wrist_frame_;
  const common::CameraIntrinsics & intrinsics = is_head ? head_intrinsics_ : wrist_intrinsics_;
  if (!slot.has_value()) {
    return std::nullopt;
  }
  if (slot->frame_id != camera_frame) {
    // P0 级：把相机系投影公式套在别的系的点云上，位姿会整体错 1.3 m 且没有报错。
    RCLCPP_ERROR(
      get_logger(), "%s 深度图帧名 '%s' != 期望 '%s'——拒绝使用（拒绝比错位安全）", which,
      slot->frame_id.c_str(), camera_frame.c_str());
    return std::nullopt;
  }
  if (!check_aligned(which, slot->meters)) {
    return std::nullopt;
  }
  // 深度采集时刻的 TF：腕部随臂运动时绝不能用"最新 TF"转换这帧较早的深度。
  const auto transform = lookup(base_frame_, camera_frame, slot->stamp_s);
  if (!transform.has_value()) {
    return std::nullopt;
  }
  core::DepthImage depth;
  depth.width = slot->meters.cols;
  depth.height = slot->meters.rows;
  depth.frame_id = slot->frame_id;
  depth.values.resize(
    static_cast<std::size_t>(depth.width) * static_cast<std::size_t>(depth.height));
  for (int row = 0; row < slot->meters.rows; ++row) {
    const float * line = slot->meters.ptr<float>(row);
    for (int column = 0; column < slot->meters.cols; ++column) {
      depth.values[static_cast<std::size_t>(row) * static_cast<std::size_t>(depth.width) +
                    static_cast<std::size_t>(column)] = line[column];
    }
  }
  // 已经是米制，unit_scale = 1.0：单位换算只在 depth_to_meters 里做一次。
  const std::vector<common::Vec3> points = core::depth_to_points(depth, intrinsics);
  if (stamp_out != nullptr) {
    *stamp_out = slot->stamp_s;
  }
  return transform->apply_array(points);
}

std::optional<common::Vec3> MeicVisionNode::map_point_to_base(
  const common::Vec3 & point, std::optional<double> stamp_s)
{
  const auto transform = lookup(base_frame_, map_frame_, stamp_s);
  if (!transform.has_value()) {
    RCLCPP_WARN(
      get_logger(), "取不到 TF %s->%s（%s），无法定位目标槽位", map_frame_.c_str(),
      base_frame_.c_str(), stamp_s.has_value() ? "采集时刻" : "最新");
    return std::nullopt;
  }
  return transform->apply(point);
}

MeicVisionNode::RoiDepthResult MeicVisionNode::roi_points_camera_frame(
  const std::array<int, 4> & bbox, double image_stamp,
  const core::ColorComponentMask * mask)
{
  RoiDepthResult result;

  if (use_depth_image_ && head_depth_.has_value()) {
    // D3：三条流必须同帧。差太多时 2D 框与 3D 点不再是同一件东西（机器人一动就错位）。
    // 但"同帧"不等于"最新"：按 stamp 就近挑，而不是盲取最新（容差判据不变）。
    const DepthSlot * best = &(*head_depth_);
    double best_delta = std::fabs(best->stamp_s - image_stamp);
    for (const DepthSlot & candidate : head_depth_history_) {
      const double delta = std::fabs(candidate.stamp_s - image_stamp);
      if (delta < best_delta) {
        best = &candidate;
        best_delta = delta;
      }
    }
    if (best_delta > SYNC_TOLERANCE_S) {
      result.reason = "RGB_DEPTH_TIME_MISMATCH";
      RCLCPP_WARN(
        get_logger(), "RGB 与深度最近帧仍差 %.0f ms > %.0f ms（历史 %zu 帧），丢弃本帧",
        best_delta * 1000.0, SYNC_TOLERANCE_S * 1000.0, head_depth_history_.size());
      return result;
    }
    const DepthSlot & depth = *best;
    // D1：断言帧名。这一步是"坐标系只能变换一次"的落地点。
    try {
      common::tf::require_frame(depth.frame_id, head_frame_, "深度图");
    } catch (const common::tf::FrameMismatch & error) {
      result.reason = "DEPTH_FRAME_MISMATCH";
      RCLCPP_ERROR(get_logger(), "%s", error.what());
      return result;
    }
    // 内参无效（fx/fy<=0）：反投影会得 inf/NaN，直接判掉，不产出假点云。
    if (!(head_intrinsics_.fx > 0.0) || !(head_intrinsics_.fy > 0.0)) {
      result.reason = "INVALID_INTRINSICS";
      return result;
    }
    // P1/8：DepthImage 已在 to_depth_slot 里与 meters 同帧构建，这里直接复用，
    // 不再每个颜色候选都把整幅 1280×720 深度复制一遍（原实现每候选 ~3.7MB）。
    const core::DepthImage & image = depth.image;
    // 深度统计：有效比例/点数/距离/分位，供调试输出；失败时给出具体原因码。
    // 必须把 mask 传进去：反投影只用 mask 内的点，若统计仍按矩形 ROI 算，
    // "桌面深度很满"会伪装成"件可测"。传 mask 后另有 mask 口径供上层判读。
    result.depth_stats = core::depth_statistics(image, bbox, 1.0, 4.0, 0.05, mask);
    if (result.depth_stats.status == "DEPTH_MISSING") {
      result.reason = "NO_DEPTH_FRAME";
      return result;
    }
    if (result.depth_stats.status == "ROI_EMPTY") {
      result.reason = "EMPTY_ROI";
      return result;
    }
    if (result.depth_stats.status == "DEPTH_INVALID") {
      result.reason = "ROI_NO_VALID_DEPTH";
      return result;
    }
    // 只反投影 bbox 内的像素：典型 5–20 k 点，比全幅少 20 倍。
    // mask 非空时进一步只取真实颜色命中像素（块顶面），把膨胀 bbox 里的桌面/背景剔除。
    result.points = core::depth_to_points(image, head_intrinsics_, bbox, 1.0, 4.0, mask);
    result.stamp_s = depth.stamp_s;
    result.ok = !result.points.empty();
    if (!result.ok) {
      result.reason = "ROI_NO_VALID_DEPTH";
      return result;
    }

    // ---- 局部 RGB-D 实例分割（颜色候选 -> 三维实例）----
    // 一个颜色连通域可能横跨多个深度层（背景横幅 + 前景件），也可能连进桌面。
    // 不切开就交给下游，等于把"背景"当方块喂给几何与语义判据。
    core::SegmentationInput seg_in;
    seg_in.depth = &image;
    seg_in.intrinsics = head_intrinsics_;
    seg_in.bbox = bbox;
    seg_in.mask = mask;
    seg_in.unit_scale = 1.0;  // DepthSlot.meters 已经是米
    // W1-R7.4: bench-only color-guided growth comparison. In robot mode the
    // default -1 retains the original region grow EXACTLY unchanged.
    // 生长半径上限。原来的 10 px 会在目标四周各加 10 px：真机实测红色 350 方块
    // 在 52 cm 处，颜色框 430 px（理论 0.35*606/0.52=408，已含少量掩膜外扩），
    // 实例框被 halo 撑到 450 px，实测尺寸 388 mm —— 比真值 350 大 11%。
    // 降到 2 px 只用于弥合颜色掩膜的细小断裂，不再承担"扩大目标"的作用。
    if (camera_only_preview_) seg_in.color_halo_px = 2;
    result.segmentation = core::segment_rgbd_instances(seg_in);
    result.instance_count = result.segmentation.usable_objects();

    // 取点数最多的可用实例：宁可只报一个确定的，也不把多个混在一起算几何。
    for (const core::SegmentedObject & object : result.segmentation.objects) {
      if (!object.usable()) {
        continue;
      }
      // 几何证据逐实例算：实测/推断分离、单面不伪造背面、背景不跟前景混算。
      RoiDepthResult::Instance instance;
      instance.bbox = object.pixel_bbox;
      instance.evidence = core::analyze_geometry_evidence(object.points);
      instance.depth_median_m = object.depth_median_m;
      instance.color_hit_count = object.color_hit_count;
      instance.trace = object.trace;
      instance.points.reserve(object.points.size());
      for (const core::PixelPoint3D & sample : object.points) {
        instance.points.push_back(sample.point);
      }
      // bbox 相对实例掩膜（P0-4 收尾）：让 GUI 画真实实例像素，不画源颜色 blob。
      // 有界：bbox 面积远小于全幅；超上限（异常大的实例）就不带掩膜，mask_valid=false。
      const int mask_w = object.pixel_bbox[2] - object.pixel_bbox[0] + 1;
      const int mask_h = object.pixel_bbox[3] - object.pixel_bbox[1] + 1;
      if (mask_w > 0 && mask_h > 0 && mask_w * mask_h <= 200000) {
        instance.mask.assign(static_cast<std::size_t>(mask_w) * static_cast<std::size_t>(mask_h), 0);
        for (const core::PixelPoint3D & sample : object.points) {
          const int mx = sample.u - object.pixel_bbox[0];
          const int my = sample.v - object.pixel_bbox[1];
          if (mx >= 0 && my >= 0 && mx < mask_w && my < mask_h) {
            instance.mask[static_cast<std::size_t>(my) * static_cast<std::size_t>(mask_w) +
                          static_cast<std::size_t>(mx)] = 1;
          }
        }
      }
      result.instances.push_back(std::move(instance));
    }
    // 大件优先：稳定排序让同一帧多次请求的 slot 分配不抖动。
    std::stable_sort(
      result.instances.begin(), result.instances.end(),
      [](const RoiDepthResult::Instance & a, const RoiDepthResult::Instance & b) {
        return a.points.size() > b.points.size();
      });
    result.instance_count = static_cast<int>(result.instances.size());
    return result;
  }

  if (head_cloud_.has_value()) {
    const CloudSlot & cloud = *head_cloud_;
    if (std::fabs(cloud.stamp_s - image_stamp) > SYNC_TOLERANCE_S) {
      result.reason = "RGB_DEPTH_TIME_MISMATCH";
      RCLCPP_WARN(get_logger(), "RGB 与点云不同步，丢弃本帧");
      return result;
    }
    std::vector<common::Vec3> camera_points = cloud.points;
    if (cloud.frame_id != head_frame_) {
      const auto transform = lookup(head_frame_, cloud.frame_id, cloud.stamp_s);
      if (!transform.has_value()) {
        result.reason = "NO_TF";
        return result;
      }
      camera_points = transform->apply_array(cloud.points);
    }
    // 投影裁剪前必须断言点云在相机系：这是"错 1.3 m"那条事故的最后一道闸。
    result.points = core::points_in_projected_bbox(
      camera_points, bbox, head_intrinsics_, head_frame_, head_frame_);
    if (mask != nullptr) {
      // 与深度图路径一致：只保留落在真实颜色掩膜内的点，剔除桌面/背景。
      const double fx = head_intrinsics_.fx;
      const double fy = head_intrinsics_.fy;
      const double cx = head_intrinsics_.cx;
      const double cy = head_intrinsics_.cy;
      std::vector<common::Vec3> masked;
      masked.reserve(result.points.size());
      for (const common::Vec3 & point : result.points) {
        if (!(point.z > 1e-9)) {
          continue;
        }
        const int u = static_cast<int>(std::lround(fx * point.x / point.z + cx));
        const int v = static_cast<int>(std::lround(fy * point.y / point.z + cy));
        if (mask->at(u, v)) {
          masked.push_back(point);
        }
      }
      result.points = std::move(masked);
    }
    result.stamp_s = cloud.stamp_s;
    result.ok = !result.points.empty();
    if (!result.ok) {
      result.reason = "ROI_NO_VALID_DEPTH";
    }
    return result;
  }
  result.reason = "NO_DEPTH_FRAME";
  return result;
}

core::ColorProbe MeicVisionNode::make_color_probe()
{
  // 面级判据（纯色 vs 半红半蓝）只能靠颜色统计，所以需要一座"3D 面 -> 2D 像素"的桥。
  // 做法是"投影形心 + 按期望面尺寸开窗"：够稳，且不需要逐面维护点云索引。
  return [this](const common::Vec3 & normal, const common::Vec3 & centroid) {
    std::vector<common::color::Rgb> samples;
    if (!wrist_image_.has_value()) {
      return samples;
    }
    // 颜色采样用 RGB 帧，几何用深度帧：两者必须同一采集时刻，否则"3D 面"投影到
    // RGB 上落在错误的像素上（机械臂运动时尤其明显）。不同步 -> 拒绝采样（=UNKNOWN），
    // 不能拿错位的像素统计出一个错误的"纯色/混色"结论。
    if (wrist_depth_.has_value() &&
        std::fabs(wrist_depth_->stamp_s - wrist_image_->stamp_s) > SYNC_TOLERANCE_S) {
      return samples;
    }
    const auto transform = lookup(wrist_frame_, base_frame_, wrist_image_->stamp_s);
    if (!transform.has_value()) {
      // 腕部不外参兜底：拿配置里的固定外参去采样，等于在错误的像素上统计颜色，
      // 会把"半红半蓝"统计成"纯红"，进而给出错误的翻转方案。
      return samples;
    }
    const common::Vec3 local = transform->apply(centroid);
    const auto pixel = wrist_intrinsics_.pixel_of(local);
    if (!pixel.has_value()) {
      return samples;
    }
    const double edge = std::fabs(normal.z) > 0.7 ? 0.20 : 0.10;
    const double depth = std::max(local.z, 0.10);
    const int half_px = std::max(
      3, static_cast<int>(std::lround(wrist_intrinsics_.fx * edge / depth / 2.0)));
    const common::ImageFrame & frame = wrist_image_->frame;
    const int u = static_cast<int>((*pixel)[0]);
    const int v = static_cast<int>((*pixel)[1]);
    const int x0 = std::max(0, u - half_px);
    const int x1 = std::min(frame.width, u + half_px);
    const int y0 = std::max(0, v - half_px);
    const int y1 = std::min(frame.height, v + half_px);
    if (x1 <= x0 || y1 <= y0) {
      return samples;
    }
    for (int row = y0; row < y1; ++row) {
      for (int column = x0; column < x1; column += 2) {
        const std::size_t index =
          (static_cast<std::size_t>(row) * static_cast<std::size_t>(frame.width) +
           static_cast<std::size_t>(column)) *
          3U;
        samples.push_back({{frame.rgb[index], frame.rgb[index + 1], frame.rgb[index + 2]}});
      }
    }
    return samples;
  };
}

core::DepthSampler MeicVisionNode::make_depth_sampler()
{
  // 像素 -> base_link 点的采样器（M2 棱线恢复用）。
  // 同一采集时刻：深度值取 head_depth_（已米制），反投影后用该帧 stamp 的 TF 转 base_link。
  // 无有效深度/像素越界/帧名不符/TF 缺失一律返回 nullopt —— 该棱线即"不可观测"。
  return [this](double u, double v) -> std::optional<common::Vec3> {
    if (!head_depth_.has_value()) {
      return std::nullopt;
    }
    const DepthSlot & depth = *head_depth_;
    const int ui = static_cast<int>(std::lround(u));
    const int vi = static_cast<int>(std::lround(v));
    if (ui < 0 || vi < 0 || ui >= depth.meters.cols || vi >= depth.meters.rows) {
      return std::nullopt;
    }
    const float z = depth.meters.at<float>(vi, ui);
    if (!(z > 0.0f) || !std::isfinite(z)) {
      return std::nullopt;
    }
    // 相机光学系（x 右 y 下 z 前）。
    const common::Vec3 camera_point(
      (u - head_intrinsics_.cx) * z / head_intrinsics_.fx,
      (v - head_intrinsics_.cy) * z / head_intrinsics_.fy, z);
    const auto transform = lookup(base_frame_, head_frame_, depth.stamp_s);
    if (!transform.has_value()) {
      return std::nullopt;
    }
    return transform->apply(camera_point);
  };
}

// ---------------------------------------------------------------------------
// TF
// ---------------------------------------------------------------------------
std::optional<common::tf::Transform> MeicVisionNode::lookup(
  const std::string & target, const std::string & source, std::optional<double> stamp_s, double timeout_s)
{
  if (target == source) {
    return common::tf::Transform::identity();
  }
  try {
    geometry_msgs::msg::TransformStamped stamped;
    if (stamp_s.has_value()) {
      // 采集时刻 TF（P0）：用图像/深度的 header.stamp 查 TF，而不是 TimePointZero（最新）。
      // 腕部相机随臂运动时，拿"最新 TF"去转换较早的一帧会整体错位；
      // 外推失败（stamp 超出 buffer 覆盖范围）必须显式拒绝，绝不能退化成"最新 TF"。
      stamped = tf_buffer_.lookupTransform(
        target, source, tf2::timeFromSec(*stamp_s), tf2::durationFromSec(timeout_s));
    } else {
      stamped = tf_buffer_.lookupTransform(target, source, tf2::TimePointZero);
    }
    return common::tf::Transform::from_quaternion(
      common::Vec3(
        stamped.transform.translation.x, stamped.transform.translation.y,
        stamped.transform.translation.z),
      stamped.transform.rotation.x, stamped.transform.rotation.y, stamped.transform.rotation.z,
      stamped.transform.rotation.w);
  } catch (const std::exception & error) {
    // 带时间戳的查询失败（包括外推）**不回退静态外参**：回退会凭空造位姿。
    if (stamp_s.has_value()) {
      RCLCPP_WARN(
        get_logger(), "TF %s -> %s @t=%.3f 不可用（可能外推）：%s", source.c_str(),
        target.c_str(), *stamp_s, error.what());
      return std::nullopt;
    }
    const auto fallback = static_fallback(target, source);
    if (fallback.has_value()) {
      return fallback;
    }
    RCLCPP_DEBUG(
      get_logger(), "TF %s -> %s 暂不可用：%s", source.c_str(), target.c_str(), error.what());
    return std::nullopt;
  }
}

std::optional<common::tf::Transform> MeicVisionNode::static_fallback(
  const std::string & target, const std::string & source)
{
  // 只对"base_link <- 头部相机"这一条生效。腕部外参随关节角变化，
  // 用配置值兜底等于凭空造一个位姿，会把"TF 断了"伪装成"测到了"。
  if (target != base_frame_ || source != head_frame_) {
    return std::nullopt;
  }
  if (static_fallback_warned_) {
    return head_to_base_;
  }
  static_fallback_warned_ = true;
  RCLCPP_WARN(
    get_logger(),
    "取不到 TF %s -> %s，回退到配置里的静态外参 (%.3f, %.3f, %.3f)。"
    "台架上可以这样跑；真机请让 URDF/静态 TF 广播这一条，并用 calib_extrinsics 校对数值。",
    source.c_str(), target.c_str(), head_to_base_.translation.x, head_to_base_.translation.y,
    head_to_base_.translation.z);
  return head_to_base_;
}

// ---------------------------------------------------------------------------
// 发布
// ---------------------------------------------------------------------------
void MeicVisionNode::publish(const common::PerceptionSnapshot & snapshot)
{
  std::vector<PieceFacts> pieces;
  pieces.reserve(snapshot.pieces.size());
  for (const auto & item : snapshot.pieces) {
    pieces.push_back(piece_facts(item));
  }
  std::vector<TowerFacts> towers;
  towers.reserve(snapshot.towers.size());
  for (const auto & item : snapshot.towers) {
    towers.push_back(tower_facts(item));
  }
  std::vector<SlotFacts> world;
  world.reserve(snapshot.world.size());
  for (const auto & record : snapshot.world) {
    world.push_back(slot_facts(record));
  }
  std::vector<EventFacts> events;
  events.reserve(snapshot.events.size());
  for (const auto & event : snapshot.events) {
    events.push_back(event_facts(event));
  }

  nvwa_interfaces::msg::BlockArray blocks;
  blocks.header = make_header(base_frame_, snapshot.stamp_s);
  blocks.items.reserve(pieces.size());
  for (const auto & item : pieces) {
    blocks.items.push_back(to_block_msg(item));
  }
  blocks_pub_->publish(blocks);

  nvwa_interfaces::msg::TowerArray tower_array;
  tower_array.header = make_header(base_frame_, snapshot.stamp_s);
  tower_array.items.reserve(towers.size());
  for (const auto & item : towers) {
    tower_array.items.push_back(to_tower_msg(item));
  }
  towers_pub_->publish(tower_array);

  nvwa_interfaces::msg::SlotRecordArray world_array;
  world_array.header = make_header(base_frame_, snapshot.stamp_s);
  world_array.items.reserve(world.size());
  for (const auto & record : world) {
    world_array.items.push_back(to_slot_msg(record));
  }
  world_pub_->publish(world_array);

  nvwa_interfaces::msg::VisionEventArray event_array;
  event_array.header = make_header(base_frame_, snapshot.stamp_s);
  event_array.items.reserve(events.size() + pending_request_events_.size());
  for (const auto & event : events) {
    event_array.items.push_back(to_event_msg(event));
  }
  // 请求期事件（如 logo 事实过期）与快照事件走同一个话题，消费者只需订阅一处。
  for (const auto & event : pending_request_events_) {
    EventFacts facts;
    facts.code = common::to_string(event.code);
    facts.source_id = event.source_id;
    facts.confidence = event.confidence;
    facts.detail = event.detail;
    facts.stamp_s = event.stamp_s;
    event_array.items.push_back(to_event_msg(facts));
  }
  pending_request_events_.clear();
  events_pub_->publish(event_array);

  if (!publish_json_) {
    return;
  }
  // 自定义消息是契约，JSON 只是可选旁路。stamp 取 6 位小数，与 Python 版 round(...,6) 一致。
  const double stamp = std::round(snapshot.stamp_s * 1e6) / 1e6;
  // 逐个判空再发：map::operator[] 在键缺失时会**插入一个空 shared_ptr**，
  // 随后 ->publish 就是空指针解引用。构造期四个键都已建好，这里是防将来重构。
  const auto publish_json = [this](const char * name, const std::string & payload) {
    const auto found = json_pubs_.find(name);
    if (found == json_pubs_.end() || found->second == nullptr) {
      return;
    }
    std_msgs::msg::String message;
    message.data = payload;
    found->second->publish(message);
  };
  publish_json("blocks", blocks_json(stamp, base_frame_, pieces));
  publish_json("towers", towers_json(stamp, towers));
  publish_json("world_state", world_state_json(stamp, world));
  publish_json("events", events_json(stamp, events));
}

// ---------------------------------------------------------------------------
// 主循环
// ---------------------------------------------------------------------------
void MeicVisionNode::publish_input_rate()
{
  if (!input_rate_pub_) {
    return;
  }
  const double now = now_s();
  if (now - input_rate_published_at_s_ < 1.0) {
    return;
  }
  input_rate_published_at_s_ = now;

  const core::InputRateSnapshot snapshot = input_rate_.snapshot(now);
  nvwa_interfaces::msg::VisionInputRate message;
  message.header = make_header(head_frame_, now);
  message.rgb_hz = snapshot.rgb_hz;
  message.depth_hz = snapshot.depth_hz;
  message.info_hz = snapshot.info_hz;
  message.points_hz = snapshot.points_hz;
  message.rgb_age_s = snapshot.rgb_age_s;
  message.depth_age_s = snapshot.depth_age_s;
  message.sync_delta_ms = snapshot.sync_delta_ms;
  message.sync_ok = snapshot.sync_ok;
  message.sync_fail = snapshot.sync_fail;
  const auto counts = sync_pairing_.counters();
  message.sync_rgb_total = counts.rgb_total;
  message.sync_ok_total = counts.ok_total;
  message.sync_fail_total = counts.fail_total;
  message.sync_timeout_total = counts.timeout_total;
  message.sync_overflow_total = counts.overflow_total;
  message.sync_invalid_total = counts.invalid_total;
  message.sync_pending = counts.pending;

  // 摘要刻意把"收到多少"和"帧多旧"并排放：只报频率会漏掉"帧在到、但都很旧"，
  // 只报龄期会漏掉"帧新鲜、但每秒只有一两帧"。
  std::ostringstream summary;
  summary << "rgb=" << std::fixed << std::setprecision(1) << snapshot.rgb_hz << "Hz"
          << " depth=" << snapshot.depth_hz << "Hz"
          << " 帧龄rgb=" << std::setprecision(0) << (snapshot.rgb_age_s * 1000.0) << "ms"
          << " 深度=" << (snapshot.depth_age_s * 1000.0) << "ms";
  if (snapshot.sync_delta_ms >= 0.0) {
    summary << " 同步=" << std::setprecision(1) << snapshot.sync_delta_ms << "ms";
  } else if (snapshot.rgb_hz > 0.0) {
    // 有彩色帧进来却拿不到新鲜的配对结果 -> 明确说"过期"，不是"未配对"。
    summary << " 同步=STALE";
  } else {
    summary << " 同步=未配对";
  }
  summary << " 配对ok=" << snapshot.sync_ok << " fail=" << snapshot.sync_fail;
  summary << " 累计RGB=" << counts.rgb_total << " OK=" << counts.ok_total
          << " FAIL=" << counts.fail_total << " PENDING=" << counts.pending
          << " timeout=" << counts.timeout_total << " overflow=" << counts.overflow_total;
  if (snapshot.rgb_hz <= 0.0) {
    summary << " [节点未收到彩色帧]";
  }
  message.summary = summary.str();
  input_rate_pub_->publish(message);
}

void MeicVisionNode::tick()
{
  guard("tick", [this]() {
    // 放在扫描频率门**之前**：输入实况要在没请求、没扫描时也照常刷新，
    // 否则"相机有画面、视觉没结果"时恰好什么都看不到。
    attempt_sync_pairing();  // 即使深度暂时停发，也要结清超时项。
    publish_input_rate();
    const double current = now_s();
    if (current < next_scan_at_) {
      return;
    }
    // request_ 在每拍被一次性消费（request_.reset()），所以"request_.has_value()"
    // 只在请求刚到达那一拍为真，下一拍立刻退回 idle 频率（5 Hz = 200 ms 节拍）。
    // 实测后果：单轮计算只需 62 ms，却要 273 ms 才出一个结果——中间 210 ms 是
    // 在按 idle 节拍空转。改成"请求活跃期内保持 boost"，节拍由 scan_boost_hz 决定。
    const bool request_active =
      last_request_at_ > 0.0 && (current - last_request_at_) < boost_hold_s_;
    // 节拍只看"最近是否还在持续收到请求"，不再叠加 request_deadline_：
    // deadline 决定的是"这一拍要不要真去处理那份请求"，不是"扫描要多快"。
    // 之前两者绑在一起，请求 timeout 一过就退回 5 Hz 空闲节拍，实测把节拍
    // 压到 213 ms，而单轮计算只需 80 ms。
    const bool boosted = request_active;
    // 频率参数在**每拍重读**：现场调参时不必重启节点（重启会丢掉世界状态表，
    // 而丢掉表意味着下一拍所有槽位回到 UNKNOWN，行为树会以为场景变了）。
    double rate = boosted ? scan_boost_hz_ : scan_idle_hz_;
    try {
      rate = get_parameter(boosted ? "scan_boost_hz" : "scan_idle_hz").as_double();
    } catch (const std::exception &) {
      // 参数被改成了非数值时保留启动时的值：宁可继续按旧频率扫描，
      // 也不要在这里抛异常把感知停掉。
    }
    if (!(rate > 0.0) || !std::isfinite(rate)) {
      rate = boosted ? 20.0 : 5.0;
    }
    next_scan_at_ = current + 1.0 / rate;

    if (request_.has_value()) {
      const ScanRequest request = *request_;
      // **一次性消费**：不清空会每帧重复测同一件，把 20 Hz 的算力全耗在一个槽位上。
      request_.reset();
      if (current > request_deadline_) {
        RCLCPP_DEBUG(
          get_logger(), "请求已过期：%s:%s", request.kind.c_str(), request.zone.c_str());
      } else {
        // 单个请求出错绝不能带走整个循环：这里再包一层，handle_request 内部也有。
        double work_ms = 0.0;
        {
          const ScopedTimer timer(work_ms);
          guard("handle_request", [this, &request]() { handle_request(request); });
        }
        if (work_ms > 40.0) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
            "视觉扫描阻塞 executor %.1f ms（当前仍为单线程）", work_ms);
        }
      }
    }

    const common::PerceptionSnapshot snapshot = pipeline_->snapshot(current);
    publish(snapshot);

    // 快照日志：只在"世界状态真的变了"或每 log_period_s 秒打印一次。
    // 固定 1 s 一次会让 ros2 launch 的终端被刷屏，真正有用的告警全被冲走。
    std::vector<std::string> signature;
    signature.reserve(snapshot.world.size() + snapshot.events.size());
    for (const auto & record : snapshot.world) {
      if (record.state != "UNKNOWN") {
        signature.push_back(record.group + "/" + record.slot_id + "=" + record.state);
      }
    }
    for (const auto & event : snapshot.events) {
      signature.push_back(common::to_string(event.code));
    }
    const bool due = current - last_log_at_ >= log_period_s_;
    if (!last_log_signature_valid_ || signature != last_log_signature_ || due) {
      RCLCPP_INFO(
        get_logger(), "%s",
        common::terminal::TerminalDashboard(true).snapshot(snapshot).c_str());
      last_log_at_ = current;
      last_log_signature_ = std::move(signature);
      last_log_signature_valid_ = true;
    }
  });
}

// ---------------------------------------------------------------------------
// 入口
// ---------------------------------------------------------------------------
int run_node(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    auto node = std::make_shared<MeicVisionNode>();
    rclcpp::spin(node);
  } catch (const std::exception & error) {
    // 构造失败几乎总是配置问题（找不到 vision.yaml / 阈值与规则矛盾）。
    // 这里必须把修法说出来，否则现场只看到一屏 backtrace。
    RCLCPP_FATAL(
      rclcpp::get_logger("meic_vision_node"),
      "节点启动失败：%s\n"
      "常见原因：1) 未 colcon build，share/ 里没有 vision.yaml；"
      "2) MEIC_VISION_CONFIG 指向的文件不存在；3) 配置里的阈值与 rules 矛盾。",
      error.what());
    exit_code = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return exit_code;
}
}  // namespace nvwa::detector
