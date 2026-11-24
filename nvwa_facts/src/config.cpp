#include "nvwa_facts/config.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <set>
#include <sstream>

namespace nvwa::facts
{
namespace config
{
namespace
{
namespace fs = std::filesystem;

std::string format_number(double value)
{
  std::ostringstream stream;
  stream << value;
  return stream.str();
}

template<typename T>
T read_scalar(const YAML::Node & parent, const std::string & key, const T & fallback)
{
  const YAML::Node node = parent[key];
  if (!node.IsDefined() || node.IsNull()) {
    return fallback;
  }
  try {
    return node.as<T>();
  } catch (const YAML::Exception & error) {
    throw ConfigError("字段 `" + key + "` 无法解析：" + error.what());
  }
}

template<typename T>
T require_scalar(const YAML::Node & parent, const std::string & key, const std::string & where)
{
  const YAML::Node node = parent[key];
  if (!node.IsDefined() || node.IsNull()) {
    throw ConfigError(where + " 缺少必填字段 `" + key + "`");
  }
  try {
    return node.as<T>();
  } catch (const YAML::Exception & error) {
    throw ConfigError(where + "." + key + " 无法解析：" + error.what());
  }
}

YAML::Node require_block(const YAML::Node & parent, const std::string & key, const std::string & where)
{
  const YAML::Node node = parent[key];
  if (!node.IsDefined() || !node.IsMap()) {
    throw ConfigError(where + " 缺少必填配置块 `" + key + "`");
  }
  return node;
}

YAML::Node optional_block(const YAML::Node & parent, const std::string & key)
{
  const YAML::Node node = parent[key];
  if (!node.IsDefined() || !node.IsMap()) {
    return YAML::Node(YAML::NodeType::Map);
  }
  return node;
}

std::vector<double> require_number_list(
  const YAML::Node & node, std::size_t expected, const std::string & what)
{
  if (!node.IsDefined() || !node.IsSequence()) {
    throw ConfigError(what + " 必须是数字序列");
  }
  if (node.size() != expected) {
    throw ConfigError(what + " 必须是 " + std::to_string(expected) + " 个数字");
  }
  std::vector<double> values;
  values.reserve(expected);
  for (std::size_t index = 0; index < node.size(); ++index) {
    try {
      values.push_back(node[index].as<double>());
    } catch (const YAML::Exception & error) {
      throw ConfigError(what + " 的第 " + std::to_string(index + 1) + " 项不是数字：" + error.what());
    }
  }
  return values;
}

std::vector<double> read_number_list(const YAML::Node & node, const std::vector<double> & fallback)
{
  if (!node.IsDefined() || !node.IsSequence()) {
    return fallback;
  }
  std::vector<double> values;
  values.reserve(node.size());
  for (std::size_t index = 0; index < node.size(); ++index) {
    try {
      values.push_back(node[index].as<double>());
    } catch (const YAML::Exception &) {
      // 单元素坏掉不做整块回退，直接报错：静默跳过会让候选方位角少一个，
      // 视角规划器因此漏掉某个可行的站位，表现为"某个塔位总是规划失败"。
      throw ConfigError("数值序列中存在无法解析的项");
    }
  }
  return values;
}

Vec3 require_vec3(const YAML::Node & node, const std::string & what)
{
  const std::vector<double> values = require_number_list(node, 3, what);
  return Vec3(values[0], values[1], values[2]);
}

Vec3 read_vec3(const YAML::Node & node, const Vec3 & fallback)
{
  if (!node.IsDefined() || !node.IsSequence() || node.size() != 3) {
    return fallback;
  }
  try {
    return Vec3(node[0].as<double>(), node[1].as<double>(), node[2].as<double>());
  } catch (const YAML::Exception &) {
    return fallback;
  }
}

std::map<std::string, double> read_double_map(const YAML::Node & node)
{
  std::map<std::string, double> result;
  if (!node.IsDefined() || !node.IsMap()) {
    return result;
  }
  for (const auto & entry : node) {
    try {
      result[entry.first.as<std::string>()] = entry.second.as<double>();
    } catch (const YAML::Exception & error) {
      throw ConfigError(std::string("数值映射中存在无法解析的项：") + error.what());
    }
  }
  return result;
}

std::string upper_ascii(const std::string & text)
{
  std::string result = text;
  for (char & character : result) {
    if (character >= 'a' && character <= 'z') {
      character = static_cast<char>(character - 'a' + 'A');
    }
  }
  return result;
}

CameraChannelConfig load_camera_channel(const YAML::Node & raw, const std::string & where)
{
  CameraChannelConfig channel;
  channel.type = read_scalar<std::string>(raw, "type", "");
  channel.rgb_topic = require_scalar<std::string>(raw, "rgb_topic", where);
  channel.depth_topic = read_scalar<std::string>(raw, "depth_topic", "");
  channel.points_topic = require_scalar<std::string>(raw, "points_topic", where);
  channel.info_topic = read_scalar<std::string>(raw, "info_topic", "");
  const YAML::Node intrinsics = require_block(raw, "intrinsics", where);
  channel.intrinsics.fx = require_scalar<double>(intrinsics, "fx", where + ".intrinsics");
  channel.intrinsics.fy = require_scalar<double>(intrinsics, "fy", where + ".intrinsics");
  channel.intrinsics.cx = require_scalar<double>(intrinsics, "cx", where + ".intrinsics");
  channel.intrinsics.cy = require_scalar<double>(intrinsics, "cy", where + ".intrinsics");
  channel.intrinsics.width = read_scalar<int>(intrinsics, "width", 0);
  channel.intrinsics.height = read_scalar<int>(intrinsics, "height", 0);
  return channel;
}

GroundFilterConfig load_ground(const YAML::Node & raw)
{
  GroundFilterConfig ground;
  ground.max_iterations = read_scalar<int>(raw, "max_iterations", ground.max_iterations);
  ground.distance_threshold =
    read_scalar<double>(raw, "distance_threshold", ground.distance_threshold);
  ground.normal_hint = read_vec3(raw["normal_hint"], ground.normal_hint);
  ground.max_angle_deg = read_scalar<double>(raw, "max_angle_deg", ground.max_angle_deg);
  ground.min_inlier_ratio = read_scalar<double>(raw, "min_inlier_ratio", ground.min_inlier_ratio);
  return ground;
}

BoxOperatorConfig load_box(const YAML::Node & raw)
{
  BoxOperatorConfig config;
  config.plane_rms_max_m = read_scalar<double>(raw, "plane_rms_max_m", config.plane_rms_max_m);
  config.edge_tolerance_m = read_scalar<double>(raw, "edge_tolerance_m", config.edge_tolerance_m);
  config.max_view_angle_deg =
    read_scalar<double>(raw, "max_view_angle_deg", config.max_view_angle_deg);
  config.min_top_pixels = read_scalar<int>(raw, "min_top_pixels", config.min_top_pixels);
  config.top_band_m = read_scalar<double>(raw, "top_band_m", config.top_band_m);
  config.stack_layer_tolerance_m =
    read_scalar<double>(raw, "stack_layer_tolerance_m", config.stack_layer_tolerance_m);
  config.min_points = read_scalar<int>(raw, "min_points", config.min_points);
  return config;
}

TopOperatorConfig load_top(const YAML::Node & raw)
{
  TopOperatorConfig config;
  config.face_plane_rms_max_m =
    read_scalar<double>(raw, "face_plane_rms_max_m", config.face_plane_rms_max_m);
  config.min_view_angle_deg = read_scalar<double>(raw, "min_view_angle_deg", config.min_view_angle_deg);
  config.max_view_angle_deg = read_scalar<double>(raw, "max_view_angle_deg", config.max_view_angle_deg);
  config.mixed_face_angle_deg =
    read_scalar<double>(raw, "mixed_face_angle_deg", config.mixed_face_angle_deg);
  config.min_points_per_face =
    read_scalar<int>(raw, "min_points_per_face", config.min_points_per_face);
  config.min_visible_faces = read_scalar<int>(raw, "min_visible_faces", config.min_visible_faces);
  config.flip_tolerance_deg = read_scalar<double>(raw, "flip_tolerance_deg", config.flip_tolerance_deg);
  return config;
}

SlotOperatorConfig load_slot(const YAML::Node & raw)
{
  SlotOperatorConfig config;
  config.height_tolerance_m = read_scalar<double>(raw, "height_tolerance_m", config.height_tolerance_m);
  config.edge_tolerance_m = read_scalar<double>(raw, "edge_tolerance_m", config.edge_tolerance_m);
  config.center_tolerance_m = read_scalar<double>(raw, "center_tolerance_m", config.center_tolerance_m);
  config.max_verticality_deg =
    read_scalar<double>(raw, "max_verticality_deg", config.max_verticality_deg);
  config.max_view_angle_deg = read_scalar<double>(raw, "max_view_angle_deg", config.max_view_angle_deg);
  config.min_points = read_scalar<int>(raw, "min_points", config.min_points);
  config.layer_height_bin_m = read_scalar<double>(raw, "layer_height_bin_m", config.layer_height_bin_m);
  return config;
}

HoleOperatorConfig load_hole(const YAML::Node & raw)
{
  HoleOperatorConfig config;
  config.radius_tolerance_m = read_scalar<double>(raw, "radius_tolerance_m", config.radius_tolerance_m);
  config.circle_rms_max_m = read_scalar<double>(raw, "circle_rms_max_m", config.circle_rms_max_m);
  config.distance_threshold_m =
    read_scalar<double>(raw, "distance_threshold_m", config.distance_threshold_m);
  config.max_view_angle_deg = read_scalar<double>(raw, "max_view_angle_deg", config.max_view_angle_deg);
  config.min_points = read_scalar<int>(raw, "min_points", config.min_points);
  return config;
}

BallOperatorConfig load_ball(const YAML::Node & raw)
{
  BallOperatorConfig config;
  config.radius_tolerance_m = read_scalar<double>(raw, "radius_tolerance_m", config.radius_tolerance_m);
  config.min_inlier_ratio = read_scalar<double>(raw, "min_inlier_ratio", config.min_inlier_ratio);
  config.max_outlier_ratio_for_fit =
    read_scalar<double>(raw, "max_outlier_ratio_for_fit", config.max_outlier_ratio_for_fit);
  config.min_points = read_scalar<int>(raw, "min_points", config.min_points);
  return config;
}

LogoOperatorConfig load_logo(const YAML::Node & raw)
{
  LogoOperatorConfig config;
  config.min_score = read_scalar<double>(raw, "min_score", config.min_score);
  config.max_age_ms = read_scalar<double>(raw, "max_age_ms", config.max_age_ms);
  return config;
}

TransferOperatorConfig load_transfer(const YAML::Node & raw)
{
  TransferOperatorConfig config;
  config.max_components = read_scalar<int>(raw, "max_components", config.max_components);
  config.min_pixels = read_scalar<int>(raw, "min_pixels", config.min_pixels);
  config.cluster_tolerance_m =
    read_scalar<double>(raw, "cluster_tolerance_m", config.cluster_tolerance_m);
  config.max_stack_layers = read_scalar<int>(raw, "max_stack_layers", config.max_stack_layers);
  config.stack_gap_m = read_scalar<double>(raw, "stack_gap_m", config.stack_gap_m);
  return config;
}

CuboidOperatorConfig load_cuboid(const YAML::Node & raw)
{
  CuboidOperatorConfig config;
  config.canny_low = read_scalar<int>(raw, "canny_low", config.canny_low);
  config.canny_high = read_scalar<int>(raw, "canny_high", config.canny_high);
  config.min_edge_length_px =
    read_scalar<double>(raw, "min_edge_length_px", config.min_edge_length_px);
  config.side_offset_px = read_scalar<double>(raw, "side_offset_px", config.side_offset_px);
  config.plane_rms_max_m = read_scalar<double>(raw, "plane_rms_max_m", config.plane_rms_max_m);
  config.min_plane_angle_deg =
    read_scalar<double>(raw, "min_plane_angle_deg", config.min_plane_angle_deg);
  config.min_points_per_plane =
    read_scalar<int>(raw, "min_points_per_plane", config.min_points_per_plane);
  config.min_top_points = read_scalar<int>(raw, "min_top_points", config.min_top_points);
  return config;
}

LayerAlignmentConfig load_layer_alignment(const YAML::Node & raw)
{
  LayerAlignmentConfig config;
  config.center_tolerance_m =
    read_scalar<double>(raw, "center_tolerance_m", config.center_tolerance_m);
  config.max_delta_yaw_deg =
    read_scalar<double>(raw, "max_delta_yaw_deg", config.max_delta_yaw_deg);
  config.max_tilt_deg = read_scalar<double>(raw, "max_tilt_deg", config.max_tilt_deg);
  config.min_support_overlap_ratio =
    read_scalar<double>(raw, "min_support_overlap_ratio", config.min_support_overlap_ratio);
  return config;
}

TopOrientationConfig load_top_orientation(const YAML::Node & raw)
{
  TopOrientationConfig config;
  config.pure_red_normal_sign =
    read_scalar<int>(raw, "pure_red_normal_sign", config.pure_red_normal_sign);
  config.min_horizontal_projection =
    read_scalar<double>(raw, "min_horizontal_projection", config.min_horizontal_projection);
  config.min_red_blue_separation_m =
    read_scalar<double>(raw, "min_red_blue_separation_m", config.min_red_blue_separation_m);
  config.flip_tolerance_deg =
    read_scalar<double>(raw, "flip_tolerance_deg", config.flip_tolerance_deg);
  config.rgbd_sync_tolerance_s =
    read_scalar<double>(raw, "rgbd_sync_tolerance_s", config.rgbd_sync_tolerance_s);
  config.face_plane_tolerance_m =
    read_scalar<double>(raw, "face_plane_tolerance_m", config.face_plane_tolerance_m);
  config.face_edge_m = read_scalar<double>(raw, "face_edge_m", config.face_edge_m);
  config.face_edge_inset_m =
    read_scalar<double>(raw, "face_edge_inset_m", config.face_edge_inset_m);
  config.min_face_points = read_scalar<int>(raw, "min_face_points", config.min_face_points);
  config.min_color_points = read_scalar<int>(raw, "min_color_points", config.min_color_points);
  config.min_color_coverage =
    read_scalar<double>(raw, "min_color_coverage", config.min_color_coverage);
  return config;
}

BudgetConfig load_budget(const YAML::Node & raw)
{
  BudgetConfig config;
  config.speed_ground_mps = read_scalar<double>(raw, "speed_ground_mps", config.speed_ground_mps);
  config.speed_ramp_mps = read_scalar<double>(raw, "speed_ramp_mps", config.speed_ramp_mps);
  config.speed_stair_mps = read_scalar<double>(raw, "speed_stair_mps", config.speed_stair_mps);
  config.move_to_transfer_m = read_scalar<double>(raw, "move_to_transfer_m", config.move_to_transfer_m);
  config.move_to_build_m = read_scalar<double>(raw, "move_to_build_m", config.move_to_build_m);
  config.climb_ramp_once = read_scalar<bool>(raw, "climb_ramp_once", config.climb_ramp_once);
  config.climb_stair_once = read_scalar<bool>(raw, "climb_stair_once", config.climb_stair_once);
  config.pick_s = read_scalar<double>(raw, "pick_s", config.pick_s);
  config.flip_s = read_scalar<double>(raw, "flip_s", config.flip_s);
  config.place_layer_s = read_scalar<double>(raw, "place_layer_s", config.place_layer_s);
  config.verify_layer_s = read_scalar<double>(raw, "verify_layer_s", config.verify_layer_s);
  config.verify_tower_s = read_scalar<double>(raw, "verify_tower_s", config.verify_tower_s);
  config.turn_s = read_scalar<double>(raw, "turn_s", config.turn_s);
  config.stone_pick_s = read_scalar<double>(raw, "stone_pick_s", config.stone_pick_s);
  config.stone_align_s = read_scalar<double>(raw, "stone_align_s", config.stone_align_s);
  config.retry_penalty_s = read_scalar<double>(raw, "retry_penalty_s", config.retry_penalty_s);
  return config;
}

TrackingConfig load_tracking(const YAML::Node & raw)
{
  TrackingConfig config;
  config.backend = read_scalar<std::string>(raw, "backend", config.backend);
  config.frame_rate = read_scalar<int>(raw, "frame_rate", config.frame_rate);
  config.high_threshold = read_scalar<double>(raw, "high_threshold", config.high_threshold);
  config.low_threshold = read_scalar<double>(raw, "low_threshold", config.low_threshold);
  config.new_track_threshold =
    read_scalar<double>(raw, "new_track_threshold", config.new_track_threshold);
  config.match_threshold = read_scalar<double>(raw, "match_threshold", config.match_threshold);
  config.association_distance_m =
    read_scalar<double>(raw, "association_distance_m", config.association_distance_m);
  config.min_confirmation_frames =
    read_scalar<int>(raw, "min_confirmation_frames", config.min_confirmation_frames);
  config.max_missed_frames = read_scalar<int>(raw, "max_missed_frames", config.max_missed_frames);
  config.ema_alpha = read_scalar<double>(raw, "ema_alpha", config.ema_alpha);
  config.blend_max_gap_s = read_scalar<double>(raw, "blend_max_gap_s", config.blend_max_gap_s);
  return config;
}

EventConfig load_events(const YAML::Node & raw)
{
  EventConfig config;
  config.low_confidence_threshold =
    read_scalar<double>(raw, "low_confidence_threshold", config.low_confidence_threshold);
  config.low_confidence_repeat_s =
    read_scalar<double>(raw, "low_confidence_repeat_s", config.low_confidence_repeat_s);
  config.prediction_mismatch_cooldown_s =
    read_scalar<double>(raw, "prediction_mismatch_cooldown_s", config.prediction_mismatch_cooldown_s);
  return config;
}

TowerSlot build_tower_slot(const YAML::Node & item)
{
  TowerSlot slot;
  slot.id = require_scalar<std::string>(item, "id", "towers[]");
  const std::string level = upper_ascii(require_scalar<std::string>(item, "level", "建塔处 " + slot.id));
  if (level != "L1" && level != "L2") {
    throw ConfigError(
      "建塔处 " + slot.id + " 的 level 必须是 L1/L2，实际 " +
      require_scalar<std::string>(item, "level", "建塔处 " + slot.id));
  }
  slot.level = level;
  slot.is_public = require_scalar<bool>(item, "public", "建塔处 " + slot.id);
  slot.center_map = require_vec3(item["center_map"], "建塔处 " + slot.id + " 的 center_map");
  slot.floor_z_m =
    (level == "L2") ? rules::FIELD.l2_build_floor_z_m() : rules::FIELD.l1_build_floor_z_m();
  return slot;
}

PedestalConfig build_pedestal(const YAML::Node & item)
{
  if (!item.IsMap()) {
    throw ConfigError(
      "基座配置不完整（需要 id / center_map / rim_z_m / outer_radius_m）：" + YAML::Dump(item));
  }
  PedestalConfig pedestal;
  try {
    pedestal.id = require_scalar<std::string>(item, "id", "pedestals[]");
    pedestal.center_map = require_vec3(item["center_map"], "基座 " + pedestal.id + " 的 center_map");
    pedestal.rim_z_m = require_scalar<double>(item, "rim_z_m", "基座 " + pedestal.id);
    pedestal.outer_radius_m = require_scalar<double>(item, "outer_radius_m", "基座 " + pedestal.id);
  } catch (const ConfigError & error) {
    throw ConfigError(
      std::string("基座配置不完整（需要 id / center_map / rim_z_m / outer_radius_m）：") +
      YAML::Dump(item) + " <- " + error.what());
  }
  return pedestal;
}

Extrinsic load_extrinsic(const YAML::Node & raw, const std::string & where)
{
  if (!raw.IsMap()) {
    throw ConfigError(where + " 必须形如 {translation: [x,y,z], rpy: [r,p,y]}");
  }
  Extrinsic extrinsic;
  extrinsic.translation = require_vec3(raw["translation"], where + ".translation");
  const std::vector<double> rpy = require_number_list(raw["rpy"], 3, where + ".rpy");
  extrinsic.rpy = {{rpy[0], rpy[1], rpy[2]}};
  return extrinsic;
}

bool path_exists(const fs::path & path)
{
  std::error_code code;
  return fs::exists(path, code) && !code;
}

std::vector<std::string> split_path_list(const std::string & value)
{
  std::vector<std::string> parts;
  std::string current;
  for (const char character : value) {
    if (character == ':') {
      if (!current.empty()) {
        parts.push_back(current);
      }
      current.clear();
    } else {
      current += character;
    }
  }
  if (!current.empty()) {
    parts.push_back(current);
  }
  return parts;
}
}  // namespace

ConfigError::ConfigError(const std::string & message)
: std::runtime_error(message)
{
}

ConfigFileNotFound::ConfigFileNotFound(const std::string & message)
: std::runtime_error(message)
{
}

std::string resolve_config_path(const std::optional<std::string> & explicit_path)
{
  if (explicit_path.has_value() && !explicit_path->empty()) {
    const fs::path path(*explicit_path);
    if (!path_exists(path)) {
      throw ConfigFileNotFound("指定的配置文件不存在：" + path.string());
    }
    return path.string();
  }

  const char * from_env = std::getenv("MEIC_VISION_CONFIG");
  if (from_env != nullptr && *from_env != '\0') {
    const fs::path path(from_env);
    if (!path_exists(path)) {
      throw ConfigFileNotFound("MEIC_VISION_CONFIG 指向的文件不存在：" + path.string());
    }
    return path.string();
  }

  // 3) 安装后的 share 目录。直接读 AMENT_PREFIX_PATH 而不是 ament_index_cpp：
  //    本包要求"没有 rclcpp 也能编译"，因此不能依赖任何 ROS 库。
  const char * prefix_value = std::getenv("AMENT_PREFIX_PATH");
  if (prefix_value != nullptr) {
    for (const std::string & prefix : split_path_list(prefix_value)) {
      const fs::path candidate =
        fs::path(prefix) / "share" / "nvwa_br_bringup" / "config" / "vision.yaml";
      if (path_exists(candidate)) {
        return candidate.string();
      }
    }
  }

  // 4) 源码树回退：从本源文件所在目录与当前工作目录逐级向上找。
  std::vector<fs::path> starts;
  std::error_code code;
  const fs::path source_path = fs::absolute(fs::path(__FILE__), code);
  if (!code) {
    starts.push_back(source_path.parent_path());
  }
  const fs::path cwd = fs::current_path(code);
  if (!code) {
    starts.push_back(cwd);
  }
  // 布局变了：R7 是 src/action/bringup/...，新工程是 nvwa_br/nvwa_br_bringup/config/。
  // 这是迁移里唯一允许改的非算法代码（路径解析回退表）。
  const std::array<std::string, 2> relatives{{
    "nvwa_br/nvwa_br_bringup/config/vision.yaml",
    "config/vision.yaml",
  }};
  for (const fs::path & start : starts) {
    for (fs::path parent = start;; parent = parent.parent_path()) {
      for (const std::string & relative : relatives) {
        const fs::path candidate = parent / relative;
        if (path_exists(candidate)) {
          return candidate.string();
        }
      }
      if (parent.parent_path() == parent || parent.empty()) {
        break;
      }
    }
  }

  throw ConfigFileNotFound(
    "找不到 vision.yaml：请用 --config 指定，或设 MEIC_VISION_CONFIG，或先 colcon build");
}

Vec3 PedestalConfig::to_slot_center() const
{
  return center_map;
}

VisionConfig VisionConfig::from_yaml(const std::optional<std::string> & path, TeamColor team)
{
  const std::string resolved = resolve_config_path(path);
  YAML::Node data;
  try {
    data = YAML::LoadFile(resolved);
  } catch (const YAML::Exception & error) {
    throw ConfigError("读取配置文件失败：" + resolved + "：" + error.what());
  }
  if (!data.IsMap()) {
    throw ConfigError("配置文件根节点必须是映射：" + resolved);
  }
  const std::string where = resolved;

  const YAML::Node frames = require_block(data, "frames", where);
  const YAML::Node extrinsics = require_block(data, "extrinsics", where);
  const YAML::Node camera_raw = require_block(data, "camera", where);
  const YAML::Node cloud_raw = require_block(data, "point_cloud", where);
  const YAML::Node scheme_raw = require_block(data, "scheme", where);
  const YAML::Node operator_raw = require_block(scheme_raw, "operators", where);

  VisionConfig config;
  config.raw = data;
  config.team = team;
  config.base_frame = require_scalar<std::string>(frames, "base", where + ".frames");
  config.head_frame = require_scalar<std::string>(frames, "head_camera", where + ".frames");
  config.wrist_frame = require_scalar<std::string>(frames, "wrist_camera", where + ".frames");
  config.head_to_base = load_extrinsic(
    require_block(extrinsics, "head_camera_to_base", where),
    "extrinsics.head_camera_to_base");

  config.cameras.head = load_camera_channel(
    require_block(camera_raw, "head", where), "camera.head");
  config.cameras.wrist = load_camera_channel(
    require_block(camera_raw, "wrist", where), "camera.wrist");

  const YAML::Node face_raw = optional_block(camera_raw, "face");
  config.cameras.face.pure_dominance =
    read_scalar<double>(face_raw, "pure_dominance", config.cameras.face.pure_dominance);
  config.cameras.face.mixed_low =
    read_scalar<double>(face_raw, "mixed_low", config.cameras.face.mixed_low);
  config.cameras.face.mixed_high =
    read_scalar<double>(face_raw, "mixed_high", config.cameras.face.mixed_high);
  config.cameras.face.min_coverage =
    read_scalar<double>(face_raw, "min_coverage", config.cameras.face.min_coverage);
  config.cameras.face.min_samples =
    read_scalar<int>(face_raw, "min_samples", config.cameras.face.min_samples);

  const YAML::Node chromaticity_raw = optional_block(camera_raw, "chromaticity");
  config.cameras.chromaticity.min_sum =
    read_scalar<int>(chromaticity_raw, "min_sum", config.cameras.chromaticity.min_sum);
  const YAML::Node red_raw = optional_block(chromaticity_raw, "red");
  const YAML::Node blue_raw = optional_block(chromaticity_raw, "blue");
  config.cameras.chromaticity.red_r_min =
    read_scalar<double>(red_raw, "r_min", config.cameras.chromaticity.red_r_min);
  config.cameras.chromaticity.red_r_minus_g_min =
    read_scalar<double>(red_raw, "r_minus_g_min", config.cameras.chromaticity.red_r_minus_g_min);
  config.cameras.chromaticity.red_r_minus_b_min =
    read_scalar<double>(red_raw, "r_minus_b_min", config.cameras.chromaticity.red_r_minus_b_min);
  config.cameras.chromaticity.blue_b_min =
    read_scalar<double>(blue_raw, "b_min", config.cameras.chromaticity.blue_b_min);
  config.cameras.chromaticity.blue_b_minus_r_min =
    read_scalar<double>(blue_raw, "b_minus_r_min", config.cameras.chromaticity.blue_b_minus_r_min);
  config.cameras.chromaticity.blue_b_minus_g_min =
    read_scalar<double>(blue_raw, "b_minus_g_min", config.cameras.chromaticity.blue_b_minus_g_min);

  // 颜色自标定：红/蓝参考像素样本（应对光照/白平衡）。
  const YAML::Node calib_raw = optional_block(camera_raw, "color_calibration");
  auto read_samples = [&calib_raw](const char * key, std::vector<std::array<int, 3>> & out) {
    const YAML::Node node = calib_raw[key];
    if (!node.IsDefined() || !node.IsSequence()) {
      return;
    }
    out.clear();
    for (const YAML::Node & sample : node) {
      if (sample.IsSequence() && sample.size() >= 3) {
        out.push_back(std::array<int, 3>{
          sample[0].as<int>(), sample[1].as<int>(), sample[2].as<int>()});
      }
    }
  };
  read_samples("red_samples", config.cameras.color_calibration.red_samples);
  read_samples("blue_samples", config.cameras.color_calibration.blue_samples);

  if (camera_raw["roi_normalized"].IsDefined()) {
    const std::vector<double> roi = require_number_list(
      camera_raw["roi_normalized"], 4, "camera.roi_normalized");
    config.cameras.roi_normalized = {{roi[0], roi[1], roi[2], roi[3]}};
  }
  config.cameras.min_component_pixels =
    read_scalar<int>(camera_raw, "min_component_pixels", config.cameras.min_component_pixels);

  const YAML::Node roi = require_block(cloud_raw, "roi", where);
  const std::vector<double> roi_x = require_number_list(roi["x"], 2, "point_cloud.roi.x");
  const std::vector<double> roi_y = require_number_list(roi["y"], 2, "point_cloud.roi.y");
  const std::vector<double> roi_z = require_number_list(roi["z"], 2, "point_cloud.roi.z");
  config.point_cloud.roi_min = Vec3(roi_x[0], roi_y[0], roi_z[0]);
  config.point_cloud.roi_max = Vec3(roi_x[1], roi_y[1], roi_z[1]);
  config.point_cloud.ground = load_ground(optional_block(cloud_raw, "ground"));
  config.point_cloud.voxel_size =
    read_scalar<double>(cloud_raw, "voxel_size", config.point_cloud.voxel_size);
  const YAML::Node outlier_raw = optional_block(cloud_raw, "outlier");
  config.point_cloud.k_neighbors =
    read_scalar<int>(outlier_raw, "k_neighbors", config.point_cloud.k_neighbors);
  config.point_cloud.stddev_multiplier =
    read_scalar<double>(outlier_raw, "stddev_multiplier", config.point_cloud.stddev_multiplier);

  config.operators.box = load_box(optional_block(operator_raw, "box"));
  config.operators.top = load_top(optional_block(operator_raw, "top"));
  config.operators.slot = load_slot(optional_block(operator_raw, "slot"));
  config.operators.hole = load_hole(optional_block(operator_raw, "hole"));
  config.operators.ball = load_ball(optional_block(operator_raw, "ball"));
  config.operators.logo = load_logo(optional_block(operator_raw, "logo"));
  config.operators.transfer = load_transfer(optional_block(operator_raw, "transfer"));
  config.operators.cuboid = load_cuboid(optional_block(operator_raw, "cuboid"));
  config.operators.layer_alignment =
    load_layer_alignment(optional_block(operator_raw, "layer_alignment"));
  config.operators.top_orientation =
    load_top_orientation(optional_block(operator_raw, "top_orientation"));

  const YAML::Node view_raw = optional_block(scheme_raw, "view");
  config.view.arm_reach_m = read_scalar<double>(view_raw, "arm_reach_m", config.view.arm_reach_m);
  config.view.min_clearance_m =
    read_scalar<double>(view_raw, "min_clearance_m", config.view.min_clearance_m);
  config.view.candidate_azimuths_deg = read_number_list(
    view_raw["candidate_azimuths_deg"], config.view.candidate_azimuths_deg);
  config.view.candidate_radii_m = read_number_list(
    view_raw["candidate_radii_m"], config.view.candidate_radii_m);
  config.view.max_view_attempts =
    read_scalar<int>(view_raw, "max_view_attempts", config.view.max_view_attempts);
  config.view.cost_weights = read_double_map(view_raw["cost_weights"]);
  config.view.confidence_target = read_double_map(view_raw["confidence_target"]);

  config.budget = load_budget(optional_block(scheme_raw, "budget"));

  config.static_before_measurement_s =
    read_scalar<double>(scheme_raw, "static_before_measurement_s", config.static_before_measurement_s);
  config.pose_max_age_s = read_scalar<double>(scheme_raw, "pose_max_age_s", config.pose_max_age_s);

  const YAML::Node ttl_raw = require_block(scheme_raw, "ttl_s", where);
  for (const auto & entry : ttl_raw) {
    try {
      config.ttls[entry.first.as<std::string>()] = entry.second.as<double>();
    } catch (const YAML::Exception & error) {
      throw ConfigError("scheme.ttl_s 中存在无法解析的项：" + std::string(error.what()));
    }
  }

  const YAML::Node towers_raw = data["towers"];
  if (towers_raw.IsDefined() && towers_raw.IsSequence()) {
    for (std::size_t index = 0; index < towers_raw.size(); ++index) {
      config.towers.push_back(build_tower_slot(towers_raw[index]));
    }
  }
  const YAML::Node pedestals_raw = data["pedestals"];
  if (pedestals_raw.IsDefined() && pedestals_raw.IsSequence()) {
    for (std::size_t index = 0; index < pedestals_raw.size(); ++index) {
      config.pedestals.push_back(build_pedestal(pedestals_raw[index]));
    }
  }

  const YAML::Node world_raw = require_block(data, "world_slots", where);
  for (const auto & entry : world_raw) {
    const std::string group = entry.first.as<std::string>();
    std::vector<std::string> slot_ids;
    if (entry.second.IsSequence()) {
      for (std::size_t index = 0; index < entry.second.size(); ++index) {
        try {
          slot_ids.push_back(entry.second[index].as<std::string>());
        } catch (const YAML::Exception & error) {
          throw ConfigError(
            "world_slots." + group + " 中存在无法解析为字符串的槽位：" + error.what());
        }
      }
    } else if (entry.second.IsDefined() && !entry.second.IsNull()) {
      throw ConfigError("world_slots." + group + " 必须是槽位 id 列表");
    }
    config.world_slots[group] = slot_ids;
  }

  config.tracking = load_tracking(optional_block(data, "tracking"));
  config.events = load_events(optional_block(data, "events"));

  config.validate();
  return config;
}

void VisionConfig::validate() const
{
  const FaceColorThresholds & face = cameras.face;
  if (!(face.pure_dominance > face.mixed_high)) {
    throw ConfigError(
      "面级判据顺序错误：pure_dominance(" + format_number(face.pure_dominance) +
      ") 必须 > mixed_high(" + format_number(face.mixed_high) + ")，" +
      "否则半红半蓝的塔顶侧面会被判成纯色顶面（违反术语 12 + 3.5.6）");
  }
  if (face.mixed_low >= face.mixed_high) {
    throw ConfigError("mixed_low 必须小于 mixed_high");
  }

  std::set<std::string> required_ttls;
  for (const SlotGroup group :
    {SlotGroup::TRANSFER, SlotGroup::TOWER, SlotGroup::PEDESTAL, SlotGroup::ROBOT_POSE})
  {
    required_ttls.insert(to_string(group));
  }
  std::vector<std::string> missing;
  for (const std::string & group : required_ttls) {
    if (ttls.find(group) == ttls.end()) {
      missing.push_back(group);
    }
  }
  if (!missing.empty()) {
    std::string joined;
    for (const std::string & group : missing) {
      joined += (joined.empty() ? "" : ", ") + group;
    }
    throw ConfigError("scheme.ttl_s 缺少槽组 TTL：[" + joined + "]");
  }

  std::vector<std::string> forbidden;
  for (const auto & entry : world_slots) {
    if (rules::BR_FORBIDDEN_REGIONS.find(entry.first) != rules::BR_FORBIDDEN_REGIONS.end()) {
      forbidden.push_back(entry.first);
    }
  }
  if (!forbidden.empty()) {
    std::sort(forbidden.begin(), forbidden.end());
    std::string detail;
    for (const std::string & name : forbidden) {
      detail += (detail.empty() ? "" : "；") + name + "（" + rules::BR_FORBIDDEN_REGIONS.at(name) + "）";
    }
    throw ConfigError(
      "world_slots 中出现不属于 BR 职责的槽组：" + detail +
      "。视觉只服务传递区/建塔处/中央基座，详见 rules::BR_FORBIDDEN_REGIONS");
  }

  std::vector<std::string> unknown_groups;
  for (const auto & entry : world_slots) {
    if (entry.first != "transfer" && entry.first != "pedestal" && entry.first != "robot_pose") {
      unknown_groups.push_back(entry.first);
    }
  }
  if (!unknown_groups.empty()) {
    std::sort(unknown_groups.begin(), unknown_groups.end());
    std::string joined;
    for (const std::string & group : unknown_groups) {
      joined += (joined.empty() ? "" : ", ") + group;
    }
    throw ConfigError("world_slots 含未知槽组：[" + joined + "]");
  }

  const double voxel_limit = rules::TOP.max_edge_m() / 10.0;
  if (point_cloud.voxel_size > voxel_limit) {
    throw ConfigError(
      "voxel_size(" + format_number(point_cloud.voxel_size) +
      ") 过大：应 <= 塔顶边长/10 = " + format_number(voxel_limit) + " m，" +
      "否则 200 mm 件会被降采样压没");
  }

  for (const TowerSlot & slot : towers) {
    const double expected = slot.floor_z_m;
    // 建塔处的 z 必须等于所在楼层的底面高度。写成别的高度（例如把 L2 塔位留在 0.6）
    // 会让相机视野与对位高度整体错一层，而运行期没有任何报错。
    if (std::abs(slot.center_map.z - expected) > 0.05) {
      throw ConfigError(
        "建塔处 " + slot.id + " 的 center_map.z=" + format_number(slot.center_map.z) + " 与 " +
        slot.level + " 底面高度 " + format_number(expected) + " 不符");
    }
  }

  if (towers.empty()) {
    throw ConfigError("必须至少配置一个建塔处（术语 19）");
  }

  for (const PedestalConfig & pedestal_config : pedestals) {
    // 中央基座的座面高度由规则推导（L2 0.9 + 基座 0.8 = 1.7），配置只做核对。
    if (std::abs(pedestal_config.rim_z_m - rules::FIELD.central_base_rim_z_m()) > 0.05) {
      throw ConfigError(
        "基座 " + pedestal_config.id + " 的 rim_z_m=" + format_number(pedestal_config.rim_z_m) +
        " 与规则推导的 " + format_number(rules::FIELD.central_base_rim_z_m()) + " m 不符（术语 20）");
    }
  }
}

const PedestalConfig & VisionConfig::pedestal(const std::string & pedestal_id) const
{
  for (const PedestalConfig & item : pedestals) {
    if (item.id == pedestal_id) {
      return item;
    }
  }
  throw std::out_of_range("未配置的基座：" + pedestal_id);
}

const TowerSlot & VisionConfig::tower(const std::string & slot_id) const
{
  for (const TowerSlot & item : towers) {
    if (item.id == slot_id) {
      return item;
    }
  }
  throw std::out_of_range("未配置的建塔处：" + slot_id);
}

OperatorConfig VisionConfig::operator_config(const std::string & name) const
{
  if (name == "box") {
    return operators.box;
  }
  if (name == "top") {
    return operators.top;
  }
  if (name == "slot") {
    return operators.slot;
  }
  if (name == "hole") {
    return operators.hole;
  }
  if (name == "ball") {
    return operators.ball;
  }
  if (name == "logo" || name == "tag") {
    // tag 是旧请求名的兼容别名；配置只保留 logo，避免再误以为需要 AprilTag。
    return operators.logo;
  }
  if (name == "transfer") {
    return operators.transfer;
  }
  if (name == "cuboid") {
    return operators.cuboid;
  }
  if (name == "layer_alignment") {
    return operators.layer_alignment;
  }
  if (name == "top_orientation") {
    return operators.top_orientation;
  }
  throw std::out_of_range("未配置的算子：" + name);
}

double VisionConfig::layer_height(LayerRole role) const
{
  switch (role) {
    case LayerRole::FOUNDATION:
      return rules::TOWER.layer_heights_m[0];
    case LayerRole::MIDDLE:
      return rules::TOWER.layer_heights_m[1];
    case LayerRole::TOP:
      return rules::TOWER.layer_heights_m[2];
  }
  return rules::TOWER.layer_heights_m[0];
}
}  // namespace config
}  // namespace nvwa::facts
