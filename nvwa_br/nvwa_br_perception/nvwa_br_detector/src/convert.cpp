#include "nvwa_br_detector/convert.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

namespace nvwa::detector
{
namespace
{
std::string shortest_number(double value)
{
  char buffer[64];
  for (int precision = 1; precision <= 17; ++precision) {
    std::snprintf(buffer, sizeof(buffer), "%.*g", precision, value);
    if (std::strtod(buffer, nullptr) == value) {
      break;
    }
  }
  return std::string(buffer);
}

std::string escape_string(const std::string & value)
{
  std::string out;
  out.reserve(value.size() + 2);
  for (const char raw : value) {
    const unsigned char byte = static_cast<unsigned char>(raw);
    switch (raw) {
      case '"':
        out += "\\\"";
        break;
      case '\\':
        out += "\\\\";
        break;
      case '\n':
        out += "\\n";
        break;
      case '\r':
        out += "\\r";
        break;
      case '\t':
        out += "\\t";
        break;
      case '\b':
        out += "\\b";
        break;
      case '\f':
        out += "\\f";
        break;
      default:
        if (byte < 0x20U) {
          // 控制字符必须转义，否则 JSON 直接非法（消费方的 json.loads 会整条丢帧）。
          char buffer[8];
          std::snprintf(buffer, sizeof(buffer), "\\u%04x", static_cast<unsigned int>(byte));
          out += buffer;
        } else {
          out += raw;
        }
        break;
    }
  }
  return out;
}

std::string join_facts(const std::vector<std::string> & parts)
{
  std::string out = "[";
  for (std::size_t index = 0; index < parts.size(); ++index) {
    if (index != 0U) {
      out += ",";
    }
    out += parts[index];
  }
  out += "]";
  return out;
}

std::string piece_json(const PieceFacts & item)
{
  std::string out = "{";
  out += "\"slot_id\":" + json_string(item.slot_id);
  out += ",\"track_id\":" + json_string(item.track_id);
  out += ",\"kind\":" + std::to_string(static_cast<int>(item.kind));
  out += ",\"color\":" + std::to_string(static_cast<int>(item.color));
  out += ",\"up_face\":" + std::to_string(static_cast<int>(item.up_face));
  out += ",\"source_level\":" + std::to_string(static_cast<int>(item.source_level));
  out += ",\"confidence\":" + json_number(item.confidence);
  out += ",\"graspable\":";
  out += item.graspable ? "true" : "false";
  out += ",\"stack_index\":" + std::to_string(item.stack_index);
  out += ",\"pose\":{";
  out += "\"x\":" + json_number(item.pose.x);
  out += ",\"y\":" + json_number(item.pose.y);
  out += ",\"z\":" + json_number(item.pose.z);
  out += ",\"roll\":" + json_number(item.pose.roll);
  out += ",\"pitch\":" + json_number(item.pose.pitch);
  out += ",\"yaw\":" + json_number(item.pose.yaw);
  out += "}";
  out += ",\"top_pose\":{";
  out += "\"x\":" + json_number(item.top_pose.x);
  out += ",\"y\":" + json_number(item.top_pose.y);
  out += ",\"z\":" + json_number(item.top_pose.z);
  out += ",\"yaw\":" + json_number(item.top_pose.yaw);
  out += "}";
  out += ",\"dimensions\":{";
  out += "\"x\":" + json_number(item.dimensions.x);
  out += ",\"y\":" + json_number(item.dimensions.y);
  out += ",\"z\":" + json_number(item.dimensions.z);
  out += "}";
  out += ",\"flip\":{";
  out += "\"needed\":";
  out += item.flip.needed ? "true" : "false";
  out += ",\"target_color\":" + std::to_string(static_cast<int>(item.flip.target_color));
  out += ",\"axis\":[" + json_number(item.flip.axis[0]) + "," + json_number(item.flip.axis[1]) +
         "," + json_number(item.flip.axis[2]) + "]";
  out += ",\"angle_deg\":" + json_number(item.flip.angle_deg);
  out += ",\"flip_required\":";
  out += item.flip.flip_required ? "true" : "false";
  out += ",\"flip_plan_valid\":";
  out += item.flip.flip_plan_valid ? "true" : "false";
  out += ",\"orientation_observable\":";
  out += item.flip.orientation_observable ? "true" : "false";
  out += "}";
  out += ",\"stamp_s\":" + json_number(item.stamp_s);
  out += ",\"frame_id\":" + json_string(item.frame_id);
  // JSON 旁路是 Block 消息的等价视图：消息里有的字段这里也要有，
  // 否则"用 JSON 调试的消费者"与"用消息的消费者"看到的是两份不同的世界。
  out += ",\"image_bbox\":[" + std::to_string(item.image_bbox[0]) + "," +
         std::to_string(item.image_bbox[1]) + "," + std::to_string(item.image_bbox[2]) + "," +
         std::to_string(item.image_bbox[3]) + "]";
  out += ",\"image_bbox_valid\":";
  out += item.image_bbox_valid ? "true" : "false";
  out += "}";
  return out;
}

std::string tower_json(const TowerFacts & item)
{
  std::string out = "{";
  out += "\"slot_id\":" + json_string(item.slot_id);
  out += ",\"level\":" + json_string(item.level);
  out += ",\"is_public_build_zone\":";
  out += item.is_public_build_zone ? "true" : "false";
  out += ",\"state\":" + std::to_string(static_cast<int>(item.state));
  out += ",\"height_m\":" + json_number(item.height_m);
  out += ",\"top_edge_m\":" + json_number(item.top_edge_m);
  out += ",\"footprint_m\":" + json_number(item.footprint_m);
  out += ",\"verticality_deg\":" + json_number(item.verticality_deg);
  out += ",\"verticality_valid\":";
  out += item.verticality_valid ? "true" : "false";
  out += ",\"top_face\":" + std::to_string(static_cast<int>(item.top_face));
  out += ",\"scoring_team\":" + std::to_string(static_cast<int>(item.scoring_team));
  out += ",\"layers\":[";
  for (std::size_t index = 0; index < item.layers.size(); ++index) {
    if (index != 0U) {
      out += ",";
    }
    out += json_string(item.layers[index]);
  }
  out += "]";
  out += ",\"confidence\":" + json_number(item.confidence);
  out += ",\"source_level\":" + std::to_string(static_cast<int>(item.source_level));
  out += ",\"structurally_complete\":";
  out += item.structurally_complete ? "true" : "false";
  out += ",\"alignment_verified\":";
  out += item.alignment_verified ? "true" : "false";
  out += ",\"alignment_pair_count\":" + std::to_string(item.alignment_pair_count);
  out += ",\"alignment_pair_verified\":" + std::to_string(item.alignment_pair_verified);
  out += ",\"alignment_precise\":";
  out += item.alignment_precise ? "true" : "false";
  out += ",\"alignment_requires_edges\":";
  out += item.alignment_requires_edges ? "true" : "false";
  out += ",\"alignment_reason\":" + json_string(item.alignment_reason);
  out += ",\"stamp_s\":" + json_number(item.stamp_s);
  out += "}";
  return out;
}

std::string slot_json(const SlotFacts & record)
{
  std::string out = "{";
  out += "\"group\":" + json_string(record.group);
  out += ",\"slot_id\":" + json_string(record.slot_id);
  out += ",\"state\":" + json_string(record.state);
  out += ",\"confidence\":" + json_number(record.confidence);
  out += ",\"observed_at_s\":" + json_number(record.observed_at_s);
  out += ",\"source_level\":" + std::to_string(static_cast<int>(record.source_level));
  out += ",\"ttl_s\":" + json_number(record.ttl_s);
  out += ",\"detail\":" + json_string(record.detail);
  out += "}";
  return out;
}

std::string event_json(const EventFacts & event)
{
  std::string out = "{";
  out += "\"code\":" + json_string(event.code);
  out += ",\"source_id\":" + json_string(event.source_id);
  out += ",\"confidence\":" + json_number(event.confidence);
  out += ",\"detail\":" + json_string(event.detail);
  out += ",\"stamp_s\":" + json_number(event.stamp_s);
  out += "}";
  return out;
}
}  // namespace

// ---------------------------------------------------------------------------
// 枚举编码
// ---------------------------------------------------------------------------
std::uint8_t kind_code(common::PieceKind kind)
{
  const int raw = static_cast<int>(kind);
  if (raw < 0 || raw >= static_cast<int>(KIND_CODE.size())) {
    return 0;
  }
  return KIND_CODE[static_cast<std::size_t>(raw)];
}

std::uint8_t team_code(common::TeamColor color)
{
  const int raw = static_cast<int>(color);
  if (raw < 0 || raw >= static_cast<int>(TEAM_CODE.size())) {
    return 0;
  }
  return TEAM_CODE[static_cast<std::size_t>(raw)];
}

std::uint8_t up_face_code(common::UpFace up_face)
{
  const int raw = static_cast<int>(up_face);
  if (raw < 0 || raw >= static_cast<int>(UP_FACE_CODE.size())) {
    return 0;
  }
  return UP_FACE_CODE[static_cast<std::size_t>(raw)];
}

std::uint8_t tower_state_code(common::TowerState state)
{
  for (const auto & entry : TOWER_STATE_CODE) {
    if (entry.state == state) {
      return entry.code;
    }
  }
  return 0;
}

std::uint8_t source_level_code(common::SourceLevel level)
{
  const int raw = static_cast<int>(level);
  if (raw < 0 || raw > 3) {
    // 兜底取最保守的 L3_PRIOR：宁可只用于"走近看看"，也不能把未知等级标成可精放。
    return 3;
  }
  return static_cast<std::uint8_t>(raw);
}

// ---------------------------------------------------------------------------
// 时间戳
// ---------------------------------------------------------------------------
StampParts stamp_to_parts(double stamp_s)
{
  StampParts parts;
  if (!std::isfinite(stamp_s) || stamp_s < 0.0) {
    // 负时间在 ROS 里是非法值；StampedTransform 会被 tf2 静默丢掉。
    return parts;
  }
  const double floor_s = std::floor(stamp_s);
  const double nanos = std::round((stamp_s - floor_s) * 1e9);
  double seconds = floor_s;
  double nanoseconds = nanos;
  if (nanoseconds >= 1e9) {
    seconds += 1.0;
    nanoseconds -= 1e9;
  }
  if (seconds > static_cast<double>(std::numeric_limits<std::int32_t>::max())) {
    // int32 溢出会变成负数时间戳（1970），消费方算出的龄期直接爆掉。
    seconds = static_cast<double>(std::numeric_limits<std::int32_t>::max());
    nanoseconds = 0.0;
  }
  parts.sec = static_cast<std::int32_t>(seconds);
  parts.nanosec = static_cast<std::uint32_t>(std::max(0.0, nanoseconds));
  return parts;
}

// ---------------------------------------------------------------------------
// 事实 -> 扁平表示
// ---------------------------------------------------------------------------
PieceFacts piece_facts(const common::PieceObservation & item)
{
  PieceFacts facts;
  facts.slot_id = item.id;
  facts.track_id = item.track_id;
  facts.kind = kind_code(item.kind);
  facts.color = team_code(item.color);
  facts.up_face = up_face_code(item.up_face);
  facts.source_level = source_level_code(item.source_level);
  facts.confidence = item.confidence;
  // **可抓性是派生量，不单独存**：source_level 与 confidence 任一变化都会改变它。
  // 若在这里缓存一个旧值，行为树会拿到"L3 但 graspable=true"这种自相矛盾的组合。
  facts.graspable = item.graspable();
  facts.stack_index = item.stack_index;
  facts.pose.x = item.pose.position.x;
  facts.pose.y = item.pose.position.y;
  facts.pose.z = item.pose.position.z;
  facts.pose.roll = item.pose.roll;
  facts.pose.pitch = item.pose.pitch;
  facts.pose.yaw = item.pose.yaw;
  facts.top_pose.x = item.top_pose.position.x;
  facts.top_pose.y = item.top_pose.position.y;
  facts.top_pose.z = item.top_pose.position.z;
  facts.top_pose.yaw = item.top_pose.yaw;
  facts.dimensions.x = item.dimensions.length;
  facts.dimensions.y = item.dimensions.width;
  facts.dimensions.z = item.dimensions.height;
  if (item.flip.has_value()) {
    facts.flip.needed = item.flip->needed;
    facts.flip.target_color = team_code(item.flip->target_color);
    facts.flip.axis = {{item.flip->axis.x, item.flip->axis.y, item.flip->axis.z}};
    facts.flip.angle_deg = item.flip->angle_deg;
    facts.flip.flip_required = item.flip->flip_required;
    facts.flip.flip_plan_valid = item.flip->flip_plan_valid;
    facts.flip.orientation_observable = item.flip->orientation_observable;
  }
  // 没有翻转方案时 needed=false 且轴为零向量：消费方必须结合 up_face 判断
  // "需要翻但轴向未知"，而不是"不用翻"（见 FlipPlan.msg 的注释）。
  facts.stamp_s = item.stamp_s;
  facts.frame_id = item.pose.frame_id;
  if (item.image_bbox.has_value()) {
    facts.image_bbox = *item.image_bbox;
    facts.image_bbox_valid = true;
  }
  return facts;
}

TowerFacts tower_facts(const common::TowerObservation & item)
{
  TowerFacts facts;
  facts.slot_id = item.slot.id;
  facts.level = item.slot.level;
  facts.is_public_build_zone = item.slot.is_public_build_zone();
  facts.state = tower_state_code(item.state);
  facts.height_m = item.height_m;
  facts.top_edge_m = item.top_edge_m;
  facts.footprint_m = item.footprint_m;
  // 垂直度"测不出"必须显式标记：报 0 度会让行为树以为"很直，可以继续叠"，
  // 而单层塔的 0 度只是"没有量"，真实倾斜可能已经超过 3 度判据。
  facts.verticality_deg = item.verticality_deg;
  facts.verticality_valid = item.verticality_valid;
  facts.top_face = up_face_code(item.top_face);
  // 3.5.7：全塔归属由**顶面颜色**决定，不由件本身颜色决定。
  facts.scoring_team = team_code(item.is_whole_tower_of());
  facts.layers = item.layers;
  facts.confidence = item.confidence;
  facts.source_level = source_level_code(item.source_level);
  facts.stamp_s = item.stamp_s;
  facts.structurally_complete = item.structurally_complete;
  facts.alignment_verified = item.alignment_verified;
  facts.alignment_pair_count = item.alignment_pair_count;
  facts.alignment_pair_verified = item.alignment_pair_verified;
  facts.alignment_precise = item.alignment_precise;
  facts.alignment_requires_edges = item.alignment_requires_edges;
  facts.alignment_reason = item.alignment_reason;
  facts.foundation_team = team_code(item.foundation_team);
  facts.middle_team = team_code(item.middle_team);
  facts.top_face_team = team_code(item.top_face_team);
  return facts;
}

SlotFacts slot_facts(const common::SlotRecord & record)
{
  SlotFacts facts;
  facts.group = record.group;
  facts.slot_id = record.slot_id;
  facts.state = record.state;
  facts.confidence = record.confidence;
  // 观测时刻而不是写入时刻：消费方用它算 I2 龄期（位姿超过 100 ms 就必须重测）。
  facts.observed_at_s = record.stamp_s;
  facts.source_level = source_level_code(record.source_level);
  facts.ttl_s = record.ttl_s;
  facts.detail = record.detail;
  return facts;
}

EventFacts event_facts(const common::VisionEvent & event)
{
  EventFacts facts;
  facts.code = common::to_string(event.code);
  facts.source_id = event.source_id;
  facts.confidence = event.confidence;
  facts.detail = event.detail;
  facts.stamp_s = event.stamp_s;
  return facts;
}

// ---------------------------------------------------------------------------
// JSON
// ---------------------------------------------------------------------------
std::string json_number(double value)
{
  if (std::isnan(value)) {
    // 与 Python 的 json.dumps 一致（它输出非标准的 NaN，json.loads 能读回）。
    return "NaN";
  }
  if (std::isinf(value)) {
    return value > 0.0 ? "Infinity" : "-Infinity";
  }
  if (value == 0.0) {
    // -0.0 与 0 在 JSON 里应打印成同一个串，否则两次运行 diff 出差异。
    return "0";
  }
  return shortest_number(value);
}

std::string json_string(const std::string & value) { return "\"" + escape_string(value) + "\""; }

std::string blocks_json(
  double stamp_s, const std::string & frame_id, const std::vector<PieceFacts> & items)
{
  std::vector<std::string> parts;
  parts.reserve(items.size());
  for (const auto & item : items) {
    parts.push_back(piece_json(item));
  }
  return "{\"stamp_s\":" + json_number(stamp_s) + ",\"frame_id\":" + json_string(frame_id) +
         ",\"items\":" + join_facts(parts) + "}";
}

std::string towers_json(double stamp_s, const std::vector<TowerFacts> & items)
{
  std::vector<std::string> parts;
  parts.reserve(items.size());
  for (const auto & item : items) {
    parts.push_back(tower_json(item));
  }
  return "{\"stamp_s\":" + json_number(stamp_s) + ",\"items\":" + join_facts(parts) + "}";
}

std::string world_state_json(double stamp_s, const std::vector<SlotFacts> & items)
{
  std::vector<std::string> parts;
  parts.reserve(items.size());
  for (const auto & record : items) {
    parts.push_back(slot_json(record));
  }
  return "{\"stamp_s\":" + json_number(stamp_s) + ",\"items\":" + join_facts(parts) + "}";
}

std::string events_json(double stamp_s, const std::vector<EventFacts> & items)
{
  std::vector<std::string> parts;
  parts.reserve(items.size());
  for (const auto & event : items) {
    parts.push_back(event_json(event));
  }
  return "{\"stamp_s\":" + json_number(stamp_s) + ",\"items\":" + join_facts(parts) + "}";
}

CuboidEdgeFacts cuboid_edge_facts(const common::CuboidEdge3D & item)
{
  CuboidEdgeFacts facts;
  facts.start = item.start.as_array();
  facts.end = item.end.as_array();
  facts.length_m = item.length_m;
  facts.observable = item.observable;
  facts.confidence = item.confidence;
  facts.edge_index = item.edge_index;
  facts.cuboid_id = item.cuboid_id;
  facts.direction_axis = item.direction_axis;
  facts.side_sign = item.side_sign;
  facts.obb_residual_m = item.obb_residual_m;
  facts.reason = item.reason;
  return facts;
}

CuboidFacts cuboid_facts(const common::ObservedCuboid & item)
{
  CuboidFacts facts;
  facts.track_id = item.track_id;
  facts.kind = kind_code(item.kind);
  facts.team_color = team_code(item.team_color);
  facts.pose = PoseFacts{
    item.pose.position.x, item.pose.position.y, item.pose.position.z, item.pose.roll,
    item.pose.pitch, item.pose.yaw};
  facts.dimensions = DimensionsFacts{
    item.dimensions.length, item.dimensions.width, item.dimensions.height};
  facts.pose_covariance = item.pose_covariance;
  facts.visible_edge_count = item.visible_edge_count;
  facts.visible_faces = item.visible_faces;
  facts.measured_edge_long_m = item.measured_edge_long_m;
  facts.measured_edge_short_m = item.measured_edge_short_m;
  facts.top_visible_ratio = item.top_visible_ratio;
  facts.center_constraints = item.center_constraints;
  facts.edges_3d.reserve(item.edges_3d.size());
  for (const common::CuboidEdge3D & edge : item.edges_3d) {
    facts.edges_3d.push_back(cuboid_edge_facts(edge));
  }
  facts.confidence = item.confidence;
  facts.valid = item.valid;
  facts.reason = item.reason;
  facts.stamp_s = item.stamp_s;
  return facts;
}

std::string cuboids_json(double stamp_s, const std::vector<CuboidFacts> & items)
{
  std::vector<std::string> parts;
  parts.reserve(items.size());
  for (const auto & item : items) {
    std::string out = "{";
    out += "\"track_id\":" + json_string(item.track_id);
    out += ",\"kind\":" + std::to_string(static_cast<int>(item.kind));
    out += ",\"team_color\":" + std::to_string(static_cast<int>(item.team_color));
    out += ",\"pose\":{\"x\":" + json_number(item.pose.x) + ",\"y\":" + json_number(item.pose.y) +
           ",\"z\":" + json_number(item.pose.z) + ",\"roll\":" + json_number(item.pose.roll) +
           ",\"pitch\":" + json_number(item.pose.pitch) + ",\"yaw\":" +
           json_number(item.pose.yaw) + "}";
    out += ",\"dimensions\":{\"x\":" + json_number(item.dimensions.x) +
           ",\"y\":" + json_number(item.dimensions.y) +
           ",\"z\":" + json_number(item.dimensions.z) + "}";
    out += ",\"pose_covariance\":[" + json_number(item.pose_covariance[0]) + "," +
           json_number(item.pose_covariance[1]) + "," + json_number(item.pose_covariance[2]) +
           "," + json_number(item.pose_covariance[3]) + "," + json_number(item.pose_covariance[4]) +
           "," + json_number(item.pose_covariance[5]) + "]";
    out += ",\"visible_edge_count\":" + std::to_string(item.visible_edge_count);
    out += ",\"visible_faces\":[";
    for (std::size_t index = 0; index < item.visible_faces.size(); ++index) {
      if (index != 0U) {
        out += ",";
      }
      out += json_string(item.visible_faces[index]);
    }
    out += "]";
    out += ",\"measured_edge_long_m\":" + json_number(item.measured_edge_long_m);
    out += ",\"measured_edge_short_m\":" + json_number(item.measured_edge_short_m);
    out += ",\"top_visible_ratio\":" + json_number(item.top_visible_ratio);
    out += ",\"center_constraints\":" + std::to_string(item.center_constraints);
    out += ",\"edges_3d\":[";
    for (std::size_t index = 0; index < item.edges_3d.size(); ++index) {
      if (index != 0U) {
        out += ",";
      }
      const CuboidEdgeFacts & edge = item.edges_3d[index];
      out += "{\"edge_index\":" + std::to_string(edge.edge_index);
      out += ",\"cuboid_id\":" + json_string(edge.cuboid_id);
      out += ",\"start\":[" + json_number(edge.start[0]) + "," + json_number(edge.start[1]) +
             "," + json_number(edge.start[2]) + "]";
      out += ",\"end\":[" + json_number(edge.end[0]) + "," + json_number(edge.end[1]) + "," +
             json_number(edge.end[2]) + "]";
      out += ",\"length_m\":" + json_number(edge.length_m);
      out += ",\"observable\":";
      out += edge.observable ? "true" : "false";
      out += ",\"confidence\":" + json_number(edge.confidence);
      out += ",\"direction_axis\":" + std::to_string(edge.direction_axis);
      out += ",\"side_sign\":" + std::to_string(edge.side_sign);
      out += ",\"obb_residual_m\":" + json_number(edge.obb_residual_m);
      out += ",\"reason\":" + json_string(edge.reason);
      out += "}";
    }
    out += "]";
    out += ",\"confidence\":" + json_number(item.confidence);
    out += ",\"valid\":";
    out += item.valid ? "true" : "false";
    out += ",\"reason\":" + json_string(item.reason);
    out += ",\"stamp_s\":" + json_number(item.stamp_s);
    out += "}";
    parts.push_back(out);
  }
  return "{\"stamp_s\":" + json_number(stamp_s) + ",\"items\":" + join_facts(parts) + "}";
}

LayerAlignmentFacts layer_alignment_facts(const common::LayerAlignment & item)
{
  LayerAlignmentFacts facts;
  facts.tower_slot = item.tower_slot;
  facts.lower_id = item.lower_id;
  facts.upper_id = item.upper_id;
  facts.dx_m = item.dx_m;
  facts.dy_m = item.dy_m;
  facts.delta_yaw_rad = item.delta_yaw_rad;
  facts.tilt_deg = item.tilt_deg;
  facts.support_overlap_ratio = item.support_overlap_ratio;
  facts.max_extent_m = item.max_extent_m;
  facts.valid = item.valid;
  facts.confidence = item.confidence;
  facts.reason = item.reason;
  facts.stamp_s = item.stamp_s;
  facts.edge_match_count = item.edge_match_count;
  facts.edge_max_error_m = item.edge_max_error_m;
  facts.edge_angle_error_deg = item.edge_angle_error_deg;
  facts.edge_alignment_valid = item.edge_alignment_valid;
  facts.edge_evidence_conflict = item.edge_evidence_conflict;
  facts.correction_x_m = item.correction_x_m;
  facts.correction_y_m = item.correction_y_m;
  facts.center_uncertainty_m = item.center_uncertainty_m;
  facts.edge_pairs.reserve(item.edge_pairs.size());
  for (const common::EdgePairError & pair : item.edge_pairs) {
    EdgePairFacts pair_facts;
    pair_facts.lower_edge_index = pair.lower_edge_index;
    pair_facts.upper_edge_index = pair.upper_edge_index;
    pair_facts.direction_axis = pair.direction_axis;
    pair_facts.distance_m = pair.distance_m;
    pair_facts.angle_deg = pair.angle_deg;
    pair_facts.offset_x_m = pair.offset_x_m;
    pair_facts.offset_y_m = pair.offset_y_m;
    pair_facts.endpoint_gap_m = pair.endpoint_gap_m;
    pair_facts.observable = pair.observable;
    facts.edge_pairs.push_back(pair_facts);
  }
  return facts;
}

std::string layer_alignments_json(double stamp_s, const std::vector<LayerAlignmentFacts> & items)
{
  std::vector<std::string> parts;
  parts.reserve(items.size());
  for (const auto & item : items) {
    std::string out = "{";
    out += "\"tower_slot\":" + json_string(item.tower_slot);
    out += ",\"lower_id\":" + json_string(item.lower_id);
    out += ",\"upper_id\":" + json_string(item.upper_id);
    out += ",\"dx_m\":" + json_number(item.dx_m);
    out += ",\"dy_m\":" + json_number(item.dy_m);
    out += ",\"delta_yaw_rad\":" + json_number(item.delta_yaw_rad);
    out += ",\"tilt_deg\":" + json_number(item.tilt_deg);
    out += ",\"support_overlap_ratio\":" + json_number(item.support_overlap_ratio);
    out += ",\"max_extent_m\":" + json_number(item.max_extent_m);
    out += ",\"valid\":";
    out += item.valid ? "true" : "false";
    out += ",\"confidence\":" + json_number(item.confidence);
    out += ",\"reason\":" + json_string(item.reason);
    out += ",\"stamp_s\":" + json_number(item.stamp_s);
    out += ",\"edge_match_count\":" + std::to_string(item.edge_match_count);
    out += ",\"edge_max_error_m\":" + json_number(item.edge_max_error_m);
    out += ",\"edge_angle_error_deg\":" + json_number(item.edge_angle_error_deg);
    out += ",\"edge_alignment_valid\":";
    out += item.edge_alignment_valid ? "true" : "false";
    out += ",\"edge_evidence_conflict\":";
    out += item.edge_evidence_conflict ? "true" : "false";
    out += ",\"correction_x_m\":" + json_number(item.correction_x_m);
    out += ",\"correction_y_m\":" + json_number(item.correction_y_m);
    out += ",\"center_uncertainty_m\":" + json_number(item.center_uncertainty_m);
    out += ",\"edge_pairs\":[";
    for (std::size_t index = 0; index < item.edge_pairs.size(); ++index) {
      if (index != 0U) {
        out += ",";
      }
      const EdgePairFacts & pair = item.edge_pairs[index];
      out += "{\"lower_edge_index\":" + std::to_string(pair.lower_edge_index);
      out += ",\"upper_edge_index\":" + std::to_string(pair.upper_edge_index);
      out += ",\"direction_axis\":" + std::to_string(pair.direction_axis);
      out += ",\"distance_m\":" + json_number(pair.distance_m);
      out += ",\"angle_deg\":" + json_number(pair.angle_deg);
      out += ",\"offset_x_m\":" + json_number(pair.offset_x_m);
      out += ",\"offset_y_m\":" + json_number(pair.offset_y_m);
      out += ",\"endpoint_gap_m\":" + json_number(pair.endpoint_gap_m);
      out += ",\"observable\":";
      out += pair.observable ? "true" : "false";
      out += "}";
    }
    out += "]";
    out += "}";
    parts.push_back(out);
  }
  return "{\"stamp_s\":" + json_number(stamp_s) + ",\"items\":" + join_facts(parts) + "}";
}

TopOrientationFacts top_orientation_facts(const common::TopOrientation & item)
{
  TopOrientationFacts facts;
  facts.slot_id = item.slot_id;
  facts.up_face = up_face_code(item.up_face);
  facts.red_direction = {{
    item.mixed_face_red_direction_3d.x, item.mixed_face_red_direction_3d.y,
    item.mixed_face_red_direction_3d.z}};
  facts.red_normal = {{item.red_pure_normal.x, item.red_pure_normal.y, item.red_pure_normal.z}};
  facts.blue_normal = {{item.blue_pure_normal.x, item.blue_pure_normal.y, item.blue_pure_normal.z}};
  facts.orientation_valid = item.orientation_valid;
  facts.flip_plan_valid = item.flip_plan_valid;
  facts.flip_axis = {{item.flip_axis.x, item.flip_axis.y, item.flip_axis.z}};
  facts.flip_angle_deg = item.flip_angle_deg;
  facts.confidence = item.confidence;
  facts.reason = item.reason;
  facts.stamp_s = item.stamp_s;
  return facts;
}

std::string top_orientations_json(double stamp_s, const std::vector<TopOrientationFacts> & items)
{
  std::vector<std::string> parts;
  parts.reserve(items.size());
  for (const auto & item : items) {
    std::string out = "{";
    out += "\"slot_id\":" + json_string(item.slot_id);
    out += ",\"up_face\":" + std::to_string(static_cast<int>(item.up_face));
    out += ",\"mixed_face_red_direction_3d\":[" + json_number(item.red_direction[0]) + "," +
           json_number(item.red_direction[1]) + "," + json_number(item.red_direction[2]) + "]";
    out += ",\"red_pure_normal\":[" + json_number(item.red_normal[0]) + "," +
           json_number(item.red_normal[1]) + "," + json_number(item.red_normal[2]) + "]";
    out += ",\"blue_pure_normal\":[" + json_number(item.blue_normal[0]) + "," +
           json_number(item.blue_normal[1]) + "," + json_number(item.blue_normal[2]) + "]";
    out += ",\"orientation_valid\":";
    out += item.orientation_valid ? "true" : "false";
    out += ",\"flip_plan_valid\":";
    out += item.flip_plan_valid ? "true" : "false";
    out += ",\"flip_axis\":[" + json_number(item.flip_axis[0]) + "," +
           json_number(item.flip_axis[1]) + "," + json_number(item.flip_axis[2]) + "]";
    out += ",\"flip_angle_deg\":" + json_number(item.flip_angle_deg);
    out += ",\"confidence\":" + json_number(item.confidence);
    out += ",\"reason\":" + json_string(item.reason);
    out += ",\"stamp_s\":" + json_number(item.stamp_s);
    out += "}";
    parts.push_back(out);
  }
  return "{\"stamp_s\":" + json_number(stamp_s) + ",\"items\":" + join_facts(parts) + "}";
}

TowerAffiliationFacts tower_affiliation_facts(const common::TowerAffiliation & item)
{
  TowerAffiliationFacts facts;
  facts.slot_id = item.slot_id;
  facts.foundation_team = team_code(item.foundation_team);
  facts.middle_team = team_code(item.middle_team);
  facts.top_face_team = team_code(item.top_face_team);
  facts.scoring_team = team_code(item.scoring_team);
  facts.is_opponent_base = item.is_opponent_base;
  facts.is_opponent_scoring = item.is_opponent_scoring;
  facts.valid = item.valid;
  facts.confidence = item.confidence;
  facts.reason = item.reason;
  facts.stamp_s = item.stamp_s;
  return facts;
}

std::string tower_affiliations_json(double stamp_s, const std::vector<TowerAffiliationFacts> & items)
{
  std::vector<std::string> parts;
  parts.reserve(items.size());
  for (const auto & item : items) {
    std::string out = "{";
    out += "\"slot_id\":" + json_string(item.slot_id);
    out += ",\"foundation_team\":" + std::to_string(static_cast<int>(item.foundation_team));
    out += ",\"middle_team\":" + std::to_string(static_cast<int>(item.middle_team));
    out += ",\"top_face_team\":" + std::to_string(static_cast<int>(item.top_face_team));
    out += ",\"scoring_team\":" + std::to_string(static_cast<int>(item.scoring_team));
    out += ",\"is_opponent_base\":";
    out += item.is_opponent_base ? "true" : "false";
    out += ",\"is_opponent_scoring\":";
    out += item.is_opponent_scoring ? "true" : "false";
    out += ",\"valid\":";
    out += item.valid ? "true" : "false";
    out += ",\"confidence\":" + json_number(item.confidence);
    out += ",\"reason\":" + json_string(item.reason);
    out += ",\"stamp_s\":" + json_number(item.stamp_s);
    out += "}";
    parts.push_back(out);
  }
  return "{\"stamp_s\":" + json_number(stamp_s) + ",\"items\":" + join_facts(parts) + "}";
}
}  // namespace nvwa::detector
