// 消费者视角 JSON 的实现：场景构造（多帧循环）+ 事实 -> JSON 的纯映射。
//
// 本文件的映射是 `nvwa_interfaces/msg/*.msg` 注释的直接落地。**不要**把编码改成
// static_cast：TowerState 的声明顺序与消息编码故意不同（见 scene_json.hpp 的说明）。
#include "nvwa_devtools/scene_json.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "nvwa_facts/rules.hpp"
#include "nvwa_br_perception_core/pipeline.hpp"
#include "nvwa_br_perception_core/transfer.hpp"
#include "nvwa_devtools/demo.hpp"

namespace nvwa::devtools
{
namespace
{
const JsonValue & null_value()
{
  static const JsonValue kNull;
  return kNull;
}

std::string format_real(double value)
{
  if (!std::isfinite(value)) {
    return "0.0";
  }
  char buffer[64];
  const auto result = std::to_chars(buffer, buffer + sizeof(buffer), value);
  std::string text(buffer, result.ptr);
  if (text.find('.') == std::string::npos && text.find('e') == std::string::npos &&
    text.find('E') == std::string::npos)
  {
    text += ".0";
  }
  return text;
}

std::string escape_string(const std::string & text)
{
  std::string out;
  out.reserve(text.size() + 2U);
  out.push_back('"');
  for (unsigned char byte : text) {
    switch (byte) {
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
      default:
        if (byte < 0x20U) {
          char buffer[8];
          std::snprintf(buffer, sizeof(buffer), "\\u%04x", byte);
          out += buffer;
        } else {
          // >= 0x20 的字节原样输出（含多字节 UTF-8：ensure_ascii=False 的等价行为）。
          out.push_back(static_cast<char>(byte));
        }
        break;
    }
  }
  out.push_back('"');
  return out;
}

void dump_into(const JsonValue & value, int indent, int depth, bool pretty, std::string * out)
{
  const std::string pad = pretty ? std::string(static_cast<std::size_t>(indent * (depth + 1)), ' ') : "";
  const std::string pad_close =
    pretty ? std::string(static_cast<std::size_t>(indent * depth), ' ') : "";
  switch (value.type()) {
    case JsonValue::Type::Null:
      *out += "null";
      return;
    case JsonValue::Type::Bool:
      *out += value.as_bool() ? "true" : "false";
      return;
    case JsonValue::Type::Int:
      *out += std::to_string(value.as_int());
      return;
    case JsonValue::Type::Real:
      *out += format_real(value.as_double());
      return;
    case JsonValue::Type::String:
      *out += escape_string(value.as_string());
      return;
    case JsonValue::Type::Array: {
      const auto & items = value.elements();
      if (items.empty()) {
        *out += "[]";
        return;
      }
      *out += "[";
      for (std::size_t index = 0; index < items.size(); ++index) {
        if (index != 0U) {
          *out += ',';
        }
        if (pretty) {
          *out += "\n";
          *out += pad;
        }
        dump_into(items[index], indent, depth + 1, pretty, out);
      }
      if (pretty) {
        *out += "\n";
        *out += pad_close;
      }
      *out += "]";
      return;
    }
    case JsonValue::Type::Object: {
      const auto & members = value.members();
      if (members.empty()) {
        *out += "{}";
        return;
      }
      *out += "{";
      for (std::size_t index = 0; index < members.size(); ++index) {
        if (index != 0U) {
          *out += ',';
        }
        if (pretty) {
          *out += "\n";
          *out += pad;
        }
        *out += escape_string(members[index].first);
        *out += pretty ? ": " : ":";
        dump_into(members[index].second, indent, depth + 1, pretty, out);
      }
      if (pretty) {
        *out += "\n";
        *out += pad_close;
      }
      *out += "}";
      return;
    }
  }
}

JsonValue pose_to_json(const common::Pose3 & pose, bool with_roll_pitch)
{
  JsonValue out = JsonValue::object();
  out.set("x", JsonValue::real(pose.position.x));
  out.set("y", JsonValue::real(pose.position.y));
  out.set("z", JsonValue::real(pose.position.z));
  if (with_roll_pitch) {
    out.set("roll", JsonValue::real(pose.roll));
    out.set("pitch", JsonValue::real(pose.pitch));
  }
  out.set("yaw", JsonValue::real(pose.yaw));
  return out;
}

std::vector<core::PieceCandidate> scene_candidates(double stamp_s)
{
  namespace rules = common::rules;
  const common::Vec3 heavy_center(0.90, -0.26, rules::FOUNDATION.max_edge_m() / 2.0);
  const common::Vec3 top_center(0.90, 0.28, rules::TOP.max_edge_m() / 2.0);

  std::vector<core::PieceCandidate> candidates;
  {
    core::PieceCandidate candidate;
    candidate.slot_id = "transfer_01";
    candidate.points = cube_surface(heavy_center, rules::FOUNDATION.max_edge_m());
    candidate.color = common::TeamColor::RED;
    candidate.view_angle_deg = 38.0;
    candidate.top_pixels = 4200;
    candidate.stamp_s = stamp_s;
    candidate.image_bbox = std::array<int, 4>{{240, 300, 400, 460}};
    candidates.push_back(std::move(candidate));
  }
  {
    core::PieceCandidate candidate;
    candidate.slot_id = "transfer_02";
    // 真实单视角点云只有朝上的面 + 相邻侧面；喂整块立方体会让 O_top 分不到纯色侧面。
    candidate.points = visible_surfaces(top_center, rules::TOP.max_edge_m());
    candidate.color = common::TeamColor::RED;
    candidate.view_angle_deg = 35.0;
    candidate.top_pixels = 1500;
    candidate.stamp_s = stamp_s;
    candidate.image_bbox = std::array<int, 4>{{430, 300, 520, 390}};
    candidate.color_probe = mixed_top_color_probe();
    candidates.push_back(std::move(candidate));
  }
  return candidates;
}
}  // namespace

// ---------------------------------------------------------------------------
// JsonValue
// ---------------------------------------------------------------------------
JsonValue::JsonValue() = default;

JsonValue JsonValue::null()
{
  return JsonValue();
}

JsonValue JsonValue::boolean(bool value)
{
  JsonValue out;
  out.type_ = Type::Bool;
  out.bool_value_ = value;
  return out;
}

JsonValue JsonValue::integer(long long value)
{
  JsonValue out;
  out.type_ = Type::Int;
  out.int_value_ = value;
  return out;
}

JsonValue JsonValue::real(double value)
{
  JsonValue out;
  out.type_ = Type::Real;
  out.real_value_ = value;
  return out;
}

JsonValue JsonValue::string(const std::string & value)
{
  JsonValue out;
  out.type_ = Type::String;
  out.text_ = value;
  return out;
}

JsonValue JsonValue::array()
{
  JsonValue out;
  out.type_ = Type::Array;
  return out;
}

JsonValue JsonValue::object()
{
  JsonValue out;
  out.type_ = Type::Object;
  return out;
}

JsonValue::Type JsonValue::type() const {return type_;}
bool JsonValue::is_null() const {return type_ == Type::Null;}
bool JsonValue::is_bool() const {return type_ == Type::Bool;}
bool JsonValue::is_number() const {return type_ == Type::Int || type_ == Type::Real;}
bool JsonValue::is_string() const {return type_ == Type::String;}
bool JsonValue::is_array() const {return type_ == Type::Array;}
bool JsonValue::is_object() const {return type_ == Type::Object;}

std::size_t JsonValue::size() const
{
  switch (type_) {
    case Type::Array:
      return items_.size();
    case Type::Object:
      return members_.size();
    case Type::String:
      return text_.size();
    default:
      return 0;
  }
}

JsonValue & JsonValue::set(const std::string & key, JsonValue value)
{
  for (auto & member : members_) {
    if (member.first == key) {
      member.second = std::move(value);
      return *this;
    }
  }
  members_.emplace_back(key, std::move(value));
  return *this;
}

const JsonValue * JsonValue::find(const std::string & key) const
{
  for (const auto & member : members_) {
    if (member.first == key) {
      return &member.second;
    }
  }
  return nullptr;
}

bool JsonValue::has(const std::string & key) const
{
  return find(key) != nullptr;
}

const JsonValue & JsonValue::at(const std::string & key) const
{
  const JsonValue * found = find(key);
  return found == nullptr ? null_value() : *found;
}

const std::vector<std::pair<std::string, JsonValue>> & JsonValue::members() const
{
  return members_;
}

std::vector<std::string> JsonValue::keys() const
{
  std::vector<std::string> out;
  out.reserve(members_.size());
  for (const auto & member : members_) {
    out.push_back(member.first);
  }
  return out;
}

JsonValue & JsonValue::push(JsonValue value)
{
  items_.push_back(std::move(value));
  return *this;
}

const std::vector<JsonValue> & JsonValue::elements() const
{
  return items_;
}

bool JsonValue::as_bool(bool fallback) const
{
  return type_ == Type::Bool ? bool_value_ : fallback;
}

long long JsonValue::as_int(long long fallback) const
{
  if (type_ == Type::Int) {
    return int_value_;
  }
  if (type_ == Type::Real) {
    return static_cast<long long>(std::llround(real_value_));
  }
  if (type_ == Type::Bool) {
    return bool_value_ ? 1 : 0;
  }
  return fallback;
}

double JsonValue::as_double(double fallback) const
{
  if (type_ == Type::Real) {
    return real_value_;
  }
  if (type_ == Type::Int) {
    return static_cast<double>(int_value_);
  }
  return fallback;
}

const std::string & JsonValue::as_string() const
{
  static const std::string kEmpty;
  return type_ == Type::String ? text_ : kEmpty;
}

std::string dump_json(const JsonValue & value, int indent)
{
  const bool pretty = indent >= 0;
  std::string out;
  dump_into(value, pretty ? indent : 0, 0, pretty, &out);
  return out;
}

// ---------------------------------------------------------------------------
// 枚举 -> 整数编码
// ---------------------------------------------------------------------------
int kind_code(common::PieceKind kind)
{
  switch (kind) {
    case common::PieceKind::UNKNOWN:
      return 0;
    case common::PieceKind::HEAVY_350:
      return 1;
    case common::PieceKind::TOP_200:
      return 2;
  }
  return 0;
}

int team_code(common::TeamColor color)
{
  switch (color) {
    case common::TeamColor::UNKNOWN:
      return 0;
    case common::TeamColor::RED:
      return 1;
    case common::TeamColor::BLUE:
      return 2;
  }
  return 0;
}

int up_face_code(common::UpFace face)
{
  switch (face) {
    case common::UpFace::UNKNOWN:
      return 0;
    case common::UpFace::PURE_RED:
      return 1;
    case common::UpFace::PURE_BLUE:
      return 2;
    case common::UpFace::MIXED:
      return 3;
  }
  return 0;
}

int tower_state_code(common::TowerState state)
{
  // 见头文件说明：这里的 6/7 与声明顺序**相反**，必须逐条写。
  switch (state) {
    case common::TowerState::UNKNOWN:
      return 0;
    case common::TowerState::EMPTY:
      return 1;
    case common::TowerState::FOUNDATION_PLACED:
      return 2;
    case common::TowerState::STACK_READY:
      return 3;
    case common::TowerState::COMPLETE:
      return 4;
    case common::TowerState::WRONG_ORDER:
      return 5;
    case common::TowerState::OCCUPIED_OR_INVALID:
      return 6;
    case common::TowerState::LEANING:
      return 7;
  }
  return 0;
}

int source_level_code(common::SourceLevel level)
{
  switch (level) {
    case common::SourceLevel::L0_ROI_3D:
      return 0;
    case common::SourceLevel::L1_2D_DEPTH:
      return 1;
    case common::SourceLevel::L2_SINGLE_3D:
      return 2;
    case common::SourceLevel::L3_PRIOR:
      return 3;
  }
  // 兜底取最保守的 L3_PRIOR：宁可只用于"走近看看"。
  return 3;
}

int event_code(common::EventCode code)
{
  // 事件码在消息里是字符串，这里是**整数码**（与 Python 版 convert.py 的 .value 对齐，
  // 即枚举声明顺序）。消费者按字符串读消息，只有本样本用整数。
  switch (code) {
    case common::EventCode::LAYER_OK:
      return 0;
    case common::EventCode::TOWER_OK:
      return 1;
    case common::EventCode::TOWER_WRONG_ORDER:
      return 2;
    case common::EventCode::TOWER_LEANING:
      return 3;
    case common::EventCode::SLOT_OCCUPIED:
      return 4;
    case common::EventCode::TOP_NEEDS_FLIP:
      return 5;
    case common::EventCode::TOP_FACE_MISMATCH:
      return 6;
    case common::EventCode::NO_TOP_AVAILABLE:
      return 7;
    case common::EventCode::NO_PIECE_IN_TRANSFER:
      return 8;
    case common::EventCode::LOW_CONFIDENCE:
      return 9;
    case common::EventCode::PREDICTION_MISMATCH:
      return 10;
    case common::EventCode::STONE_SEATED:
      return 11;
  }
  return 0;
}

// ---------------------------------------------------------------------------
// 事实 -> JSON
// ---------------------------------------------------------------------------
JsonValue piece_to_json(const common::PieceObservation & item)
{
  JsonValue out = JsonValue::object();
  out.set("slot_id", JsonValue::string(item.id));
  out.set("track_id", JsonValue::string(item.track_id));
  out.set("kind", JsonValue::integer(kind_code(item.kind)));
  out.set("color", JsonValue::integer(team_code(item.color)));
  out.set("up_face", JsonValue::integer(up_face_code(item.up_face)));
  out.set("source_level", JsonValue::integer(source_level_code(item.source_level)));
  out.set("confidence", JsonValue::real(item.confidence));
  out.set("graspable", JsonValue::boolean(item.graspable()));
  out.set("stack_index", JsonValue::integer(item.stack_index));
  out.set("pose", pose_to_json(item.pose, true));
  out.set("top_pose", pose_to_json(item.top_pose, false));
  {
    JsonValue dimensions = JsonValue::object();
    dimensions.set("x", JsonValue::real(item.dimensions.length));
    dimensions.set("y", JsonValue::real(item.dimensions.width));
    dimensions.set("z", JsonValue::real(item.dimensions.height));
    out.set("dimensions", std::move(dimensions));
  }
  {
    JsonValue flip = JsonValue::object();
    const bool needed = item.flip.has_value() && item.flip->needed;
    flip.set("needed", JsonValue::boolean(needed));
    flip.set(
      "target_color",
      JsonValue::integer(team_code(item.flip.has_value() ? item.flip->target_color : common::TeamColor::UNKNOWN)));
    {
      JsonValue axis = JsonValue::array();
      axis.push(JsonValue::real(item.flip.has_value() ? item.flip->axis.x : 0.0));
      axis.push(JsonValue::real(item.flip.has_value() ? item.flip->axis.y : 0.0));
      axis.push(JsonValue::real(item.flip.has_value() ? item.flip->axis.z : 0.0));
      flip.set("axis", std::move(axis));
    }
    flip.set("angle_deg", JsonValue::real(item.flip.has_value() ? item.flip->angle_deg : 0.0));
    out.set("flip", std::move(flip));
  }
  out.set("stamp_s", JsonValue::real(item.stamp_s));
  out.set("frame_id", JsonValue::string(item.pose.frame_id));
  return out;
}

JsonValue tower_to_json(const common::TowerObservation & item)
{
  JsonValue out = JsonValue::object();
  out.set("slot_id", JsonValue::string(item.slot.id));
  out.set("level", JsonValue::string(item.slot.level));
  out.set("is_public_build_zone", JsonValue::boolean(item.slot.is_public_build_zone()));
  out.set("state", JsonValue::integer(tower_state_code(item.state)));
  out.set("height_m", JsonValue::real(item.height_m));
  out.set("top_edge_m", JsonValue::real(item.top_edge_m));
  out.set("footprint_m", JsonValue::real(item.footprint_m));
  out.set("verticality_deg", JsonValue::real(item.verticality_deg));
  out.set("verticality_valid", JsonValue::boolean(item.verticality_valid));
  out.set("top_face", JsonValue::integer(up_face_code(item.top_face)));
  out.set("scoring_team", JsonValue::integer(team_code(item.is_whole_tower_of())));
  {
    JsonValue layers = JsonValue::array();
    for (const auto & layer : item.layers) {
      layers.push(JsonValue::string(layer));
    }
    out.set("layers", std::move(layers));
  }
  out.set("confidence", JsonValue::real(item.confidence));
  out.set("source_level", JsonValue::integer(source_level_code(item.source_level)));
  out.set("stamp_s", JsonValue::real(item.stamp_s));
  return out;
}

JsonValue slot_to_json(const common::SlotRecord & record)
{
  JsonValue out = JsonValue::object();
  out.set("group", JsonValue::string(record.group));
  out.set("slot_id", JsonValue::string(record.slot_id));
  out.set("state", JsonValue::string(record.state));
  out.set("confidence", JsonValue::real(record.confidence));
  // 字段名是 observed_at_s（不是 stamp_s）：消息里它叫 observed_at_s，且语义是
  // **观测时刻**而不是写入时刻 —— 两者混用会让 TTL 计算整体偏移。
  out.set("observed_at_s", JsonValue::real(record.stamp_s));
  out.set("source_level", JsonValue::integer(source_level_code(record.source_level)));
  out.set("ttl_s", JsonValue::real(record.ttl_s));
  out.set("detail", JsonValue::string(record.detail));
  return out;
}

JsonValue event_to_json(const common::VisionEvent & event)
{
  JsonValue out = JsonValue::object();
  out.set("code", JsonValue::integer(event_code(event.code)));
  out.set("source_id", JsonValue::string(event.source_id));
  out.set("confidence", JsonValue::real(event.confidence));
  out.set("detail", JsonValue::string(event.detail));
  out.set("stamp_s", JsonValue::real(event.stamp_s));
  return out;
}

// ---------------------------------------------------------------------------
// 场景
// ---------------------------------------------------------------------------
common::config::VisionConfig scene_config(const std::optional<std::string> & config_path)
{
  return common::config::VisionConfig::from_yaml(config_path, common::TeamColor::RED);
}

JsonValue build_scene(const common::config::VisionConfig & config, int frames)
{
  core::VisionPipeline pipeline(config, config.team);
  std::vector<JsonValue> pictures;
  const int frame_count = std::max(1, frames);
  pictures.reserve(static_cast<std::size_t>(frame_count));

  // 首帧之前先喂一次位姿（t=0）：静止时长从这里起算，否则首帧 stationary_for 为 0，
  // I1 不满足会让所有候选被正确地丢弃 —— 那是正确行为，但导出结果会是空的。
  pipeline.update_base_pose(pose_at(0.0, 0.0, 0.0), 0.0);

  for (int index = 0; index < frame_count; ++index) {
    const double now_s = FIRST_STAMP_S + static_cast<double>(index) * FRAME_STEP_S;
    // 每帧都喂同一位姿：静止时长是视觉自己"量"出来的，只喂一次会在下一帧过期。
    pipeline.update_base_pose(pose_at(0.0, 0.0, 0.0), now_s);
    pipeline.observe_transfer(scene_candidates(now_s), now_s);
    // 塔顶颜色本应由腕部 O_top 给出（头部相机 1.28 m 看不到 1.50 m 的塔顶），
    // 所以这里把 top_face 作为已知量传入，避免头部算子给出 UNKNOWN。
    pipeline.observe_tower(
      "l1_public_1",
      stacked_tower_points(common::Vec3(1.30, 0.35, 0.0), common::rules::FIELD.l1_build_floor_z_m()),
      std::optional<double>(30.0), now_s, common::UpFace::PURE_RED);

    const common::PerceptionSnapshot snapshot = pipeline.snapshot(now_s);
    JsonValue picture = JsonValue::object();
    picture.set("stamp_s", JsonValue::real(snapshot.stamp_s));
    {
      JsonValue blocks = JsonValue::array();
      for (const auto & item : snapshot.pieces) {
        blocks.push(piece_to_json(item));
      }
      picture.set("blocks", std::move(blocks));
    }
    {
      JsonValue towers = JsonValue::array();
      for (const auto & item : snapshot.towers) {
        towers.push(tower_to_json(item));
      }
      picture.set("towers", std::move(towers));
    }
    {
      JsonValue world = JsonValue::array();
      for (const auto & record : snapshot.world) {
        world.push(slot_to_json(record));
      }
      picture.set("world_state", std::move(world));
    }
    {
      JsonValue events = JsonValue::array();
      for (const auto & event : snapshot.events) {
        events.push(event_to_json(event));
      }
      picture.set("events", std::move(events));
    }
    {
      JsonValue diagnostics = JsonValue::array();
      for (const auto & item : snapshot.diagnostics) {
        diagnostics.push(JsonValue::string(item));
      }
      picture.set("diagnostics", std::move(diagnostics));
    }
    pictures.push_back(std::move(picture));
  }

  if (pictures.size() == 1U) {
    return pictures.front();
  }
  JsonValue out = JsonValue::object();
  JsonValue list = JsonValue::array();
  for (auto & picture : pictures) {
    list.push(std::move(picture));
  }
  out.set("frames", std::move(list));
  return out;
}

int scene_json_main(int argc, char ** argv)
{
  std::optional<std::string> config_path = std::nullopt;
  int frames = 1;
  bool compact = false;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index] == nullptr ? "" : argv[index];
    if (argument == "--help" || argument == "-h") {
      std::cout <<
        "usage: meic_vision_scene_json [-h] [--config CONFIG] [--frames FRAMES] [--compact]\n"
        "\n"
        "导出消费者视角的感知 JSON（blocks/towers/world_state/events）\n"
        "\n"
        "options:\n"
        "  -h, --help         show this help message and exit\n"
        "  --config CONFIG    配置文件路径；留空走四级回退\n"
        "  --frames FRAMES    帧数（>1 可看到事件边沿触发）\n"
        "  --compact          单行 JSON（便于 diff）\n";
      return 0;
    }
    if (argument == "--config") {
      if (index + 1 >= argc) {
        std::cerr << "--config 需要一个路径参数\n";
        return 2;
      }
      config_path = std::string(argv[++index]);
      continue;
    }
    if (argument == "--frames") {
      if (index + 1 >= argc) {
        std::cerr << "--frames 需要一个整数参数\n";
        return 2;
      }
      frames = std::atoi(argv[++index]);
      continue;
    }
    if (argument == "--compact") {
      compact = true;
      continue;
    }
    std::cerr << "未知参数: " << argument << "\n";
    return 2;
  }

  try {
    const common::config::VisionConfig config = scene_config(config_path);
    const JsonValue payload = build_scene(config, frames);
    std::cout << dump_json(payload, compact ? -1 : 2) << "\n";
    std::cout.flush();
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "导出失败: " << error.what() << "\n";
    return 1;
  }
}
}  // namespace nvwa::devtools

#if defined(MEIC_VISION_DEVTOOLS_WITH_MAIN_SCENE_JSON)
int main(int argc, char ** argv) { return nvwa::devtools::scene_json_main(argc, argv); }
#endif
