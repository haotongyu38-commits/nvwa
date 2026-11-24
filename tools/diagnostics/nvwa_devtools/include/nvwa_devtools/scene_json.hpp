// 把合成场景导出成**消费者视角的 JSON**（不需要 ROS、不需要相机）。
//
// 给谁用
// ------
// 行为树/上位机的同学要先把消费端写出来：字段名、枚举取值、事件何时出现。
// 这个工具把"感知节点会发出什么"固化成可 diff 的 JSON 样本，联调时对着它写解析即可。
//
// 与 nvwa_br_detector 的关系（为什么本文件自己实现映射）
// ---------------------------------------------------------
// 字段映射的唯一定义处是 `nvwa_br_detector/convert.py` 的 `*_to_dict`。本包原本
// 直接 import 它，刻意"不重写映射"。移植到 C++ 之后这条依赖**不能保留**：
//   * `nvwa_br_detector` 目前仍是 ament_python 包（它自己的 C++ 移植尚未落地），
//     CMake 侧 `find_package` 找不到任何导入目标；
//   * 反向依赖（detector 依赖 devtools）会形成环，而本包的四个可执行文件在 detector
//     移植完成前也必须能构建。
// 因此这里按 `nvwa_interfaces/msg/*.msg` 的注释逐条实现纯映射，并把**编码值写在
// switch 里而不是 static_cast**：TowerState 的 C++ 声明顺序（LEANING 在
// OCCUPIED_OR_INVALID 之前）与消息编码（6=OCCUPIED_OR_INVALID、7=LEANING）**不同**，
// 用 static_cast 会把这两个状态在消费者侧互换 —— 那是"歪塔被当成占位失效"的静默错误。
// 单测逐条断言这些编码，防止两份实现漂移。
//
// 输出结构
// --------
// 单帧（默认）::
//
//   {"stamp_s": 0.6, "blocks": [...], "towers": [...],
//    "world_state": [...], "events": [...], "diagnostics": [...]}
//
// 多帧（--frames N）::
//
//   {"frames": [<上面那个结构>, ...]}
//
// 多帧才看得见**边沿触发**：同一状态只在第一帧报一次事件，之后安静。
//
// 跑法::
//
//   ros2 run nvwa_devtools meic_vision_scene_json
//   ros2 run nvwa_devtools meic_vision_scene_json --frames 3 --compact
#pragma once

#include <cstddef>
#include <string>
#include <utility>
#include <vector>

#include "nvwa_facts/config.hpp"
#include "nvwa_facts/types.hpp"

namespace nvwa::devtools
{
namespace common = nvwa::facts;

inline constexpr double FIRST_STAMP_S = 0.60;
inline constexpr double FRAME_STEP_S = 0.05;

// ---------------------------------------------------------------------------
// 极简 JSON 值（键**保持插入顺序**）
// ---------------------------------------------------------------------------
class JsonValue
{
public:
  enum class Type { Null, Bool, Int, Real, String, Array, Object };

  JsonValue();

  static JsonValue null();
  static JsonValue boolean(bool value);
  static JsonValue integer(long long value);
  static JsonValue real(double value);
  static JsonValue string(const std::string & value);
  static JsonValue array();
  static JsonValue object();

  Type type() const;
  bool is_null() const;
  bool is_bool() const;
  bool is_number() const;
  bool is_string() const;
  bool is_array() const;
  bool is_object() const;
  std::size_t size() const;

  // --- 对象 ---
  JsonValue & set(const std::string & key, JsonValue value);
  const JsonValue * find(const std::string & key) const;
  bool has(const std::string & key) const;
  const JsonValue & at(const std::string & key) const;
  const std::vector<std::pair<std::string, JsonValue>> & members() const;
  std::vector<std::string> keys() const;

  // --- 数组 ---
  JsonValue & push(JsonValue value);
  const std::vector<JsonValue> & elements() const;

  // --- 标量 ---
  bool as_bool(bool fallback = false) const;
  long long as_int(long long fallback = 0) const;
  double as_double(double fallback = 0.0) const;
  const std::string & as_string() const;

private:
  Type type_ = Type::Null;
  bool bool_value_ = false;
  long long int_value_ = 0;
  double real_value_ = 0.0;
  std::string text_;
  std::vector<JsonValue> items_;
  std::vector<std::pair<std::string, JsonValue>> members_;
};

std::string dump_json(const JsonValue & value, int indent = 2);

// ---------------------------------------------------------------------------
// 枚举 -> 整数编码（对外协议，改动等于破坏兼容）
// ---------------------------------------------------------------------------
int kind_code(common::PieceKind kind);
int team_code(common::TeamColor color);
int up_face_code(common::UpFace face);
int tower_state_code(common::TowerState state);
int source_level_code(common::SourceLevel level);
int event_code(common::EventCode code);

// ---------------------------------------------------------------------------
// 事实 -> JSON（字段与 nvwa_interfaces 一一对应）
// ---------------------------------------------------------------------------
JsonValue piece_to_json(const common::PieceObservation & item);
JsonValue tower_to_json(const common::TowerObservation & item);
JsonValue slot_to_json(const common::SlotRecord & record);
JsonValue event_to_json(const common::VisionEvent & event);

// ---------------------------------------------------------------------------
// 场景
// ---------------------------------------------------------------------------
common::config::VisionConfig scene_config(
  const std::optional<std::string> & config_path = std::nullopt);

JsonValue build_scene(const common::config::VisionConfig & config, int frames = 1);

int scene_json_main(int argc, char ** argv);
}  // namespace nvwa::devtools
