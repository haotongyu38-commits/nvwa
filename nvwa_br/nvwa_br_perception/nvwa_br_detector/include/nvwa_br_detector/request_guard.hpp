// 扫描请求的**准入校验**（纯函数，不含 ROS 类型）。
//
// 为什么需要独立一层
// ------------------
// /nuwa/vision/request 与 /nuwa/vision/request_scan 在同一 ROS 域内**任何进程都能发**。
// 只校验 kind 是字符串还不够，会带来三类事故：
//
// * 任意 zone 字符串都能往世界状态表里写一行 -> **状态表被无限扩张**（内存与语义双污染），
//   而且行为树会开始按"攻击者编的槽位名"派任务；
// * timeout_ms 传 NaN -> `NaN < x` 恒为 false，**绕过一切区间比较**，
//   于是"位姿龄期 <=100 ms"这类判据随机通过，看起来有检查其实没有；
// * timeout_ms 传数组/字符串 -> 转换抛异常，而回调里一次未捕获异常就等于
//   **感知永久停摆**（节点从此不再更新任何事实，且 topic 看起来还在）。
//
// 所以校验做成纯函数：两个入口共用同一套规则，且能在没有 ROS 的环境里单测。
// 原则：**宁可拒掉一个合法请求，也不要让非法请求进入状态机。**
//
// 与 Python 版的对应关系
// ----------------------
// Python 的 payload 是 `Mapping[str, Any]`，靠 isinstance 判类型。C++ 侧没有动态类型，
// 因此这里带一个**最小的 JSON 值类型**（JsonValue）：它只区分"对象 / 数组 / 字符串 /
// 数字 / 布尔 / null"，正好覆盖准入校验需要的全部判断。服务入口把类型化字段包成同一个
// JsonValue，从而保证"两个入口走同一套校验"这件事在类型上就无法绕过。
#pragma once

#include <cstddef>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "nvwa_facts/config.hpp"

namespace nvwa::detector
{
namespace common = nvwa::facts;

// ---------------------------------------------------------------------------
// 允许的请求种类
// ---------------------------------------------------------------------------
inline constexpr std::size_t ALLOWED_KIND_COUNT = 9;
inline constexpr const char * ALLOWED_KINDS[ALLOWED_KIND_COUNT] = {
  "STONE_TRANSFER", "TRANSFER", "BOX", "SLOT", "TOP", "HOLE", "BALL", "TAG", "TOWER_TOP"};

inline constexpr double DEFAULT_TIMEOUT_MS = 300.0;
inline constexpr double MIN_TIMEOUT_MS = 20.0;
inline constexpr double MAX_TIMEOUT_MS = 5000.0;
inline constexpr std::size_t MAX_ZONE_LEN = 64;
inline constexpr std::size_t MAX_KIND_LEN = 16;

enum class RequestKind {
  STONE_TRANSFER,
  TRANSFER,
  BOX,
  SLOT,
  TOP,
  HOLE,
  BALL,
  TAG,
  TOWER_TOP,
  UNKNOWN,
};

RequestKind request_kind(const std::string & kind);

std::string to_string(RequestKind kind);

// ---------------------------------------------------------------------------
// 最小 JSON 值
// ---------------------------------------------------------------------------
class JsonValue
{
public:
  enum class Kind {
    OBJECT,
    ARRAY,
    STRING,
    NUMBER,
    BOOLEAN,
    NULL_VALUE,
  };

  JsonValue() = default;

  static JsonValue object();
  static JsonValue array();
  static JsonValue string(std::string value);
  static JsonValue number(double value);
  static JsonValue boolean(bool value);
  static JsonValue null_value();

  Kind kind() const;
  std::string type_name() const;

  const std::string & as_string() const;
  double as_number() const;
  bool as_bool() const;

  void set(const std::string & key, JsonValue value);
  const JsonValue * find(const std::string & key) const;

  void push(JsonValue value);
  const std::vector<JsonValue> & items() const;

private:
  Kind kind_ = Kind::NULL_VALUE;
  std::string text_;
  double number_ = 0.0;
  bool boolean_ = false;
  std::vector<std::pair<std::string, JsonValue>> members_;
  std::vector<JsonValue> items_;
};

bool parse_json(const std::string & text, JsonValue & out, std::string & error);

// ---------------------------------------------------------------------------
// 校验结果
// ---------------------------------------------------------------------------
struct ScanRequest {
  std::string kind;
  std::string zone;
  double timeout_ms = DEFAULT_TIMEOUT_MS;

  double timeout_s() const { return timeout_ms / 1000.0; }
};

struct Rejection {
  std::string code;
  std::string detail;

  std::string to_string() const { return code + ": " + detail; }
};

struct Admission {
  std::optional<ScanRequest> request;
  std::optional<Rejection> rejection;

  bool accepted() const { return request.has_value(); }
};

struct AdmissionLimits {
  std::size_t max_zone_len = MAX_ZONE_LEN;
  double min_timeout_ms = MIN_TIMEOUT_MS;
  double max_timeout_ms = MAX_TIMEOUT_MS;
  double default_timeout_ms = DEFAULT_TIMEOUT_MS;
};

Admission parse_request(
  const JsonValue & payload, const std::set<std::string> & allowed_zones,
  const AdmissionLimits & limits = AdmissionLimits{});

JsonValue service_payload(const std::string & kind, const std::string & zone, double timeout_ms);

std::set<std::string> allowed_zones_from_config(const common::config::VisionConfig & config);

// ---------------------------------------------------------------------------
// 限流
// ---------------------------------------------------------------------------
class RateLimiter
{
public:
  explicit RateLimiter(std::size_t max_events = 5, double window_s = 1.0);

  bool allow(double now_s);

  std::size_t pending() const { return events_.size(); }
  std::size_t max_events() const { return max_events_; }
  double window_s() const { return window_s_; }

private:
  std::size_t max_events_;
  double window_s_;
  std::vector<double> events_;
};
}  // namespace nvwa::detector
