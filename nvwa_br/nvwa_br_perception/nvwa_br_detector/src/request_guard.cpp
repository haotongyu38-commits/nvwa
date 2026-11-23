#include "nvwa_br_detector/request_guard.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>

namespace nvwa::detector
{
namespace
{
constexpr int MAX_JSON_DEPTH = 32;

std::string trim(const std::string & value)
{
  const char * whitespace = " \t\n\r\f\v";
  const std::size_t begin = value.find_first_not_of(whitespace);
  if (begin == std::string::npos) {
    return std::string();
  }
  const std::size_t end = value.find_last_not_of(whitespace);
  return value.substr(begin, end - begin + 1);
}

std::string to_upper_ascii(const std::string & value)
{
  std::string out = value;
  for (char & character : out) {
    character = static_cast<char>(std::toupper(static_cast<unsigned char>(character)));
  }
  return out;
}

void append_utf8(std::string & out, std::uint32_t codepoint)
{
  if (codepoint <= 0x7FU) {
    out += static_cast<char>(codepoint);
  } else if (codepoint <= 0x7FFU) {
    out += static_cast<char>(0xC0U | (codepoint >> 6U));
    out += static_cast<char>(0x80U | (codepoint & 0x3FU));
  } else if (codepoint <= 0xFFFFU) {
    out += static_cast<char>(0xE0U | (codepoint >> 12U));
    out += static_cast<char>(0x80U | ((codepoint >> 6U) & 0x3FU));
    out += static_cast<char>(0x80U | (codepoint & 0x3FU));
  } else {
    out += static_cast<char>(0xF0U | (codepoint >> 18U));
    out += static_cast<char>(0x80U | ((codepoint >> 12U) & 0x3FU));
    out += static_cast<char>(0x80U | ((codepoint >> 6U) & 0x3FU));
    out += static_cast<char>(0x80U | (codepoint & 0x3FU));
  }
}

class JsonParser
{
public:
  JsonParser(const std::string & text, std::string & error) : text_(text), error_(error) {}

  bool parse(JsonValue & out)
  {
    skip_whitespace();
    if (!parse_value(out, 0)) {
      return false;
    }
    skip_whitespace();
    if (index_ != text_.size()) {
      return fail("尾随内容：一个请求只能是单个 JSON 值");
    }
    return true;
  }

private:
  bool fail(const std::string & message)
  {
    if (error_.empty()) {
      error_ = message + "（偏移 " + std::to_string(index_) + "）";
    }
    return false;
  }

  void skip_whitespace()
  {
    while (index_ < text_.size()) {
      const char character = text_[index_];
      if (character == ' ' || character == '\t' || character == '\n' || character == '\r') {
        ++index_;
      } else {
        break;
      }
    }
  }

  bool parse_value(JsonValue & out, int depth)
  {
    if (depth > MAX_JSON_DEPTH) {
      return fail("嵌套过深（拒绝栈溢出的探测性输入）");
    }
    skip_whitespace();
    if (index_ >= text_.size()) {
      return fail("输入意外结束");
    }
    switch (text_[index_]) {
      case '{':
        return parse_object(out, depth);
      case '[':
        return parse_array(out, depth);
      case '"': {
        std::string value;
        if (!parse_string(value)) {
          return false;
        }
        out = JsonValue::string(std::move(value));
        return true;
      }
      case 't':
        if (text_.compare(index_, 4, "true") == 0) {
          index_ += 4;
          out = JsonValue::boolean(true);
          return true;
        }
        return fail("非法字面量（期望 true）");
      case 'f':
        if (text_.compare(index_, 5, "false") == 0) {
          index_ += 5;
          out = JsonValue::boolean(false);
          return true;
        }
        return fail("非法字面量（期望 false）");
      case 'n':
        if (text_.compare(index_, 4, "null") == 0) {
          index_ += 4;
          out = JsonValue::null_value();
          return true;
        }
        return fail("非法字面量（期望 null）");
      default:
        return parse_number(out);
    }
  }

  bool parse_object(JsonValue & out, int depth)
  {
    out = JsonValue::object();
    ++index_;  // '{'
    skip_whitespace();
    if (index_ < text_.size() && text_[index_] == '}') {
      ++index_;
      return true;
    }
    while (true) {
      skip_whitespace();
      if (index_ >= text_.size() || text_[index_] != '"') {
        return fail("对象的键必须是字符串");
      }
      std::string key;
      if (!parse_string(key)) {
        return false;
      }
      skip_whitespace();
      if (index_ >= text_.size() || text_[index_] != ':') {
        return fail("键之后必须是 ':'");
      }
      ++index_;
      JsonValue value;
      if (!parse_value(value, depth + 1)) {
        return false;
      }
      out.set(key, std::move(value));
      skip_whitespace();
      if (index_ >= text_.size()) {
        return fail("对象没有闭合");
      }
      if (text_[index_] == ',') {
        ++index_;
        continue;
      }
      if (text_[index_] == '}') {
        ++index_;
        return true;
      }
      return fail("对象成员之间必须是 ',' 或 '}'");
    }
  }

  bool parse_array(JsonValue & out, int depth)
  {
    out = JsonValue::array();
    ++index_;  // '['
    skip_whitespace();
    if (index_ < text_.size() && text_[index_] == ']') {
      ++index_;
      return true;
    }
    while (true) {
      JsonValue value;
      if (!parse_value(value, depth + 1)) {
        return false;
      }
      out.push(std::move(value));
      skip_whitespace();
      if (index_ >= text_.size()) {
        return fail("数组没有闭合");
      }
      if (text_[index_] == ',') {
        ++index_;
        continue;
      }
      if (text_[index_] == ']') {
        ++index_;
        return true;
      }
      return fail("数组元素之间必须是 ',' 或 ']'");
    }
  }

  bool parse_string(std::string & out)
  {
    ++index_;  // 开引号
    out.clear();
    while (index_ < text_.size()) {
      const char character = text_[index_++];
      if (character == '"') {
        return true;
      }
      if (character != '\\') {
        out += character;
        continue;
      }
      if (index_ >= text_.size()) {
        return fail("转义序列被截断");
      }
      const char escape = text_[index_++];
      switch (escape) {
        case '"':
          out += '"';
          break;
        case '\\':
          out += '\\';
          break;
        case '/':
          out += '/';
          break;
        case 'b':
          out += '\b';
          break;
        case 'f':
          out += '\f';
          break;
        case 'n':
          out += '\n';
          break;
        case 'r':
          out += '\r';
          break;
        case 't':
          out += '\t';
          break;
        case 'u': {
          std::uint32_t codepoint = 0;
          if (!parse_hex4(codepoint)) {
            return false;
          }
          // 代理对：高位在 0xD800-0xDBFF，低位在 0xDC00-0xDFFF。
          if (codepoint >= 0xD800U && codepoint <= 0xDBFFU && index_ + 1 < text_.size() &&
              text_[index_] == '\\' && text_[index_ + 1] == 'u') {
            index_ += 2;
            std::uint32_t low = 0;
            if (!parse_hex4(low)) {
              return false;
            }
            if (low >= 0xDC00U && low <= 0xDFFFU) {
              codepoint = 0x10000U + ((codepoint - 0xD800U) << 10U) + (low - 0xDC00U);
            } else {
              append_utf8(out, codepoint);
              codepoint = low;
            }
          }
          append_utf8(out, codepoint);
          break;
        }
        default:
          return fail("未知的转义字符");
      }
    }
    return fail("字符串没有闭合");
  }

  bool parse_hex4(std::uint32_t & out)
  {
    if (index_ + 4 > text_.size()) {
      return fail("\\u 之后需要 4 位十六进制");
    }
    out = 0;
    for (int digit = 0; digit < 4; ++digit) {
      const char character = text_[index_ + static_cast<std::size_t>(digit)];
      std::uint32_t value = 0;
      if (character >= '0' && character <= '9') {
        value = static_cast<std::uint32_t>(character - '0');
      } else if (character >= 'a' && character <= 'f') {
        value = static_cast<std::uint32_t>(character - 'a') + 10U;
      } else if (character >= 'A' && character <= 'F') {
        value = static_cast<std::uint32_t>(character - 'A') + 10U;
      } else {
        return fail("\\u 之后必须是十六进制数字");
      }
      out = out * 16U + value;
    }
    index_ += 4;
    return true;
  }

  bool parse_number(JsonValue & out)
  {
    const std::size_t begin = index_;
    if (index_ < text_.size() && (text_[index_] == '-' || text_[index_] == '+')) {
      ++index_;
    }
    bool digits = false;
    while (index_ < text_.size() && std::isdigit(static_cast<unsigned char>(text_[index_]))) {
      digits = true;
      ++index_;
    }
    if (index_ < text_.size() && text_[index_] == '.') {
      ++index_;
      while (index_ < text_.size() && std::isdigit(static_cast<unsigned char>(text_[index_]))) {
        digits = true;
        ++index_;
      }
    }
    if (!digits) {
      return fail("既不是字面量也不是数字");
    }
    if (index_ < text_.size() && (text_[index_] == 'e' || text_[index_] == 'E')) {
      ++index_;
      if (index_ < text_.size() && (text_[index_] == '-' || text_[index_] == '+')) {
        ++index_;
      }
      bool exponent_digits = false;
      while (index_ < text_.size() && std::isdigit(static_cast<unsigned char>(text_[index_]))) {
        exponent_digits = true;
        ++index_;
      }
      if (!exponent_digits) {
        return fail("指数部分缺少数字");
      }
    }
    const std::string literal = text_.substr(begin, index_ - begin);
    try {
      out = JsonValue::number(std::stod(literal));
    } catch (const std::exception &) {
      // 例如 "1e400" 溢出：这不是攻击面（结果只会被夹到 INF 再被有限性检查拒掉），
      // 但绝不能让它变成异常穿出回调。
      out = JsonValue::number(std::nan(""));
    }
    return true;
  }

  const std::string & text_;
  std::string & error_;
  std::size_t index_ = 0;
};
}  // namespace

// ---------------------------------------------------------------------------
// JsonValue
// ---------------------------------------------------------------------------
JsonValue JsonValue::object()
{
  JsonValue value;
  value.kind_ = Kind::OBJECT;
  return value;
}

JsonValue JsonValue::array()
{
  JsonValue value;
  value.kind_ = Kind::ARRAY;
  return value;
}

JsonValue JsonValue::string(std::string text)
{
  JsonValue value;
  value.kind_ = Kind::STRING;
  value.text_ = std::move(text);
  return value;
}

JsonValue JsonValue::number(double number)
{
  JsonValue value;
  value.kind_ = Kind::NUMBER;
  value.number_ = number;
  return value;
}

JsonValue JsonValue::boolean(bool flag)
{
  JsonValue value;
  value.kind_ = Kind::BOOLEAN;
  value.boolean_ = flag;
  return value;
}

JsonValue JsonValue::null_value()
{
  JsonValue value;
  value.kind_ = Kind::NULL_VALUE;
  return value;
}

JsonValue::Kind JsonValue::kind() const { return kind_; }

std::string JsonValue::type_name() const
{
  switch (kind_) {
    case Kind::OBJECT:
      return "object";
    case Kind::ARRAY:
      return "array";
    case Kind::STRING:
      return "string";
    case Kind::NUMBER:
      return "number";
    case Kind::BOOLEAN:
      return "bool";
    case Kind::NULL_VALUE:
      break;
  }
  return "null";
}

const std::string & JsonValue::as_string() const { return text_; }

double JsonValue::as_number() const { return number_; }

bool JsonValue::as_bool() const { return boolean_; }

void JsonValue::set(const std::string & key, JsonValue value)
{
  for (auto & member : members_) {
    if (member.first == key) {
      member.second = std::move(value);
      return;
    }
  }
  members_.emplace_back(key, std::move(value));
}

const JsonValue * JsonValue::find(const std::string & key) const
{
  if (kind_ != Kind::OBJECT) {
    return nullptr;
  }
  for (const auto & member : members_) {
    if (member.first == key) {
      return &member.second;
    }
  }
  return nullptr;
}

void JsonValue::push(JsonValue value) { items_.push_back(std::move(value)); }

const std::vector<JsonValue> & JsonValue::items() const { return items_; }

// ---------------------------------------------------------------------------
// JSON 解析
// ---------------------------------------------------------------------------
bool parse_json(const std::string & text, JsonValue & out, std::string & error)
{
  error.clear();
  if (text.empty()) {
    error = "空字符串不是合法 JSON";
    return false;
  }
  JsonParser parser(text, error);
  return parser.parse(out);
}

// ---------------------------------------------------------------------------
// 请求种类
// ---------------------------------------------------------------------------
RequestKind request_kind(const std::string & kind)
{
  const std::string normalised = to_upper_ascii(trim(kind));
  if (normalised == "STONE_TRANSFER") {
    return RequestKind::STONE_TRANSFER;
  }
  if (normalised == "TRANSFER") {
    return RequestKind::TRANSFER;
  }
  if (normalised == "BOX") {
    return RequestKind::BOX;
  }
  if (normalised == "SLOT") {
    return RequestKind::SLOT;
  }
  if (normalised == "TOP") {
    return RequestKind::TOP;
  }
  if (normalised == "HOLE") {
    return RequestKind::HOLE;
  }
  if (normalised == "BALL") {
    return RequestKind::BALL;
  }
  if (normalised == "TAG") {
    return RequestKind::TAG;
  }
  if (normalised == "TOWER_TOP") {
    return RequestKind::TOWER_TOP;
  }
  return RequestKind::UNKNOWN;
}

std::string to_string(RequestKind kind)
{
  switch (kind) {
    case RequestKind::STONE_TRANSFER:
      return "STONE_TRANSFER";
    case RequestKind::TRANSFER:
      return "TRANSFER";
    case RequestKind::BOX:
      return "BOX";
    case RequestKind::SLOT:
      return "SLOT";
    case RequestKind::TOP:
      return "TOP";
    case RequestKind::HOLE:
      return "HOLE";
    case RequestKind::BALL:
      return "BALL";
    case RequestKind::TAG:
      return "TAG";
    case RequestKind::TOWER_TOP:
      return "TOWER_TOP";
    case RequestKind::UNKNOWN:
      break;
  }
  return "UNKNOWN";
}

// ---------------------------------------------------------------------------
// 准入校验
// ---------------------------------------------------------------------------
Admission parse_request(
  const JsonValue & payload, const std::set<std::string> & allowed_zones,
  const AdmissionLimits & limits)
{
  Admission admission;

  // ---------------- 必须是一个对象 ----------------
  if (payload.kind() != JsonValue::Kind::OBJECT) {
    admission.rejection = Rejection{
      "NOT_A_MAPPING", "请求必须是键值对象，实际 " + payload.type_name()};
    return admission;
  }

  // ---------------- kind ----------------
  // 缺失按 null 处理：与 Python 的 payload.get("kind") -> None 一致，
  // 这样"忘记传 kind"和"传了 null"给出同一个理由码，日志更好查。
  const JsonValue null_value = JsonValue::null_value();
  const JsonValue & raw_kind = payload.find("kind") != nullptr ? *payload.find("kind") : null_value;
  if (raw_kind.kind() != JsonValue::Kind::STRING) {
    admission.rejection =
      Rejection{"KIND_NOT_STRING", "kind 必须是字符串，实际 " + raw_kind.type_name()};
    return admission;
  }
  const std::string kind = to_upper_ascii(trim(raw_kind.as_string()));
  if (kind.empty()) {
    admission.rejection = Rejection{"KIND_EMPTY", "kind 不能为空"};
    return admission;
  }
  if (kind.size() > MAX_KIND_LEN) {
    admission.rejection = Rejection{
      "KIND_TOO_LONG", "kind 长度 " + std::to_string(kind.size()) + " > " +
                         std::to_string(MAX_KIND_LEN)};
    return admission;
  }
  if (request_kind(kind) == RequestKind::UNKNOWN) {
    std::string allowed;
    for (std::size_t index = 0; index < ALLOWED_KIND_COUNT; ++index) {
      if (index != 0U) {
        allowed += ",";
      }
      allowed += ALLOWED_KINDS[index];
    }
    admission.rejection =
      Rejection{"KIND_UNKNOWN", "kind=" + kind + " 不在允许集合 {" + allowed + "}"};
    return admission;
  }

  // ---------------- zone（白名单） ----------------
  const JsonValue & raw_zone = payload.find("zone") != nullptr ? *payload.find("zone") : null_value;
  if (raw_zone.kind() != JsonValue::Kind::STRING) {
    admission.rejection =
      Rejection{"ZONE_NOT_STRING", "zone 必须是字符串，实际 " + raw_zone.type_name()};
    return admission;
  }
  const std::string zone = trim(raw_zone.as_string());
  if (zone.empty()) {
    admission.rejection =
      Rejection{"ZONE_EMPTY", "zone 不能为空：没有槽位就无法与 world_state 对齐"};
    return admission;
  }
  if (zone.size() > limits.max_zone_len) {
    admission.rejection = Rejection{
      "ZONE_TOO_LONG", "zone 长度 " + std::to_string(zone.size()) + " > " +
                         std::to_string(limits.max_zone_len)};
    return admission;
  }
  if (allowed_zones.find(zone) == allowed_zones.end()) {
    admission.rejection = Rejection{
      "ZONE_NOT_CONFIGURED", "zone=" + zone + " 不在已配置槽位内（共 " +
                               std::to_string(allowed_zones.size()) + " 个）。"
                               "拒绝写入未知槽位，否则世界状态表会被无限扩张"};
    return admission;
  }

  // ---------------- timeout（有限数值 + 截断） ----------------
  const JsonValue * raw_timeout = payload.find("timeout_ms");
  double timeout = limits.default_timeout_ms;
  if (raw_timeout != nullptr) {
    // 布尔不是数值：Python 的 isinstance(True, Real) 会把 True 当 1.0，
    // 所以它**显式**先判 bool；这里是同一个意图——JSON 的 true/false 一律拒绝。
    if (raw_timeout->kind() == JsonValue::Kind::BOOLEAN) {
      admission.rejection = Rejection{
        "TIMEOUT_NOT_NUMBER", "timeout_ms 必须是数值，实际 bool（数组/字符串一律拒绝）"};
      return admission;
    }
    if (raw_timeout->kind() != JsonValue::Kind::NUMBER) {
      admission.rejection = Rejection{
        "TIMEOUT_NOT_NUMBER", "timeout_ms 必须是数值，实际 " + raw_timeout->type_name() +
                                "（数组/字符串一律拒绝）"};
      return admission;
    }
    timeout = raw_timeout->as_number();
  }
  if (!std::isfinite(timeout)) {
    // NaN 会绕过一切上下限比较（NaN < x 恒为 false），必须显式拒绝。
    admission.rejection = Rejection{
      "TIMEOUT_NOT_FINITE", "timeout_ms 不是有限数（NaN/Inf 会绕过所有范围检查）"};
    return admission;
  }
  timeout = std::min(std::max(timeout, limits.min_timeout_ms), limits.max_timeout_ms);

  ScanRequest request;
  request.kind = kind;
  request.zone = zone;
  request.timeout_ms = timeout;
  admission.request = std::move(request);
  return admission;
}

JsonValue service_payload(const std::string & kind, const std::string & zone, double timeout_ms)
{
  JsonValue payload = JsonValue::object();
  payload.set("kind", JsonValue::string(kind));
  payload.set("zone", JsonValue::string(zone));
  payload.set("timeout_ms", JsonValue::number(timeout_ms));
  return payload;
}

std::set<std::string> allowed_zones_from_config(const common::config::VisionConfig & config)
{
  std::set<std::string> zones;
  for (const auto & entry : config.world_slots) {
    for (const auto & slot_id : entry.second) {
      zones.insert(slot_id);
    }
  }
  for (const auto & tower : config.towers) {
    zones.insert(tower.id);
  }
  for (const auto & pedestal : config.pedestals) {
    zones.insert(pedestal.id);
  }
  return zones;
}

// ---------------------------------------------------------------------------
// 限流
// ---------------------------------------------------------------------------
RateLimiter::RateLimiter(std::size_t max_events, double window_s)
: max_events_(max_events), window_s_(window_s)
{
}

bool RateLimiter::allow(double now_s)
{
  // 先清窗口：`now_s - stamp <= window_s` 与 Python 版同号（相等算仍在窗口内）。
  // 时刻倒退（时钟跳变）时差值变负，这些记录会被保留 —— 这是有意的保守选择：
  // 时间不可信时宁可多拒几条请求，也不要放开限流。
  std::vector<double> kept;
  kept.reserve(events_.size());
  for (const double stamp : events_) {
    if (now_s - stamp <= window_s_) {
      kept.push_back(stamp);
    }
  }
  events_.swap(kept);
  if (events_.size() >= max_events_) {
    return false;
  }
  events_.push_back(now_s);
  return true;
}
}  // namespace nvwa::detector
