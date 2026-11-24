#include "nvwa_facts/types.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace nvwa::facts
{
namespace
{
constexpr double kPi = 3.14159265358979323846;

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

std::string json_number(double value, int decimals)
{
  if (!std::isfinite(value)) {
    if (std::isnan(value)) {
      return "NaN";
    }
    return value > 0.0 ? "Infinity" : "-Infinity";
  }
  char buffer[64];
  std::snprintf(buffer, sizeof(buffer), "%.*f", decimals, value);
  std::string text(buffer);
  const std::size_t dot = text.find('.');
  if (dot != std::string::npos) {
    while (!text.empty() && text.back() == '0') {
      text.pop_back();
    }
    if (!text.empty() && text.back() == '.') {
      text += '0';
    }
  }
  return text;
}

std::string json_escape(const std::string & text)
{
  std::string result;
  result.reserve(text.size() + 8);
  for (const char character : text) {
    switch (character) {
      case '"':
        result += "\\\"";
        break;
      case '\\':
        result += "\\\\";
        break;
      case '\n':
        result += "\\n";
        break;
      case '\r':
        result += "\\r";
        break;
      case '\t':
        result += "\\t";
        break;
      default:
        result += character;
        break;
    }
  }
  return result;
}
}  // namespace

// ---------------------------------------------------------------------------
// Vec3
// ---------------------------------------------------------------------------
Vec3::Vec3(double x_in, double y_in, double z_in)
: x(x_in), y(y_in), z(z_in)
{
}

Vec3 Vec3::operator+(const Vec3 & other) const
{
  return Vec3(x + other.x, y + other.y, z + other.z);
}

Vec3 Vec3::operator-(const Vec3 & other) const
{
  return Vec3(x - other.x, y - other.y, z - other.z);
}

Vec3 Vec3::operator*(double factor) const
{
  return Vec3(x * factor, y * factor, z * factor);
}

Vec3 operator*(double factor, const Vec3 & vector)
{
  return vector * factor;
}

Vec3 Vec3::scale(double factor) const
{
  return *this * factor;
}

double Vec3::dot(const Vec3 & other) const
{
  return x * other.x + y * other.y + z * other.z;
}

Vec3 Vec3::cross(const Vec3 & other) const
{
  return Vec3(
    y * other.z - z * other.y,
    z * other.x - x * other.z,
    x * other.y - y * other.x);
}

double Vec3::norm() const
{
  return std::sqrt(dot(*this));
}

Vec3 Vec3::normalized() const
{
  const double length = norm();
  // 零向量返回零向量：视觉里"退化"是常态（单点 ROI、法向共线），
  // 抛异常会逼调用方写 try，而 try 通常被写成"忽略"。
  if (!(length >= 1e-12)) {
    return Vec3(0.0, 0.0, 0.0);
  }
  return Vec3(x / length, y / length, z / length);
}

Vec3 Vec3::horizontal() const
{
  return Vec3(x, y, 0.0);
}

double Vec3::angle_to_deg(const Vec3 & other) const
{
  const double denominator = norm() * other.norm();
  if (!(denominator >= 1e-12)) {
    return 0.0;
  }
  // clamp 到 [-1, 1]：acos 在 |cos| > 1 时返回 NaN，而浮点噪声让
  // "两个同向单位向量"的 cos 常常是 1.0000000000000002。
  const double cosine = std::max(-1.0, std::min(1.0, dot(other) / denominator));
  return std::acos(cosine) * 180.0 / kPi;
}

std::array<double, 3> Vec3::as_array() const
{
  return {x, y, z};
}

double Vec3::operator[](std::size_t index) const
{
  return as_array()[index];
}

// ---------------------------------------------------------------------------
// Pose3
// ---------------------------------------------------------------------------
Pose3::Pose3(
  const Vec3 & position_in, double roll_in, double pitch_in, double yaw_in,
  const std::string & frame_in)
: position(position_in), roll(roll_in), pitch(pitch_in), yaw(yaw_in), frame_id(frame_in)
{
}

Pose3 Pose3::translated(const Vec3 & offset) const
{
  return Pose3(position + offset, roll, pitch, yaw, frame_id);
}

double normalize_yaw_quarter_turn(double yaw)
{
  const double quarter = kPi / 2.0;
  // 四重对称件只需要区分 90 度的整数倍。这里只归一**一次**：
  // 视觉归一后又让下位机再归一，两次归一的边界会在 45 度附近抖动，
  // 表现为夹爪反复小幅旋转。
  double wrapped = std::fmod(yaw + quarter / 2.0, quarter);
  if (wrapped < 0.0) {
    // C++ 的 fmod 保留被除数符号，Python 的 % 不保留；这里补成非负，
    // 使 (-50 度) 与 (40 度) 落在同一个区间里。
    wrapped += quarter;
  }
  return wrapped - quarter / 2.0;
}

// ---------------------------------------------------------------------------
// Dimensions / CameraIntrinsics / ImageFrame
// ---------------------------------------------------------------------------
std::array<double, 3> Dimensions::sorted() const
{
  std::array<double, 3> edges{{length, width, height}};
  std::sort(edges.begin(), edges.end());
  return edges;
}

double Dimensions::max() const
{
  return std::max(length, std::max(width, height));
}

std::optional<std::array<double, 2>> CameraIntrinsics::pixel_of(const Vec3 & point) const
{
  if (point.z <= 1e-9) {
    // 在相机背后或落在光心上：投影无意义。返回 nullopt 而不是一个巨大数，
    // 因为巨大数会被下游当成"检测到了但在画面外"，从而生成一个假的抓取目标。
    return std::nullopt;
  }
  return std::array<double, 2>{{fx * point.x / point.z + cx, fy * point.y / point.z + cy}};
}

double CameraIntrinsics::mm_per_pixel(double distance_m) const
{
  // 深度 848x480/87 度 -> f~447 px -> 约 2.24*d mm/px；
  // RGB 1920x1080/69 度 -> f~1397 px -> 约 0.716*d mm/px。
  return distance_m / std::max(fx, 1e-9) * 1000.0;
}

void ImageFrame::validate() const
{
  const std::size_t expected =
    static_cast<std::size_t>(std::max(0, width)) * static_cast<std::size_t>(std::max(0, height)) * 3U;
  if (rgb.size() != expected) {
    throw std::invalid_argument("ImageFrame.rgb 长度必须等于 width*height*3");
  }
}

std::array<std::uint8_t, 3> ImageFrame::pixel(int x, int y) const
{
  const std::size_t offset = (static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
                             static_cast<std::size_t>(x)) *
                             3U;
  return {{rgb[offset], rgb[offset + 1], rgb[offset + 2]}};
}

std::vector<std::array<std::uint8_t, 3>> ImageFrame::pixel_region(
  const std::array<int, 4> & bbox, double inset) const
{
  const int x0 = bbox[0];
  const int y0 = bbox[1];
  const int x1 = bbox[2];
  const int y1 = bbox[3];
  const double dx = static_cast<double>(x1 - x0) * inset;
  const double dy = static_cast<double>(y1 - y0) * inset;
  const int xa = static_cast<int>(std::lround(static_cast<double>(x0) + dx));
  const int xb = static_cast<int>(std::lround(static_cast<double>(x1) - dx));
  const int ya = static_cast<int>(std::lround(static_cast<double>(y0) + dy));
  const int yb = static_cast<int>(std::lround(static_cast<double>(y1) - dy));

  std::vector<std::array<std::uint8_t, 3>> pixels;
  if (rgb.empty()) {
    return pixels;
  }
  const int y_begin = std::max(0, ya);
  const int y_end = std::min(height - 1, yb);
  const int x_begin = std::max(0, xa);
  const int x_end = std::min(width - 1, xb);
  if (y_end < y_begin || x_end < x_begin) {
    return pixels;
  }
  pixels.reserve(static_cast<std::size_t>(y_end - y_begin + 1) *
                 static_cast<std::size_t>(x_end - x_begin + 1));
  for (int y = y_begin; y <= y_end; ++y) {
    for (int x = x_begin; x <= x_end; ++x) {
      pixels.push_back(pixel(x, y));
    }
  }
  return pixels;
}

// ---------------------------------------------------------------------------
// 枚举
// ---------------------------------------------------------------------------
std::string to_string(TeamColor color)
{
  switch (color) {
    case TeamColor::RED:
      return "RED";
    case TeamColor::BLUE:
      return "BLUE";
    case TeamColor::UNKNOWN:
      return "UNKNOWN";
  }
  return "UNKNOWN";
}

TeamColor opponent(TeamColor color)
{
  // UNKNOWN 的对手仍是 UNKNOWN：不知道本队颜色时任何"归属"判断都必须弃权，
  // 不能默认"对手是蓝"。
  if (color == TeamColor::RED) {
    return TeamColor::BLUE;
  }
  if (color == TeamColor::BLUE) {
    return TeamColor::RED;
  }
  return TeamColor::UNKNOWN;
}

std::string to_string(PieceKind kind)
{
  switch (kind) {
    case PieceKind::HEAVY_350:
      return "HEAVY_350";
    case PieceKind::TOP_200:
      return "TOP_200";
    case PieceKind::UNKNOWN:
      return "UNKNOWN";
  }
  return "UNKNOWN";
}

std::string to_string(LayerRole role)
{
  switch (role) {
    case LayerRole::FOUNDATION:
      return "FOUNDATION";
    case LayerRole::MIDDLE:
      return "MIDDLE";
    case LayerRole::TOP:
      return "TOP";
  }
  return "FOUNDATION";
}

std::string to_string(UpFace face)
{
  switch (face) {
    case UpFace::PURE_RED:
      return "PURE_RED";
    case UpFace::PURE_BLUE:
      return "PURE_BLUE";
    case UpFace::MIXED:
      return "MIXED";
    case UpFace::UNKNOWN:
      return "UNKNOWN";
  }
  return "UNKNOWN";
}

TeamColor up_face_color(UpFace face)
{
  if (face == UpFace::PURE_RED) {
    return TeamColor::RED;
  }
  if (face == UpFace::PURE_BLUE) {
    return TeamColor::BLUE;
  }
  // MIXED / UNKNOWN 都没有归属：半红半蓝的侧面（4.1.4 的开赛初态）
  // 如果被算成某一队的颜色，就等于把分送给了对方。
  return TeamColor::UNKNOWN;
}

bool usable_for_scoring(UpFace face)
{
  return face == UpFace::PURE_RED || face == UpFace::PURE_BLUE;
}

std::string to_string(TowerState state)
{
  switch (state) {
    case TowerState::UNKNOWN:
      return "UNKNOWN";
    case TowerState::EMPTY:
      return "EMPTY";
    case TowerState::FOUNDATION_PLACED:
      return "FOUNDATION_PLACED";
    case TowerState::STACK_READY:
      return "STACK_READY";
    case TowerState::COMPLETE:
      return "COMPLETE";
    case TowerState::WRONG_ORDER:
      return "WRONG_ORDER";
    case TowerState::LEANING:
      return "LEANING";
    case TowerState::OCCUPIED_OR_INVALID:
      return "OCCUPIED_OR_INVALID";
  }
  return "UNKNOWN";
}

std::string to_string(SlotGroup group)
{
  switch (group) {
    case SlotGroup::TRANSFER:
      return "transfer";
    case SlotGroup::TOWER:
      return "tower";
    case SlotGroup::PEDESTAL:
      return "pedestal";
    case SlotGroup::ROBOT_POSE:
      return "robot_pose";
  }
  return "transfer";
}

std::string to_string(EventCode code)
{
  switch (code) {
    case EventCode::LAYER_OK:
      return "LAYER_OK";
    case EventCode::TOWER_OK:
      return "TOWER_OK";
    case EventCode::TOWER_WRONG_ORDER:
      return "TOWER_WRONG_ORDER";
    case EventCode::TOWER_LEANING:
      return "TOWER_LEANING";
    case EventCode::SLOT_OCCUPIED:
      return "SLOT_OCCUPIED";
    case EventCode::TOP_NEEDS_FLIP:
      return "TOP_NEEDS_FLIP";
    case EventCode::TOP_FACE_MISMATCH:
      return "TOP_FACE_MISMATCH";
    case EventCode::NO_TOP_AVAILABLE:
      return "NO_TOP_AVAILABLE";
    case EventCode::NO_PIECE_IN_TRANSFER:
      return "NO_PIECE_IN_TRANSFER";
    case EventCode::LOW_CONFIDENCE:
      return "LOW_CONFIDENCE";
    case EventCode::PREDICTION_MISMATCH:
      return "PREDICTION_MISMATCH";
    case EventCode::STONE_SEATED:
      return "STONE_SEATED";
    case EventCode::POST_OBSERVATION_MISSING:
      return "POST_OBSERVATION_MISSING";
    case EventCode::POST_OBSERVATION_STALE:
      return "POST_OBSERVATION_STALE";
    case EventCode::CLOCK_SKEW:
      return "CLOCK_SKEW";
  }
  return "LOW_CONFIDENCE";
}

std::string VisionEvent::to_json() const
{
  std::string text = "{";
  text += "\"code\": \"" + json_escape(to_string(code)) + "\"";
  text += ", \"stamp_s\": " + json_number(stamp_s, 6);
  text += ", \"source_id\": \"" + json_escape(source_id) + "\"";
  text += ", \"confidence\": " + json_number(confidence, 4);
  text += ", \"detail\": \"" + json_escape(detail) + "\"";
  text += "}";
  return text;
}

// ---------------------------------------------------------------------------
// 聚合类型
// ---------------------------------------------------------------------------
bool TowerSlot::is_public_build_zone() const
{
  if (!is_public) {
    return false;
  }
  const std::string level_upper = upper_ascii(level);
  return level_upper == "L1" || level_upper == "L2";
}

bool FaceObservation::is_horizontal() const
{
  return normal.angle_to_deg(Z_AXIS) < 30.0;
}

bool PieceObservation::graspable() const
{
  // 置信度门槛 0.30 与来源等级是**与**关系：等级够（L1 及以上）但置信度低，
  // 说明这一帧的几何/颜色统计不可信；置信度高但等级是 L2/L3，
  // 说明位姿来自单点或先验。两者任一不满足都不该伸手。
  return allows_grasp(source_level) && confidence >= 0.30;
}

TeamColor TowerObservation::is_whole_tower_of() const
{
  return usable_for_scoring(top_face) ? up_face_color(top_face) : TeamColor::UNKNOWN;
}

double SlotRecord::age_s() const
{
  // 没有 now 参数就无法算真实年龄。恒返回 0 是为了让这个属性永远不会被误用成
  // "这条记录很新"的依据 —— 需要年龄就显式传 now（freshness/expired/at）。
  return 0.0;
}

TruthValue SlotRecord::freshness(double now_s) const
{
  return (now_s - stamp_s <= ttl_s) ? TruthValue::TRUE : TruthValue::UNKNOWN;
}

bool SlotRecord::expired(double now_s) const
{
  // 用取反而不是直接写 >：这样 NaN 的 now 会落到"过期"一侧，
  // 而不会因为 NaN 比较恒 false 被当成新鲜记录。
  return !(now_s - stamp_s <= ttl_s);
}

SlotRecord SlotRecord::at(double now_s) const
{
  if (!expired(now_s)) {
    return *this;
  }
  SlotRecord stale;
  stale.group = group;
  stale.slot_id = slot_id;
  stale.state = "UNKNOWN";
  stale.confidence = 0.0;
  // 保留**原始观测时刻**：赛后要回答"最后一次看到是什么时候"，这比 now 更有信息量。
  stale.stamp_s = stamp_s;
  // 关键修复：过期的记录不能再声称 L0。只改 state 而保留 L0 会让消费者
  // 以为"刚用 ROI 拟合出来、只是内容未知"，于是拿去做精放。
  stale.source_level = SourceLevel::L3_PRIOR;
  stale.ttl_s = ttl_s;
  char buffer[128];
  std::snprintf(
    buffer, sizeof(buffer), "TTL_EXPIRED(was=%s,age=%.2fs)", state.c_str(), now_s - stamp_s);
  stale.detail = buffer;
  return stale;
}

std::string SlotRecord::to_json() const
{
  std::string text = "{";
  text += "\"group\": \"" + json_escape(group) + "\"";
  text += ", \"slot_id\": \"" + json_escape(slot_id) + "\"";
  text += ", \"state\": \"" + json_escape(state) + "\"";
  text += ", \"confidence\": " + json_number(confidence, 4);
  text += ", \"stamp_s\": " + json_number(stamp_s, 6);
  text += ", \"source_level\": \"" + json_escape(to_string(source_level)) + "\"";
  text += ", \"ttl_s\": " + json_number(ttl_s, 6);
  text += ", \"detail\": \"" + json_escape(detail) + "\"";
  text += "}";
  return text;
}

const PieceObservation * PerceptionSnapshot::piece(const std::string & piece_id) const
{
  for (const PieceObservation & item : pieces) {
    if (item.id == piece_id) {
      return &item;
    }
  }
  return nullptr;
}

const TowerObservation * PerceptionSnapshot::tower(const std::string & slot_id) const
{
  for (const TowerObservation & item : towers) {
    if (item.slot.id == slot_id) {
      return &item;
    }
  }
  return nullptr;
}

std::vector<const PieceObservation *> PerceptionSnapshot::graspable() const
{
  std::vector<const PieceObservation *> candidates;
  for (const PieceObservation & item : pieces) {
    if (item.graspable()) {
      candidates.push_back(&item);
    }
  }
  // 置信度降序。行为树只挑第一个，因此排序必须是**稳定**的：
  // 同一置信度的两件在相邻两帧里顺序互换会让行为树来回换目标。
  std::stable_sort(
    candidates.begin(), candidates.end(),
    [](const PieceObservation * left, const PieceObservation * right) {
      return left->confidence > right->confidence;
    });
  return candidates;
}
}  // namespace nvwa::facts
