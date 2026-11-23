#include "nvwa_br_perception_core/operators.hpp"
#include "nvwa_br_perception_core/top_face.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

#include "nvwa_facts/geometry.hpp"
#include "nvwa_facts/rules.hpp"
#include "nvwa_br_perception_core/detail.hpp"

namespace nvwa::perception
{
namespace
{
constexpr double kPi = 3.14159265358979323846;

std::string format_fixed(double value, int decimals)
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

std::string json_quote(const std::string & text)
{
  std::string result = "\"";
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
      default:
        result += character;
        break;
    }
  }
  result += "\"";
  return result;
}

std::string json_vec(const common::Vec3 & value)
{
  return "[" + format_fixed(value.x, 4) + "," + format_fixed(value.y, 4) + "," +
         format_fixed(value.z, 4) + "]";
}

bool nearly_same_normal(const common::Vec3 & left, const common::Vec3 & right, double angle_deg)
{
  return left.angle_to_deg(right) < angle_deg;
}
}  // namespace

// ---------------------------------------------------------------------------
// OperatorPayload / OperatorResult
// ---------------------------------------------------------------------------
std::string OperatorPayload::state_label() const
{
  if (!state_text.empty()) {
    return state_text;
  }
  if (state.has_value()) {
    return common::to_string(*state);
  }
  return "";
}

double OperatorResult::confidence() const
{
  return quality.has_value() ? quality->confidence : 0.0;
}

common::SourceLevel OperatorResult::source_level() const
{
  // 没有 quality 时给 L3_PRIOR：UNKNOWN 结果不能继续声称自己是高可信来源，
  // 否则消费方会看到"L0 + conf 0"这种自相矛盾的记录并把它当可信的空洞事实。
  return quality.has_value() ? quality->source_level : common::SourceLevel::L3_PRIOR;
}

double OperatorResult::residual() const
{
  return quality.has_value() ? quality->residual : std::numeric_limits<double>::infinity();
}

bool OperatorResult::ok() const
{
  return truth == common::TruthValue::TRUE;
}

std::string OperatorResult::to_json() const
{
  std::ostringstream stream;
  stream << "{\"operator\":" << json_quote(operator_name)
         << ",\"truth\":" << json_quote(common::to_string(truth))
         << ",\"confidence\":" << format_fixed(confidence(), 4)
         << ",\"source_level\":" << json_quote(common::to_string(source_level()))
         << ",\"residual\":";
  if (!quality.has_value()) {
    stream << "null";
  } else {
    stream << format_fixed(residual(), 6);
  }
  stream << ",\"reason\":";
  if (!reason.has_value()) {
    stream << "null";
  } else {
    stream << "{\"code\":" << json_quote(reason->code) << ",\"detail\":" << json_quote(reason->detail)
           << "}";
  }
  if (payload.state.has_value() || !payload.state_text.empty()) {
    stream << ",\"state\":" << json_quote(payload.state_label());
  }
  if (payload.up_face.has_value()) {
    stream << ",\"up_face\":" << json_quote(common::to_string(*payload.up_face));
  }
  if (payload.center.has_value()) {
    stream << ",\"center\":" << json_vec(*payload.center);
  }
  stream << "}";
  return stream.str();
}

OperatorResult make_unknown(
  const std::string & operator_name, const std::string & code, const std::string & detail)
{
  OperatorResult result;
  result.operator_name = operator_name;
  result.truth = common::TruthValue::UNKNOWN;
  result.reason = common::UnknownReason{code, detail};
  return result;
}

OperatorResult make_failed(
  const std::string & operator_name, double residual, double limit, const OperatorPayload & payload,
  const std::string & code)
{
  OperatorResult result;
  result.operator_name = operator_name;
  result.truth = common::TruthValue::FALSE;
  result.quality =
    common::FitQuality::from_residual(residual, limit, common::SourceLevel::L0_ROI_3D);
  result.payload = payload;
  result.reason = common::UnknownReason{
    code, "residual=" + format_fixed(residual, 4) + "m limit=" + format_fixed(limit, 4) + "m"};
  return result;
}

OperatorResult make_accepted(
  const std::string & operator_name, double residual, double limit, const OperatorPayload & payload,
  common::SourceLevel level)
{
  OperatorResult result;
  result.operator_name = operator_name;
  const common::FitQuality quality = common::FitQuality::from_residual(residual, limit, level);
  result.truth = quality.accepted();
  result.quality = quality;
  result.payload = payload;
  // FALSE（残差超限）也要带理由码：它同样是"需要人工看一眼"的事实变化。
  if (result.truth == common::TruthValue::FALSE) {
    result.reason = common::UnknownReason{
      "RESIDUAL_EXCEEDED",
      "residual=" + format_fixed(residual, 4) + "m limit=" + format_fixed(limit, 4) + "m"};
  }
  return result;
}

// ===========================================================================
// O_box
// ===========================================================================
BoxOperator::BoxOperator(const common::config::BoxOperatorConfig & config)
: config_(config)
{
}

const common::config::BoxOperatorConfig & BoxOperator::config() const
{
  return config_;
}

double BoxOperator::edge_m() const
{
  // 0.350 来自术语 11，不在配置里重复写：配置一旦与规则不符就是两份真理。
  return common::rules::FOUNDATION.max_edge_m();
}

int BoxOperator::stack_index_of(
  const std::vector<common::Vec3> & points, const common::Vec3 & top_center,
  const common::Vec3 & normal) const
{
  const double half = edge_m() / 2.0;
  if (points.size() < 40) {
    // 点太少时高度跨度不可信：几十个点的 10/90 分位差可以随便被两三个噪点拉开。
    return 0;
  }
  const common::Vec3 axis = normal.normalized();
  std::vector<double> heights;
  heights.reserve(points.size());
  for (const common::Vec3 & point : points) {
    const common::Vec3 relative = point - top_center;
    const double height = relative.dot(axis);
    // 平面内偏移 = 相对向量减去沿轴分量；只统计落在顶面 footprint（含 30 mm 余量）内的点，
    // 否则旁边的地面/邻件会被算进高度跨度里，把单件判成两层。
    const common::Vec3 planar = relative - axis.scale(height);
    if (planar.norm() <= half + 0.03) {
      heights.push_back(height);
    }
  }
  if (heights.size() < 20) {
    return 0;
  }
  const double span = detail::percentile(heights, 90.0) - detail::percentile(heights, 10.0);
  const int layers = static_cast<int>(std::lround(span / edge_m()));
  // span≈0.35 -> 1 层（下面没东西）-> index 0；span≈0.70 -> 2 层 -> index 1。
  // 夹到 [0, 2]：3 层以上在传递区不可能（3.4.4 的携带上限是 2 件），
  // 给出 >2 只会让行为树去规划一个不存在的抓取顺序。
  return std::max(0, std::min(2, layers - 1));
}

OperatorResult BoxOperator::fit(
  const std::vector<common::Vec3> & roi_points, std::optional<double> view_angle_deg, int top_pixels,
  common::TeamColor color) const
{
  // --- 可观测性前置：不满足就 UNKNOWN，不硬算 ---
  // view_angle_deg 缺省/NaN 时 observable() 直接给 UNKNOWN：把"没测出视角"当 0 度
  // 等于把 max_view_angle_deg 关掉，会让"相机在目标侧下方"的帧也给出位姿。
  common::ViewRequirement required_view;
  required_view.name = "O_box";
  required_view.max_view_angle_deg = config_.max_view_angle_deg;
  required_view.min_pixels = config_.min_top_pixels;
  if (required_view.observable(view_angle_deg, top_pixels, 0) != common::TruthValue::TRUE) {
    return make_unknown(
      "O_box", "VIEW_UNSATISFIED",
      "需要俯角≥" + format_fixed(90.0 - config_.max_view_angle_deg, 0) + "° 且顶面像素≥" +
        std::to_string(config_.min_top_pixels) + "；实际 γ=" +
        (view_angle_deg.has_value() ? format_fixed(*view_angle_deg, 1) : std::string("None")) + "、" +
        std::to_string(top_pixels) + "px");
  }

  if (static_cast<int>(roi_points.size()) < config_.min_points) {
    return make_unknown(
      "O_box", "INSUFFICIENT_DEPTH",
      "ROI 内仅 " + std::to_string(roi_points.size()) + " 点 < " +
        std::to_string(config_.min_points));
  }

  // --- 取最高深度带作为顶面（ROI 已被 2D 模板限定，故不做聚类）---
  // 12 mm 的带宽：D435i 在 1 m 处噪声 2–3 mm，覆盖 3σ 又不至于把侧壁卷进来；
  // 取太厚会把侧壁点混进平面拟合，顶面残差虚高，350 件会被判成"没有可靠平面"。
  // 顶面用**共享证据**取，不再按世界 Z 截 12 mm 薄带：
  // 一个 350 mm 的面倾斜 15°，自身高度差就有 91 mm，薄带只会切到顶上一条窄边，
  // 最小外接矩形必然量错 —— 这就是 tilted 用例被误判的直接原因。
  // 共享实现同时做"法向朝上"校验：只有侧面可见时判 TOP_FACE_UNOBSERVABLE，
  // 绝不把侧面当顶面推出位姿。
  TopFaceConfig face_config;
  face_config.band_m = config_.top_band_m;
  face_config.min_points = static_cast<std::size_t>(std::max(12, config_.min_points / 2));
  const TopFace top_face = select_top_face(roi_points, face_config);
  if (!top_face.valid) {
    return make_unknown(
      "O_box", top_face.reason,
      "顶面不可用（" + top_face.reason + "）：点集 " + std::to_string(roi_points.size()) + " 点");
  }
  std::vector<common::Vec3> top_band = top_face.points;
  const std::size_t band_min = std::max<std::size_t>(12, config_.min_points / 2);
  if (top_band.size() < band_min) {
    return make_unknown(
      "O_box", "TOP_HIDDEN",
      "顶面带仅 " + std::to_string(top_band.size()) + " 点：可能被夹爪/上层件遮挡");
  }

  // --- 顶面拟合 ---
  // 用 PCA（等价于 numpy 的 SVD 取最小奇异向量）：法向统一翻到 z>0，
  // "上"只认重力。若归一化不统一，相邻两帧会给出方向相反的法向，
  // 实体中心会沿法向跳到件的另一侧（差 350 mm）。
  const std::pair<common::geometry::Plane, double> fit =
    common::geometry::fit_plane_pca(top_band);
  const common::geometry::Plane & plane = fit.first;
  const double plane_rms = fit.second;
  const common::Vec3 & normal = plane.normal;

  std::vector<common::Vec3> band_points;
  band_points.reserve(top_band.size());
  for (const common::Vec3 & point : top_band) {
    band_points.push_back(point);
  }
  const common::Vec3 top_center = detail::centroid(band_points);

  // --- 顶面 2D 轮廓 -> 最小面积矩形 ---
  // 必须沿凸包边扫描（见 geometry::minimum_area_rect 的说明）：用 PCA 会把正方形的方向
  // 任意转到 45°，350 mm 会被量成 ≈495 mm，尺寸判类直接失败。
  const common::geometry::MinAreaRect rect =
    common::geometry::minimum_area_rect(detail::to_plane_points(top_band));
  const double edge = edge_m();
  const double edge_error =
    std::max(std::fabs(rect.long_edge() - edge), std::fabs(rect.short_edge() - edge));

  // 实体中心 = 顶面中心沿法向反推半个边长。
  const common::Vec3 center = top_center - normal.scale(edge / 2.0);
  const int stack_index = stack_index_of(roi_points, top_center, normal);

  OperatorPayload payload;
  payload.center = center;
  payload.top_center = top_center;
  payload.top_normal = normal;
  payload.yaw_rad = rect.yaw;
  payload.yaw_normalized_rad = common::normalize_yaw_quarter_turn(rect.yaw);
  payload.edge_m = std::array<double, 2>{{rect.length, rect.width}};
  payload.dimensions = common::Dimensions{edge, edge, edge};
  payload.color = color;
  payload.kind = common::PieceKind::HEAVY_350;
  payload.stack_index = stack_index;
  payload.plane_rms_m = plane_rms;
  payload.point_count = static_cast<int>(roi_points.size());
  // roll/pitch 由法向直接反解：翻滚/俯仰只影响抓取姿态的手腕，不影响位置。
  payload.roll_rad = std::atan2(normal.y, normal.z);
  payload.pitch_rad = std::atan2(-normal.x, normal.z);

  const double residual = std::max(plane_rms, edge_error);
  const double limit = std::max(config_.plane_rms_max_m, config_.edge_tolerance_m);
  if (plane_rms > config_.plane_rms_max_m || edge_error > config_.edge_tolerance_m) {
    // 看清了但不合格（例如拿 200 件当 350 拟合）-> FALSE，让行为树走异常分支。
    return make_failed("O_box", residual, limit, payload, "DIMENSION_OR_PLANE_OUT_OF_TOLERANCE");
  }
  return make_accepted("O_box", residual, limit, payload);
}

// ===========================================================================
// O_top
// ===========================================================================
TopFaceOperator::TopFaceOperator(
  const common::config::TopOperatorConfig & config,
  const common::color::ChromaticityColorModel & color)
: config_(config), color_(color)
{
}

const common::config::TopOperatorConfig & TopFaceOperator::config() const
{
  return config_;
}

double TopFaceOperator::edge_m() const
{
  return common::rules::TOP.max_edge_m();
}

OperatorResult TopFaceOperator::analyze(
  const std::vector<common::Vec3> & roi_points, std::optional<double> view_angle_deg,
  const ColorProbe & color_probe, std::optional<common::TeamColor> target_color) const
{
  // 注意：这里**只校验角度**。可见面数要等分割完才知道，属于后置检查。
  // 把 min_visible_features 塞进 RequiredView 会让"还没分面就被判不满足" ——
  // γ=35°（完全合法）却拿到 VIEW_UNSATISFIED 的经典事故。
  common::ViewRequirement required_view;
  required_view.name = "O_top";
  required_view.max_view_angle_deg = config_.max_view_angle_deg;
  required_view.min_view_angle_deg = config_.min_view_angle_deg;
  if (required_view.observable(view_angle_deg, 0, 0) != common::TruthValue::TRUE) {
    return make_unknown(
      "O_top", "VIEW_UNSATISFIED",
      "塔顶需要斜视 " + format_fixed(config_.min_view_angle_deg, 0) + "°–" +
        format_fixed(config_.max_view_angle_deg, 0) + "°：γ=" +
        (view_angle_deg.has_value() ? format_fixed(*view_angle_deg, 1) : std::string("None")) +
        "。太小只能看到朝上的面（判不出翻哪侧），太大则面被压扁看不清");
  }
  if (!color_probe) {
    // 没有颜色来源时**不凭几何猜颜色**：术语 13 下"朝上的面是哪一类"只能由像素回答，
    // 靠几何只能知道"有个水平面和一到两个竖直面"。
    return make_unknown("O_top", "NO_COLOR_SOURCE", "未提供颜色探针，无法判定面的颜色");
  }
  if (static_cast<int>(roi_points.size()) < config_.min_points_per_face) {
    return make_unknown(
      "O_top", "INSUFFICIENT_DEPTH",
      "仅 " + std::to_string(roi_points.size()) + " 点，少于单面下限");
  }

  const std::optional<std::vector<common::FaceObservation>> segmented =
    segment_faces(roi_points, color_probe);
  if (!segmented.has_value()) {
    return make_unknown("O_top", "FACE_SEGMENTATION_FAILED", "无法分出朝上/侧面，换视角重测");
  }
  const std::vector<common::FaceObservation> & faces = *segmented;
  if (static_cast<int>(faces.size()) < config_.min_visible_faces) {
    return make_unknown(
      "O_top", "TOO_FEW_FACES",
      "只见 " + std::to_string(faces.size()) + " 个面（需要 ≥" +
        std::to_string(config_.min_visible_faces) +
        "）：主要是朝上的面，看不到竖直的纯色面 -> 判不出翻哪一侧");
  }

  std::size_t up_index = 0;
  for (std::size_t index = 1; index < faces.size(); ++index) {
    if (faces[index].normal.dot(common::Z_AXIS) > faces[up_index].normal.dot(common::Z_AXIS)) {
      up_index = index;
    }
  }
  const common::FaceObservation & up = faces[up_index];
  const std::optional<common::FlipPlan> flip = plan_flip(up, faces, target_color);

  // 判定是否可用：纯色朝上即"可直接封顶"；半红半蓝则必须翻转（4.1.4 + 3.5.8）。
  if (up.up_face == common::UpFace::UNKNOWN) {
    return make_unknown(
      "O_top", "UP_FACE_UNKNOWN", "朝上的面颜色落在判据灰区（阴影/反光），换视角重测");
  }

  OperatorPayload payload;
  payload.up_face = up.up_face;
  payload.faces = faces;
  payload.flip = flip;
  payload.edge_m = std::array<double, 2>{{edge_m(), edge_m()}};
  payload.kind = common::PieceKind::TOP_200;
  if (target_color.has_value()) {
    const common::TeamColor up_color = common::up_face_color(up.up_face);
    payload.matches_target = (up_color == *target_color);
  }

  // 残差取"最差的那个面的平面残差"：翻不翻、往哪翻都取决于面识别正确。
  double residual = 0.0;
  for (const common::FaceObservation & face : faces) {
    residual = std::max(residual, face.plane_rms_m);
  }
  const double limit = config_.face_plane_rms_max_m;
  if (residual > limit) {
    return make_failed("O_top", residual, limit, payload, "FACE_PLANE_RMS_EXCEEDED");
  }
  // "accepted" 表示"面的几何与颜色都看清了"，**不代表**"可直接用来封顶"。
  // 是否可直接封顶看 payload.up_face 与 usable_for_scoring()。
  return make_accepted("O_top", residual, limit, payload);
}

std::optional<std::vector<common::FaceObservation>> TopFaceOperator::segment_faces(
  const std::vector<common::Vec3> & data, const ColorProbe & color_probe) const
{
  const common::Vec3 cloud_centre = detail::centroid(data);
  std::vector<common::Vec3> remaining = data;
  std::vector<common::FaceObservation> faces;
  int side_index = 0;

  // 最多尝试 5 次分割：UP + 2 个侧面 + 可能被跳过的底面/背面。
  for (int attempt = 0; attempt < 5; ++attempt) {
    if (static_cast<int>(remaining.size()) < config_.min_points_per_face) {
      break;
    }
    // 第一个面必须有法向先验（重力方向）：否则 RANSAC 可能先抓到一个竖直侧面，
    // 把它命名成 "UP"，于是"朝上的面"变成侧面 —— 翻转方案会整体错 90°。
    const std::optional<common::Vec3> hint =
      faces.empty() ? std::optional<common::Vec3>(common::Z_AXIS) : std::nullopt;
    const common::geometry::PlaneFit plane_fit = common::geometry::fit_plane_ransac(
      remaining, config_.face_plane_rms_max_m * 1.5, 120, hint, faces.empty() ? 35.0 : 180.0, 0.12);
    if (!plane_fit.plane.has_value()) {
      break;
    }
    const int inlier_count = detail::count_inliers(plane_fit.inliers);
    if (inlier_count < config_.min_points_per_face) {
      break;
    }

    const std::vector<common::Vec3> inliers = detail::select_inliers(remaining, plane_fit.inliers);
    const common::Vec3 centroid = detail::centroid(inliers);
    common::Vec3 normal = plane_fit.plane->normal;

    // (1) 法向背离点云质心 = 朝外 = 该面真正的朝向。
    //     不这么做的话，fit_plane_pca/RANSAC 的"朝上"约定会把立方体的底面也报成 +Z。
    if ((centroid - cloud_centre).dot(normal) < 0.0) {
      normal = normal.scale(-1.0);
    }

    // (2) 朝下的水平面：单视角真实点云里不存在，出现了就是合成/多视角输入，
    //     移掉内点并继续，**既不计数也不算侧面**，否则会误判成"面数不足"。
    if (normal.dot(common::Z_AXIS) < -0.6) {
      remaining = detail::reject_inliers(remaining, plane_fit.inliers);
      continue;
    }

    std::string name;
    if (faces.empty()) {
      name = "UP";
    } else {
      if (std::fabs(normal.dot(common::Z_AXIS)) > 0.5) {
        // 另一个水平面（例如上件底面与下件顶面重合）：不是侧面，跳过。
        remaining = detail::reject_inliers(remaining, plane_fit.inliers);
        continue;
      }
      name = side_index == 0 ? "SIDE_1" : "SIDE_2";
      ++side_index;
    }

    const common::color::FaceColorStat stat = color_.classify_face(color_probe(normal, centroid));
    common::FaceObservation face;
    face.name = name;
    face.normal = normal;
    face.centroid = centroid;
    face.point_count = inlier_count;
    face.plane_rms_m = plane_fit.rms;
    face.up_face = stat.up_face;
    face.color_confidence = stat.confidence;
    faces.push_back(face);

    remaining = detail::reject_inliers(remaining, plane_fit.inliers);
    if (side_index >= 2) {
      break;
    }
  }

  if (faces.empty()) {
    return std::nullopt;
  }

  // 去掉法向几乎重合的重复面（同一面被切成两半的情况）。保留先出现的那个：
  // 先出现的点数更多、RANSAC 残差更低。
  std::vector<common::FaceObservation> merged;
  for (const common::FaceObservation & face : faces) {
    bool duplicate = false;
    for (const common::FaceObservation & kept : merged) {
      if (nearly_same_normal(kept.normal, face.normal, config_.mixed_face_angle_deg)) {
        duplicate = true;
        break;
      }
    }
    if (!duplicate) {
      merged.push_back(face);
    }
  }
  return merged;
}

std::optional<common::FlipPlan> TopFaceOperator::plan_flip(
  const common::FaceObservation & up, const std::vector<common::FaceObservation> & faces,
  std::optional<common::TeamColor> target_color) const
{
  if (up.up_face == common::UpFace::PURE_RED || up.up_face == common::UpFace::PURE_BLUE) {
    // 已经纯色朝上：无需翻。needed=false 且 flip_required=false，轴与角度显式给 0。
    // 这里的 orientation_observable=true：我们已经看清朝上的面是纯色。
    common::FlipPlan plan;
    plan.needed = false;
    plan.axis = common::Vec3(0.0, 0.0, 0.0);
    plan.angle_deg = 0.0;
    plan.target_color = common::up_face_color(up.up_face);
    plan.current_up = up.up_face;
    plan.source_face_normal = common::Vec3(0.0, 0.0, 1.0);
    plan.flip_required = false;
    plan.flip_plan_valid = true;
    plan.orientation_observable = true;
    return plan;
  }
  if (up.up_face != common::UpFace::MIXED) {
    // 朝上的面自己都判不清 -> 不给方案（调用方已经在 analyze 里弃权）。
    return std::nullopt;
  }

  std::vector<const common::FaceObservation *> pure_faces;
  for (const common::FaceObservation & face : faces) {
    if (face.up_face == common::UpFace::PURE_RED || face.up_face == common::UpFace::PURE_BLUE) {
      pure_faces.push_back(&face);
    }
  }
  if (pure_faces.empty()) {
    // 侧视不足：看不到纯色面，无法决定翻哪侧。**必须**给出一个 flip_required=true 但
    // flip_plan_valid=false 的方案 —— 消费方据此知道"要翻但方向未知"，绝不能执行翻转。
    common::FlipPlan plan;
    plan.needed = false;
    plan.axis = common::Vec3(0.0, 0.0, 0.0);
    plan.angle_deg = 0.0;
    plan.target_color = target_color.value_or(common::TeamColor::RED);
    plan.current_up = up.up_face;
    plan.source_face_normal = common::Vec3(0.0, 0.0, 0.0);
    plan.flip_required = true;
    plan.flip_plan_valid = false;
    plan.orientation_observable = false;
    return plan;
  }

  const common::TeamColor wanted = target_color.value_or(common::TeamColor::RED);
  const common::FaceObservation * chosen = pure_faces.front();
  for (const common::FaceObservation * face : pure_faces) {
    if (common::up_face_color(face->up_face) == wanted) {
      chosen = face;
      break;
    }
  }

  const common::Vec3 normal = chosen->normal.horizontal().normalized();
  if (normal.norm() < 1e-6) {
    // 纯色面法向竖直（理论上不该出现：那它就是朝上的面）。
    return std::nullopt;
  }

  // 两个候选轴只差一个符号；用 Rodrigues 回代挑出真正能把 normal 转到 +Z 的那个。
  // 符号写反会把目标色转到地下，而肉眼几乎看不出差别，所以这里**必须**回代验证。
  const std::array<common::Vec3, 2> candidates{{normal.cross(common::Z_AXIS),
                                                common::Z_AXIS.cross(normal)}};
  for (const common::Vec3 & axis : candidates) {
    if (axis.norm() < 1e-6) {
      continue;
    }
    const common::Vec3 unit_axis = axis.normalized();
    const common::Vec3 rotated =
      common::geometry::rotate_about_axis(normal, unit_axis, 90.0);
    if (rotated.angle_to_deg(common::Z_AXIS) <= config_.flip_tolerance_deg) {
      common::FlipPlan plan;
      plan.needed = true;
      plan.axis = unit_axis;
      plan.angle_deg = 90.0;
      plan.target_color = common::up_face_color(chosen->up_face);
      plan.current_up = up.up_face;
      plan.source_face_normal = normal;
      plan.flip_required = true;
      plan.flip_plan_valid = true;
      plan.orientation_observable = true;
      return plan;
    }
  }
  // 回代两个轴都对不上 -> 几何已超出模型假设（例如纯色面不水平）。方向未知，弃权：
  // 给出"要翻但无有效方案"，绝不执行。
  common::FlipPlan plan;
  plan.needed = false;
  plan.axis = common::Vec3(0.0, 0.0, 0.0);
  plan.angle_deg = 0.0;
  plan.target_color = wanted;
  plan.current_up = up.up_face;
  plan.flip_required = true;
  plan.flip_plan_valid = false;
  plan.orientation_observable = false;
  return plan;
}

// ===========================================================================
// O_slot
// ===========================================================================
SlotOperator::SlotOperator(const common::config::SlotOperatorConfig & config)
: config_(config)
{
}

const common::config::SlotOperatorConfig & SlotOperator::config() const
{
  return config_;
}

common::TowerState SlotOperator::classify(
  double height_m, double top_edge_m, double footprint_m) const
{
  const common::rules::TowerSpec & spec = common::rules::TOWER;
  const double tol = config_.height_tolerance_m;
  const double edge_tol = config_.edge_tolerance_m;
  const double build_zone = common::rules::FIELD.build_zone_edge_m;
  const double foundation_edge = common::rules::FOUNDATION.max_edge_m();
  const double top_edge = common::rules::TOP.max_edge_m();

  // 3.5.1：这里只判"物体**自身尺寸**是否已超过建塔处"，即跨度与 500mm 比较。
  // "整个投影是否越界"必须靠塔位中心做位置判定（见 inspect_cloud 的 containment），
  // 不能用一个标量代替 —— 旧实现把"距中心包络"和"跨度"混用，导致同一份点集
  // 在不同调用路径下得到相反结论。留 50mm 余量因实测包络含噪点。
  if (footprint_m > build_zone + 0.05) {
    return common::TowerState::OCCUPIED_OR_INVALID;
  }
  if (height_m < 0.08) {
    return common::TowerState::EMPTY;
  }
  if (height_m > spec.total_height_m() + 0.06) {
    // 比三层还高：多半是别人的东西堆在这里。
    return common::TowerState::OCCUPIED_OR_INVALID;
  }

  const std::array<int, 3> layer_counts{{1, 2, 3}};
  const std::array<double, 3> expected_heights{{
    spec.layer_heights_m[0],
    spec.layer_heights_m[0] + spec.layer_heights_m[1],
    spec.total_height_m(),
  }};
  for (std::size_t index = 0; index < layer_counts.size(); ++index) {
    const double expected = expected_heights[index];
    // 高度门限随层数放宽：三层塔的层高累积误差更大，卡死 15 mm 会让
    // "每层都放得很好但纸盒尺寸有 ±5 mm 公差"的塔被判 UNKNOWN。
    if (std::fabs(height_m - expected) > std::max(tol, 0.02 * expected)) {
      continue;
    }
    if (layer_counts[index] < 3) {
      // 一/二层：顶层应该仍是 350 宽（塔基或中段）。
      if (std::fabs(top_edge_m - foundation_edge) <= edge_tol * 1.6) {
        return layer_counts[index] == 1 ? common::TowerState::FOUNDATION_PLACED
                                        : common::TowerState::STACK_READY;
      }
      // 高度像一/二层但顶层宽明显更小 -> 说不清（可能只看到半个顶）。
      return common::TowerState::UNKNOWN;
    }
    // 三层高度：靠顶层宽度区分"完整"与"层序错"。
    if (std::fabs(top_edge_m - top_edge) <= edge_tol) {
      return common::TowerState::COMPLETE;
    }
    if (std::fabs(top_edge_m - foundation_edge) <= edge_tol * 1.6) {
      // 8.1.6b：塔顶被放到了中间，高度仍是 0.90 但顶层是 350 宽。
      return common::TowerState::WRONG_ORDER;
    }
    return common::TowerState::UNKNOWN;
  }
  return common::TowerState::UNKNOWN;
}

std::vector<common::Vec3> SlotOperator::layer_centers_of(
  const std::vector<common::Vec3> & data, double base_z_m, double height_m) const
{
  const common::rules::TowerSpec & spec = common::rules::TOWER;
  std::vector<common::Vec3> centers;
  double accumulated = 0.0;
  for (std::size_t index = 0; index < spec.layer_heights_m.size(); ++index) {
    const double layer_height = spec.layer_heights_m[index];
    const double bottom = accumulated;
    accumulated += layer_height;
    if (bottom + layer_height / 2.0 > height_m + 0.02) {
      break;  // 这一层还没放到
    }
    const double target = base_z_m + bottom + layer_height / 2.0;
    std::vector<common::Vec3> band;
    band.reserve(data.size());
    for (const common::Vec3 & point : data) {
      if (std::fabs(point.z - target) <= layer_height * 0.35) {
        band.push_back(point);
      }
    }
    if (band.size() < 5) {
      // 切片里点太少（被遮挡）：这个层心不可信，跳过而不是给一个噪点质心。
      continue;
    }
    const common::Vec3 centroid = detail::centroid(band);
    centers.push_back(common::Vec3{centroid.x, centroid.y, target});
  }
  return centers;
}

std::pair<double, bool> SlotOperator::verticality_of(const std::vector<common::Vec3> & centers) const
{
  if (centers.size() < 2) {
    // 一个点时任何倾斜都不可观测。报 0.0 会误导行为树认为"这塔很直"，
    // 因此同时给出 valid=false，让调用方知道这个 0 不构成证据。
    return {0.0, false};
  }
  return {common::geometry::verticality_deg(centers), true};
}

double SlotOperator::residual_of(
  common::TowerState state, double height_m, double top_edge_m) const
{
  const common::rules::TowerSpec & spec = common::rules::TOWER;
  double expected_height = 0.0;
  double expected_edge = 0.0;
  bool known = true;
  switch (state) {
    case common::TowerState::EMPTY:
      expected_height = 0.0;
      expected_edge = 0.0;
      break;
    case common::TowerState::FOUNDATION_PLACED:
      expected_height = spec.layer_heights_m[0];
      expected_edge = common::rules::FOUNDATION.max_edge_m();
      break;
    case common::TowerState::STACK_READY:
      expected_height = spec.layer_heights_m[0] + spec.layer_heights_m[1];
      expected_edge = common::rules::FOUNDATION.max_edge_m();
      break;
    case common::TowerState::COMPLETE:
    case common::TowerState::LEANING:
      expected_height = spec.total_height_m();
      expected_edge = common::rules::TOP.max_edge_m();
      break;
    case common::TowerState::WRONG_ORDER:
      expected_height = spec.total_height_m();
      expected_edge = common::rules::FOUNDATION.max_edge_m();
      break;
    case common::TowerState::UNKNOWN:
    case common::TowerState::OCCUPIED_OR_INVALID:
      known = false;
      break;
  }
  if (!known) {
    return std::numeric_limits<double>::infinity();
  }
  return std::max(std::fabs(height_m - expected_height), std::fabs(top_edge_m - expected_edge));
}

OperatorResult SlotOperator::inspect_cloud(
  const std::vector<common::Vec3> & roi_points, double base_z_m, std::optional<double> view_angle_deg,
  common::UpFace top_face, std::optional<common::Vec3> zone_center_xy) const
{
  common::ViewRequirement required_view;
  required_view.name = "O_slot";
  required_view.max_view_angle_deg = config_.max_view_angle_deg;
  if (required_view.observable(view_angle_deg, 0, 0) != common::TruthValue::TRUE) {
    return make_unknown(
      "O_slot", "VIEW_UNSATISFIED",
      "需要俯角≤" + format_fixed(config_.max_view_angle_deg, 0) + "° 且能看到塔的轮廓；γ=" +
        (view_angle_deg.has_value() ? format_fixed(*view_angle_deg, 1) : std::string("None")));
  }

  // 只留塔位底面以上的点（把 L1/L2 台面本身剔掉）。
  std::vector<common::Vec3> data;
  data.reserve(roi_points.size());
  for (const common::Vec3 & point : roi_points) {
    if (point.z >= base_z_m - 0.02) {
      data.push_back(point);
    }
  }
  if (static_cast<int>(data.size()) < config_.min_points) {
    // 点太少只有两种可能：空的，或者看不清。**空塔位也必须由"确实没有点"来证明**，
    // 而"点少"并不等于"没有塔"（可能是被挡住）-> UNKNOWN 而不是 EMPTY。
    return make_unknown(
      "O_slot", "INSUFFICIENT_POINTS",
      "柱体内仅 " + std::to_string(data.size()) + " 点，无法区分空塔位与遮挡");
  }

  double z_max = std::numeric_limits<double>::lowest();
  for (const common::Vec3 & point : data) {
    z_max = std::max(z_max, point.z);
  }
  const double height = z_max - base_z_m;
  // 足迹用**轴对齐包络（AABB）**判"投影是否超出 500×500 建塔处"。
  // 点已在建塔处局部系（原点=塔位中心，由 node 平移）：用"距原点最大包络"判越界，
  // 不用 span（max-min）——span 只反映尺寸、不反映位置偏移：尺寸对的方块放边缘
  // （偏移 200mm）投影已越过 ±250mm，但 span 仍是 350mm，旧判据判不出。
  const std::vector<common::geometry::Point2D> footprint_pts = detail::to_plane_points(data);
  double fx_min = std::numeric_limits<double>::infinity();
  double fx_max = -std::numeric_limits<double>::infinity();
  double fy_min = std::numeric_limits<double>::infinity();
  double fy_max = -std::numeric_limits<double>::infinity();
  for (const common::geometry::Point2D & point : footprint_pts) {
    fx_min = std::min(fx_min, point[0]);
    fx_max = std::max(fx_max, point[0]);
    fy_min = std::min(fy_min, point[1]);
    fy_max = std::max(fy_max, point[1]);
  }
  // footprint 的语义分两种情形，不能混：
  //  * 调用方给了塔位中心 -> 用"距塔位中心的最大包络"，这才是"越界"判据；
  //  * 没给中心 -> 只能用跨度（max-min），它只反映尺寸、不反映位置，此时**不能**
  //    对包含关系下任何结论，containment 必须保持 UNKNOWN（不许假装合法）。
  const double span = std::max(fx_max - fx_min, fy_max - fy_min);
  const double zone_x = zone_center_xy.has_value() ? zone_center_xy->x : 0.0;
  const double zone_y = zone_center_xy.has_value() ? zone_center_xy->y : 0.0;
  const double half_zone = common::rules::FIELD.build_zone_edge_m / 2.0;
  double reach_x = 0.0;
  double reach_y = 0.0;
  if (zone_center_xy.has_value()) {
    for (const common::geometry::Point2D & point : footprint_pts) {
      reach_x = std::max(reach_x, std::fabs(point[0] - zone_x));
      reach_y = std::max(reach_y, std::fabs(point[1] - zone_y));
    }
  }
  const double footprint = zone_center_xy.has_value() ? std::max(reach_x, reach_y) : span;

  // --- 建塔处包含判定（3.5.1）---
  // footprint 是标量，只能回答"物体有多宽/离中心多远"，回答不了"**整个投影**是否
  // 都在 500×500 之内"。这里逐点求到四条边界的距离，取最小值作为有符号余量。
  // 不确定度 1 cm：与深度噪声、边缘外扩同量级；不确定度跨过边界时必须 UNKNOWN，
  // 不能凭"看起来在界内"就宣布合法。
  const double clearance = half_zone - footprint;
  const double containment_uncertainty = 0.010;
  ContainmentState containment = ContainmentState::UNKNOWN;
  std::string containment_reason;
  if (!zone_center_xy.has_value()) {
    containment_reason = "ZONE_CENTER_UNKNOWN";
  } else if (clearance > containment_uncertainty) {
    containment = ContainmentState::INSIDE;
    containment_reason = "CLEARANCE_OK";
  } else if (clearance < -containment_uncertainty) {
    containment = ContainmentState::OUTSIDE;
    containment_reason = "CROSSES_BUILD_ZONE_BOUNDARY";
  } else {
    containment_reason = "CLEARANCE_WITHIN_UNCERTAINTY";
  }

  // 顶层宽度：只取最上面 80 mm 的切片（一层塔顶 200 mm，80 mm 足以只落在一层之内）。
  std::vector<common::Vec3> top_band;
  top_band.reserve(data.size());
  for (const common::Vec3 & point : data) {
    if (point.z >= z_max - 0.08) {
      top_band.push_back(point);
    }
  }
  const double top_edge =
    top_band.size() >= 8
      ? common::geometry::minimum_area_rect(detail::to_plane_points(top_band)).long_edge()
      : 0.0;

  common::TowerState state = classify(height, top_edge, footprint);
  // 越界优先于其它结论：投影越界的塔无论多高多直都不合法。
  if (containment == ContainmentState::OUTSIDE) {
    state = common::TowerState::OCCUPIED_OR_INVALID;
  }
  // 含塔位中心时 footprint 是"距中心的包络"，此时"物体自身跨度是否超标"
  // 还要单独用 extent 判一次，避免 600mm 的怪件因为贴中心而被判合法。
  if (zone_center_xy.has_value() &&
      std::max(fx_max - fx_min, fy_max - fy_min) > common::rules::FIELD.build_zone_edge_m + 0.05) {
    state = common::TowerState::OCCUPIED_OR_INVALID;
  }
  const std::vector<common::Vec3> layer_centers = layer_centers_of(data, base_z_m, height);
  const std::pair<double, bool> verticality = verticality_of(layer_centers);

  // 层间水平偏移（相邻层中心在水平面上的距离）。这是"对齐合格"的独立判据，
  // **不是**垂直度的替代量：两层可以同时横移（整塔仍竖直）而垂直度测不出。
  // center_tolerance_m 必须真正参与判定，否则它只是配置里的装饰。
  std::optional<double> max_layer_offset;
  if (layer_centers.size() >= 2) {
    double worst = 0.0;
    for (std::size_t index = 1; index < layer_centers.size(); ++index) {
      const common::Vec3 delta = layer_centers[index] - layer_centers[index - 1];
      const double horizontal = common::Vec3{delta.x, delta.y, 0.0}.norm();
      worst = std::max(worst, horizontal);
    }
    max_layer_offset = worst;
  }

  // 垂直度必须**进入判定**，否则配置里的 max_verticality_deg 只是装饰。
  // 实测反例：每层横移 40/80 mm 的塔，垂直度 7.26°、水平包络仍在 500 mm 建塔处内
  // -> 曾被安静地判成 COMPLETE，下游继续往上叠第三层，然后倒。
  const bool leaning = verticality.second && verticality.first > config_.max_verticality_deg;

  OperatorPayload payload;
  payload.state = state;
  payload.height_m = height;
  payload.top_edge_m = top_edge;
  payload.footprint_m = footprint;
  payload.verticality_deg = verticality.first;
  payload.verticality_valid = verticality.second;
  payload.layer_centers = layer_centers;
  payload.top_face = top_face;
  payload.point_count = static_cast<int>(data.size());
  payload.max_layer_offset_m = max_layer_offset;
  payload.containment = containment;
  payload.containment_clearance_m = zone_center_xy.has_value() ? std::optional<double>(clearance) : std::nullopt;
  payload.containment_uncertainty_m = containment_uncertainty;
  payload.containment_reason = containment_reason;

  // 结构完整与几何合格分离（P0）：
  // * structurally_complete：三层齐全、层序正确 —— 纯结构事实，由总高+顶层宽推出；
  // * alignment_verified：垂直度与层间偏移都**可观测且**在容差内 —— 几何合格。
  payload.structurally_complete = (state == common::TowerState::COMPLETE);
  const bool offset_within = !max_layer_offset.has_value() ||
    *max_layer_offset <= config_.center_tolerance_m;
  payload.alignment_verified =
    verticality.second && !leaning && offset_within;
  if (!payload.alignment_verified) {
    payload.alignment_reason =
      !verticality.second
        ? "VERTICALITY_UNOBSERVABLE"
        : (leaning
             ? "VERTICALITY_EXCEEDED"
             : (!offset_within ? "LAYER_OFFSET_EXCEEDED" : "ALIGNMENT_UNKNOWN"));
  }
  switch (state) {
    case common::TowerState::FOUNDATION_PLACED:
      payload.layers = {"BOX"};
      break;
    case common::TowerState::STACK_READY:
      payload.layers = {"BOX", "BOX"};
      break;
    case common::TowerState::COMPLETE:
    case common::TowerState::LEANING:
      payload.layers = {"BOX", "BOX", "TOP"};
      break;
    case common::TowerState::WRONG_ORDER:
      payload.layers = {"BOX", "TOP", "BOX"};
      break;
    default:
      payload.layers = {};
      break;
  }

  // 残差：高度与"最近的合法总高"之差，和顶层宽度与"该高度应有宽度"之差取大者。
  const double residual = residual_of(state, height, top_edge);
  const double limit = std::max(config_.height_tolerance_m, config_.edge_tolerance_m);

  if (state == common::TowerState::UNKNOWN) {
    return make_unknown(
      "O_slot", "STATE_AMBIGUOUS",
      "高度 " + format_fixed(height, 3) + " m 与顶层宽 " + format_fixed(top_edge, 3) +
        " m 不匹配任何合法形态");
  }
  if (leaning && (state == common::TowerState::FOUNDATION_PLACED ||
                  state == common::TowerState::STACK_READY ||
                  state == common::TowerState::COMPLETE))
  {
    // 层数已经够、可测倾角 -> 升级为 LEANING 并给 FALSE：
    // 继续往上叠会倒，而"倒塔"在 8.1.6 下直接丢整座塔的分。
    payload.state = common::TowerState::LEANING;
    payload.layers = {"BOX", "BOX", "TOP"};
    payload.tilt_residual_deg = verticality.first - config_.max_verticality_deg;
    return make_failed(
      "O_slot", verticality.first - config_.max_verticality_deg, config_.max_verticality_deg,
      payload, "VERTICALITY_EXCEEDED");
  }
  if (state == common::TowerState::WRONG_ORDER || state == common::TowerState::OCCUPIED_OR_INVALID) {
    // 这两类"看清了但不合格"应返回 FALSE，让行为树走异常分支。
    return make_failed("O_slot", residual, limit, payload, common::to_string(state));
  }
  // 层间水平偏移超限（P0：center_tolerance_m 必须真正参与验收）。注意它和 LEANING 不同：
  // 两层同向横移时整塔仍竖直，垂直度测不出，但"对齐不合格"本身必须报 FALSE，
  // 否则行为树会按"几何合格"继续往上叠。
  if (state == common::TowerState::COMPLETE && max_layer_offset.has_value() &&
      *max_layer_offset > config_.center_tolerance_m)
  {
    payload.alignment_reason = "LAYER_OFFSET_EXCEEDED";
    return make_failed(
      "O_slot", *max_layer_offset, config_.center_tolerance_m, payload, "LAYER_OFFSET_EXCEEDED");
  }
  return make_accepted("O_slot", residual, limit, payload);
}

OperatorResult SlotOperator::inspect_layers(const std::vector<OperatorResult> & layers) const
{
  const common::rules::TowerSpec & spec = common::rules::TOWER;
  std::vector<common::Vec3> centers;
  for (const OperatorResult & item : layers) {
    if (item.ok() && item.payload.center.has_value()) {
      centers.push_back(*item.payload.center);
    }
  }

  if (centers.empty()) {
    OperatorPayload payload;
    payload.state = common::TowerState::EMPTY;
    payload.height_m = 0.0;
    payload.verticality_deg = 0.0;
    payload.verticality_valid = false;
    return make_accepted("O_slot", 0.0, config_.height_tolerance_m, payload);
  }

  // 按 z 排序，保证即使输入顺序乱了也能正确配对。
  std::sort(centers.begin(), centers.end(), [](const common::Vec3 & left, const common::Vec3 & right) {
    return left.z < right.z;
  });

  std::vector<double> deltas;
  for (std::size_t index = 0; index + 1 < centers.size(); ++index) {
    deltas.push_back(centers[index + 1].z - centers[index].z);
  }
  const std::array<double, 2> spacings = spec.center_spacings_m();
  std::vector<double> expected;
  for (std::size_t index = 0; index < deltas.size() && index < spacings.size(); ++index) {
    expected.push_back(spacings[index]);
  }
  double residual = 0.0;
  for (std::size_t index = 0; index < deltas.size() && index < expected.size(); ++index) {
    residual = std::max(residual, std::fabs(deltas[index] - expected[index]));
  }

  const std::size_t count = centers.size();
  const double height =
    (centers.back().z - centers.front().z) + spec.layer_heights_m[std::min<std::size_t>(count - 1, 2)];
  common::TowerState state = common::TowerState::COMPLETE;
  if (count == 1) {
    state = common::TowerState::FOUNDATION_PLACED;
  } else if (count == 2) {
    state = common::TowerState::STACK_READY;
  } else if (count > 3) {
    state = common::TowerState::OCCUPIED_OR_INVALID;
  }

  const std::pair<double, bool> verticality = verticality_of(centers);

  OperatorPayload payload;
  payload.state = state;
  payload.height_m = height;
  payload.delta_z_m = deltas;
  payload.expected_delta_z_m = expected;
  payload.layers.clear();
  for (std::size_t index = 0; index < count; ++index) {
    payload.layers.push_back(index == 2 ? "TOP" : "BOX");
  }
  payload.verticality_deg = verticality.first;
  payload.verticality_valid = verticality.second;
  payload.layer_centers = centers;
  payload.top_edge_m =
    count == 3 ? common::rules::TOP.max_edge_m() : common::rules::FOUNDATION.max_edge_m();
  payload.footprint_m = common::rules::FOUNDATION.max_edge_m();
  payload.structurally_complete = (state == common::TowerState::COMPLETE);
  payload.alignment_verified = verticality.second &&
    verticality.first <= config_.max_verticality_deg;
  if (!payload.alignment_verified) {
    payload.alignment_reason =
      verticality.second ? "VERTICALITY_EXCEEDED" : "VERTICALITY_UNOBSERVABLE";
  }

  if (residual > config_.height_tolerance_m) {
    return make_failed(
      "O_slot", residual, config_.height_tolerance_m, payload, "LAYER_SPACING_MISMATCH");
  }
  return make_accepted("O_slot", residual, config_.height_tolerance_m, payload);
}

// ===========================================================================
// O_hole
// ===========================================================================
HoleOperator::HoleOperator(const common::config::HoleOperatorConfig & config)
: config_(config)
{
}

const common::config::HoleOperatorConfig & HoleOperator::config() const
{
  return config_;
}

double HoleOperator::radius_m() const
{
  return common::rules::FIELD.central_base_hole_radius_m();
}

OperatorResult HoleOperator::fit(
  const std::vector<common::Vec3> & roi_points, std::optional<double> view_angle_deg) const
{
  common::ViewRequirement required_view;
  required_view.name = "O_hole";
  required_view.max_view_angle_deg = config_.max_view_angle_deg;
  if (required_view.observable(view_angle_deg, 0, 0) != common::TruthValue::TRUE) {
    return make_unknown(
      "O_hole", "VIEW_UNSATISFIED",
      "座孔深≥60 mm（V3 下界），必须腕部近垂直俯视（γ≤" + format_fixed(config_.max_view_angle_deg, 0) +
        "°）；γ=" + (view_angle_deg.has_value() ? format_fixed(*view_angle_deg, 1) : std::string("None")));
  }
  if (static_cast<int>(roi_points.size()) < config_.min_points) {
    return make_unknown(
      "O_hole", "INSUFFICIENT_RIM", "孔口点仅 " + std::to_string(roi_points.size()));
  }

  const common::geometry::CircleFit circle_fit = common::geometry::fit_circle_ransac(
    roi_points, radius_m(), config_.radius_tolerance_m, config_.distance_threshold_m, 200, 0.30);
  if (!circle_fit.circle.has_value()) {
    return make_unknown(
      "O_hole", "CIRCLE_NOT_FOUND",
      "未找到半径≈90 mm 的圆，可能被五色石遮挡或视角太斜");
  }

  const std::size_t total = std::max<std::size_t>(roi_points.size(), 1);
  const double inlier_ratio =
    static_cast<double>(detail::count_inliers(circle_fit.inliers)) / static_cast<double>(total);

  OperatorPayload payload;
  payload.center = circle_fit.circle->center;
  payload.radius_m = circle_fit.circle->radius;
  payload.inlier_ratio = inlier_ratio;
  payload.circle_rms_m = circle_fit.circle->rms;
  payload.point_count = static_cast<int>(roi_points.size());

  const double residual =
    std::max(circle_fit.circle->rms, std::fabs(circle_fit.circle->radius - radius_m()));
  const double limit = std::max(config_.circle_rms_max_m, config_.radius_tolerance_m);
  if (residual > limit) {
    return make_failed("O_hole", residual, limit, payload, "HOLE_GEOMETRY_OUT_OF_TOLERANCE");
  }
  return make_accepted("O_hole", residual, limit, payload);
}

// ===========================================================================
// O_ball
// ===========================================================================
BallOperator::BallOperator(const common::config::BallOperatorConfig & config)
: config_(config)
{
}

const common::config::BallOperatorConfig & BallOperator::config() const
{
  return config_;
}

double BallOperator::radius_m() const
{
  return common::rules::STONE_DIAMETER_M / 2.0;
}

OperatorResult BallOperator::fit(const std::vector<common::Vec3> & roi_points) const
{
  if (static_cast<int>(roi_points.size()) < config_.min_points) {
    return make_unknown(
      "O_ball", "INSUFFICIENT_SURFACE",
      "球面点仅 " + std::to_string(roi_points.size()) + "，球冠可见比例不足");
  }

  const common::geometry::SphereFit sphere_fit = common::geometry::fit_sphere_ransac(
    roi_points, radius_m(), config_.radius_tolerance_m, 200, config_.min_inlier_ratio);
  if (!sphere_fit.sphere.has_value()) {
    return make_unknown(
      "O_ball", "SPHERE_NOT_FOUND",
      "未找到 R≈105 mm 的球：可能被遮挡、高反光或球冠可见不足 40%");
  }

  const common::geometry::Sphere & sphere = *sphere_fit.sphere;
  OperatorPayload payload;
  payload.center = sphere.center;
  payload.radius_m = sphere.radius;
  payload.inlier_ratio = sphere.inlier_ratio;
  payload.sphere_rms_m = sphere.rms;
  payload.point_count = static_cast<int>(roi_points.size());

  const double radial_error = std::fabs(sphere.radius - radius_m());
  // 合格判据：内点比例够 + 半径落在中误差带内（2 倍容差，给真机噪声留余量）。
  const double radial_limit = config_.radius_tolerance_m * 2.0;
  if (sphere.inlier_ratio < config_.min_inlier_ratio || radial_error > radial_limit) {
    return make_failed(
      "O_ball", std::max(radial_error, 1.0 - sphere.inlier_ratio),
      std::max(radial_limit, 1.0 - config_.min_inlier_ratio), payload, "SPHERE_QUALITY_INSUFFICIENT");
  }
  return make_accepted("O_ball", radial_error, radial_limit, payload);
}

// ===========================================================================
// O_logo
// ===========================================================================
LogoOperator::LogoOperator(const common::config::LogoOperatorConfig & config)
: config_(config)
{
}

const common::config::LogoOperatorConfig & LogoOperator::config() const
{
  return config_;
}

OperatorResult LogoOperator::validate(
  const std::string & logo_name, const std::optional<common::Pose3> & pose,
  std::optional<double> score, std::optional<double> observation_age_ms) const
{
  if (!pose.has_value() || !score.has_value() || !std::isfinite(*score) ||
    !observation_age_ms.has_value() || !std::isfinite(*observation_age_ms))
  {
    // 目标不可见/没有距离 -> UNKNOWN；绝不能把"没看见"误报为"定位错误"。
    return make_unknown("O_logo", "LOGO_NOT_LOCALIZABLE", "Logo 不可见、无距离或质量字段无效");
  }
  if (*observation_age_ms < 0.0 || *observation_age_ms > config_.max_age_ms) {
    return make_unknown("O_logo", "LOGO_STALE", "LogoOffset 已过期，拒绝使用上一帧位置");
  }
  if (*score < 0.0 || *score > 1.0) {
    return make_unknown("O_logo", "LOGO_SCORE_INVALID", "Logo 置信度不在 [0,1]");
  }

  OperatorPayload payload;
  payload.logo_name = logo_name;
  payload.pose = *pose;
  payload.logo_score = *score;
  payload.observation_age_ms = *observation_age_ms;

  const double residual = 1.0 - *score;
  const double limit = 1.0 - config_.min_score;
  if (*score < config_.min_score) {
    return make_failed("O_logo", residual, limit, payload, "LOGO_SCORE_BELOW_THRESHOLD");
  }
  // Logo 的尺度测距与方位只给 L2：禁止把 bbox 中心当作精放用的 6D 姿态。
  return make_accepted("O_logo", residual, limit, payload, common::SourceLevel::L2_SINGLE_3D);
}
}  // namespace nvwa::perception
