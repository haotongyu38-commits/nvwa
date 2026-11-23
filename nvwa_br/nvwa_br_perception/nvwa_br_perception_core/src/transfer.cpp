#include "nvwa_br_perception_core/transfer.hpp"
#include "nvwa_br_perception_core/top_face.hpp"

#include <cmath>
#include <string>

#include "nvwa_facts/geometry.hpp"
#include "nvwa_facts/rules.hpp"
#include "nvwa_br_perception_core/detail.hpp"

namespace nvwa::perception
{
  namespace
  {
    constexpr double kTopBandRmsMaxM = 0.010;

    constexpr double kTopBandM = 0.012;
  } // namespace

  TransferOperator::TransferOperator(
      const common::config::TransferOperatorConfig &config, const BoxOperator &box,
      const TopFaceOperator &top_face)
      : config_(config),
        box_(box),
        top_face_(top_face),
        heavy_edge_(common::rules::FOUNDATION.max_edge_m()),
        top_edge_(common::rules::TOP.max_edge_m())
  {
    // 350 与 200 的间距是 150 mm；取 12%（18 mm）做判类容差。
    // 为什么不是 10%：实测一次 350 件在 1.1 m 处、被夹爪压住一角时顶面长边会短
    // 12 mm，10%（15 mm）刚好卡在边界上，会偶发派发到 O_top 那条路上去。
    size_tolerance_ = (heavy_edge_ - top_edge_) * 0.12;
  }

  const common::config::TransferOperatorConfig &TransferOperator::config() const
  {
    return config_;
  }

  std::optional<double> TransferOperator::measure_top_edge(
      const std::vector<common::Vec3> &points) const
  {
    const std::optional<TopBandGeometry> band = measure_top_band(points);
    if (!band.has_value())
    {
      return std::nullopt;
    }
    return band->edge;
  }

  std::optional<TransferOperator::TopBandGeometry> TransferOperator::measure_top_band(
      const std::vector<common::Vec3> &points) const
  {
    if (points.size() < 12)
    {
      return std::nullopt;
    }
    // 与 O_box 共用同一套顶面证据（见 nvwa_br_perception_core/top_face.hpp）：
    // 预分类和精分类必须用**同一份实测顶面**，不能各截各的带。
    TopFaceConfig face_config;
    face_config.band_m = kTopBandM;
    face_config.single_face_rms_m = kTopBandRmsMaxM;
    const TopFace top_face = select_top_face(points, face_config);
    if (!top_face.valid)
    {
      // TOP_FACE_UNOBSERVABLE / NO_POINTS / PLANE_DEGENERATE：量不出就不量，
      // 交给上层保持 UNKNOWN，绝不编一个尺寸出来。
      return std::nullopt;
    }
    std::vector<common::Vec3> band = top_face.points;
    if (band.size() < 8)
    {
      return std::nullopt;
    }
    const std::pair<common::geometry::Plane, double> fit = common::geometry::fit_plane_pca(band);
    if (!(fit.second <= kTopBandRmsMaxM))
    {
      // 太散（或退化时 fit.second = inf）：这条带里混了两个不同高度的面，量不出边长。
      return std::nullopt;
    }
    const common::geometry::MinAreaRect rect =
        common::geometry::minimum_area_rect(detail::to_plane_points(band));
    TopBandGeometry geometry;
    geometry.edge = rect.long_edge();
    geometry.short_edge = rect.short_edge();
    geometry.top_center = detail::centroid(band);
    geometry.plane_rms_m = fit.second;
    return geometry;
  }

  std::pair<OperatorResult, std::optional<common::PieceObservation>> TransferOperator::analyze(
      const PieceCandidate &candidate, std::optional<common::TeamColor> target_color) const
  {
    if (static_cast<int>(candidate.points.size()) < box_.config().min_points)
    {
      // 点太少最常见的原因是 2D 框与 3D 点没有对齐（分辨率/内参不一致），
      // 其次是目标被夹爪或邻件遮挡。两种情况都该"换视角重测"而不是硬算。
      return {
          make_unknown(
              "O_transfer", "INSUFFICIENT_DEPTH",
              "候选 " + candidate.slot_id + " 仅 " + std::to_string(candidate.points.size()) +
                  " 点：先检查 2D/3D 对齐，再考虑换视角"),
          std::nullopt};
    }

    const std::optional<double> measured_edge = measure_top_edge(candidate.points);
    if (!measured_edge.has_value())
    {
      return {
          make_unknown("O_transfer", "TOP_FACE_NOT_VISIBLE", "顶面无法拟合（可能被夹爪/邻件遮挡）"),
          std::nullopt};
    }

    if (std::fabs(*measured_edge - heavy_edge_) <= size_tolerance_)
    {
      return analyze_heavy(candidate);
    }
    if (std::fabs(*measured_edge - top_edge_) <= size_tolerance_)
    {
      // 200 mm 件：无颜色探针时先走"初识别"（只给尺寸/位置/朝向 UNKNOWN），
      // 有颜色探针才走完整六面分类。两者都返回 TOP_200 事实，确保观察链不断。
      if (!candidate.color_probe)
      {
        return analyze_top_coarse(candidate);
      }
      return analyze_top(candidate, target_color);
    }
    return {
        make_unknown(
            "O_transfer", "AMBIGUOUS_SIZE",
            "顶面长边 " + std::to_string(*measured_edge) +
                " m 既不像 350（术语 11/12）也不像 200（术语 13）：可能是两件粘连或多件堆叠，"
                "需要换视角/换槽位"),
        std::nullopt};
  }

  std::pair<OperatorResult, std::optional<common::PieceObservation>> TransferOperator::analyze_heavy(
      const PieceCandidate &candidate) const
  {
    const OperatorResult result =
        box_.fit(candidate.points, candidate.view_angle_deg, candidate.top_pixels, candidate.color);
    if (!result.ok())
    {
      // FALSE（尺寸超差）与 UNKNOWN（看不清）都不落事实：前者由 pipeline 的
      // FALSE 分支负责报警，后者由 LOW_CONFIDENCE 覆盖。
      return {result, std::nullopt};
    }

    common::PieceObservation observation;
    observation.id = candidate.slot_id;
    observation.kind = common::PieceKind::HEAVY_350;
    observation.color = candidate.color;
    // 350 件是纯色立方，不存在"混色面"问题：up_face 恒 UNKNOWN，
    // 消费方若按 up_face 判断归属会自然落到"不适用"分支。
    observation.up_face = common::UpFace::UNKNOWN;
    observation.pose = common::Pose3{
        result.payload.center.value_or(common::Vec3{}),
        result.payload.roll_rad.value_or(0.0),
        result.payload.pitch_rad.value_or(0.0),
        result.payload.yaw_normalized_rad.value_or(0.0),
        "base_link"};
    observation.top_pose = common::Pose3{
        result.payload.top_center.value_or(common::Vec3{}), 0.0, 0.0,
        result.payload.yaw_normalized_rad.value_or(0.0), "base_link"};
    observation.dimensions = common::Dimensions{heavy_edge_, heavy_edge_, heavy_edge_};
    observation.confidence = result.confidence();
    observation.point_count = result.payload.point_count;
    observation.source_level = result.source_level();
    observation.stamp_s = candidate.stamp_s;
    observation.slot_group = "transfer";
    observation.image_bbox = candidate.image_bbox;
    observation.stack_index = result.payload.stack_index;
    observation.residual = result.residual();
    return {result, observation};
  }

  std::pair<OperatorResult, std::optional<common::PieceObservation>> TransferOperator::analyze_top(
      const PieceCandidate &candidate, std::optional<common::TeamColor> target_color) const
  {
    const OperatorResult result = top_face_.analyze(
        candidate.points, candidate.view_angle_deg, candidate.color_probe, target_color);
    if (!result.ok())
    {
      return {result, std::nullopt};
    }

    const std::vector<common::FaceObservation> &faces = result.payload.faces;
    const common::UpFace up = result.payload.up_face.value_or(common::UpFace::UNKNOWN);
    // 朝上的面 = 法向与重力方向夹角最小的那个面。faces 非空由 O_top 的
    // min_visible_faces 检查保证，这里仍取 first 兜底以免空容器 UB。
    std::size_t up_index = 0;
    for (std::size_t index = 1; index < faces.size(); ++index)
    {
      if (faces[index].normal.dot(common::Z_AXIS) > faces[up_index].normal.dot(common::Z_AXIS))
      {
        up_index = index;
      }
    }
    const common::FaceObservation up_face_obs = faces[up_index];

    common::PieceObservation observation;
    observation.id = candidate.slot_id;
    observation.kind = common::PieceKind::TOP_200;
    // 颜色取"朝上纯色面的颜色"；朝上半红半蓝时退回 2D 阶段的颜色（此时该颜色
    // **不参与 3.5.6 的归属**，只作为 tracking 的属性记录）。
    observation.color =
        common::usable_for_scoring(up) ? common::up_face_color(up) : candidate.color;
    observation.up_face = up;
    observation.pose = common::Pose3{
        up_face_obs.centroid - common::Vec3(0.0, 0.0, top_edge_ / 2.0), 0.0, 0.0, 0.0, "base_link"};
    observation.top_pose = common::Pose3{up_face_obs.centroid, 0.0, 0.0, 0.0, "base_link"};
    observation.dimensions = common::Dimensions{top_edge_, top_edge_, top_edge_};
    // 置信度取"几何置信度"与"朝上面颜色置信度 + 0.2"的较小者：
    // 颜色统计再好也不能超过几何能给的把握；反之亦然。
    observation.confidence = std::min(result.confidence(), up_face_obs.color_confidence + 0.2);
    int total_points = 0;
    for (const common::FaceObservation &face : faces)
    {
      total_points += face.point_count;
    }
    observation.point_count = total_points;
    observation.source_level = result.source_level();
    observation.stamp_s = candidate.stamp_s;
    observation.slot_group = "transfer";
    observation.image_bbox = candidate.image_bbox;
    observation.stack_index = 0;
    observation.flip = result.payload.flip;
    observation.residual = result.residual();
    return {result, observation};
  }

  std::pair<OperatorResult, std::optional<common::PieceObservation>> TransferOperator::analyze_top_coarse(
      const PieceCandidate &candidate) const
  {
    // 200 mm 件初识别：没有颜色探针，只量尺寸/位置，朝向显式 UNKNOWN。
    // 这是 P0 修正 —— 旧实现在这里直接 NO_COLOR_SOURCE 弃权，导致 TOP_200 候选
    // 根本进不了 piece_cache_，后续 observe_top 永远找不到目标。
    const std::optional<TopBandGeometry> band = measure_top_band(candidate.points);
    if (!band.has_value())
    {
      return {
          make_unknown("O_transfer", "TOP_FACE_NOT_VISIBLE", "顶面无法拟合（可能被夹爪/邻件遮挡）"),
          std::nullopt};
    }
    // 顶面长边还要复核一次 ≈200：measure_top_band 返回的是拟合值，件型派发依赖它。
    // 同时要求短边也 ≈200：正方形顶面两向都应是 200。只卡长边会让"一条 200 mm 的点线"
    // （退化）误判成塔顶。
    if (std::fabs(band->edge - top_edge_) > size_tolerance_ ||
        std::fabs(band->short_edge - top_edge_) > size_tolerance_)
    {
      return {
          make_unknown(
              "O_transfer", "AMBIGUOUS_SIZE",
              "顶面长/短边 " + std::to_string(band->edge) + "/" + std::to_string(band->short_edge) +
                  " m 不像是 200（术语 13）"),
          std::nullopt};
    }

    common::PieceObservation observation;
    observation.id = candidate.slot_id;
    observation.kind = common::PieceKind::TOP_200;
    // 朝向未知：颜色不能猜，flip 也不给（方向未知绝不执行翻转）。
    observation.color = candidate.color;
    observation.up_face = common::UpFace::UNKNOWN;
    observation.pose = common::Pose3{
        band->top_center - common::Vec3(0.0, 0.0, top_edge_ / 2.0), 0.0, 0.0, 0.0, "base_link"};
    observation.top_pose = common::Pose3{band->top_center, 0.0, 0.0, 0.0, "base_link"};
    observation.dimensions = common::Dimensions{top_edge_, top_edge_, top_edge_};
    // 置信度：只按顶面平面残差给，且上限压到 0.5 —— 没有朝向证据，不能报高置信。
    const common::FitQuality quality = common::FitQuality::from_residual(
        band->plane_rms_m, kTopBandRmsMaxM, common::SourceLevel::L2_SINGLE_3D);
    observation.confidence = std::min(0.5, quality.confidence);
    observation.point_count = static_cast<int>(candidate.points.size());
    observation.source_level = common::SourceLevel::L2_SINGLE_3D;
    observation.stamp_s = candidate.stamp_s;
    observation.slot_group = "transfer";
    observation.image_bbox = candidate.image_bbox;
    observation.stack_index = 0;
    observation.residual = band->plane_rms_m;

    // 结果本身是"候选已建立但朝向未测"：用 make_accepted 但来源等级 L2、置信度打折，
    // 让 pipeline 落一条 TOP_200/UNKNOWN_FACE 事实，供后续 TOP 精测关联。
    OperatorPayload payload;
    payload.kind = common::PieceKind::TOP_200;
    payload.up_face = common::UpFace::UNKNOWN;
    payload.center = observation.pose.position;
    payload.top_center = observation.top_pose.position;
    payload.edge_m = std::array<double, 2>{{top_edge_, top_edge_}};
    payload.point_count = observation.point_count;
    OperatorResult result = make_accepted(
        "O_transfer", band->plane_rms_m, kTopBandRmsMaxM, payload, common::SourceLevel::L2_SINGLE_3D);
    result.quality->confidence = observation.confidence;
    return {result, observation};
  }

  std::string piece_state_label(const common::PieceObservation &observation)
  {
    if (observation.kind == common::PieceKind::HEAVY_350)
    {
      std::string suffix = "UNKNOWN_COLOR";
      if (observation.color == common::TeamColor::RED)
      {
        suffix = "RED";
      }
      else if (observation.color == common::TeamColor::BLUE)
      {
        suffix = "BLUE";
      }
      return "350_" + suffix;
    }
    std::string suffix = "UNKNOWN_FACE";
    switch (observation.up_face)
    {
    case common::UpFace::PURE_RED:
      suffix = "PURE_RED";
      break;
    case common::UpFace::PURE_BLUE:
      suffix = "PURE_BLUE";
      break;
    case common::UpFace::MIXED:
      suffix = "MIXED";
      break;
    case common::UpFace::UNKNOWN:
      break;
    }
    return "200_" + suffix;
  }
} // namespace nvwa::perception
