#include "meic_vision_core/cuboid.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include <opencv2/imgproc.hpp>

#include "meic_vision_common/geometry.hpp"
#include "meic_vision_common/rules.hpp"
#include "meic_vision_core/detail.hpp"

namespace meic_vision_core
{
  namespace
  {
    constexpr double kPi = 3.14159265358979323846;

    bool solve3(
        const std::array<std::array<double, 3>, 3> &a, const std::array<double, 3> &b,
        std::array<double, 3> *out)
    {
      std::array<std::array<double, 3>, 3> m = a;
      std::array<double, 3> rhs = b;
      for (int column = 0; column < 3; ++column)
      {
        int pivot = column;
        double best = std::fabs(m[column][column]);
        for (int row = column + 1; row < 3; ++row)
        {
          if (std::fabs(m[row][column]) > best)
          {
            best = std::fabs(m[row][column]);
            pivot = row;
          }
        }
        if (best < 1e-12)
        {
          return false;
        }
        if (pivot != column)
        {
          std::swap(m[pivot], m[column]);
          std::swap(rhs[pivot], rhs[column]);
        }
        const double scale = m[column][column];
        for (int j = column; j < 3; ++j)
        {
          m[column][j] /= scale;
        }
        rhs[column] /= scale;
        for (int row = column + 1; row < 3; ++row)
        {
          const double factor = m[row][column];
          for (int j = column; j < 3; ++j)
          {
            m[row][j] -= factor * m[column][j];
          }
          rhs[row] -= factor * rhs[column];
        }
      }
      std::array<double, 3> solution{{0.0, 0.0, 0.0}};
      for (int row = 2; row >= 0; --row)
      {
        double value = rhs[row];
        for (int j = row + 1; j < 3; ++j)
        {
          value -= m[row][j] * solution[j];
        }
        solution[row] = value;
      }
      *out = solution;
      return true;
    }

    double normalize_line_angle_deg(double angle_deg)
    {
      double a = std::fmod(angle_deg, 180.0);
      if (a < 0.0)
      {
        a += 180.0;
      }
      return a;
    }

  } // namespace

  // ---------------------------------------------------------------------------
  // 2D 棱线候选
  // ---------------------------------------------------------------------------
  std::vector<Edge2D> extract_edges_2d(
      const cv::Mat &gray, const std::array<int, 4> &roi, const CuboidOperatorConfig &config)
  {
    std::vector<Edge2D> edges;
    if (gray.empty())
    {
      return edges;
    }
    cv::Mat work;
    if (gray.channels() == 3)
    {
      cv::cvtColor(gray, work, cv::COLOR_BGR2GRAY);
    }
    else if (gray.channels() == 4)
    {
      cv::cvtColor(gray, work, cv::COLOR_BGRA2GRAY);
    }
    else
    {
      work = gray;
    }

    cv::Mat canny;
    cv::Canny(work, canny, config.canny_low, config.canny_high);

    // LSD：比 HoughLinesP 更适合"方块棱线"，它输出线段端点而非无限直线，且对
    // 短边（200 mm 塔顶在 1 m 处约 90 px）的召回更好。OpenCV 4.x 已并入 imgproc。
    cv::Ptr<cv::LineSegmentDetector> lsd = cv::createLineSegmentDetector(cv::LSD_REFINE_STD);
    std::vector<cv::Vec4f> lines;
    lsd->detect(canny, lines);

    const double margin = 6.0; // 端点允许略微超出 ROI（去畸变/对齐差一两个像素）
    for (const cv::Vec4f &line : lines)
    {
      const double u0 = line[0];
      const double v0 = line[1];
      const double u1 = line[2];
      const double v1 = line[3];
      const double du = u1 - u0;
      const double dv = v1 - v0;
      const double length = std::hypot(du, dv);
      if (length < config.min_edge_length_px)
      {
        continue; // 过短：噪声/纹理线，不是方块棱线
      }
      // 两端点都必须落在 ROI 内（带余量）：方块区域外的背景棱线一律丢弃。
      const auto inside = [&](double u, double v)
      {
        return u >= roi[0] - margin && u <= roi[2] + margin && v >= roi[1] - margin &&
               v <= roi[3] + margin;
      };
      if (!inside(u0, v0) || !inside(u1, v1))
      {
        continue;
      }
      Edge2D edge;
      edge.u0 = u0;
      edge.v0 = v0;
      edge.u1 = u1;
      edge.v1 = v1;
      edge.length_px = length;
      edge.angle_deg = normalize_line_angle_deg(std::atan2(dv, du) * 180.0 / kPi);
      // 像素长归一：200 px 视为满分。过长的线（可能是塔轮廓/地面接缝）不额外加分。
      edge.confidence = std::min(1.0, length / 200.0);
      edges.push_back(edge);
    }
    std::sort(edges.begin(), edges.end(), [](const Edge2D &left, const Edge2D &right)
              { return left.length_px > right.length_px; });
    return edges;
  }

  // ---------------------------------------------------------------------------
  // 3D 棱线恢复
  // ---------------------------------------------------------------------------
  std::optional<common::CuboidEdge3D> recover_edge_3d(
      const Edge2D &edge, const DepthSampler &sampler, const CuboidOperatorConfig &config)
  {
    if (!sampler)
    {
      return std::nullopt;
    }
    const double du = edge.u1 - edge.u0;
    const double dv = edge.v1 - edge.v0;
    const double length = std::hypot(du, dv);
    if (length < 1e-6)
    {
      return std::nullopt;
    }
    const double tu = du / length;
    const double tv = dv / length;
    const double nu = -tv; // 垂直方向
    const double nv = tu;

    std::vector<common::Vec3> left;
    std::vector<common::Vec3> right;
    const int steps = std::max(4, static_cast<int>(length / 4.0));
    for (int step = 0; step <= steps; ++step)
    {
      const double f = static_cast<double>(step) / static_cast<double>(steps);
      const double su = edge.u0 + tu * length * f;
      const double sv = edge.v0 + tv * length * f;
      for (int k = 1; k <= 3; ++k)
      {
        const double offset = config.side_offset_px * static_cast<double>(k);
        const auto sample = [&](double u, double v, std::vector<common::Vec3> &out)
        {
          const auto point = sampler(u, v);
          if (point.has_value())
          {
            out.push_back(*point);
          }
        };
        sample(su - nu * offset, sv - nv * offset, left);
        sample(su + nu * offset, sv + nv * offset, right);
      }
    }

    if (static_cast<int>(left.size()) < config.min_points_per_plane ||
        static_cast<int>(right.size()) < config.min_points_per_plane)
    {
      return std::nullopt; // 单面/无深度：该棱线不可观测
    }

    const std::pair<common::geometry::Plane, double> fit_left =
        common::geometry::fit_plane_pca(left);
    const std::pair<common::geometry::Plane, double> fit_right =
        common::geometry::fit_plane_pca(right);
    const double rms = std::max(fit_left.second, fit_right.second);
    if (!(rms <= config.plane_rms_max_m))
    {
      return std::nullopt; // 两侧平面拟合太散，交线不可靠
    }

    // 两侧平面不能近平行：平行时交线对噪声极敏感（几何上无法唯一确定）。
    const double angle = fit_left.first.normal.angle_to_deg(fit_right.first.normal);
    if (angle < config.min_plane_angle_deg || angle > 180.0 - config.min_plane_angle_deg)
    {
      return std::nullopt;
    }

    // 交线方向 = n1 x n2。
    common::Vec3 direction = fit_left.first.normal.cross(fit_right.first.normal);
    const double dir_norm = direction.norm();
    if (dir_norm < 1e-12)
    {
      return std::nullopt;
    }
    direction = direction.scale(1.0 / dir_norm);

    // 交线上一点：满足两平面方程 n1·p = -d1、n2·p = -d2，且与 direction 垂直
    // （取离原点最近的点，保证解唯一、数值稳）。
    const std::array<std::array<double, 3>, 3> matrix{{
        {{fit_left.first.normal.x, fit_left.first.normal.y, fit_left.first.normal.z}},
        {{fit_right.first.normal.x, fit_right.first.normal.y, fit_right.first.normal.z}},
        {{direction.x, direction.y, direction.z}},
    }};
    const std::array<double, 3> rhs{{
        -fit_left.first.offset,
        -fit_right.first.offset,
        0.0,
    }};
    std::array<double, 3> origin_arr{{0.0, 0.0, 0.0}};
    if (!solve3(matrix, rhs, &origin_arr))
    {
      return std::nullopt;
    }
    const common::Vec3 origin(origin_arr[0], origin_arr[1], origin_arr[2]);

    // 端点：把两侧采样点投影到交线上，取沿 direction 的最远范围。
    double min_t = std::numeric_limits<double>::max();
    double max_t = std::numeric_limits<double>::lowest();
    for (const common::Vec3 &point : left)
    {
      const double t = (point - origin).dot(direction);
      min_t = std::min(min_t, t);
      max_t = std::max(max_t, t);
    }
    for (const common::Vec3 &point : right)
    {
      const double t = (point - origin).dot(direction);
      min_t = std::min(min_t, t);
      max_t = std::max(max_t, t);
    }
    if (!(max_t > min_t))
    {
      return std::nullopt;
    }

    common::CuboidEdge3D edge3d;
    edge3d.start = origin + direction.scale(min_t);
    edge3d.end = origin + direction.scale(max_t);
    edge3d.length_m = max_t - min_t;
    edge3d.observable = true;
    // 置信度：两侧平面残差越大越低（exp(-(rms/limit)²)）。
    const double ratio = rms / config.plane_rms_max_m;
    edge3d.confidence = std::exp(-(ratio * ratio));
    return edge3d;
  }

  // ---------------------------------------------------------------------------
  // OBB 棱线编号（M9）
  // ---------------------------------------------------------------------------
  namespace
  {
    std::array<common::Vec3, 3> obb_axes(const common::Pose3 &pose)
    {
      const double c = std::cos(pose.yaw);
      const double s = std::sin(pose.yaw);
      return {{
          common::Vec3{c, s, 0.0},    // x'
          common::Vec3{-s, c, 0.0},   // y'
          common::Vec3{0.0, 0.0, 1.0} // z'
      }};
    }

    double point_to_line_distance(
        const common::Vec3 &point, const common::Vec3 &start, const common::Vec3 &direction)
    {
      const common::Vec3 delta = point - start;
      const common::Vec3 perpendicular = delta - direction.scale(delta.dot(direction));
      return perpendicular.norm();
    }

  } // namespace

  ObbEdgeIndex obb_edge(int index, const common::Dimensions &dimensions)
  {
    ObbEdgeIndex edge;
    if (index < 0 || index >= 12)
    {
      edge.direction_axis = -1;
      return edge;
    }
    const double hx = dimensions.length / 2.0;
    const double hy = dimensions.width / 2.0;
    const double hz = dimensions.height / 2.0;
    const auto make = [](double x0, double y0, double z0, double x1, double y1, double z1,
                         int axis)
    {
      ObbEdgeIndex out;
      out.local_start = common::Vec3{x0, y0, z0};
      out.local_end = common::Vec3{x1, y1, z1};
      out.direction_axis = axis;
      return out;
    };
    switch (index)
    {
    case 0:
      return make(-hx, hy, hz, hx, hy, hz, 0); // 顶面 y=+
    case 1:
      return make(hx, hy, hz, hx, -hy, hz, 1); // 顶面 x=+
    case 2:
      return make(hx, -hy, hz, -hx, -hy, hz, 0); // 顶面 y=-
    case 3:
      return make(-hx, -hy, hz, -hx, hy, hz, 1); // 顶面 x=-
    case 4:
      return make(-hx, hy, -hz, hx, hy, -hz, 0); // 底面 y=+
    case 5:
      return make(hx, hy, -hz, hx, -hy, -hz, 1); // 底面 x=+
    case 6:
      return make(hx, -hy, -hz, -hx, -hy, -hz, 0); // 底面 y=-
    case 7:
      return make(-hx, -hy, -hz, -hx, hy, -hz, 1); // 底面 x=-
    case 8:
      return make(hx, hy, -hz, hx, hy, hz, 2); // 竖直棱 (+,+)
    case 9:
      return make(hx, -hy, -hz, hx, -hy, hz, 2); // 竖直棱 (+,-)
    case 10:
      return make(-hx, -hy, -hz, -hx, -hy, hz, 2); // 竖直棱 (-,-)
    case 11:
      return make(-hx, hy, -hz, -hx, hy, hz, 2); // 竖直棱 (-,+)
    default:
      return make(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1);
    }
  }

  common::Vec3 obb_local_to_base(const common::Vec3 &local, const common::Pose3 &pose)
  {
    const std::array<common::Vec3, 3> axes = obb_axes(pose);
    return pose.position + axes[0].scale(local.x) + axes[1].scale(local.y) +
           axes[2].scale(local.z);
  }

  int obb_edges_touching_faces(const std::vector<std::string> &visible_faces)
  {
    // 只做几何上界统计：一条棱线至少有 1 个端点相邻面可见才算"可能可见"。
    // 备注：真正的可见性由深度采样决定（recover_edge_3d 返回 nullopt 即不可见），
    // 这个计数只进日志/诊断，不参与任何合格判定。
    const bool top = std::find(visible_faces.begin(), visible_faces.end(), "+Z") != visible_faces.end();
    const bool bottom =
        std::find(visible_faces.begin(), visible_faces.end(), "-Z") != visible_faces.end();
    int count = 0;
    // 竖直棱：任一端点相邻的面可见即可（顶面可见时，四条竖直棱的上端点都可见）。
    if (top || bottom)
    {
      count += 4;
    }
    // 水平棱：需要它所在的那个面可见。
    if (top)
    {
      count += 4;
    }
    if (bottom)
    {
      count += 4;
    }
    // 侧面（+X/-X/+Y/-Y）上的棱线不改变计数：它们与顶/底棱线重合。
    return count;
  }

  // ---------------------------------------------------------------------------
  // 棱线 -> OBB 身份
  // ---------------------------------------------------------------------------
  bool assign_edge_to_obb(
      common::CuboidEdge3D &edge, const common::Pose3 &pose, const common::Dimensions &dimensions,
      const CuboidOperatorConfig &config)
  {
    const common::Vec3 span = edge.end - edge.start;
    const double length = span.norm();
    if (!(length > 1e-6))
    {
      edge.reason = "EDGE_DEGENERATE";
      return false;
    }
    const common::Vec3 direction = span.scale(1.0 / length);
    const std::array<common::Vec3, 3> axes = obb_axes(pose);

    // 方向分类：与重力轴近平行 -> 竖直棱；否则按与 x'/y' 的投影大小定水平方向。
    // 20° 的来历与 recover_edge_3d 的 min_plane_angle_deg 同源：更小的夹角意味着
    // 这条"棱线"其实是一条斜线的数值噪声，分类结果不可信。
    const double vertical_dot = std::fabs(direction.dot(common::Z_AXIS));
    int axis = -1;
    if (vertical_dot >= std::cos(20.0 * kPi / 180.0))
    {
      axis = 2;
    }
    else
    {
      axis = std::fabs(direction.dot(axes[0])) >= std::fabs(direction.dot(axes[1])) ? 0 : 1;
    }

    // 在该方向类别的理想棱线里取"观测棱线到其支撑直线距离"最小的一条。
    int best_index = -1;
    double best_residual = std::numeric_limits<double>::max();
    const common::Vec3 midpoint = edge.start + span.scale(0.5);
    for (int index = 0; index < 12; ++index)
    {
      const ObbEdgeIndex ideal = obb_edge(index, dimensions);
      if (ideal.direction_axis != axis)
      {
        continue;
      }
      const common::Vec3 ideal_start = obb_local_to_base(ideal.local_start, pose);
      const common::Vec3 ideal_end = obb_local_to_base(ideal.local_end, pose);
      common::Vec3 ideal_direction = ideal_end - ideal_start;
      const double ideal_length = ideal_direction.norm();
      if (!(ideal_length > 1e-9))
      {
        continue;
      }
      ideal_direction = ideal_direction.scale(1.0 / ideal_length);
      // 判据用**中点**到理想直线的距离：观测棱线可能只看到一段，
      // 端点落在理想线段之外是"没看到"而不是"不属于这条棱"。
      const double residual = point_to_line_distance(midpoint, ideal_start, ideal_direction);
      if (residual < best_residual)
      {
        best_residual = residual;
        best_index = index;
      }
    }

    if (best_index < 0 || best_residual > config.edge_obb_tolerance_m)
    {
      // 关联不上：这条棱线是真的（深度解出来了），但它不属于这个 OBB 的任何一条棱。
      // 典型原因：邻件的棱线混进 ROI、或者中心估计本身就错了。
      edge.edge_index = -1;
      edge.direction_axis = -1;
      edge.side_sign = 0;
      edge.obb_residual_m = best_residual;
      edge.reason = best_index < 0 ? "OBB_AXIS_EMPTY" : "OBB_MISMATCH";
      return false;
    }

    // side_sign：水平棱给"垂直于自身方向的那一侧"的符号；竖直棱给 0（由 index 唯一确定）。
    int side_sign = 0;
    switch (best_index)
    {
    case 0:
    case 4:
      side_sign = 1;
      break; // y = +hy
    case 2:
    case 6:
      side_sign = -1;
      break; // y = -hy
    case 1:
    case 5:
      side_sign = 1;
      break; // x = +hx
    case 3:
    case 7:
      side_sign = -1;
      break; // x = -hx
    default:
      side_sign = 0;
      break;
    }
    edge.edge_index = best_index;
    edge.direction_axis = axis;
    edge.side_sign = side_sign;
    edge.obb_residual_m = best_residual;
    edge.observable = true;
    return true;
  }

  // ---------------------------------------------------------------------------
  // 单层方块位姿
  // ---------------------------------------------------------------------------
  namespace
  {
    struct AxisEstimate
    {
      double value = 0.0;
      double weight = 0.0;
      std::string source;
    };

    double weighted_mean(const std::vector<AxisEstimate> &estimates)
    {
      double sum = 0.0;
      double total = 0.0;
      for (const AxisEstimate &item : estimates)
      {
        sum += item.value * item.weight;
        total += item.weight;
      }
      return total > 1e-12 ? sum / total : 0.0;
    }

    double estimate_spread(const std::vector<AxisEstimate> &estimates, double mean)
    {
      if (estimates.size() < 2)
      {
        return std::numeric_limits<double>::quiet_NaN();
      }
      double total = 0.0;
      double squared = 0.0;
      for (const AxisEstimate &item : estimates)
      {
        total += item.weight;
        squared += item.weight * (item.value - mean) * (item.value - mean);
      }
      if (!(total > 1e-12))
      {
        return std::numeric_limits<double>::quiet_NaN();
      }
      return std::sqrt(squared / total);
    }

  } // namespace

  common::ObservedCuboid fit_cuboid(
      const std::vector<common::Vec3> &top_points, const std::vector<Edge2D> &edges,
      const DepthSampler &sampler, common::PieceKind kind, const CuboidOperatorConfig &config,
      double stamp_s, const std::string &cuboid_id)
  {
    common::ObservedCuboid cuboid;
    cuboid.kind = kind;
    cuboid.stamp_s = stamp_s;
    cuboid.frame_id = "base_link";

    const double edge_m = (kind == common::PieceKind::TOP_200)
                              ? common::rules::TOP.max_edge_m()
                              : common::rules::FOUNDATION.max_edge_m();
    // 规则里 350 件与 200 件都是立方体（350³ / 200³）。高度不另设参数：立方体的中心
    // 就是"顶面沿法向下来半个边长"，多一个独立高度参数就多一处可以写错的地方。
    cuboid.dimensions = common::Dimensions{edge_m, edge_m, edge_m};

    if (static_cast<int>(top_points.size()) < config.min_top_points)
    {
      cuboid.reason = "TOP_PLANE_UNOBSERVABLE";
      return cuboid; // valid=false
    }

    // 顶面平面：+Z 先验的 RANSAC，剔掉侧壁与离群点。
    const common::geometry::PlaneFit fit = common::geometry::fit_plane_ransac(
        top_points, config.plane_rms_max_m * 1.5, 120, common::Z_AXIS, 35.0, 0.12);
    if (!fit.plane.has_value() || fit.inliers.empty())
    {
      cuboid.reason = "TOP_PLANE_UNOBSERVABLE";
      return cuboid;
    }

    common::Vec3 top_normal = fit.plane->normal;
    if (top_normal.dot(common::Z_AXIS) < 0.0)
    {
      top_normal = top_normal.scale(-1.0); // 统一朝上
    }

    // 顶面上的正交基（u, v）：**必须用平面自身的基**，不能把 x/y 直接当平面坐标 ——
    // 顶面有 1–2° 倾斜时，把点投到 xy 平面上会让最小面积矩形量出的边长按 1/cos(tilt)
    // 偏大，1° 就是 0.15 mm，2° 就够把 200 件量成 200.1 而与 350 类的判断边界打滑。
    common::Vec3 u_axis = common::Z_AXIS.cross(top_normal);
    if (u_axis.norm() < 1e-6)
    {
      u_axis = common::Vec3{1.0, 0.0, 0.0};
    }
    u_axis = u_axis.normalized();
    const common::Vec3 v_axis = top_normal.cross(u_axis).normalized();

    std::vector<common::Vec3> plane_points;
    plane_points.reserve(top_points.size());
    for (std::size_t index = 0; index < top_points.size(); ++index)
    {
      if (fit.inliers[index] != 0U)
      {
        plane_points.push_back(fit.plane->project(top_points[index]));
      }
    }
    if (static_cast<int>(plane_points.size()) < config.min_top_points)
    {
      cuboid.reason = "TOP_PLANE_UNOBSERVABLE";
      return cuboid;
    }

    // 所有局部 2D 运算都相对 plane_origin，避免 1 m 量级的绝对坐标进最小面积矩形
    // （叉积/面积量在 1e-1 尺度上更稳，也便于单测用人造坐标复现）。
    const common::Vec3 plane_origin = plane_points.front();
    std::vector<common::geometry::Point2D> local2d;
    local2d.reserve(plane_points.size());
    for (const common::Vec3 &point : plane_points)
    {
      const common::Vec3 delta = point - plane_origin;
      local2d.push_back(common::geometry::Point2D{{delta.dot(u_axis), delta.dot(v_axis)}});
    }

    const common::geometry::MinAreaRect rect = common::geometry::minimum_area_rect(local2d);
    const double measured_long = std::max(rect.length, rect.width);
    const double measured_short = std::min(rect.length, rect.width);
    cuboid.measured_edge_long_m = measured_long;
    cuboid.measured_edge_short_m = measured_short;
    cuboid.top_visible_ratio = rect.area / (edge_m * edge_m);

    // 可见度门控：轮廓都不是正方形了，还去反推中心就是把噪声当测量。
    if (!(measured_long > 0.0) || cuboid.top_visible_ratio < config.min_top_visible_ratio)
    {
      cuboid.reason = "TOP_EDGE_UNOBSERVABLE";
      return cuboid;
    }
    if (std::fabs(measured_long - edge_m) > config.max_edge_ratio_error * edge_m)
    {
      // 长边都不对：要么尺寸判类错了（把 350 当 200），要么 ROI 里混了别的东西。
      cuboid.reason = "TOP_EDGE_SIZE_MISMATCH";
      return cuboid;
    }

    // rect.yaw 是"长边方向"在 (u,v) 平面里的角度。把它还原成三维方向再取 yaw。
    const double cos_yaw = std::cos(rect.yaw);
    const double sin_yaw = std::sin(rect.yaw);
    const common::Vec3 x_axis =
        u_axis.scale(cos_yaw) + v_axis.scale(sin_yaw);                          // 沿长边（x'）
    const common::Vec3 y_axis = u_axis.scale(-sin_yaw) + v_axis.scale(cos_yaw); // 沿短边（y'）
    const double yaw_world = common::normalize_yaw_quarter_turn(std::atan2(x_axis.y, x_axis.x));

    // 把点投到 (x', y') 上：中心估计的两个自由度就在这两个轴上。
    std::vector<double> along_x;
    std::vector<double> along_y;
    along_x.reserve(local2d.size());
    along_y.reserve(local2d.size());
    for (const common::Vec3 &point : plane_points)
    {
      const common::Vec3 delta = point - plane_origin;
      along_x.push_back(delta.dot(x_axis));
      along_y.push_back(delta.dot(y_axis));
    }
    const auto extent = [](const std::vector<double> &values)
    {
      const auto result = std::minmax_element(values.begin(), values.end());
      return std::make_pair(*result.first, *result.second);
    };
    const std::pair<double, double> span_x = extent(along_x);
    const std::pair<double, double> span_y = extent(along_y);

    const double half = edge_m / 2.0;
    // 轮廓"钉住中心"的判据：该方向上的实测跨度≈已知边长，说明两条对边**都**看到了，
    // 中心 = 两端中值。跨度明显小于边长 -> 至少缺一条边，该方向中心不可由轮廓确定。
    const double full_tolerance = std::max(0.010, config.max_edge_ratio_error * edge_m);
    std::vector<AxisEstimate> estimates_x;
    std::vector<AxisEstimate> estimates_y;
    if (span_x.second - span_x.first >= edge_m - full_tolerance)
    {
      estimates_x.push_back(
          AxisEstimate{(span_x.first + span_x.second) / 2.0, 1.0, "TOP_CONTOUR_X"});
    }
    if (span_y.second - span_y.first >= edge_m - full_tolerance)
    {
      estimates_y.push_back(
          AxisEstimate{(span_y.first + span_y.second) / 2.0, 1.0, "TOP_CONTOUR_Y"});
    }
    // 顶面轮廓贡献了几个自由度（0/1/2）。后面用来判断"中心是否依赖棱线"。
    const int contour_constraints = static_cast<int>(estimates_x.size() + estimates_y.size());

    // 逐条恢复 3D 棱线并关联到 OBB。**用估计前的临时位姿**做关联：棱线关联只需要
    // yaw 与尺寸（都不依赖中心），中心的旋转对称性不会被这个顺序污染。
    common::Pose3 provisional_pose;
    provisional_pose.position = plane_points.front(); // 仅用于关联（关联不含平移）
    provisional_pose.yaw = yaw_world;
    provisional_pose.frame_id = "base_link";

    cuboid.edges_3d.clear();
    for (const Edge2D &edge : edges)
    {
      const auto recovered = recover_edge_3d(edge, sampler, config);
      if (!recovered.has_value())
      {
        continue; // 不可观测：不猜、不落盘
      }
      common::CuboidEdge3D item = *recovered;
      item.cuboid_id = cuboid_id;
      // 关联需要一个"大致对"的平移原点：判据是**棱线中点到理想直线的距离**，
      // 沿棱线方向平移、以及整条棱沿线外平移都不影响这个距离的一半分量，
      // 但**垂直于棱线的平移会**。用顶面内点质心减半高当原点：它被遮挡时会偏，
      // 但偏不过半个边长；而同类理想棱之间的间距正是半个边长，所以"最近的那条"
      // 仍然判得对。真正的中心在后面由轮廓 + 已关联棱线联合解出，不依赖此临时原点。
      common::Vec3 centroid;
      for (const common::Vec3 &point : plane_points)
      {
        centroid = centroid + point;
      }
      centroid = centroid.scale(1.0 / static_cast<double>(plane_points.size()));
      common::Pose3 assoc_pose = provisional_pose;
      assoc_pose.position = centroid - common::Vec3{0.0, 0.0, edge_m / 2.0};
      if (assign_edge_to_obb(item, assoc_pose, cuboid.dimensions, config))
      {
        cuboid.edges_3d.push_back(item);
      }
    }

    // 已关联棱线也能约束中心：竖直棱是"一个角"（同时钉住 x' 与 y'），
    // 顶面上的水平棱钉住一个坐标。这就是"用可见边线恢复中心"的那一半约束。
    for (const common::CuboidEdge3D &item : cuboid.edges_3d)
    {
      if (!item.observable || item.edge_index < 0)
      {
        continue;
      }
      const ObbEdgeIndex ideal = obb_edge(item.edge_index, cuboid.dimensions);
      if (ideal.direction_axis < 0)
      {
        continue;
      }
      const common::Vec3 midpoint = (item.start + item.end).scale(0.5);
      // 棱线中点相对平面原点的 (x', y') 坐标。
      const common::Vec3 delta = midpoint - plane_origin;
      const double mid_x = delta.dot(x_axis);
      const double mid_y = delta.dot(y_axis);
      // 理想棱线在局部系里的中点（相对方块中心）-> 反解方块中心在该轴上的坐标。
      const common::Vec3 ideal_midpoint =
          (ideal.local_start + ideal.local_end).scale(0.5);
      const double weight = std::max(0.2, item.confidence);
      if (ideal.direction_axis == 2)
      {
        // 竖直棱：同时给出 x' 与 y'（角点 = center ± half, ± half）。
        estimates_x.push_back(
            AxisEstimate{mid_x - ideal_midpoint.x, weight, "OBB_VERTICAL_EDGE"});
        estimates_y.push_back(
            AxisEstimate{mid_y - ideal_midpoint.y, weight, "OBB_VERTICAL_EDGE"});
      }
      else if (ideal.direction_axis == 0)
      {
        // 平行 x' 的棱：钉住 y'。
        estimates_y.push_back(
            AxisEstimate{mid_y - ideal_midpoint.y, weight, "OBB_HORIZONTAL_EDGE"});
      }
      else
      {
        estimates_x.push_back(
            AxisEstimate{mid_x - ideal_midpoint.x, weight, "OBB_HORIZONTAL_EDGE"});
      }
    }

    // 中心两个自由度必须**各自**有约束。少一个就不是"中心"，是"一条线"。
    if (estimates_x.empty() || estimates_y.empty() ||
        static_cast<int>(estimates_x.size() + estimates_y.size()) < config.min_center_constraints)
    {
      cuboid.reason = "CENTER_UNOBSERVABLE";
      return cuboid;
    }

    const double center_x = weighted_mean(estimates_x);
    const double center_y = weighted_mean(estimates_y);
    cuboid.center_constraints = static_cast<int>(estimates_x.size() + estimates_y.size());

    // 回到三维：平面上的顶面中心 = origin + u*(x 分量) + v*(y 分量)。
    const double local_u = center_x * cos_yaw - center_y * sin_yaw;
    const double local_v = center_x * sin_yaw + center_y * cos_yaw;
    const common::Vec3 top_center = plane_origin + u_axis.scale(local_u) + v_axis.scale(local_v);

    // 一致性检查：观测到的顶面点必须落在重建出的正方形内（留一个容差）。
    // 这一条专治"两个件混进同一个 ROI"：中心解出来后，点云会明显伸出正方形之外。
    const double containment_tolerance = std::max(0.030, config.max_edge_ratio_error * edge_m);
    for (std::size_t index = 0; index < plane_points.size(); ++index)
    {
      if (std::fabs(along_x[index] - center_x) > half + containment_tolerance ||
          std::fabs(along_y[index] - center_y) > half + containment_tolerance)
      {
        cuboid.reason = "CENTER_INCONSISTENT";
        return cuboid;
      }
    }

    // 几何中心：沿法向从顶面反推半高（用已知边长，不用被遮挡点云的质心）。
    const common::Vec3 center = top_center - top_normal.scale(edge_m / 2.0);

    cuboid.pose = common::Pose3{center, 0.0, 0.0, yaw_world, "base_link"};
    cuboid.top_normal = top_normal;
    cuboid.visible_faces.push_back("+Z");
    cuboid.visible_edge_count = static_cast<int>(cuboid.edges_3d.size());

    // 协方差：z 用顶面残差；x/y 用中心估计的离散度（1 个估计 -> NaN "不可估计"）；
    // roll/pitch 未估计 -> NaN。**不用 0 假装很准**。
    const double rms2 = fit.rms * fit.rms;
    // 注意：pose_covariance 的槽位语义是**方差**（米²），不是标准差。
    // 把 σ 直接写进"协方差"会让下游把 8 mm 的不确定度当成 64 mm，或反之 ——
    // 统一按方差存，取用时显式开方。
    const double sigma_x = estimate_spread(estimates_x, center_x);
    const double sigma_y = estimate_spread(estimates_y, center_y);
    cuboid.pose_covariance[0] = sigma_x * sigma_x;
    cuboid.pose_covariance[1] = sigma_y * sigma_y;
    cuboid.pose_covariance[2] = rms2;
    cuboid.pose_covariance[3] = std::numeric_limits<double>::quiet_NaN();
    cuboid.pose_covariance[4] = std::numeric_limits<double>::quiet_NaN();

    // yaw 的不确定度来自**能约束 yaw 的证据条数**，不是来自长宽比。
    // 正方形的最小面积矩形在角度上是退化的（任何朝向的面积几乎相同），
    // 所以 yaw 实际是被"看到的棱线方向"约束的：有条数 N，就该按 1/√N 收缩。
    // 0.035 rad ≈ 2°：单条棱线的 LSD 方向噪声量级；4 条棱线时降到 ≈1°。**待标定**。
    int associated_edges = 0;
    for (const common::CuboidEdge3D &item : cuboid.edges_3d)
    {
      if (item.observable && item.edge_index >= 0)
      {
        ++associated_edges;
      }
    }
    const double yaw_sigma = 0.035 / std::sqrt(static_cast<double>(std::max(1, associated_edges)));
    cuboid.pose_covariance[5] = yaw_sigma * yaw_sigma;

    // 棱线条数门控 —— **只在中心确实依赖棱线时才生效**。
    //
    // 顶面轮廓本身是真实测量：它同时钉住 x/y 两个自由度时，中心已经成立，
    // 棱线只是旁证，条数不足只该降置信度，不该否决整条观测（否则"顶面完全可见、
    // 但深度解不出侧壁交线"这种最干净的场景反而被判 UNKNOWN）。
    // 反之，若轮廓只钉住一个方向（另一方向靠棱线补），棱线条数就成了硬条件：
    // 这时"中心"实际是"一条线和推理的交点"，证据不足就不能当中心。
    const bool center_needs_edges = contour_constraints < 2;
    if (center_needs_edges && associated_edges < config.min_observable_edges)
    {
      cuboid.reason = "INSUFFICIENT_GEOMETRY";
      return cuboid;
    }

    // 中心不确定度门控：对 10 mm 的对齐门限，1σ 超过 max_center_uncertainty_m 时
    // "合格/不合格"本身就不可靠。宁可报 UNKNOWN 让上层换角度重测，也不要给一个
    // 看起来精确、实际 ±8 mm 的中心去驱动机械臂。
    const auto known = [](double value)
    { return std::isfinite(value); };
    if (known(sigma_x) && known(sigma_y))
    {
      const double sigma_h = std::sqrt(sigma_x * sigma_x + sigma_y * sigma_y);
      if (sigma_h > config.max_center_uncertainty_m)
      {
        cuboid.reason = "CENTER_UNCERTAIN";
        return cuboid;
      }
    }
    double confidence = 1.0;
    if (!(known(sigma_x) && known(sigma_y)))
    {
      // 少于 3 个估计时离散度无法估计（NaN）。此时**不宣布"很准"**，
      // 但也不一律拒绝 —— 顶面轮廓钉住两个自由度已经是合法解。
      // 保守做法：中心可用，但置信度打折，不确定度保持 NaN 让上层自己判断。
      confidence *= 0.6;
    }

    const double ratio = fit.rms / config.plane_rms_max_m;
    confidence *= std::exp(-(ratio * ratio));
    // 可见度也进置信度：只看到一条边时，即使平面拟合很好，中心也只有一半证据。
    confidence *= std::max(0.0, std::min(1.0, cuboid.top_visible_ratio));
    // 已关联棱线越多，"这些边同属于一个 OBB"越可信 -> 置信度按条数递增（最多到 1）。
    confidence *= std::min(
        1.0,
        static_cast<double>(associated_edges) /
            static_cast<double>(std::max(1, config.min_observable_edges + 2)));
    cuboid.confidence = std::max(0.0, std::min(1.0, confidence));
    cuboid.valid = true;
    return cuboid;
  }

  // ---------------------------------------------------------------------------
  // 由可见侧面重建方块（M9：在位塔）
  // ---------------------------------------------------------------------------
  namespace
  {
    struct SidePlane
    {
      double nx = 0.0;
      double ny = 0.0;
      double d = 0.0;
      int inliers = 0;
      double rms = 0.0;
    };

    std::vector<common::Vec3> side_normal_hints()
    {
      std::vector<common::Vec3> hints;
      hints.reserve(24);
      for (int step = 0; step < 24; ++step)
      {
        const double angle = step * 15.0 * kPi / 180.0;
        hints.push_back(common::Vec3{std::cos(angle), std::sin(angle), 0.0});
      }
      return hints;
    }

    std::optional<SidePlane> refit_side(
        const std::vector<common::Vec3> &points, const std::vector<std::uint8_t> &inliers,
        const common::Vec3 &inside_point)
    {
      std::vector<common::Vec3> kept;
      kept.reserve(inliers.size());
      for (std::size_t index = 0; index < inliers.size(); ++index)
      {
        if (inliers[index] != 0U)
        {
          kept.push_back(points[index]);
        }
      }
      if (kept.size() < 3U)
      {
        return std::nullopt;
      }
      double mean_x = 0.0;
      double mean_y = 0.0;
      for (const common::Vec3 &point : kept)
      {
        mean_x += point.x;
        mean_y += point.y;
      }
      mean_x /= static_cast<double>(kept.size());
      mean_y /= static_cast<double>(kept.size());
      double sxx = 0.0;
      double syy = 0.0;
      double sxy = 0.0;
      for (const common::Vec3 &point : kept)
      {
        const double dx = point.x - mean_x;
        const double dy = point.y - mean_y;
        sxx += dx * dx;
        syy += dy * dy;
        sxy += dx * dy;
      }
      const double trace = sxx + syy;
      const double disc = std::sqrt(std::max(0.0, (sxx - syy) * (sxx - syy) + 4.0 * sxy * sxy));
      const double lambda_min = 0.5 * (trace - disc);
      double nx = 0.0;
      double ny = 0.0;
      if (std::fabs(sxy) > 1e-12)
      {
        nx = lambda_min - syy;
        ny = sxy;
      }
      else if (sxx <= syy)
      {
        nx = 1.0; // 法向沿方差较小的轴
      }
      else
      {
        ny = 1.0;
      }
      const double norm = std::hypot(nx, ny);
      if (!(norm > 1e-9))
      {
        return std::nullopt;
      }
      nx /= norm;
      ny /= norm;

      // 定符号：外法向必须背离 inside_point。
      // 从内部点指向面心 (mean - inside) 就是外法向的方向；与它反向即翻过来。
      const double ox = mean_x - inside_point.x;
      const double oy = mean_y - inside_point.y;
      if (nx * ox + ny * oy < 0.0)
      {
        nx = -nx;
        ny = -ny;
      }

      SidePlane side;
      side.nx = nx;
      side.ny = ny;
      side.inliers = static_cast<int>(kept.size());
      side.d = side.nx * mean_x + side.ny * mean_y;
      double squared = 0.0;
      for (const common::Vec3 &point : kept)
      {
        const double residual = side.nx * point.x + side.ny * point.y - side.d;
        squared += residual * residual;
      }
      side.rms = std::sqrt(squared / static_cast<double>(kept.size()));
      return side;
    }

  } // namespace

  common::ObservedCuboid fit_cuboid_from_visible_faces(
      const std::vector<common::Vec3> &face_points, common::PieceKind kind,
      const CuboidOperatorConfig &config, double stamp_s, const std::string &cuboid_id,
      const std::string &tower_slot, int layer_index)
  {
    common::ObservedCuboid cuboid;
    cuboid.kind = kind;
    cuboid.stamp_s = stamp_s;
    cuboid.frame_id = "base_link";
    cuboid.tower_slot = tower_slot;
    cuboid.layer_index = layer_index;

    const double edge_m = (kind == common::PieceKind::TOP_200)
                              ? common::rules::TOP.max_edge_m()
                              : common::rules::FOUNDATION.max_edge_m();
    cuboid.dimensions = common::Dimensions{edge_m, edge_m, edge_m};
    const double half = edge_m / 2.0;

    if (static_cast<int>(face_points.size()) < config.min_top_points)
    {
      cuboid.reason = "INSUFFICIENT_GEOMETRY";
      return cuboid;
    }

    // 可见侧面点云的水平重心：它一定落在方块**外侧包络内**（被遮挡时偏向可见侧，
    // 但绝不会跑到方块外面一个边长的位置）。用它给每个侧面定外法向的符号。
    // 为什么不能精确点：还不知道中心。但只要它"大概在里面"，就足以定符号 ——
    // 定符号只要求内/外判别正确，不要求精确定位。
    common::Vec3 inside_point;
    {
      double sx = 0.0;
      double sy = 0.0;
      for (const common::Vec3 &point : face_points)
      {
        sx += point.x;
        sy += point.y;
      }
      inside_point = common::Vec3{
          sx / static_cast<double>(face_points.size()),
          sy / static_cast<double>(face_points.size()), 0.0};
    }

    // 逐先验找竖直侧面：每个先验跑一次带先验的 RANSAC，收集互不平行的面。
    const std::vector<common::Vec3> hints = side_normal_hints();
    std::vector<SidePlane> sides;
    for (const common::Vec3 &hint : hints)
    {
      const common::geometry::PlaneFit fit = common::geometry::fit_plane_ransac(
          face_points, config.plane_rms_max_m * 2.0, 60, hint, 35.0, 0.10);
      if (!fit.plane.has_value())
      {
        continue;
      }
      // 只接受**近竖直**的面：法向竖直分量必须小。
      if (std::fabs(fit.plane->normal.z) > std::sin(20.0 * kPi / 180.0))
      {
        continue;
      }
      const auto refit = refit_side(face_points, fit.inliers, inside_point);
      if (!refit.has_value() || refit->inliers < config.min_points_per_plane)
      {
        continue;
      }
      // 与已收集的面平行（<15°）就跳过：同一个面会被多个先验重复命中。
      bool duplicate = false;
      for (const SidePlane &kept : sides)
      {
        if (std::fabs(kept.nx * refit->nx + kept.ny * refit->ny) > std::cos(15.0 * kPi / 180.0))
        {
          duplicate = true;
          break;
        }
      }
      if (!duplicate)
      {
        sides.push_back(*refit);
      }
    }

    if (sides.empty())
    {
      cuboid.reason = "INSUFFICIENT_GEOMETRY";
      return cuboid;
    }

    // 按内点数排序，最多取 4 个（一个方块最多 4 个侧面）。
    std::sort(sides.begin(), sides.end(), [](const SidePlane &a, const SidePlane &b)
              { return a.inliers > b.inliers; });
    if (sides.size() > 4U)
    {
      sides.resize(4U);
    }

    // 只有 1 个侧面：沿该面法向的中心可定、沿切向完全不可定 -> **不宣布中心可观测**。
    // 这就是"看见一个面不等于知道方块在哪"这条限制的落地点。
    if (sides.size() < 2U)
    {
      cuboid.reason = "CENTER_UNOBSERVABLE";
      return cuboid;
    }

    // 找一对**近似垂直**的面（相邻两面）。相对两面平行，只能给出"中心在中间"一条约束。
    const SidePlane *first = nullptr;
    const SidePlane *second = nullptr;
    double best_angle = 0.0;
    for (std::size_t i = 0; i < sides.size(); ++i)
    {
      for (std::size_t j = i + 1; j < sides.size(); ++j)
      {
        const double dot = std::fabs(sides[i].nx * sides[j].nx + sides[i].ny * sides[j].ny);
        const double angle = std::acos(std::max(0.0, std::min(1.0, dot))) * 180.0 / kPi;
        if (90.0 - angle < 25.0 && (first == nullptr || angle > best_angle))
        {
          first = &sides[i];
          second = &sides[j];
          best_angle = angle;
        }
      }
    }
    if (first == nullptr || second == nullptr)
    {
      cuboid.reason = "CENTER_UNOBSERVABLE";
      return cuboid;
    }

    // 外法向已知（见 refit_side），所以中心位置**唯一**：中心在该面外侧 half 处，
    // 即 n·C = d - half。两个不平行的面联立即可。
    const double det = first->nx * second->ny - second->nx * first->ny;
    if (std::fabs(det) < 1e-9)
    {
      cuboid.reason = "INSUFFICIENT_GEOMETRY";
      return cuboid;
    }
    const double r1 = first->d - half;
    const double r2 = second->d - half;
    const double center_x = (r1 * second->ny - r2 * first->ny) / det;
    const double center_y = (first->nx * r2 - second->nx * r1) / det;
    // 解出的中心必须真的在"两个面的内侧半个边长"处：残差超限说明这两个面
    // 不属于同一个方块（或尺寸判类错），此时宁可 UNKNOWN。
    for (const SidePlane *side : {first, second})
    {
      const double distance = side->nx * center_x + side->ny * center_y - side->d;
      if (std::fabs(distance + half) > config.edge_obb_tolerance_m)
      {
        cuboid.reason = "INSUFFICIENT_GEOMETRY";
        return cuboid;
      }
    }

    // z：用该层点的 z 中位数作该层中心。
    // 注意**不用** "层底 + 半高"这种先验值去覆盖它 —— 那样 z 就变成了假设而非观测。
    //
    // 但中位数只在**去掉层间接缝余量之后**才可信：调用方为了让侧面拟合看到完整一面，
    // 会在层上下各留一点余量，那些点属于邻层。顶层只有 200 mm 高时，15 mm 的接缝
    // 就占了 7%，足以把中位数拉偏 7 mm 以上。
    std::vector<double> zs;
    zs.reserve(face_points.size());
    for (const common::Vec3 &point : face_points)
    {
      zs.push_back(point.z);
    }
    const std::size_t mid = zs.size() / 2;
    std::nth_element(zs.begin(), zs.begin() + static_cast<long>(mid), zs.end());
    const double median_z = zs[mid];

    // yaw：由侧面法向给出（法向与方块某根轴平行），按 90° 对称归一。
    // 外法向与方块某根轴平行，直接取它的方向当轴（已带符号，无需再判断正负）。
    const SidePlane &axis_side = (first->inliers >= second->inliers) ? *first : *second;
    const double yaw =
        common::normalize_yaw_quarter_turn(std::atan2(axis_side.ny, axis_side.nx));

    cuboid.pose = common::Pose3{
        common::Vec3{center_x, center_y, median_z}, 0.0, 0.0, yaw, "base_link"};
    // 未见顶面时不能凭空声称看到了倾斜：顶面法向按重力轴给，并把 tilt 证据留给"能看到
    // 顶面的那一层"（塔顶层）。
    cuboid.top_normal = common::Z_AXIS;
    cuboid.visible_faces.clear();
    for (const SidePlane *side : {first, second})
    {
      const double dot_x = side->nx * std::cos(yaw) + side->ny * std::sin(yaw);
      const double dot_y = -side->nx * std::sin(yaw) + side->ny * std::cos(yaw);
      const char *name = (std::fabs(dot_x) >= std::fabs(dot_y))
                             ? (dot_x > 0.0 ? "+X" : "-X")
                             : (dot_y > 0.0 ? "+Y" : "-Y");
      if (std::find(cuboid.visible_faces.begin(), cuboid.visible_faces.end(), name) ==
          cuboid.visible_faces.end())
      {
        cuboid.visible_faces.emplace_back(name);
      }
    }

    // 两个相邻侧面的交线 = 一条**竖直棱线**。这是真实观测（不是补全），
    // 直接落盘供上层做对应棱线配对。
    {
      const double det = first->nx * second->ny - second->nx * first->ny;
      if (std::fabs(det) > 1e-9)
      {
        const double ix = (first->d * second->ny - second->d * first->ny) / det;
        const double iy = (first->nx * second->d - second->nx * first->d) / det;
        const double rms_side = std::max(first->rms, second->rms);
        const double ratio = rms_side / config.plane_rms_max_m;
        common::CuboidEdge3D vertical;
        vertical.start = common::Vec3{ix, iy, median_z - half};
        vertical.end = common::Vec3{ix, iy, median_z + half};
        vertical.length_m = edge_m;
        vertical.observable = true;
        vertical.confidence = std::exp(-(ratio * ratio));
        vertical.cuboid_id = cuboid_id;
        if (assign_edge_to_obb(vertical, cuboid.pose, cuboid.dimensions, config))
        {
          cuboid.edges_3d.push_back(vertical);
        }
      }
    }

    cuboid.visible_edge_count = static_cast<int>(cuboid.edges_3d.size());
    cuboid.center_constraints = 2; // 两个不平行侧面 = 两个独立约束
    // 侧面观测下**顶面根本没看到**：top_visible_ratio 显式记 0，不填一个看起来正常的值。
    cuboid.measured_edge_long_m = edge_m;
    cuboid.measured_edge_short_m = edge_m;
    cuboid.top_visible_ratio = 0.0;

    // 协方差：中心是两条直线交会解，不确定度由两个面的残差按交角放大传播。
    const double rms_side = std::max(first->rms, second->rms);
    const double sin_between = std::sin(best_angle * kPi / 180.0);
    const double sigma = sin_between > 0.2 ? rms_side / sin_between : rms_side;
    cuboid.pose_covariance[0] = sigma * sigma;
    cuboid.pose_covariance[1] = sigma * sigma;
    // z 来自层切分先验而非本次测量 -> NaN（不可估计），不填 0。
    cuboid.pose_covariance[2] = std::numeric_limits<double>::quiet_NaN();
    cuboid.pose_covariance[3] = std::numeric_limits<double>::quiet_NaN();
    cuboid.pose_covariance[4] = std::numeric_limits<double>::quiet_NaN();
    cuboid.pose_covariance[5] = 0.035 * 0.035;

    const double ratio = rms_side / config.plane_rms_max_m;
    cuboid.confidence = std::exp(-(ratio * ratio));
    if (sigma > config.max_center_uncertainty_m)
    {
      cuboid.reason = "CENTER_UNCERTAIN";
      return cuboid;
    }
    cuboid.valid = true;
    return cuboid;
  }

  // ---------------------------------------------------------------------------
  // 3D -> 2D 投影
  // ---------------------------------------------------------------------------
  ProjectedLine2D project_line(
      const common::Vec3 &start, const common::Vec3 &end,
      const common::CameraIntrinsics &intrinsics)
  {
    ProjectedLine2D line;
    const auto p0 = intrinsics.pixel_of(start);
    const auto p1 = intrinsics.pixel_of(end);
    if (!p0.has_value() || !p1.has_value())
    {
      return line;
    }
    const std::array<double, 2> a = *p0;
    const std::array<double, 2> b = *p1;
    // 两端都在相机前方且投影有限（pixel_of 已拒 z<=0 与 NaN）。
    if (!std::isfinite(a[0]) || !std::isfinite(a[1]) || !std::isfinite(b[0]) || !std::isfinite(b[1]))
    {
      return line;
    }
    line.u0 = a[0];
    line.v0 = a[1];
    line.u1 = b[0];
    line.v1 = b[1];
    line.valid = true;
    return line;
  }

  ProjectedCuboidEdges project_cuboid_edges(
      const common::ObservedCuboid &cuboid, const common::CameraIntrinsics &intrinsics)
  {
    ProjectedCuboidEdges result;
    if (!cuboid.valid)
    {
      result.status = "UNOBSERVABLE";
      return result;
    }

    // 实测棱线：只投影 observable=true 的 edges_3d。
    result.measured.reserve(cuboid.edges_3d.size());
    for (const common::CuboidEdge3D &edge : cuboid.edges_3d)
    {
      if (!edge.observable)
      {
        continue;
      }
      const ProjectedLine2D line = project_line(edge.start, edge.end, intrinsics);
      if (line.valid)
      {
        result.measured.push_back(line);
      }
    }

    // 状态：单面可见时位姿不可唯一确定，不得宣称完整姿态/八角点。
    result.status = cuboid.visible_faces.size() <= 1U ? "SINGLE_FACE_ONLY" : "OK";

    // 理论 OBB 边（INFERRED，虚线）只在多面可见、位姿可信时画。
    // SINGLE_FACE_ONLY 时画 12 条 OBB 边 = 伪造 8 个角点/三维姿态，禁止。
    if (result.status != "OK")
    {
      return result;
    }
    result.inferred.reserve(12);
    for (int index = 0; index < 12; ++index)
    {
      const ObbEdgeIndex local = obb_edge(index, cuboid.dimensions);
      if (local.direction_axis < 0)
      {
        continue;
      }
      const common::Vec3 start = obb_local_to_base(local.local_start, cuboid.pose);
      const common::Vec3 end = obb_local_to_base(local.local_end, cuboid.pose);
      const ProjectedLine2D line = project_line(start, end, intrinsics);
      if (line.valid)
      {
        result.inferred.push_back(line);
      }
    }
    return result;
  }
} // namespace meic_vision_core
