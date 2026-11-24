// 可观测几何证据的实现。
//
// RANSAC 用**固定种子**的线性同余取点：肉眼看起来一样的两帧点云必须给出
// 一样的结果，否则回归测试写不出来，线上也难以复现"上次还好好的"。
#include "nvwa_br_perception_core/geometry_evidence.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <opencv2/core.hpp>

namespace nvwa::perception
{

  const char *to_string(FaceCount count)
  {
    switch (count)
    {
    case FaceCount::NONE:
      return "NONE";
    case FaceCount::ONE:
      return "ONE";
    case FaceCount::TWO:
      return "TWO";
    case FaceCount::THREE:
      return "THREE";
    case FaceCount::MORE:
      return "MORE";
    }
    return "NONE";
  }

  const char *to_string(SizeEvidence evidence)
  {
    switch (evidence)
    {
    case SizeEvidence::NONE:
      return "NONE";
    case SizeEvidence::PARTIAL:
      return "PARTIAL";
    case SizeEvidence::MEASURED:
      return "MEASURED";
    case SizeEvidence::INFERRED:
      return "INFERRED";
    }
    return "NONE";
  }

  namespace
  {

    constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

    // 固定种子的线性同余：可复现的伪随机。
    struct Lcg
    {
      std::uint32_t state;
      explicit Lcg(std::uint32_t seed)
          : state(seed) {}
      std::uint32_t next()
      {
        state = state * 1664525u + 1013904223u;
        return state;
      }
      std::size_t pick(std::size_t n) { return static_cast<std::size_t>(next()) % n; }
    };

    common::Vec3 cross(const common::Vec3 &a, const common::Vec3 &b)
    {
      return common::Vec3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
    }

    double dot(const common::Vec3 &a, const common::Vec3 &b)
    {
      return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    double norm(const common::Vec3 &a) { return std::sqrt(dot(a, a)); }

    bool normalize(common::Vec3 &v)
    {
      const double n = norm(v);
      if (!std::isfinite(n) || n < 1e-12)
      {
        return false;
      }
      v.x /= n;
      v.y /= n;
      v.z /= n;
      return true;
    }

    // 点是否在相机前方（光学系 Z 向前）。
    bool in_front(const common::Vec3 &p) { return std::isfinite(p.z) && p.z > 0.0; }

    struct Plane
    {
      common::Vec3 normal;
      double offset = 0.0; // normal·x = offset
      bool valid = false;
    };

    double distance_to(const Plane &plane, const common::Vec3 &point)
    {
      return std::fabs(dot(plane.normal, point) - plane.offset);
    }

    // 由三个点构造平面。三点近似共线时判失败（否则法向是噪声）。
    bool plane_from_points(const common::Vec3 &a, const common::Vec3 &b, const common::Vec3 &c,
                           Plane &plane)
    {
      const common::Vec3 ab = b - a;
      const common::Vec3 ac = c - a;
      common::Vec3 n = cross(ab, ac);
      // 面积判据：叉积模长 = 2*面积。太小说明三点几乎共线。
      if (!normalize(n) || norm(cross(ab, ac)) * 0.5 < 1e-6)
      {
        return false;
      }
      plane.normal = n;
      plane.offset = dot(n, a);
      plane.valid = true;
      return true;
    }

    // 用内点做一次最小二乘精修：协方差最小特征向量即法向。
    bool refine_plane(const std::vector<common::Vec3> &points, const std::vector<int> &indices,
                      Plane &plane)
    {
      if (indices.size() < 3)
      {
        return false;
      }
      double sx = 0.0, sy = 0.0, sz = 0.0;
      for (const int index : indices)
      {
        sx += points[static_cast<std::size_t>(index)].x;
        sy += points[static_cast<std::size_t>(index)].y;
        sz += points[static_cast<std::size_t>(index)].z;
      }
      const double inv = 1.0 / static_cast<double>(indices.size());
      const common::Vec3 centroid(sx * inv, sy * inv, sz * inv);

      double cxx = 0.0, cxy = 0.0, cxz = 0.0, cyy = 0.0, cyz = 0.0, czz = 0.0;
      for (const int index : indices)
      {
        const common::Vec3 p = points[static_cast<std::size_t>(index)] - centroid;
        cxx += p.x * p.x;
        cxy += p.x * p.y;
        cxz += p.x * p.z;
        cyy += p.y * p.y;
        cyz += p.y * p.z;
        czz += p.z * p.z;
      }
      const double scale = inv;
      cv::Mat covariance = (cv::Mat_<double>(3, 3) << cxx * scale, cxy * scale, cxz * scale,
                            cxy * scale, cyy * scale, cyz * scale,
                            cxz * scale, cyz * scale, czz * scale);
      cv::Mat w, u, vt;
      cv::SVD::compute(covariance, w, u, vt);
      // 对称矩阵：奇异值降序，最小奇异值对应的右奇异向量就是法向。
      common::Vec3 normal(vt.at<double>(2, 0), vt.at<double>(2, 1), vt.at<double>(2, 2));
      if (!normalize(normal))
      {
        return false;
      }
      plane.normal = normal;
      plane.offset = dot(normal, centroid);
      plane.valid = true;
      return true;
    }

    // 把内点投影到面内两条主轴上，得到实测跨度。
    void measure_extents(const std::vector<common::Vec3> &points, const std::vector<int> &indices,
                         const Plane &plane, PlaneEvidence &evidence)
    {
      // 面内基：任取一个与法向不平行的参考向量做正交化。
      common::Vec3 reference = std::fabs(plane.normal.z) < 0.9 ? common::Vec3(0, 0, 1) : common::Vec3(1, 0, 0);
      common::Vec3 axis_a = reference - plane.normal * dot(reference, plane.normal);
      if (!normalize(axis_a))
      {
        return;
      }
      const common::Vec3 axis_b = cross(plane.normal, axis_a);

      double a_min = 1e18, a_max = -1e18, b_min = 1e18, b_max = -1e18;
      for (const int index : indices)
      {
        const common::Vec3 p = points[static_cast<std::size_t>(index)];
        const double a = dot(p, axis_a);
        const double b = dot(p, axis_b);
        a_min = std::min(a_min, a);
        a_max = std::max(a_max, a);
        b_min = std::min(b_min, b);
        b_max = std::max(b_max, b);
      }
      if (a_max < a_min || b_max < b_min)
      {
        return;
      }
      evidence.axis_a = axis_a;
      evidence.axis_b = axis_b;
      evidence.extent_a_m = a_max - a_min;
      evidence.extent_b_m = b_max - b_min;
      evidence.long_edge_m = std::max(evidence.extent_a_m, evidence.extent_b_m);
      evidence.short_edge_m = std::min(evidence.extent_a_m, evidence.extent_b_m);
    }

    // 从一组点里依次抽出最多 max_planes 个平面（RANSAC + 最小二乘精修）。
    std::vector<PlaneEvidence> extract_planes(
        const std::vector<common::Vec3> &points, const EvidenceConfig &config)
    {
      std::vector<PlaneEvidence> planes;
      if (points.size() < config.min_plane_inliers)
      {
        return planes;
      }
      std::vector<bool> consumed(points.size(), false);
      std::vector<int> remaining;
      remaining.reserve(points.size());
      for (std::size_t i = 0; i < points.size(); ++i)
      {
        remaining.push_back(static_cast<int>(i));
      }

      for (int plane_index = 0; plane_index < std::max(1, config.max_planes); ++plane_index)
      {
        if (remaining.size() < config.min_plane_inliers)
        {
          break;
        }
        Lcg rng(12345u + static_cast<std::uint32_t>(plane_index) * 7919u);
        Plane best;
        std::size_t best_count = 0;
        for (int iteration = 0; iteration < std::max(1, config.ransac_iterations); ++iteration)
        {
          const std::size_t i0 = rng.pick(remaining.size());
          const std::size_t i1 = rng.pick(remaining.size());
          const std::size_t i2 = rng.pick(remaining.size());
          if (i0 == i1 || i1 == i2 || i0 == i2)
          {
            continue;
          }
          Plane candidate;
          if (!plane_from_points(
                  points[static_cast<std::size_t>(remaining[i0])],
                  points[static_cast<std::size_t>(remaining[i1])],
                  points[static_cast<std::size_t>(remaining[i2])], candidate))
          {
            continue;
          }
          std::size_t count = 0;
          for (const int index : remaining)
          {
            if (distance_to(candidate, points[static_cast<std::size_t>(index)]) <=
                config.plane_threshold_m)
            {
              count += 1;
            }
          }
          if (count > best_count)
          {
            best_count = count;
            best = candidate;
          }
        }
        if (!best.valid || best_count < config.min_plane_inliers)
        {
          break;
        }

        // 收集内点 -> 精修 -> 重新收集（避免边界点抖动）。
        std::vector<int> inliers;
        for (const int index : remaining)
        {
          const common::Vec3 p = points[static_cast<std::size_t>(index)];
          if (distance_to(best, p) <= config.plane_threshold_m)
          {
            inliers.push_back(index);
          }
        }
        Plane refined = best;
        if (!refine_plane(points, inliers, refined))
        {
          break;
        }
        inliers.clear();
        for (const int index : remaining)
        {
          const common::Vec3 p = points[static_cast<std::size_t>(index)];
          if (distance_to(refined, p) <= config.plane_threshold_m)
          {
            inliers.push_back(index);
          }
        }
        if (inliers.size() < config.min_plane_inliers)
        {
          break;
        }

        // 法向翻向相机：观测到的应该总是朝向相机的那一面。
        common::Vec3 centroid_sum(0, 0, 0);
        for (const int index : inliers)
        {
          const common::Vec3 p = points[static_cast<std::size_t>(index)];
          centroid_sum = centroid_sum + p;
        }
        const common::Vec3 centroid = centroid_sum * (1.0 / static_cast<double>(inliers.size()));
        if (dot(refined.normal, centroid) > 0.0)
        {
          refined.normal = refined.normal * -1.0;
          refined.offset = -refined.offset;
        }

        PlaneEvidence evidence;
        evidence.normal = refined.normal;
        evidence.centroid = centroid;
        evidence.inlier_count = inliers.size();
        evidence.inlier_ratio = static_cast<double>(inliers.size()) / static_cast<double>(points.size());
        double squared = 0.0;
        for (const int index : inliers)
        {
          const double d = distance_to(refined, points[static_cast<std::size_t>(index)]);
          squared += d * d;
        }
        evidence.rms_error_m = std::sqrt(squared / static_cast<double>(inliers.size()));
        measure_extents(points, inliers, refined, evidence);
        planes.push_back(evidence);

        for (const int index : inliers)
        {
          consumed[static_cast<std::size_t>(index)] = true;
        }
        remaining.erase(
            std::remove_if(
                remaining.begin(), remaining.end(),
                [&consumed](int index)
                { return consumed[static_cast<std::size_t>(index)]; }),
            remaining.end());
      }
      return planes;
    }

  } // namespace

  GeometryEvidence analyze_geometry_evidence(
      const std::vector<common::Vec3> &points, const EvidenceConfig &config)
  {
    GeometryEvidence evidence;
    if (points.size() < config.min_plane_inliers)
    {
      evidence.status = "INSUFFICIENT_DEPTH";
      evidence.reason = "点数不足（" + std::to_string(points.size()) + " < " +
                        std::to_string(config.min_plane_inliers) + "）";
      return evidence;
    }

    std::vector<common::Vec3> finite_points;
    finite_points.reserve(points.size());
    for (const common::Vec3 &p : points)
    {
      if (in_front(p) && std::isfinite(p.x) && std::isfinite(p.y))
      {
        finite_points.push_back(p);
      }
    }
    if (finite_points.size() < config.min_plane_inliers)
    {
      evidence.status = "INSUFFICIENT_DEPTH";
      evidence.reason = "相机前方有效点不足";
      return evidence;
    }

    evidence.planes = extract_planes(finite_points, config);
    evidence.face_count = static_cast<FaceCount>(std::min<std::size_t>(evidence.planes.size(), 4U));

    // 主导平面（内点最多 = 通常是顶面）的内点集带出去。
    // 斜视一个件时会同时看到顶面和侧面：把两个面一起交给下游的顶面拟合，
    // 残差必然变大，于是"明明看清了"却被判 DIMENSION_OR_PLANE_OUT_OF_TOLERANCE。
    // 下游要的是顶面，这里就只给顶面；侧面仍然记录在 planes 里作为立体证据。
    if (!evidence.planes.empty())
    {
      const PlaneEvidence *dominant = &evidence.planes.front();
      for (const PlaneEvidence &plane : evidence.planes)
      {
        if (plane.inlier_count > dominant->inlier_count)
        {
          dominant = &plane;
        }
      }
      const double offset = dot(dominant->normal, dominant->centroid);
      evidence.dominant_plane_points.reserve(dominant->inlier_count);
      for (const common::Vec3 &point : finite_points)
      {
        if (std::fabs(dot(dominant->normal, point) - offset) <= config.plane_threshold_m)
        {
          evidence.dominant_plane_points.push_back(point);
        }
      }
    }

    if (evidence.planes.empty())
    {
      evidence.status = "NO_PLANE";
      evidence.reason = "没有找到稳定平面（点云可能全是噪声或曲面）";
      return evidence;
    }

    // ---- 近平行平面合并（必须先做，否则"只看一个面"会被误判为退化）----
    // 真机实测：红色 350 方块在正前方约 52 cm，操作者只能看见一个面，
    // 却被判 DEGENERATE（"多个平面但互不正交"）。
    // 原因是深度噪声让 RANSAC 把**同一张平面**切成两块法向略有差异的分块，
    // 两者 |dot| 接近 1（近平行），正交对数为 0，于是落进"多平面不正交"分支。
    // 只看一个面应当得到 SINGLE_FACE_ONLY，而不是 DEGENERATE。
    // 这里先合并近平行（夹角 < 15°）且法向分离很小的平面，再判正交关系。
    if (evidence.planes.size() > 1U)
    {
      constexpr double kParallelDot = 0.966;         // cos(15°)
      constexpr double kSameSurfaceSlackM = 0.03;    // 同一张面允许的额外法向偏移
      std::vector<PlaneEvidence> merged;
      merged.reserve(evidence.planes.size());
      for (const auto & plane : evidence.planes)
      {
        bool absorbed = false;
        for (auto & keep : merged)
        {
          if (std::fabs(dot(keep.normal, plane.normal)) < kParallelDot)
          {
            continue;
          }
          const double offset = std::fabs(
            dot(keep.normal, plane.centroid) - dot(keep.normal, keep.centroid));
          if (offset > config.plane_threshold_m + kSameSurfaceSlackM)
          {
            continue;
          }
          // 以内点更多的那块为基准，保留它的法向与面内主轴（跨度由它的内点直接量出）
          if (plane.inlier_count > keep.inlier_count)
          {
            const std::size_t total = keep.inlier_count + plane.inlier_count;
            const double ratio = keep.inlier_ratio + plane.inlier_ratio;
            keep = plane;
            keep.inlier_count = total;
            keep.inlier_ratio = std::min(1.0, ratio);
          }
          else
          {
            keep.inlier_count += plane.inlier_count;
            keep.inlier_ratio = std::min(1.0, keep.inlier_ratio + plane.inlier_ratio);
          }
          absorbed = true;
          break;
        }
        if (!absorbed)
        {
          merged.push_back(plane);
        }
      }
      evidence.planes = std::move(merged);
    }

    // 面与面的正交关系：这是"像个立体件"最直接的证据。
    for (std::size_t i = 0; i < evidence.planes.size(); ++i)
    {
      for (std::size_t j = i + 1; j < evidence.planes.size(); ++j)
      {
        const double d = std::fabs(dot(evidence.planes[i].normal, evidence.planes[j].normal));
        if (d < config.orthogonal_dot_max)
        {
          evidence.orthogonal_pairs += 1;
        }
      }
    }

    // 尺寸：**同一个面**的长短边，不能跨面拼。
    //
    // 旧实现分别对全部面取"最大长边"和"最大短边"，两者可能来自不同平面 —— 侧面的
    // 长边 + 顶面的短边有可能刚好凑成 350×200，于是把一个根本不是标准件的东西判成
    // 标准件。这是"看起来成功但结论错误"里最难查的一类。
    //
    // 选择规则：在有效面里取**内点最多**的那个面（观测最充分），长短边都从它取；
    // 若另一个面的建议尺寸与它差超过容差，则标记 dimension_ambiguous —— 说明尺寸
    // 存在竞争解释，下游不得据此下强结论。
    int best_index = -1;
    double best_support = -1.0;
    for (std::size_t index = 0; index < evidence.planes.size(); ++index)
    {
      const PlaneEvidence &plane = evidence.planes[index];
      if (!std::isfinite(plane.long_edge_m) || !std::isfinite(plane.short_edge_m))
      {
        continue;
      }
      if (plane.inlier_ratio < config.min_inlier_ratio)
      {
        continue;
      }
      const double support = static_cast<double>(plane.inlier_count);
      if (support > best_support)
      {
        best_support = support;
        best_index = static_cast<int>(index);
      }
    }
    double best_long = kNaN;
    double best_short = kNaN;
    if (best_index >= 0)
    {
      const PlaneEvidence &plane = evidence.planes[static_cast<std::size_t>(best_index)];
      best_long = plane.long_edge_m;
      best_short = plane.short_edge_m;
      evidence.measured_plane_index = best_index;
      evidence.dimension_reason = "SAME_FACE_MAX_SUPPORT";
      const double tol_agree = config.size_tolerance_m;
      for (std::size_t index = 0; index < evidence.planes.size(); ++index)
      {
        if (static_cast<int>(index) == best_index)
        {
          continue;
        }
        const PlaneEvidence &other = evidence.planes[index];
        if (!std::isfinite(other.long_edge_m) || !std::isfinite(other.short_edge_m) ||
            other.inlier_ratio < config.min_inlier_ratio)
        {
          continue;
        }
        if (std::fabs(other.long_edge_m - best_long) > tol_agree ||
            std::fabs(other.short_edge_m - best_short) > tol_agree)
        {
          evidence.dimension_ambiguous = true;
          evidence.dimension_reason = "MULTIPLE_FACES_DISAGREE";
          break;
        }
      }
    }
    else
    {
      evidence.dimension_reason = "NO_FACE_MEASURED";
    }
    evidence.measured_long_m = best_long;
    evidence.measured_short_m = best_short;

    const double tol = config.size_tolerance_m;
    evidence.matches_long_350 =
        std::isfinite(best_long) && std::fabs(best_long - config.standard_long_m) <= tol;
    evidence.matches_short_200 =
        std::isfinite(best_short) && std::fabs(best_short - config.standard_short_m) <= tol;

    if (evidence.planes.size() == 1)
    {
      evidence.status = "SINGLE_FACE_ONLY";
      evidence.size_evidence = SizeEvidence::PARTIAL;
      evidence.reason = "只观测到一个面：能测该面法向与面内两条边，"
                        "不能确定完整六自由度位姿，也不补齐被遮挡的棱线";
      evidence.confidence = std::min(0.6, 0.2 + evidence.planes[0].inlier_ratio);
      // 明确不推断：inferred_height_m 保持 NaN，has_inference 保持 false。
    }
    else if (evidence.orthogonal_pairs >= 1)
    {
      evidence.status = "OK";
      evidence.size_evidence = SizeEvidence::MEASURED;
      evidence.reason = "观测到 " + std::to_string(evidence.planes.size()) + " 个面，其中 " +
                        std::to_string(evidence.orthogonal_pairs) + " 对近似正交";
      evidence.confidence = std::min(
          0.95, 0.35 + 0.15 * static_cast<double>(evidence.planes.size()) +
                    0.05 * static_cast<double>(evidence.orthogonal_pairs));
    }
    else
    {
      evidence.status = "DEGENERATE";
      evidence.size_evidence = SizeEvidence::NONE;
      evidence.reason = "观测到多个平面但互不正交（疑似背景折叠或非立方体）";
    }
    return evidence;
  }

  GeometryEvidence analyze_geometry_evidence(
      const std::vector<PixelPoint3D> &points, const EvidenceConfig &config)
  {
    std::vector<common::Vec3> cloud;
    cloud.reserve(points.size());
    for (const PixelPoint3D &sample : points)
    {
      cloud.push_back(sample.point);
    }
    return analyze_geometry_evidence(cloud, config);
  }

} // namespace nvwa::perception
