#include "nvwa_br_perception_core/layer_alignment.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "nvwa_facts/rules.hpp"
#include "nvwa_br_perception_core/cuboid.hpp"

namespace nvwa::perception
{
  namespace
  {
    constexpr double kThresholdEps = 1e-9;

    constexpr double kPi = 3.14159265358979323846;

    common::Vec3 upper_point_in_lower_frame(
        double u, double v, double delta_yaw, const common::Vec3 &offset_lower_frame)
    {
      const double c = std::cos(delta_yaw);
      const double s = std::sin(delta_yaw);
      return common::Vec3{
          c * u - s * v + offset_lower_frame.x,
          s * u + c * v + offset_lower_frame.y, 0.0};
    }

    common::Vec3 edge_direction(const common::CuboidEdge3D &edge)
    {
      const common::Vec3 span = edge.end - edge.start;
      const double length = span.norm();
      return length > 1e-9 ? span.scale(1.0 / length) : common::Vec3{};
    }

    double parallel_angle_deg(const common::Vec3 &first, const common::Vec3 &second)
    {
      if (first.norm() < 1e-9 || second.norm() < 1e-9)
      {
        return std::numeric_limits<double>::quiet_NaN();
      }
      double cosine = std::fabs(first.normalized().dot(second.normalized()));
      cosine = std::max(0.0, std::min(1.0, cosine));
      return std::acos(cosine) * 180.0 / kPi;
    }

    double perpendicular_distance(
        const common::CuboidEdge3D &lower_edge, const common::CuboidEdge3D &upper_edge,
        const common::Vec3 &direction)
    {
      const common::Vec3 lower_mid = (lower_edge.start + lower_edge.end).scale(0.5);
      const common::Vec3 upper_mid = (upper_edge.start + upper_edge.end).scale(0.5);
      const common::Vec3 delta = upper_mid - lower_mid;
      if (direction.norm() < 1e-9)
      {
        return delta.norm();
      }
      const common::Vec3 unit = direction.normalized();
      return (delta - unit.scale(delta.dot(unit))).norm();
    }

  } // namespace

  double support_overlap_ratio(
      const common::ObservedCuboid &lower, const common::ObservedCuboid &upper,
      double delta_yaw_rad)
  {
    const double lower_half = lower.dimensions.max() / 2.0;
    const double upper_half = upper.dimensions.max() / 2.0;
    if (lower_half <= 0.0 || upper_half <= 0.0)
    {
      return 0.0;
    }

    // 上层相对下层的水平偏移，变换到下层坐标系（下层自身 yaw 已归一，但整体旋转仍在）。
    // 重叠只取决于**相对**位置与相对偏航，因此把 offset 旋转 -lower.yaw 到下层系。
    const double lower_yaw = lower.pose.yaw;
    const double cos_l = std::cos(lower_yaw);
    const double sin_l = std::sin(lower_yaw);
    const double world_dx = upper.pose.position.x - lower.pose.position.x;
    const double world_dy = upper.pose.position.y - lower.pose.position.y;
    const common::Vec3 offset_lower_frame{
        cos_l * world_dx + sin_l * world_dy, -sin_l * world_dx + cos_l * world_dy, 0.0};

    const int grid = 40;
    int inside = 0;
    int total = 0;
    for (int i = 0; i <= grid; ++i)
    {
      for (int j = 0; j <= grid; ++j)
      {
        const double u = -upper_half + 2.0 * upper_half * i / grid;
        const double v = -upper_half + 2.0 * upper_half * j / grid;
        const common::Vec3 point = upper_point_in_lower_frame(u, v, delta_yaw_rad, offset_lower_frame);
        ++total;
        if (
            std::fabs(point.x) <= lower_half + 1e-9 && std::fabs(point.y) <= lower_half + 1e-9)
        {
          ++inside;
        }
      }
    }
    return static_cast<double>(inside) / static_cast<double>(total);
  }

  std::vector<common::EdgePairError> match_edges(
      const common::ObservedCuboid &lower, const common::ObservedCuboid &upper)
  {
    std::vector<common::EdgePairError> pairs;
    for (const common::CuboidEdge3D &lower_edge : lower.edges_3d)
    {
      if (!lower_edge.observable || lower_edge.edge_index < 0)
      {
        continue;
      }
      const common::CuboidEdge3D *upper_edge = nullptr;
      for (const common::CuboidEdge3D &candidate : upper.edges_3d)
      {
        if (!candidate.observable || candidate.edge_index < 0)
        {
          continue;
        }
        if (candidate.edge_index == lower_edge.edge_index)
        {
          upper_edge = &candidate;
          break;
        }
      }
      if (upper_edge == nullptr)
      {
        continue; // 该棱线只在其中一层可见：不配对，也不算"不合格"
      }

      common::EdgePairError pair;
      pair.lower_edge_index = lower_edge.edge_index;
      pair.upper_edge_index = upper_edge->edge_index;
      pair.direction_axis = lower_edge.direction_axis;
      pair.observable = true;

      const common::Vec3 lower_dir = edge_direction(lower_edge);
      const common::Vec3 upper_dir = edge_direction(*upper_edge);
      pair.angle_deg = parallel_angle_deg(lower_dir, upper_dir);
      if (std::isnan(pair.angle_deg))
      {
        pair.observable = false;
        pairs.push_back(pair);
        continue;
      }
      pair.distance_m = perpendicular_distance(lower_edge, *upper_edge, lower_dir);

      const common::Vec3 lower_mid = (lower_edge.start + lower_edge.end).scale(0.5);
      const common::Vec3 upper_mid = (upper_edge->start + upper_edge->end).scale(0.5);
      // 带符号偏移：转动到下层坐标系，这样 correction_x/y 与 dx/dy 同系可比。
      const double cos_l = std::cos(lower.pose.yaw);
      const double sin_l = std::sin(lower.pose.yaw);
      const common::Vec3 delta = upper_mid - lower_mid;
      pair.offset_x_m = cos_l * delta.x + sin_l * delta.y;
      pair.offset_y_m = -sin_l * delta.x + cos_l * delta.y;
      pair.endpoint_gap_m = std::fabs(upper_edge->length_m - lower_edge.length_m);
      pairs.push_back(pair);
    }
    return pairs;
  }

  common::LayerAlignment align_layers(
      const common::ObservedCuboid &lower, const common::ObservedCuboid &upper,
      const common::config::LayerAlignmentConfig &config, const std::string &tower_slot)
  {
    common::LayerAlignment alignment;
    alignment.tower_slot = tower_slot;
    alignment.lower_id = lower.track_id;
    alignment.upper_id = upper.track_id;
    alignment.frame_id = lower.frame_id;
    alignment.stamp_s = std::max(lower.stamp_s, upper.stamp_s);

    if (!lower.valid)
    {
      alignment.reason = "LOWER_UNOBSERVABLE";
      return alignment;
    }
    if (!upper.valid)
    {
      alignment.reason = "UPPER_UNOBSERVABLE";
      return alignment;
    }

    // 坐标系一致性：两层都必须是同一个 base_link。不同坐标系下的点相减**没有物理
    // 含义**，直接算出来的 dx/dy 可以任意大小，而它会被下游当成"偏了 3 m"去驱动底盘。
    if (lower.frame_id != upper.frame_id)
    {
      alignment.reason = "FRAME_MISMATCH";
      return alignment;
    }
    // 时间戳一致性：base_link 是**随时间变化**的刚体坐标系（底盘在动），
    // 不同时刻的两帧各自投影到"当时的 base_link"，两者之差包含底盘运动，
    // 不是层间几何关系。超过容差就拒绝比较，让调用方在同一帧内重测。
    const double stamp_delta = std::fabs(upper.stamp_s - lower.stamp_s);
    if (stamp_delta > config.max_pair_stamp_delta_s)
    {
      alignment.reason = "STAMP_MISMATCH";
      return alignment;
    }
    // 数值健全性：NaN 会让所有比较都为 false，从而**静默**地判成"合格"。
    // 这是最危险的一种失败方式，必须在比较之前挡掉。
    const auto finite = [](double value) { return std::isfinite(value); };
    if (!finite(lower.pose.position.x) || !finite(lower.pose.position.y) ||
        !finite(lower.pose.position.z) || !finite(upper.pose.position.x) ||
        !finite(upper.pose.position.y) || !finite(upper.pose.position.z) ||
        !finite(lower.pose.yaw) || !finite(upper.pose.yaw))
    {
      alignment.reason = "NON_FINITE_INPUT";
      return alignment;
    }

    alignment.dx_m = upper.pose.position.x - lower.pose.position.x;
    alignment.dy_m = upper.pose.position.y - lower.pose.position.y;
    alignment.delta_yaw_rad =
        common::normalize_yaw_quarter_turn(upper.pose.yaw - lower.pose.yaw);
    alignment.tilt_deg = std::max(
        lower.top_normal.angle_to_deg(common::Z_AXIS),
        upper.top_normal.angle_to_deg(common::Z_AXIS));
    alignment.support_overlap_ratio =
        support_overlap_ratio(lower, upper, alignment.delta_yaw_rad);

    // 上层底面投影相对下层中心（作为塔位中心近似）的最大水平包络。**只作信息输出**，
    // 不据此判定合格 —— "是否超出 500×500 建塔区"需要塔位真实中心与朝向（map 系），
    // 那是在位塔观测（observe_alignment）里结合 slot 中心做的事，纯 align_layers 没有它。
    const double upper_half = upper.dimensions.max() / 2.0;
    const double offset_norm = std::hypot(alignment.dx_m, alignment.dy_m);
    alignment.max_extent_m = offset_norm + upper_half * std::sqrt(2.0);

    // ===== M9：对应棱线 =====
    alignment.edge_pairs = match_edges(lower, upper);
    int observable_pairs = 0;
    for (const common::EdgePairError &pair : alignment.edge_pairs)
    {
      if (!pair.observable)
      {
        continue;
      }
      ++observable_pairs;
      alignment.edge_max_error_m = std::max(alignment.edge_max_error_m, pair.distance_m);
      alignment.edge_angle_error_deg = std::max(alignment.edge_angle_error_deg, pair.angle_deg);
    }
    alignment.edge_match_count = observable_pairs;
    alignment.edge_alignment_valid =
        observable_pairs >= std::max(1, config.min_edge_matches);

    // correction：对应棱线带符号偏移的中位数（对可疑的单条棱线不敏感）。
    // 只有边线证据可用时才给；否则保持 0 并让 edge_alignment_valid=false 说明"没测出来"。
    if (alignment.edge_alignment_valid)
    {
      std::vector<double> xs;
      std::vector<double> ys;
      xs.reserve(alignment.edge_pairs.size());
      ys.reserve(alignment.edge_pairs.size());
      for (const common::EdgePairError &pair : alignment.edge_pairs)
      {
        if (!pair.observable)
        {
          continue;
        }
        xs.push_back(pair.offset_x_m);
        ys.push_back(pair.offset_y_m);
      }
      const auto median = [](std::vector<double> values)
      {
        if (values.empty())
        {
          return 0.0;
        }
        const std::size_t middle = values.size() / 2;
        std::nth_element(values.begin(), values.begin() + static_cast<long>(middle), values.end());
        double result = values[middle];
        if (values.size() % 2 == 0)
        {
          const auto lower_it = std::max_element(values.begin(), values.begin() + static_cast<long>(middle));
          result = (*lower_it + result) / 2.0;
        }
        return result;
      };
      alignment.correction_x_m = median(xs);
      alignment.correction_y_m = median(ys);
    }

    const double center_offset = std::hypot(alignment.dx_m, alignment.dy_m);
    const double confidence = std::min(lower.confidence, upper.confidence);
    alignment.confidence = confidence;

    // ===== 中心不确定度：10 mm 门限下必须按"测量值 ± 不确定度"三值判定 =====
    // 只拿点估计 9.9 mm 就宣布"合格"是不负责的：真实值可能是 14 mm。
    //
    // 传播方式：dx = x_upper - x_lower 是两个**独立**估计之差，方差直接相加
    // （pose_covariance 的槽位语义是方差）。水平偏移 |(dx,dy)| 的 1σ 再按
    // σ = sqrt(var_x + var_y) 合成（两个正交分量的平方和，各自已是方差）。
    // 任一方向为 NaN（该方向只有一个约束、无法求离散度）时整条取 NaN =
    // "不确定度未知"，绝不假设很准。
    const double var_x = lower.pose_covariance[0] + upper.pose_covariance[0];
    const double var_y = lower.pose_covariance[1] + upper.pose_covariance[1];
    double sigma_h = std::numeric_limits<double>::quiet_NaN();
    if (finite(var_x) && finite(var_y) && var_x >= 0.0 && var_y >= 0.0)
    {
      sigma_h = std::sqrt(var_x + var_y);
      alignment.center_uncertainty_m = sigma_h;
    }

    // ===== 边线证据与中心证据的一致性 =====
    // 两条证据是从同一份几何里算出来的，理应同向。若边线说"全合格"而中心说"超限"，
    // 或反之，说明至少一条不可信（典型原因：某一条棱线关联到了错误的 OBB 棱）。
    const bool edges_ok = alignment.edge_alignment_valid &&
                          alignment.edge_max_error_m <= config.edge_max_error_m + kThresholdEps &&
                          alignment.edge_angle_error_deg <= config.edge_angle_error_deg + kThresholdEps;
    const bool center_ok = center_offset <= config.center_tolerance_m + kThresholdEps;
    if (alignment.edge_alignment_valid && edges_ok != center_ok)
    {
      alignment.edge_evidence_conflict = true;
      alignment.reason = "EVIDENCE_CONFLICT";
      return alignment;
    }

    // 不确定度门控放在"合不合格"之前：测不准的时候说"不合格"同样是有害的
    // （会驱动一次不必要的纠错动作），必须明确降级成 UNKNOWN。
    //
    // σ 未知（NaN）与 σ 已知但偏大是**两种不同情况**，不能用同一套逻辑：
    // * σ 已知且 > 门限：点估计 ± σ 跨过容差边界 -> 无法裁决 -> UNKNOWN；
    //   若点估计减去 σ 仍明确超限，则"确定不合格"，可以报出来（省一次重测）。
    // * σ 未知：连"点估计 ± 多少"都不知道，**没有任何可证明的边界**。
    //   此时把 σ 当 0 代入，等价于假设"测得很准"，正好是这条门控要防的错误 ——
    //   实测中 σ=NaN 恰恰意味着该方向只有一个约束（例如只看到一个侧面），
    //   是最不可信的情形，绝不能因此得到"确定超限"的强结论。
    //   对未知一律保守 UNKNOWN。
    if (!std::isfinite(sigma_h))
    {
      alignment.reason = "CENTER_UNCERTAINTY_UNKNOWN";
      return alignment;
    }
    if (sigma_h > config.pair_center_uncertainty_max_m + kThresholdEps)
    {
      // σ 已知：点估计减去 1σ 仍超限 -> 结论不依赖不确定度，可以直接判不合格。
      const bool definitely_exceeded =
        center_offset - sigma_h > config.center_tolerance_m + kThresholdEps;
      if (!definitely_exceeded)
      {
        alignment.reason = "CENTER_UNCERTAIN";
        return alignment;
      }
    }

    // 判定顺序：先"看不看得清"，再"合不合格"。看清但不合格给出明确 reason。
    if (!center_ok)
    {
      alignment.reason = "CENTER_OFFSET_EXCEEDED";
      return alignment;
    }
    if (std::fabs(alignment.delta_yaw_rad) >
        config.max_delta_yaw_deg * kPi / 180.0 + kThresholdEps)
    {
      alignment.reason = "YAW_EXCEEDED";
      return alignment;
    }
    if (alignment.tilt_deg > config.max_tilt_deg + kThresholdEps)
    {
      alignment.reason = "TILT_EXCEEDED";
      return alignment;
    }
    if (alignment.support_overlap_ratio < config.min_support_overlap_ratio - kThresholdEps)
    {
      alignment.reason = "SUPPORT_INSUFFICIENT";
      return alignment;
    }
    // 边线超限也单独报出来：它的物理含义与中心偏移不同（"哪条边不对"），
    // 行为树据此纠错的自由度也不同（绕着某条边修 vs 整体平移）。
    if (alignment.edge_alignment_valid &&
        alignment.edge_max_error_m > config.edge_max_error_m + kThresholdEps)
    {
      alignment.reason = "EDGE_DISTANCE_EXCEEDED";
      return alignment;
    }
    if (alignment.edge_alignment_valid &&
        alignment.edge_angle_error_deg > config.edge_angle_error_deg + kThresholdEps)
    {
      alignment.reason = "EDGE_ANGLE_EXCEEDED";
      return alignment;
    }
    alignment.valid = true;
    return alignment;
  }

  std::vector<LayerPair> pair_layers(
      const std::vector<common::ObservedCuboid> & cuboids,
      const common::config::LayerAlignmentConfig & config)
  {
    std::vector<LayerPair> pairs;
    if (cuboids.size() < 2U)
    {
      return pairs;
    }

    // 按 z 升序处理：上层的候选下层必然出现在更早的位置，一遍扫完即可。
    std::vector<std::size_t> order(cuboids.size());
    for (std::size_t index = 0; index < order.size(); ++index)
    {
      order[index] = index;
    }
    std::sort(order.begin(), order.end(), [&cuboids](std::size_t a, std::size_t b) {
      return cuboids[a].pose.position.z < cuboids[b].pose.position.z;
    });

    std::vector<bool> used_as_lower(cuboids.size(), false);
    for (std::size_t upper_pos = 1; upper_pos < order.size(); ++upper_pos)
    {
      const std::size_t upper_index = order[upper_pos];
      const common::ObservedCuboid & upper = cuboids[upper_index];
      if (!upper.valid)
      {
        continue;
      }
      std::size_t best_lower = cuboids.size();
      double best_score = std::numeric_limits<double>::infinity();
      for (std::size_t lower_pos = 0; lower_pos < upper_pos; ++lower_pos)
      {
        const std::size_t lower_index = order[lower_pos];
        const common::ObservedCuboid & lower = cuboids[lower_index];
        if (!lower.valid || used_as_lower[lower_index])
        {
          continue;
        }
        // 1. 塔位关联：不同塔位永不配对。两座塔的中心相距 0.35–0.5 m 量级，
        //    单纯靠几何半径是挡不住的（同列半径 0.4 m 会把隔壁塔的底层也算进来）。
        if (lower.tower_slot != upper.tower_slot)
        {
          continue;
        }
        // 2. 层号相邻：跨层（0 与 2）不配，缺中间层时不允许把上下两层当成相邻层。
        if (lower.layer_index >= 0 && upper.layer_index >= 0 &&
            std::abs(lower.layer_index - upper.layer_index) != 1)
        {
          continue;
        }
        // 3. 几何关联。
        const double expected_gap =
          (lower.dimensions.height + upper.dimensions.height) / 2.0;
        const double actual_gap = upper.pose.position.z - lower.pose.position.z;
        const double dz_error = std::fabs(actual_gap - expected_gap);
        if (dz_error > config.pair_dz_tolerance_m)
        {
          continue;
        }
        const double xy_distance = std::hypot(
          upper.pose.position.x - lower.pose.position.x,
          upper.pose.position.y - lower.pose.position.y);
        if (xy_distance > config.pair_xy_radius_m)
        {
          continue;
        }
        const double score = dz_error + 0.5 * xy_distance;
        if (score < best_score)
        {
          best_score = score;
          best_lower = lower_index;
        }
      }
      if (best_lower == cuboids.size())
      {
        continue;
      }
      used_as_lower[best_lower] = true;
      LayerPair pair;
      pair.lower_index = best_lower;
      pair.upper_index = upper_index;
      pair.tower_slot = upper.tower_slot;
      pairs.push_back(pair);
    }
    return pairs;
  }

  // ---------------------------------------------------------------------------
  // S0：整塔聚合
  // ---------------------------------------------------------------------------
  int required_pair_count(int layer_count)
  {
    if (layer_count >= 3)
    {
      return 2;
    }
    if (layer_count == 2)
    {
      return 1;
    }
    return 0;
  }

  common::TowerAlignmentSnapshot aggregate_tower_alignment(
      std::vector<common::LayerPairAlignment> pairs, int required_pairs, bool require_edges,
      const std::string & tower_slot, double stamp_s)
  {
    common::TowerAlignmentSnapshot snapshot;
    snapshot.tower_slot = tower_slot;
    snapshot.stamp_s = stamp_s;
    snapshot.required_pairs = required_pairs;
    // 按下层层号排序，让"第一对不合格"是稳定的（否则结论随输入顺序变，无法复现）。
    std::sort(
      pairs.begin(), pairs.end(),
      [](const common::LayerPairAlignment & a, const common::LayerPairAlignment & b)
      {
        return a.lower_layer < b.lower_layer;
      });
    snapshot.pairs = std::move(pairs);
    snapshot.observed_pairs = static_cast<int>(snapshot.pairs.size());

    for (const common::LayerPairAlignment & pair : snapshot.pairs)
    {
      if (pair.observable && pair.alignment.valid)
      {
        ++snapshot.verified_pairs;
      }
    }
    snapshot.complete = snapshot.observed_pairs >= required_pairs;

    // 规则 1：单层塔没有层对可比。这不是"验证通过"，是"无需验证"。
    if (required_pairs == 0)
    {
      snapshot.verified = true;
      return snapshot;
    }

    // 规则 2：有层对没测到（数量不足或该对不可观测）。
    if (!snapshot.complete)
    {
      snapshot.reason = "LAYER_PAIR_MISSING";
      return snapshot;
    }
    for (const common::LayerPairAlignment & pair : snapshot.pairs)
    {
      if (!pair.observable)
      {
        snapshot.reason = "LAYER_PAIR_UNOBSERVABLE";
        return snapshot;
      }
    }

    // 规则 3：中心通过但棱线证据不足。
    // 这是**必须单独报出来**的一种状态：行为树对此应换角度重测，
    // 而对"棱线超限"应纠错。把两者合并成 alignment_verified=false 一个布尔，
    // 行为树就只能猜。
    if (require_edges)
    {
      for (const common::LayerPairAlignment & pair : snapshot.pairs)
      {
        if (!pair.alignment.edge_alignment_valid)
        {
          snapshot.reason = "EDGE_EVIDENCE_MISSING";
          return snapshot;
        }
      }
    }

    // 规则 4：任一对不合格，取第一个的 reason（已按层号排序 -> 稳定）。
    for (const common::LayerPairAlignment & pair : snapshot.pairs)
    {
      if (!pair.alignment.valid)
      {
        snapshot.reason = pair.alignment.reason.empty() ? "ALIGNMENT_INVALID"
                                                        : pair.alignment.reason;
        return snapshot;
      }
    }

    snapshot.verified = true;
    return snapshot;
  }
} // namespace nvwa::perception
