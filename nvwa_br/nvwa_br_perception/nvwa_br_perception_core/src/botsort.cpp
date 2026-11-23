#include "nvwa_br_perception_core/botsort.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace nvwa::perception
{
  namespace
  {
    constexpr double kForbiddenCost = 1e6;
    double iou(const std::array<double, 4> &left, const std::array<double, 4> &right)
    {
      const double x0 = std::max(left[0], right[0]);
      const double y0 = std::max(left[1], right[1]);
      const double x1 = std::min(left[2], right[2]);
      const double y1 = std::min(left[3], right[3]);
      const double intersection = std::max(0.0, x1 - x0) * std::max(0.0, y1 - y0);
      const double area_left = std::max(0.0, left[2] - left[0]) * std::max(0.0, left[3] - left[1]);
      const double area_right = std::max(0.0, right[2] - right[0]) * std::max(0.0, right[3] - right[1]);
      return intersection / std::max(area_left + area_right - intersection, 1e-9);
    }

    std::array<double, 4> to_xywh(const std::array<double, 4> &tlbr)
    {
      return std::array<double, 4>{{(tlbr[0] + tlbr[2]) / 2.0, (tlbr[1] + tlbr[3]) / 2.0, std::max(1.0, tlbr[2] - tlbr[0]),
                                    std::max(1.0, tlbr[3] - tlbr[1])}};
    }
    std::pair<KalmanVec, KalmanMat> initiate(const std::array<double, 4> &measurement)
    {
      KalmanVec mean{};
      for (std::size_t index = 0; index < 4; ++index)
      {
        mean[index] = measurement[index];
      }
      const double scale_w = std::max(measurement[2], 2.0);
      const double scale_h = std::max(measurement[3], 2.0);
      KalmanMat covariance{};
      const std::array<double, 8> diagonal{{scale_w * 0.10, scale_w * 0.10, scale_h * 0.10, scale_h * 0.10,
                                            scale_w * 0.50, scale_w * 0.50, scale_h * 0.50, scale_h * 0.50}};
      for (std::size_t index = 0; index < 8; ++index)
      {
        covariance[index][index] = diagonal[index] * diagonal[index];
      }
      return {mean, covariance};
    }

    std::pair<KalmanVec, KalmanMat> predict(const KalmanVec &mean, const KalmanMat &covariance)
    {
      // F = I，且 F[0..3][4..7] = 1：位置 += 速度。
      KalmanVec predicted_mean = mean;
      for (std::size_t index = 0; index < 4; ++index)
      {
        predicted_mean[index] = mean[index] + mean[index + 4];
      }

      const double scale_w = std::max(mean[2], 2.0);
      const double scale_h = std::max(mean[3], 2.0);
      const std::array<double, 8> diagonal{{scale_w * 0.05, scale_w * 0.05, scale_h * 0.05, scale_h * 0.05,
                                            scale_w * 0.0125, scale_w * 0.0125, scale_h * 0.0125, scale_h * 0.0125}};

      // P' = F P Fᵀ + Q。F 只有"位置行 += 速度行"这一项，所以可以展开成三项加法，
      // 省掉两次 8x8 乘法（本函数在 5 Hz ~ 15 Hz 的关联器里是每帧热路径）。
      KalmanMat predicted{};
      for (std::size_t row = 0; row < 8; ++row)
      {
        for (std::size_t column = 0; column < 8; ++column)
        {
          // (F P Fᵀ)[i][j] 展开后恰好是四项：
          //   P[i][j] + P[i][j+4](j<4) + P[i+4][j](i<4) + P[i+4][j+4](i<4 且 j<4)
          const double base = covariance[row][column];
          const double column_velocity = column < 4 ? covariance[row][column + 4] : 0.0;
          const double row_velocity = row < 4 ? covariance[row + 4][column] : 0.0;
          const double both = (row < 4 && column < 4) ? covariance[row + 4][column + 4] : 0.0;
          predicted[row][column] = base + column_velocity + row_velocity + both;
        }
      }
      for (std::size_t index = 0; index < 8; ++index)
      {
        predicted[index][index] += diagonal[index] * diagonal[index];
      }
      return {predicted_mean, predicted};
    }

    bool invert_4x4(const std::array<std::array<double, 4>, 4> &matrix,
                    std::array<std::array<double, 4>, 4> *inverse)
    {
      std::array<std::array<double, 8>, 4> work{};
      for (std::size_t row = 0; row < 4; ++row)
      {
        for (std::size_t column = 0; column < 4; ++column)
        {
          work[row][column] = matrix[row][column];
        }
        work[row][row + 4] = 1.0;
      }
      for (std::size_t pivot = 0; pivot < 4; ++pivot)
      {
        std::size_t best = pivot;
        for (std::size_t row = pivot + 1; row < 4; ++row)
        {
          if (std::fabs(work[row][pivot]) > std::fabs(work[best][pivot]))
          {
            best = row;
          }
        }
        if (std::fabs(work[best][pivot]) < 1e-12)
        {
          return false;
        }
        if (best != pivot)
        {
          std::swap(work[best], work[pivot]);
        }
        const double divisor = work[pivot][pivot];
        for (std::size_t column = 0; column < 8; ++column)
        {
          work[pivot][column] /= divisor;
        }
        for (std::size_t row = 0; row < 4; ++row)
        {
          if (row == pivot)
          {
            continue;
          }
          const double factor = work[row][pivot];
          if (factor == 0.0)
          {
            continue;
          }
          for (std::size_t column = 0; column < 8; ++column)
          {
            work[row][column] -= factor * work[pivot][column];
          }
        }
      }
      for (std::size_t row = 0; row < 4; ++row)
      {
        for (std::size_t column = 0; column < 4; ++column)
        {
          (*inverse)[row][column] = work[row][column + 4];
        }
      }
      return true;
    }

    std::pair<KalmanVec, KalmanMat> kalman_update(
        const KalmanVec &mean, const KalmanMat &covariance, const std::array<double, 4> &measurement)
    {
      // H = [I₄ 0₄]：只观测位置框，不直接观测速度。
      const double scale_w = std::max(measurement[2], 2.0);
      const double scale_h = std::max(measurement[3], 2.0);
      const std::array<std::array<double, 4>, 4> noise{{
          {{(scale_w * 0.05) * (scale_w * 0.05), 0.0, 0.0, 0.0}},
          {{0.0, (scale_w * 0.05) * (scale_w * 0.05), 0.0, 0.0}},
          {{0.0, 0.0, (scale_h * 0.05) * (scale_h * 0.05), 0.0}},
          {{0.0, 0.0, 0.0, (scale_h * 0.05) * (scale_h * 0.05)}},
      }};

      // S = H P Hᵀ + R = P[0:4,0:4] + R
      std::array<std::array<double, 4>, 4> innovation_covariance{};
      for (std::size_t row = 0; row < 4; ++row)
      {
        for (std::size_t column = 0; column < 4; ++column)
        {
          innovation_covariance[row][column] = covariance[row][column] + noise[row][column];
        }
      }
      std::array<std::array<double, 4>, 4> inverse{};
      if (!invert_4x4(innovation_covariance, &inverse))
      {
        // 奇异：这一步不更新（保持预测）。给 0 增益比给出 inf 增益安全得多。
        return {mean, covariance};
      }

      // P Hᵀ = P[:, 0:4]（8x4），K = (P Hᵀ) S⁻¹（8x4）。
      std::array<std::array<double, 4>, 8> gain{};
      for (std::size_t row = 0; row < 8; ++row)
      {
        for (std::size_t column = 0; column < 4; ++column)
        {
          double sum = 0.0;
          for (std::size_t inner = 0; inner < 4; ++inner)
          {
            sum += covariance[row][inner] * inverse[inner][column];
          }
          gain[row][column] = sum;
        }
      }

      KalmanVec corrected = mean;
      for (std::size_t row = 0; row < 8; ++row)
      {
        double delta = 0.0;
        for (std::size_t column = 0; column < 4; ++column)
        {
          delta += gain[row][column] * (measurement[column] - mean[column]);
        }
        corrected[row] = mean[row] + delta;
      }

      // P' = P − K S Kᵀ，随后对称化。
      KalmanMat updated{};
      for (std::size_t row = 0; row < 8; ++row)
      {
        for (std::size_t column = 0; column < 8; ++column)
        {
          double correction = 0.0;
          for (std::size_t outer = 0; outer < 4; ++outer)
          {
            for (std::size_t inner = 0; inner < 4; ++inner)
            {
              correction += gain[row][outer] * innovation_covariance[outer][inner] * gain[column][inner];
            }
          }
          updated[row][column] = covariance[row][column] - correction;
        }
      }
      for (std::size_t row = 0; row < 8; ++row)
      {
        for (std::size_t column = row + 1; column < 8; ++column)
        {
          const double symmetric = (updated[row][column] + updated[column][row]) / 2.0;
          updated[row][column] = symmetric;
          updated[column][row] = symmetric;
        }
      }
      return {corrected, updated};
    }

    std::vector<std::pair<int, int>> hungarian_assign(const std::vector<std::vector<double>> &cost)
    {
      const int rows = static_cast<int>(cost.size());
      const int cols = rows > 0 ? static_cast<int>(cost[0].size()) : 0;
      if (rows == 0 || cols == 0)
      {
        return {};
      }
      // 行多于列：转置后求解，再把结果换回来。
      if (rows > cols)
      {
        std::vector<std::vector<double>> transposed(cols, std::vector<double>(rows, 0.0));
        for (int row = 0; row < rows; ++row)
        {
          for (int column = 0; column < cols; ++column)
          {
            transposed[column][row] = cost[row][column];
          }
        }
        const std::vector<std::pair<int, int>> swapped = hungarian_assign(transposed);
        std::vector<std::pair<int, int>> result;
        result.reserve(swapped.size());
        for (const auto &pair : swapped)
        {
          result.emplace_back(pair.second, pair.first);
        }
        return result;
      }

      const int n = rows;
      const int m = cols;
      const double infinity = std::numeric_limits<double>::infinity();
      std::vector<double> u(n + 1, 0.0);
      std::vector<double> v(m + 1, 0.0);
      std::vector<int> p(m + 1, 0);
      std::vector<int> way(m + 1, 0);
      for (int row = 1; row <= n; ++row)
      {
        p[0] = row;
        int column0 = 0;
        std::vector<double> min_value(m + 1, infinity);
        std::vector<char> used(m + 1, 0);
        do
        {
          used[column0] = 1;
          const int row0 = p[column0];
          int column1 = -1;
          double delta = infinity;
          for (int column = 1; column <= m; ++column)
          {
            if (used[column])
            {
              continue;
            }
            const double current = cost[row0 - 1][column - 1] - u[row0] - v[column];
            if (current < min_value[column])
            {
              min_value[column] = current;
              way[column] = column0;
            }
            if (min_value[column] < delta)
            {
              delta = min_value[column];
              column1 = column;
            }
          }
          if (column1 < 0)
          {
            break; // 数值退化（全 inf），放弃剩余行。
          }
          for (int column = 0; column <= m; ++column)
          {
            if (used[column])
            {
              u[p[column]] += delta;
              v[column] -= delta;
            }
            else
            {
              min_value[column] -= delta;
            }
          }
          column0 = column1;
        } while (p[column0] != 0);
        do
        {
          const int column1 = way[column0];
          p[column0] = p[column1];
          column0 = column1;
        } while (column0 != 0);
      }

      std::vector<std::pair<int, int>> pairs;
      for (int column = 1; column <= m; ++column)
      {
        if (p[column] != 0)
        {
          pairs.emplace_back(p[column] - 1, column - 1);
        }
      }
      std::sort(pairs.begin(), pairs.end());
      return pairs;
    }

  } // namespace

  std::array<double, 4> BoTSortRealtimeTracker::Track::tlbr() const
  {
    const double cx = mean[0];
    const double cy = mean[1];
    const double width = mean[2];
    const double height = mean[3];
    return std::array<double, 4>{{cx - width / 2.0, cy - height / 2.0, cx + width / 2.0,
                                  cy + height / 2.0}};
  }

  BoTSortRealtimeTracker::BoTSortRealtimeTracker(const common::config::TrackingConfig &config)
      : high_threshold_(config.high_threshold),
        low_threshold_(config.low_threshold),
        new_track_threshold_(config.new_track_threshold),
        match_threshold_(config.match_threshold),
        max_missed_(config.max_missed_frames)
  {
  }

  std::size_t BoTSortRealtimeTracker::track_count() const
  {
    return tracks_.size();
  }

  std::tuple<std::vector<std::pair<int, int>>, std::vector<int>, std::vector<int>>
  BoTSortRealtimeTracker::associate(
      const std::vector<Track> &tracks, const std::vector<BoxDetection> &detections,
      const std::vector<int> &detection_indices, double threshold)
  {
    std::vector<std::pair<int, int>> matches;
    if (tracks.empty() || detection_indices.empty())
    {
      std::vector<int> all_tracks(tracks.size());
      for (std::size_t index = 0; index < tracks.size(); ++index)
      {
        all_tracks[index] = static_cast<int>(index);
      }
      return {matches, all_tracks, detection_indices};
    }

    // 原始代价（含 inf）用于最后的 threshold 过滤；送进匈牙利的是"inf -> 大有限值"的副本。
    std::vector<std::vector<double>> costs(
        tracks.size(), std::vector<double>(detection_indices.size(),
                                           std::numeric_limits<double>::infinity()));
    std::vector<std::vector<double>> solver_costs(
        tracks.size(), std::vector<double>(detection_indices.size(), kForbiddenCost));
    for (std::size_t row = 0; row < tracks.size(); ++row)
    {
      for (std::size_t column = 0; column < detection_indices.size(); ++column)
      {
        const BoxDetection &detection = detections[static_cast<std::size_t>(detection_indices[column])];
        if (tracks[row].class_id != detection.class_id)
        {
          continue;
        }
        const double cost = 1.0 - iou(tracks[row].tlbr(), detection.tlbr);
        costs[row][column] = cost;
        solver_costs[row][column] = cost;
      }
    }

    const std::vector<std::pair<int, int>> assignment = hungarian_assign(solver_costs);
    std::vector<int> used_tracks;
    std::vector<int> used_detections;
    for (const auto &pair : assignment)
    {
      const std::size_t row = static_cast<std::size_t>(pair.first);
      const std::size_t column = static_cast<std::size_t>(pair.second);
      if (row >= costs.size() || column >= costs[row].size())
      {
        continue;
      }
      if (!std::isfinite(costs[row][column]) || costs[row][column] > threshold)
      {
        // "假匹配"（跨品类或 IoU 不够）-> 丢弃，交给"未匹配"分支。
        continue;
      }
      matches.emplace_back(pair.first, detection_indices[column]);
      used_tracks.push_back(pair.first);
      used_detections.push_back(detection_indices[column]);
    }

    std::vector<int> unmatched_tracks;
    for (int index = 0; index < static_cast<int>(tracks.size()); ++index)
    {
      if (std::find(used_tracks.begin(), used_tracks.end(), index) == used_tracks.end())
      {
        unmatched_tracks.push_back(index);
      }
    }
    std::vector<int> unmatched_detections;
    for (const int detection_index : detection_indices)
    {
      if (std::find(used_detections.begin(), used_detections.end(), detection_index) ==
          used_detections.end())
      {
        unmatched_detections.push_back(detection_index);
      }
    }
    return {matches, unmatched_tracks, unmatched_detections};
  }

  std::vector<TrackAssignment> BoTSortRealtimeTracker::update(
      const std::vector<BoxDetection> &detections)
  {
    for (Track &track : tracks_)
    {
      const std::pair<KalmanVec, KalmanMat> step = predict(track.mean, track.covariance);
      track.mean = step.first;
      track.covariance = step.second;
      ++track.missed;
    }

    std::vector<int> high;
    std::vector<int> low;
    for (std::size_t index = 0; index < detections.size(); ++index)
    {
      const double score = detections[index].score;
      if (score >= high_threshold_)
      {
        high.push_back(static_cast<int>(index));
      }
      else if (score >= low_threshold_)
      {
        low.push_back(static_cast<int>(index));
      }
    }

    std::vector<TrackAssignment> assignments;

    const auto first = associate(tracks_, detections, high, match_threshold_);
    for (const auto &pair : std::get<0>(first))
    {
      Track &track = tracks_[static_cast<std::size_t>(pair.first)];
      const BoxDetection &detection = detections[static_cast<std::size_t>(pair.second)];
      const std::pair<KalmanVec, KalmanMat> step =
          kalman_update(track.mean, track.covariance, to_xywh(detection.tlbr));
      track.mean = step.first;
      track.covariance = step.second;
      track.slot_id = detection.slot_id;
      ++track.hits;
      track.missed = 0;
      assignments.push_back(TrackAssignment{detection.slot_id, track.track_id, track.hits});
    }

    // 第二阶段：低置信度检测只能"续命"已有轨迹，**不允许新建**（ByteTrack 的关键约束）。
    // 放宽阈值到 0.50：低分框的 IoU 本来就偏低，用同样的 0.75 会几乎全部漏配。
    std::vector<int> survivors;
    for (const int index : std::get<1>(first))
    {
      if (tracks_[static_cast<std::size_t>(index)].hits > 0)
      {
        survivors.push_back(index);
      }
    }
    if (!survivors.empty())
    {
      std::vector<Track> subset;
      subset.reserve(survivors.size());
      for (const int index : survivors)
      {
        subset.push_back(tracks_[static_cast<std::size_t>(index)]);
      }
      const auto second =
          associate(subset, detections, low, std::min(match_threshold_, 0.50));
      for (const auto &pair : std::get<0>(second))
      {
        Track &track = tracks_[static_cast<std::size_t>(survivors[static_cast<std::size_t>(pair.first)])];
        const BoxDetection &detection = detections[static_cast<std::size_t>(pair.second)];
        const std::pair<KalmanVec, KalmanMat> step =
            kalman_update(track.mean, track.covariance, to_xywh(detection.tlbr));
        track.mean = step.first;
        track.covariance = step.second;
        track.slot_id = detection.slot_id;
        ++track.hits;
        track.missed = 0;
        assignments.push_back(TrackAssignment{detection.slot_id, track.track_id, track.hits});
      }
    }

    for (const int detection_index : std::get<2>(first))
    {
      const BoxDetection &detection = detections[static_cast<std::size_t>(detection_index)];
      if (detection.score < new_track_threshold_)
      {
        continue; // 置信度不够，不新建轨迹（避免噪声造 id）
      }
      const std::pair<KalmanVec, KalmanMat> initial = initiate(to_xywh(detection.tlbr));
      Track track;
      track.track_id = next_id_;
      track.class_id = detection.class_id;
      track.slot_id = detection.slot_id;
      track.mean = initial.first;
      track.covariance = initial.second;
      track.hits = 1;
      track.missed = 0;
      tracks_.push_back(track);
      ++next_id_;
      assignments.push_back(
          TrackAssignment{detection.slot_id, tracks_.back().track_id, tracks_.back().hits});
    }

    tracks_.erase(
        std::remove_if(
            tracks_.begin(), tracks_.end(),
            [this](const Track &track)
            { return track.missed > max_missed_; }),
        tracks_.end());
    return assignments;
  }
} // namespace nvwa::perception
