#include "nvwa_br_perception_core/rgbd_pairing_queue.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace nvwa::perception {
RgbdPairingQueue::RgbdPairingQueue(std::size_t capacity, double tolerance_s,
                                   double wait_timeout_s, double reorder_grace_s)
    : capacity_(std::max<std::size_t>(1, capacity)),
      tolerance_s_(std::max(0.001, tolerance_s)),
      wait_timeout_s_(std::max(0.1, wait_timeout_s)),
      reorder_grace_s_(std::max(0.0, reorder_grace_s)) {}

void RgbdPairingQueue::record(const PairEvent& event) {
  if (event.result == PairResult::MATCHED) {
    ++counters_.ok_total;
  } else {
    ++counters_.fail_total;
    if (event.result == PairResult::TIMEOUT) ++counters_.timeout_total;
    if (event.result == PairResult::QUEUE_OVERFLOW) ++counters_.overflow_total;
    if (event.result == PairResult::INVALID_STAMP) ++counters_.invalid_total;
  }
}

std::vector<PairEvent> RgbdPairingQueue::push_rgb(double stamp_s, double now_s) {
  std::vector<PairEvent> out;
  ++counters_.rgb_total;
  if (!std::isfinite(stamp_s) || stamp_s <= 0.0 || !std::isfinite(now_s)) {
    const PairEvent event{PairResult::INVALID_STAMP, stamp_s, 0.0};
    record(event);
    out.push_back(event);
    return out;
  }
  if (pending_.size() >= capacity_) {
    const PairEvent event{PairResult::QUEUE_OVERFLOW, pending_.front().stamp_s, 0.0};
    record(event);
    out.push_back(event);
    pending_.pop_front();
  }
  pending_.push_back({stamp_s, now_s});
  return out;
}

std::vector<PairEvent> RgbdPairingQueue::reconcile(
    const std::vector<double>& depth_stamps, double now_s) {
  std::vector<PairEvent> out;
  if (!std::isfinite(now_s)) return out;

  std::vector<double> available;
  available.reserve(depth_stamps.size());
  for (double s : depth_stamps) {
    if (std::isfinite(s) && s > 0.0) available.push_back(s);
  }
  std::sort(available.begin(), available.end());
  available.erase(std::unique(available.begin(), available.end()), available.end());
  used_depth_stamps_.erase(
      std::remove_if(used_depth_stamps_.begin(), used_depth_stamps_.end(),
                     [&](double s) { return !std::binary_search(available.begin(), available.end(), s); }),
      used_depth_stamps_.end());

  // 全局按最小 stamp 差排序，不能简单先到先得：
  // RGB 100.000/100.040 + Depth 100.039 必须优先给第二帧。
  struct Match { std::size_t rgb_index; double depth_stamp; double gap; };
  std::vector<Match> candidates;
  for (std::size_t i = 0; i < pending_.size(); ++i) {
    for (double d : available) {
      if (std::find(used_depth_stamps_.begin(), used_depth_stamps_.end(), d) !=
          used_depth_stamps_.end()) continue;
      const double gap = std::abs(d - pending_[i].stamp_s);
      if (gap <= tolerance_s_) candidates.push_back({i, d, gap});
    }
  }
  std::sort(candidates.begin(), candidates.end(),
            [](const Match& a, const Match& b) {
              if (a.gap != b.gap) return a.gap < b.gap;
              return a.rgb_index < b.rgb_index;
            });
  std::vector<bool> rgb_used(pending_.size(), false);
  std::vector<PairEvent> matches(pending_.size(), {PairResult::MATCHED, 0.0, 0.0});
  for (const auto& candidate : candidates) {
    if (rgb_used[candidate.rgb_index] ||
        std::find(used_depth_stamps_.begin(), used_depth_stamps_.end(), candidate.depth_stamp) !=
            used_depth_stamps_.end()) continue;
    rgb_used[candidate.rgb_index] = true;
    used_depth_stamps_.push_back(candidate.depth_stamp);
    matches[candidate.rgb_index] =
        {PairResult::MATCHED, pending_[candidate.rgb_index].stamp_s, candidate.depth_stamp};
  }
  auto it = pending_.begin();
  std::size_t index = 0;
  while (it != pending_.end()) {
    const double elapsed = std::max(0.0, now_s - it->received_s);
    PairEvent event{PairResult::UNSYNCED, it->stamp_s, 0.0};
    bool finished = false;
    if (rgb_used[index]) {
      event = matches[index];
      finished = true;
    } else if (elapsed >= wait_timeout_s_) {
      event.result = PairResult::TIMEOUT;
      finished = true;
    } else if (!available.empty() && available.back() > it->stamp_s + tolerance_s_ &&
               elapsed >= reorder_grace_s_) {
      finished = true;
    }
    if (finished) {
      record(event);
      out.push_back(event);
      it = pending_.erase(it);
    } else {
      ++it;
    }
    ++index;
  }
  return out;
}

PairCounters RgbdPairingQueue::counters() const {
  PairCounters result = counters_;
  result.pending = static_cast<std::uint32_t>(pending_.size());
  return result;
}
}  // namespace nvwa::perception
