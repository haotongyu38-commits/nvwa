#include "nvwa_br_perception_core/input_rate.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
namespace nvwa::perception
{
  SyncPairDecision judge_sync_pair(
    double rgb_stamp_s, const std::vector<double> & depth_stamps_sorted, double tolerance_s)
  {
    SyncPairDecision decision;
    if (!std::isfinite(rgb_stamp_s) || depth_stamps_sorted.empty() || tolerance_s <= 0.0)
    {
      return decision;
    }
    double best_gap = std::numeric_limits<double>::infinity();
    double best_depth = 0.0;
    for (const double depth_stamp : depth_stamps_sorted)
    {
      const double gap = std::abs(depth_stamp - rgb_stamp_s);
      if (gap < best_gap)
      {
        best_gap = gap;
        best_depth = depth_stamp;
      }
    }
    if (best_gap <= tolerance_s)
    {
      decision.verdict = SyncVerdict::SYNCED;
      decision.depth_stamp_s = best_depth;
      return decision;
    }
    // 深度流已经越过 rgb+tolerance：确定没有配对。
    if (depth_stamps_sorted.back() > rgb_stamp_s + tolerance_s)
    {
      decision.verdict = SyncVerdict::UNSYNCED;
    }
    // 否则 PENDING：等更多深度帧覆盖窗口。
    return decision;
  }

  RateWindow::RateWindow(double window_s)
      : window_s_(window_s > 0.0 ? window_s : 1.0)
  {
  }

  void RateWindow::tick(double now_s)
  {
    if (!std::isfinite(now_s))
    {
      return;
    }
    if (!has_first_)
    {
      has_first_ = true;
      first_s_ = now_s;
    }
    stamps_.push_back(now_s);
    prune(now_s);
  }

  void RateWindow::prune(double now_s) const
  {
    // 只保留 (now - window, now] 内的事件。用严格大于下界，窗口边缘不重复计数。
    const double lower = now_s - window_s_;
    while (!stamps_.empty() && stamps_.front() <= lower)
    {
      stamps_.pop_front();
    }
  }

  std::size_t RateWindow::count(double now_s) const
  {
    if (!std::isfinite(now_s))
    {
      return 0U;
    }
    prune(now_s);
    return stamps_.size();
  }

  double RateWindow::hz(double now_s) const
  {
    if (!std::isfinite(now_s))
    {
      return 0.0;
    }
    return static_cast<double>(count(now_s)) / window_s_;
  }

  bool RateWindow::filled(double now_s) const
  {
    if (!has_first_ || !std::isfinite(now_s))
    {
      return false;
    }
    return (now_s - first_s_) >= window_s_;
  }

  void RateWindow::reset()
  {
    stamps_.clear();
    has_first_ = false;
    first_s_ = 0.0;
  }

  InputRateMonitor::InputRateMonitor(double window_s)
      : rgb_(window_s),
        depth_(window_s),
        info_(window_s),
        points_(window_s),
        sync_ok_(window_s),
        sync_fail_(window_s)
  {
  }

  void InputRateMonitor::on_rgb(double stamp_s, double now_s)
  {
    rgb_.tick(now_s);
    if (std::isfinite(stamp_s) && stamp_s > 0.0)
    {
      last_rgb_stamp_s_ = stamp_s;
    }
  }

  void InputRateMonitor::on_depth(double stamp_s, double now_s)
  {
    depth_.tick(now_s);
    if (std::isfinite(stamp_s) && stamp_s > 0.0)
    {
      last_depth_stamp_s_ = stamp_s;
    }
  }

  void InputRateMonitor::on_info(double now_s)
  {
    info_.tick(now_s);
  }

  void InputRateMonitor::on_points(double now_s)
  {
    points_.tick(now_s);
  }

  void InputRateMonitor::on_frame_synced(
      double image_stamp_s, double depth_stamp_s, double now_s)
  {
    sync_ok_.tick(now_s);
    last_sync_at_s_ = now_s;
    last_sync_ok_ = true;
    if (std::isfinite(image_stamp_s) && std::isfinite(depth_stamp_s) &&
        image_stamp_s > 0.0 && depth_stamp_s > 0.0)
    {
      sync_delta_ms_ = std::abs(image_stamp_s - depth_stamp_s) * 1000.0;
    }
  }

  void InputRateMonitor::on_frame_unsynced(double now_s)
  {
    sync_fail_.tick(now_s);
    last_sync_at_s_ = now_s;
    last_sync_ok_ = false;
  }

  InputRateSnapshot InputRateMonitor::snapshot(double now_s) const
  {
    InputRateSnapshot out;
    out.rgb_hz = rgb_.hz(now_s);
    out.depth_hz = depth_.hz(now_s);
    out.info_hz = info_.hz(now_s);
    out.points_hz = points_.hz(now_s);
    out.sync_ok = static_cast<std::uint32_t>(sync_ok_.count(now_s));
    out.sync_fail = static_cast<std::uint32_t>(sync_fail_.count(now_s));
    // 同步差只在"最近确实做过帧级判定"时才展示：保留一个几秒前的成功值
    // 等于告诉运维"同步是好的"，而实际可能早就没配上了。
    if (last_sync_ok_ && last_sync_at_s_ >= 0.0 && (now_s - last_sync_at_s_) <= kSyncStaleS)
    {
      out.sync_delta_ms = sync_delta_ms_;
      out.sync_age_s = std::max(0.0, now_s - last_sync_at_s_);
    }
    if (last_rgb_stamp_s_ > 0.0)
    {
      out.rgb_age_s = std::max(0.0, now_s - last_rgb_stamp_s_);
    }
    if (last_depth_stamp_s_ > 0.0)
    {
      out.depth_age_s = std::max(0.0, now_s - last_depth_stamp_s_);
    }
    return out;
  }

  void InputRateMonitor::reset()
  {
    rgb_.reset();
    depth_.reset();
    info_.reset();
    points_.reset();
    sync_ok_.reset();
    sync_fail_.reset();
    last_sync_at_s_ = -1.0;
    last_rgb_stamp_s_ = -1.0;
    last_depth_stamp_s_ = -1.0;
    sync_delta_ms_ = -1.0;
  }
} // namespace nvwa::perception
