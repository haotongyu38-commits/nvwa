#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <vector>

namespace nvwa::perception {
enum class PairResult : std::uint8_t {
  MATCHED, UNSYNCED, TIMEOUT, QUEUE_OVERFLOW, INVALID_STAMP
};
struct PairEvent {
  PairResult result;
  double rgb_stamp_s;
  double depth_stamp_s;
};
struct PairCounters {
  std::uint64_t rgb_total = 0;
  std::uint64_t ok_total = 0;
  std::uint64_t fail_total = 0;
  std::uint64_t timeout_total = 0;
  std::uint64_t overflow_total = 0;
  std::uint64_t invalid_total = 0;
  std::uint32_t pending = 0;
};
class RgbdPairingQueue {
public:
  explicit RgbdPairingQueue(std::size_t capacity = 32,
                            double tolerance_s = 0.060,
                            double wait_timeout_s = 0.8,
                            double reorder_grace_s = 0.15);
  std::vector<PairEvent> push_rgb(double stamp_s, double now_s);
  std::vector<PairEvent> reconcile(const std::vector<double>& depth_stamps, double now_s);
  PairCounters counters() const;
private:
  struct Pending { double stamp_s; double received_s; };
  void record(const PairEvent& event);
  std::deque<Pending> pending_;
  std::vector<double> used_depth_stamps_;
  PairCounters counters_;
  std::size_t capacity_;
  double tolerance_s_;
  double wait_timeout_s_;
  double reorder_grace_s_;
};
}  // namespace nvwa::perception
