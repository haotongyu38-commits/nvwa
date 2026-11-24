// 配准耗时统计（A06）。
//
// 为什么单独一个类：任务书要求 P50/P95/P99，而"平均值"在配准里毫无意义——
// 偶尔一次 2 秒的配准就能把 2 Hz 的周期彻底打乱，但平均值只涨几十毫秒，
// 看不出来。必须看尾部。
#ifndef RELOCALIZATION_CLOUD_FILTER__TIMING_STATS_HPP_
#define RELOCALIZATION_CLOUD_FILTER__TIMING_STATS_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace nvwa
{
namespace relocalization
{

/// 定长环形缓冲的分位数统计。定长是为了长时间运行不涨内存。
class TimingStats
{
public:
  explicit TimingStats(std::size_t capacity = 200)
  : capacity_(capacity == 0 ? 1 : capacity) {samples_.reserve(capacity_);}

  void add(double milliseconds)
  {
    // 负值 / NaN / ±Inf 一律不记：Inf 会直接毁掉 max 和 P99（用例暴露过这个洞）
    if (!std::isfinite(milliseconds) || milliseconds < 0.0) {
      return;
    }
    if (samples_.size() < capacity_) {
      samples_.push_back(milliseconds);
      return;
    }
    // 满了就覆盖最旧的：只关心"最近的性能"，不关心开赛时的。
    samples_[cursor_] = milliseconds;
    cursor_ = (cursor_ + 1) % capacity_;
  }

  std::size_t size() const {return samples_.size();}

  bool empty() const {return samples_.empty();}

  /// 分位数：p ∈ [0, 1]。空样本返回 0。
  double percentile(double p) const
  {
    if (samples_.empty()) {
      return 0.0;
    }
    std::vector<double> sorted(samples_);
    std::sort(sorted.begin(), sorted.end());
    if (p <= 0.0) {return sorted.front();}
    if (p >= 1.0) {return sorted.back();}
    // 线性插值，样本少时比取整索引更稳
    const double idx = p * static_cast<double>(sorted.size() - 1);
    const std::size_t lo = static_cast<std::size_t>(idx);
    const std::size_t hi = std::min(lo + 1, sorted.size() - 1);
    const double w = idx - static_cast<double>(lo);
    return sorted[lo] * (1.0 - w) + sorted[hi] * w;
  }

  double p50() const {return percentile(0.50);}
  double p95() const {return percentile(0.95);}
  double p99() const {return percentile(0.99);}

  double min() const {return percentile(0.0);}
  double max() const {return percentile(1.0);}

  void clear()
  {
    samples_.clear();
    cursor_ = 0;
  }

private:
  std::size_t capacity_;
  std::vector<double> samples_;
  std::size_t cursor_ = 0;
};

}  // namespace relocalization
}  // namespace nvwa

#endif  // RELOCALIZATION_CLOUD_FILTER__TIMING_STATS_HPP_
