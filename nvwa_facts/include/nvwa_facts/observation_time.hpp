// 观测时间契约（R3.2）。
//
// 为什么必须有这个东西：`observe_top()` 曾经把**处理时刻** `now_s()` 当成观测时刻
// 写进事实（`result.stamp_s` / `SlotRecord.stamp_s`）。后果有两层：
//   1. 事实看起来比实际新鲜 —— 处理延迟被当成"刚采集"；
//   2. 更糟的是它根本不是传感器时间，拿它去比 TF、做动作后验证都没有意义。
//
// 这里把三个时刻分开，任何一个都不许冒充另一个：
//   observed_at_s  传感器采集时刻（图像/深度帧头里的 stamp）
//   received_at_s  本地回调收到该帧的时刻
//   processed_at_s 算法完成时刻
#pragma once

#include <cmath>
#include <limits>
#include <string>

namespace nvwa::facts
{
// 允许"观测时刻略微在未来"的容差。
// 为什么需要：相机与主机的时钟并不严格同源，几十毫秒的抖动是常态；
// 但把容差放得太大就等于接受"用未来的数据做判断"。
// 该常量被 pipeline.hpp / nvwa_br_mission_runner/fact.hpp 引用；
// 改造前它只在三处被**引用**却从未定义 —— 任何改动 pipeline.hpp 的编译都会炸，
// 只是因为头文件一直没被重编，这个洞一直没暴露。
// 值取 0.5 s：与历史提交 ae80995 记录的"单一来源=0.5"一致。那次提交声称新增了
// 本头文件，但文件实际不存在（只有三处引用），任何重编 pipeline.hpp 的构建都会炸。
constexpr double kObservationFutureToleranceS = 0.5;

struct ObservationTime
{
  double observed_at_s = std::numeric_limits<double>::quiet_NaN();
  double received_at_s = std::numeric_limits<double>::quiet_NaN();
  double processed_at_s = std::numeric_limits<double>::quiet_NaN();
  std::string frame_id;

  bool observed_valid() const { return std::isfinite(observed_at_s) && observed_at_s > 0.0; }
  bool processed_valid() const { return std::isfinite(processed_at_s); }

  // 从采集到处理的实际延迟。任一侧无效时返回 NaN —— 不许返回 0。
  double latency_s() const
  {
    if (!observed_valid() || !processed_valid()) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    return processed_at_s - observed_at_s;
  }

  // 时间域自洽：处理不早于采集（允许负延迟在容差内，照顾不同时钟源的抖动），
  // 且延迟不超过 max_latency_s（超了说明这不是同一批数据）。
  bool coherent(double max_latency_s, double negative_tolerance_s = 0.05) const
  {
    const double latency = latency_s();
    if (!std::isfinite(latency)) {
      return false;
    }
    if (latency < -negative_tolerance_s) {
      return false;  // 处理时刻早于采集时刻 -> 时钟域不对，或时间戳被覆盖过
    }
    return latency <= max_latency_s;
  }

  // 事实年龄：以处理时刻为"现在"来算，避免调用方各写一遍。
  double age_s() const { return latency_s(); }
};

// 只有 observed 有效时才允许构造事实时间；否则 observed_at_s 保持 NaN。
ObservationTime make_observation_time(
  double observed_at_s, double received_at_s, double processed_at_s,
  const std::string & frame_id);
}  // namespace nvwa::facts
