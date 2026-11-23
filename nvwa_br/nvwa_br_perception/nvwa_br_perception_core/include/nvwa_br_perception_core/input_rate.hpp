// 相机输入实况统计（对应话题 /nuwa/vision/debug/input_rate）。
//
// 为什么需要这一层
// ---------------
// "相机有画面、视觉却没结果"是一类高频故障，可能的原因至少有三种，而它们
// 在相机侧看起来**完全一样**：
//
//   1. 相机本来就没按预期频率出图（驱动/带宽/USB 问题）；
//   2. 相机在出图，但节点订阅侧收到的帧远少于相机发出的（DDS 默认配置丢大帧、
//      QoS 不匹配、发现失败）；
//   3. 节点收到了帧，但回调被慢处理堵住，实际处理频率远低于收帧频率。
//
// `ros2 topic hz` 只能看到"话题上有数据"，区分不出 2 与 3；相机侧 FPS 更看不到 2。
// 唯一能区分三者的量是**节点自己的回调计数**，所以必须把它统计出来并发布出去。
//
// 实测背景（2026-11-20）：848x480 的 `best_effort` 图像话题在同一份数据下，
// 同进程回环可达 11 Hz，但跨进程到达节点时 22 s 内只剩 0 次彩色回调 —— 说明
// 现象 2 在这套系统上是**真实存在**的，不是理论风险。
//
// 设计约束
// --------
// * 只用相对时间戳（`now_s` / `stamp_s` 同为秒）；本类不取时钟，便于测试。
// * 滑动窗口用事件时刻判断，不用固定 tick，避免"恰好跨窗口"时计数归零。
// * 频率口径：窗口内事件数 / 窗口长度。窗口未填满时给的是**下界**（偏保守），
//   调用方读 `filled()` 就知道是不是冷启动。
#pragma once

#include <cstdint>
#include <deque>
#include <vector>

namespace nvwa::perception
{
// ---------------------------------------------------------------------------
// 帧级同步配对：按 header.stamp 判断 RGB 与深度能否配上，且**与到达顺序无关**。
//
// 为什么不能"RGB 一到就判"：深度帧可能晚于 RGB 到达。若在 RGB 回调里只看已到达的
// 深度，会把"还没到的同帧深度"误判成失配（现场实测 47.7% 的失配里有相当一部分是这个）。
// ---------------------------------------------------------------------------
enum class SyncVerdict : std::uint8_t {
  SYNCED = 0,   // 在 tolerance 内找到配对深度
  PENDING = 1,  // 深度流还没覆盖到 rgb+tolerance，等更多深度帧
  UNSYNCED = 2, // 深度流已越过 rgb+tolerance，确定没有配对
};

struct SyncPairDecision {
  SyncVerdict verdict = SyncVerdict::PENDING;
  double depth_stamp_s = 0.0;  // SYNCED 时的配对深度时刻
};

// 纯函数：depth_stamps_sorted 必须是**升序**的已到达深度采集时刻。
SyncPairDecision judge_sync_pair(
  double rgb_stamp_s, const std::vector<double> & depth_stamps_sorted, double tolerance_s);

// 单条流的滑窗频率计。
class RateWindow
{
public:
  explicit RateWindow(double window_s = 1.0);

  // 记一次事件。now_s 是**收到**时刻（不是采集时刻），两者不同正是诊断价值所在。
  void tick(double now_s);

  // 窗口内事件数。
  std::size_t count(double now_s) const;

  // 窗口内事件频率（Hz）。
  double hz(double now_s) const;

  // 窗口是否已被数据填满（否则 hz() 是下界）。
  bool filled(double now_s) const;

  void reset();

private:
  void prune(double now_s) const;

  double window_s_;
  mutable std::deque<double> stamps_;
  mutable bool has_first_ = false;
  mutable double first_s_ = 0.0;
};

// 一次快照：给发布层用，不持有引用。
struct InputRateSnapshot
{
  double rgb_hz = 0.0;
  double depth_hz = 0.0;
  double info_hz = 0.0;
  double points_hz = 0.0;
  // 最近一帧的采集龄期 = now - 采集时刻；-1 表示还没收到过帧。
  double rgb_age_s = -1.0;
  double depth_age_s = -1.0;
  // 最近一次**帧级**配对成功时的 RGB/深度采集时刻差（毫秒）；-1 表示尚未配对过。
  // 注意口径：这是"相机原始帧"层面的配对，不含候选/ROI，与请求是否存在无关。
  double sync_delta_ms = -1.0;
  // 距最近一次帧级同步判定过去了多久（秒）；-1 表示还没做过判定。
  // 用它判断 sync_delta_ms 是否还新鲜 —— 只有旧的"成功值"留在那儿是最容易骗人的。
  double sync_age_s = -1.0;
  // 窗口内帧级配对成功 / 失败 的次数（每来一帧 RGB 记一次，与候选数无关）。
  std::uint32_t sync_ok = 0;
  std::uint32_t sync_fail = 0;
};

class InputRateMonitor
{
public:
  explicit InputRateMonitor(double window_s = 1.0);

  void on_rgb(double stamp_s, double now_s);
  void on_depth(double stamp_s, double now_s);
  void on_info(double now_s);
  void on_points(double now_s);

  // 帧级配对判定：每收到一帧 RGB 调一次（不是每个候选调一次）。
  // 成对时给出两个采集时刻（差值才是同步差）；失败时只需要时刻。
  void on_frame_synced(double image_stamp_s, double depth_stamp_s, double now_s);
  void on_frame_unsynced(double now_s);

  InputRateSnapshot snapshot(double now_s) const;

  void reset();

private:
  RateWindow rgb_;
  RateWindow depth_;
  RateWindow info_;
  RateWindow points_;
  RateWindow sync_ok_;
  RateWindow sync_fail_;
  double last_rgb_stamp_s_ = -1.0;
  double last_depth_stamp_s_ = -1.0;
  double sync_delta_ms_ = -1.0;
  double last_sync_at_s_ = -1.0;
  // 最近一次帧级判定是否配对成功。只有"最近一次是成功"且足够新，才展示 sync_delta_ms：
  // 只要之后出现过配不上的帧，那个旧的成功值就必须撤销（否则运维会被误导）。
  bool last_sync_ok_ = false;
  // 超过这个时长没有新的同步判定，就把 sync_delta_ms 当成过期值，不再展示。
  static constexpr double kSyncStaleS = 2.0;
};
}  // namespace nvwa::perception
