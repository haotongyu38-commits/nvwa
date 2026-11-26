// 配准证据门：判断"这次 GICP 配准是否真的可信"（A53-01 / F01～F04）。
//
// 为什么需要它
// ------------
// 外围指标全都无法证明配准成功。`map->odom` 恰好是单位阵，既可能是
// "配准成功且机器人恰在初始位姿"，也可能是"从未配准，只把 init_pose 原样发出"，
// 两者在 TF 上**完全一样**。能分开它们的只有配准器内部的证据。
//
// 为什么不用一个 bool 开关
// ------------------------
// 人工把某个 `registration_evidence_available` 置 true，等于凭"我说它可信"就放行。
// 那和"没发现异常"一样，都不构成证据。所以本门**只承认真实采样**。
//
// 四条容易漏的拒绝
// ----------------
//   * 负方差：只比上限的写法会放过 -100，因为它确实"没超过上限"。
//   * 内点比例与计数矛盾：消息说 0.95，实际 1/1000。比例必须自己算。
//   * 同一条证据重发：不查序号的话，重复三次就等于"三次独立配准成功"。
//   * NaN 时间戳：`std::abs(NaN - x) > tol` 恒为 false，比较会**静默通过**。
//
// 数学判据不在这里重复实现：协方差的合法性交给
// `nvwa_registration_health/covariance.hpp`。本文件只做时序、去重与策略。
#ifndef NVWA_LOCALIZATION_WATCHDOG__REGISTRATION_EVIDENCE_GATE_HPP_
#define NVWA_LOCALIZATION_WATCHDOG__REGISTRATION_EVIDENCE_GATE_HPP_

#include <array>
#include <cstdint>
#include <limits>
#include <string>

#include "nvwa_registration_health/covariance.hpp"

namespace nvwa
{
namespace watchdog
{

struct EvidencePolicy
{
  /// 证据的有效期（秒）。按采集时间算：一份刚收到但采于两秒前的证据是旧的。
  double max_age_s = 0.5;
  /// 采集时间允许超前 now 的容差（秒）。超前的 time 会让 age 变负，
  /// "过期"判定永远不成立——等于把开关短路。
  double max_future_skew_s = 0.05;

  /// 有效对应点比例下限（按**实际计数**算出来的比例）。
  double min_inlier_ratio = 0.30;
  /// 绝对内点数下限。比例达标但内点只有几十个时，统计上仍然没有意义。
  std::uint32_t min_inliers = 100;
  /// 对应点对数量下限。
  std::uint32_t min_correspondences = 200;
  /// 消息声称的比例与实际计数算出的比例允许的偏差。
  /// 超过就判数据自相矛盾——宁可不用，也不要去猜哪个是对的。
  double max_ratio_inconsistency = 0.05;

  /// 证据绑定的 TF 源时间戳与实际使用的 TF 相差超过它就判不匹配（秒）。
  double max_tf_binding_skew_s = 0.05;
  /// 连续多少次"未收敛"就判为配准失效（单次可能只是偶发）。
  int max_consecutive_not_converged = 3;
  /// 恢复可信需要连续多少次合格采样（滞回）。
  int good_frames_to_verify = 3;

  /// 协方差的数学判据（转交给 nvwa_registration_health）
  nvwa::registration::CovarianceParams covariance{};
};

/// 一次配准证据采样。所有"拿不到"的量都用 NaN 表达，不许填 0。
struct EvidenceSample
{
  /// 配准**尝试**序号，由配准器每次尝试递增（成功与否都占号）。
  /// 0 表示对方没有提供。
  ///
  /// 这是防重放的关键：没有它就无法区分"三次独立配准"与"同一条结果发了三次"。
  std::uint64_t sequence = 0;

  /// 配准器**会话身份**：每次启动换一个新值，进程生命周期内不变。
  /// 0 表示对方没有提供。
  ///
  /// 序号单独用不够：进程重启后序号会从头计，消费端只比大小的话，
  /// 重启后的 seq=1 要么被判"倒退"、要么（若旧证据还没过期）
  /// 让上一进程的证据被误认成当前证据。epoch 把这两个生命周期分开。
  std::uint64_t epoch = 0;

  bool converged = false;
  std::uint16_t iterations = 0;
  float fitness_score = std::numeric_limits<float>::quiet_NaN();
  float processing_time_ms = std::numeric_limits<float>::quiet_NaN();

  std::uint32_t correspondences = 0;
  std::uint32_t inliers = 0;
  /// 消息里声称的比例。只用于**交叉核对**，不直接采信。
  float inlier_ratio = std::numeric_limits<float>::quiet_NaN();

  std::uint32_t source_points = 0;
  std::uint32_t target_points = 0;

  /// ROS 顺序的 6x6 协方差：(x,y,z,roll,pitch,yaw)，单位 m²/rad²。
  nvwa::registration::RosCovariance pose_covariance =
    nvwa::registration::unknownCovariance();

  std::string prior_map_id;
  /// 点云**采集时间**。
  double source_stamp_s = std::numeric_limits<double>::quiet_NaN();
  /// 本证据对应的那一条 map->odom 的源时间戳。
  double tf_source_stamp_s = std::numeric_limits<double>::quiet_NaN();
};

enum class EvidenceStatus : std::uint8_t
{
  kMissing = 0,             ///< 从未收到证据
  kTimestampInvalid,        ///< 采集时间非法/超前
  kStale,                   ///< 证据过期
  kMapMismatch,             ///< 先验图版本不符（用错图）
  kNotConverged,            ///< 优化未收敛
  kTooFewCorrespondences,   ///< 对应点太少
  kInconsistentCounts,      ///< 内点数大于对应点数
  kTooFewInliers,           ///< 绝对内点数不足
  kInconsistentInlierRatio, ///< 声称比例与实际计数矛盾
  kLowInlierRatio,          ///< 有效对应点比例过低
  kCovarianceUnknown,       ///< 协方差缺失/非法/退化（数学库判定）
  kDuplicateEvidence,       ///< 与上一条完全相同的配准结果（重放）
  kSequenceRegression,      ///< 序号倒退：配准器重启或消息乱序
  kEpochChanged,            ///< 配准器会话变了：必须重新累积可信
  kTfMismatch,              ///< 证据与当前使用的 TF 不是同一帧
  kAcquiring,               ///< 本次合格但还没连续够帧数
  kValid,                   ///< 证据成立
};

const char * evidenceStatusName(EvidenceStatus status);

struct EvidenceVerdict
{
  EvidenceStatus status = EvidenceStatus::kMissing;
  /// 只有 kValid 才为 true。调用方**只能用这个字段**决定可信。
  bool verified = false;
  const char * reason = "REGISTRATION_EVIDENCE_MISSING";
  int consecutive_good = 0;
  int consecutive_not_converged = 0;
  /// 校验后的协方差结论。verified 时其中的 position_std/yaw_std 可直接用于发布。
  nvwa::registration::CovarianceReport covariance{};
};

/// 纯逻辑，不依赖 rclcpp。
class RegistrationEvidenceGate
{
public:
  RegistrationEvidenceGate() = default;
  explicit RegistrationEvidenceGate(const EvidencePolicy & policy) : policy_(policy) {}

  void reset();
  void reset(const EvidencePolicy & policy);

  /// 设定先验图身份。为空表示"未配置"，此时任何证据都判 kMapMismatch——
  /// 不知道用的是哪张图，就无法证明位姿对得上真实场地。
  void setExpectedMapId(std::string map_id);

  /// 收到一次证据采样。`receipt_s` 是收到它的时刻。
  void onEvidence(const EvidenceSample & sample, double receipt_s);

  /// 判定。`now_s` 用于过期判定，`current_tf_stamp_s` 是本次实际使用的
  /// map->odom 源时间戳（NaN 表示当前没有 TF）。
  ///
  /// 非 const：一旦判定出过期/错图/TF 不匹配/序号倒退，会**立即清空**
  /// 连续可信计数。重新可信必须重新累积，不能沿用崩溃前的旧计数。
  EvidenceVerdict verdict(double now_s, double current_tf_stamp_s);

  const EvidencePolicy & policy() const {return policy_;}

  const EvidenceSample & lastSample() const {return last_sample_;}

  bool hasSample() const {return has_sample_;}

  const std::string & expectedMapId() const {return expected_map_id_;}

private:
  EvidenceVerdict classify(const EvidenceSample & sample) const;

  void clearCounters();

  EvidencePolicy policy_{};
  std::string expected_map_id_{};

  bool has_sample_ = false;
  EvidenceSample last_sample_{};
  double last_receipt_s_ = 0.0;
  int consecutive_good_ = 0;
  int consecutive_not_converged_ = 0;

  // ---- 防重放状态 ----
  bool has_sequence_ = false;
  std::uint64_t last_sequence_ = 0;
  bool has_epoch_ = false;
  std::uint64_t last_epoch_ = 0;
  /// 最近一次收到的采样是否触发了会话切换（供 verdict 使用）
  bool last_epoch_changed_ = false;
  /// 最近一次被接受为"新证据"的采集时间，用于在没有序号时识别冻结结果。
  bool has_accepted_stamp_ = false;
  double last_accepted_source_stamp_ = 0.0;
  /// 最近一次收到的采样是否被判为重复（供 verdict 使用）
  bool last_was_duplicate_ = false;
};

}  // namespace watchdog
}  // namespace nvwa

#endif  // NVWA_LOCALIZATION_WATCHDOG__REGISTRATION_EVIDENCE_GATE_HPP_
