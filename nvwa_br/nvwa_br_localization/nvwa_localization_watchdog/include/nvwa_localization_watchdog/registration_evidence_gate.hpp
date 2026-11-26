// 配准证据门：判断"这次 GICP 配准是否真的可信"。
//
// 为什么需要它
// ------------
// 外围指标全都无法证明配准成功。`map->odom` 恰好是单位阵，既可能是
// "配准成功且机器人恰在初始位姿"，也可能是"从未配准，只把 init_pose 原样发出"，
// 两者在 TF 上**完全一样**。能分开它们的只有配准器内部的证据：
// 收敛标志、inlier 数、位姿协方差、先验图版本。
//
// 为什么不用一个 bool 开关
// ------------------------
// 人工把 `registration_evidence_available` 置 true，等于凭"我说它可信"就放行。
// 那和"没发现异常"一样，都不构成证据。所以本门**只承认真实采样**：
// 没有采样就是 MISSING，采样不过关就是对应的拒绝原因，绝无旁路。
//
// 滞留与滞回
// ----------
//   * 任何一次不合格采样立刻撤销可信（不靠"等它自己好"）；
//   * 恢复可信要连续 N 次合格采样（防抖，避免单帧抖动来回切）；
//   * 证据过期（按**采集时间**算，不是接收时间）即撤销。
#ifndef NVWA_LOCALIZATION_WATCHDOG__REGISTRATION_EVIDENCE_GATE_HPP_
#define NVWA_LOCALIZATION_WATCHDOG__REGISTRATION_EVIDENCE_GATE_HPP_

#include <array>
#include <cstdint>
#include <string>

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
  /// 有效对应点比例下限。
  double min_inlier_ratio = 0.30;
  /// 对应点对数量下限。
  std::uint32_t min_correspondences = 100;
  /// 位姿协方差中三个平移方向的方差上限（m^2）。
  double max_position_var_m2 = 0.01;
  /// 偏航方差上限（rad^2）。
  double max_yaw_var_rad2 = 0.003;
  /// 证据绑定的 TF 源时间戳与实际使用的 TF 相差超过它就判不匹配（秒）。
  double max_tf_binding_skew_s = 0.05;
  /// 连续多少次"未收敛"就判为配准失效（单次可能只是偶发）。
  int max_consecutive_not_converged = 3;
  /// 恢复可信需要连续多少次合格采样（滞回）。
  int good_frames_to_verify = 3;
};

/// 一次配准证据采样。所有"拿不到"的量都用 NaN 表达，不许填 0。
struct EvidenceSample
{
  bool converged = false;
  std::uint16_t iterations = 0;
  float fitness_score = 0.0F;          ///< NaN = 未知
  float processing_time_ms = 0.0F;     ///< NaN = 未知
  std::uint32_t correspondences = 0;
  std::uint32_t inliers = 0;
  float inlier_ratio = 0.0F;           ///< NaN = 未知（分母为 0）
  std::uint32_t source_points = 0;
  std::uint32_t target_points = 0;
  /// 6x6 位姿协方差，行优先 (x,y,z,roll,pitch,yaw)。NaN = 未知。
  std::array<double, 36> pose_covariance{};
  bool has_covariance = false;         ///< 全 NaN 时为 false，便于诊断
  std::string prior_map_id;
  /// 证据对应的点云**采集时间**。
  double source_stamp_s = 0.0;
  /// 证据绑定的那条 map->odom 的源时间戳。
  double tf_source_stamp_s = 0.0;
};

enum class EvidenceStatus : std::uint8_t
{
  kMissing = 0,             ///< 从未收到证据
  kTimestampInvalid,        ///< 采集时间非法/超前
  kStale,                   ///< 证据过期
  kMapMismatch,             ///< 先验图版本不符（用错图）
  kNotConverged,            ///< 优化未收敛
  kLowInlierRatio,          ///< 有效对应点比例过低
  kTooFewCorrespondences,   ///< 对应点太少
  kCovarianceUnknown,       ///< 协方差缺失，无法证明未退化
  kPositionDegenerate,      ///< 平移方向退化
  kYawDegenerate,           ///< 偏航方向退化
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
  const char * reason = "REGISTRATION_UNVERIFIED";
  int consecutive_good = 0;
  int consecutive_not_converged = 0;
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
  EvidenceVerdict verdict(double now_s, double current_tf_stamp_s) const;

  const EvidencePolicy & policy() const {return policy_;}

  const EvidenceSample & lastSample() const {return last_sample_;}

  bool hasSample() const {return has_sample_;}

  const std::string & expectedMapId() const {return expected_map_id_;}

private:
  EvidenceVerdict classify(const EvidenceSample & sample) const;

  EvidencePolicy policy_{};
  std::string expected_map_id_{};

  bool has_sample_ = false;
  EvidenceSample last_sample_{};
  double last_receipt_s_ = 0.0;
  int consecutive_good_ = 0;
  int consecutive_not_converged_ = 0;
};

}  // namespace watchdog
}  // namespace nvwa

#endif  // NVWA_LOCALIZATION_WATCHDOG__REGISTRATION_EVIDENCE_GATE_HPP_
