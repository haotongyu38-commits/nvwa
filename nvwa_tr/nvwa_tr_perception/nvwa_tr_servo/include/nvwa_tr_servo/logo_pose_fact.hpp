// Logo 位姿的**唯一权威事实**（P0-04）。
//
// 改造前的问题
// ------------
// 同一条"logo 在哪"的事实由三处各自算、各自表态：
//
// 1. `meic_logo_pnp` 节点 → `/nuwa/logo/pose`（PoseStamped）：只发 valid 的 PnP，失败时**什么都不发**；
// 2. servo `publish_pose_status()` → `/nuwa/vision/logo_pose_status`：发 PnP 结果 + 原因码；
// 3. servo `publish_relative_pose()` → `/nuwa/vision/logo_relative_pose`：**从不使用 PnP**，
//    无条件跑 `bearing_only_pose()`（该函数 `valid` 恒为 false），于是这个话题的
//    `valid` 永远是 false、`x_m/y_m` 永远是 NaN —— 哪怕 PnP 明明成功了。
//
// 后果：消费方读 2 号话题看到"有效"，读 3 号话题看到"永远无效"，同一帧两个相反结论；
// 而 3 号话题本该是"相对位姿"的主要出口。
//
// 现在的做法
// ----------
// 所有话题都从**同一个** `LogoPoseFact` 派生，禁止各自再算一遍。事实里显式区分三档：
//
// | 情况 | valid | source_level | x/y/z | yaw |
// |---|---|---|---|---|
// | PnP 成功且无倾角二义 | **true** | 0（L0：来源=经过质量检查的 PnP）| 参考点米制坐标 | PnP yaw |
// | PnP 成功但倾角二义 | **true** | 1（L1，只够抓取，**不许精放**）| 参考点米制坐标 | 强制 NaN |
// | PnP 失败 / 无 PnP 链路 | false | 3（L3，仅方位）| NaN | 视线角 |
//
// 第二行是有意为之：`valid` 表示"求解成功"，`source_level` 才是精度档位。
// IPPE 的二义解下位置本身不可信，拿它做精放等于赌运气 —— 所以降到 L1。
//
// **L0 不等于精放许可**：`source_level==0` 只说明来源是经过质量检查的 PnP 几何，
// 目前没有任何位姿协方差 / 不确定度模型，无法证明达到放置容差。因此
// `precise_placement_allowed` 恒为 false，直到 mission 侧接入误差预算（P0-05）。
#pragma once

#include <array>
#include <limits>
#include <string>

#include <opencv2/core.hpp>

#include "nvwa_tr_servo/geometry.hpp"
#include "nvwa_tr_servo/pose_pnp.hpp"

namespace nvwa::servo
{
constexpr int kFactSourcePnp = 0;      // L0/ROI-3D：允许精放
constexpr int kFactSourceAmbiguous = 1;  // L1_2D_DEPTH：允许抓取，禁止精放
constexpr int kFactSourceBearing = 3;  // L3_PRIOR：仅方位

struct LogoPoseFact
{
  bool valid = false;
  int source_level = kFactSourceBearing;
  bool bearing_only = true;
  bool yaw_valid = false;
  std::string reason;  // valid 且非空 = 有保留（如 PLANAR_AMBIGUOUS）

  double x_m = std::numeric_limits<double>::quiet_NaN();
  double y_m = std::numeric_limits<double>::quiet_NaN();
  double z_m = std::numeric_limits<double>::quiet_NaN();
  double yaw_rad = std::numeric_limits<double>::quiet_NaN();
  // 目标姿态 R(camera<-logo)，行主序。位置和姿态必须能被**同一个**外参一起变换，
  // 只转位置不转姿态会让消息里两个字段处在不同坐标系（R3.1）。
  bool rotation_valid = false;
  std::array<std::array<double, 3>, 3> rotation_camera_logo{{
    {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}};
  double bearing_yaw_rad = std::numeric_limits<double>::quiet_NaN();
  double reprojection_error_px = std::numeric_limits<double>::quiet_NaN();
  double range_m = std::numeric_limits<double>::quiet_NaN();

  // 精放授权：**不是** valid/source_level 的同义词。
  // 只有在"来源是 L0 精测 + 有可用不确定度预算 + 未过期 + TF 可用"时才允许为 true；
  // 当前仓库没有位姿协方差模型，所以恒为 false（见 P0-05 实测精度证据）。
  bool precise_placement_allowed = false;
};

struct LogoPoseFactInputs
{
  cv::Vec3d reference_object_m{0.0, 0.0, 0.0};  // 参考点在物体系（与 pose_reference_ 同义）
  double logo_width_m = 0.0;
  double min_width_px = 0.0;
};

// PnP 链路：唯一的正式入口。
LogoPoseFact derive_logo_pose_fact(
  const PnpResult & pnp, const AlignmentSample & sample, const Intrinsics & intrinsics,
  const LogoPoseFactInputs & inputs);

// 降级事实：没有 PnP 可用时（像素差链路 / PnP 失败）。
// reason 必须说明**为什么**，禁止空串——空串在事实里表示"有效且无保留"。
LogoPoseFact bearing_only_fact(
  const AlignmentSample & sample, const Intrinsics & intrinsics,
  const LogoPoseFactInputs & inputs, const std::string & reason);

// RelativeTargetPose 的字段映射。抽出来是为了让"publisher 真的用了哪个来源"
// 可以被单测钉住：只测 fact 无法阻止 publisher 又回头自己算一遍。
struct RelativePoseFields
{
  // 光轴系原始分量：x 右 / y 下 / z 前（solvePnP 的原生输出）。
  // 要车体前向/横向必须整体经 optical_to_robot() 转换，不能只取两维。
  double x_m;
  double y_m;
  double z_m;
  double yaw_rad;
  std::array<double, 3> covariance;
  double reprojection_error_px;
  bool valid;
  int source_level;
  std::string reason;
};

RelativePoseFields relative_pose_fields(const LogoPoseFact & fact);
}  // namespace nvwa::servo
