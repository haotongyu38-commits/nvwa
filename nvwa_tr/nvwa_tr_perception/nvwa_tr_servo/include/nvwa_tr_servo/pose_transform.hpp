// 相机位姿向车体系的变换（R3.1）。
//
// 为什么单独放一层而不是直接调 `camera_point_to_base()`：
//   1. 外参可能来自**运行时 TF**（按采集时刻）或**离线实测的静态外参**。选择策略
//      必须是显式的，不能"查不到 TF 就用最新的那一帧顶替" —— 那是把运动中的
//      旧变换当成当前真值。
//   2. 位置和姿态必须用**同一个**外参。只转位置不转姿态，会让消息里两个字段
//      处在不同坐标系，而 frame_id 只能写一个。
//   3. 失败必须给出机器可读的原因码，并且**保持光轴系**，绝不产生"看起来像车体系"
//      的假坐标。
#pragma once

#include <functional>
#include <limits>
#include <string>

#include "nvwa_facts/camera_frame.hpp"
#include "nvwa_facts/types.hpp"

namespace nvwa::servo
{
namespace pose_reason
{
inline constexpr const char * kOk = "OK";
inline constexpr const char * kInputNonFinite = "INPUT_NON_FINITE";
inline constexpr const char * kNoExtrinsic = "NO_EXTRINSIC";
inline constexpr const char * kTfUnavailable = "TF_UNAVAILABLE";
inline constexpr const char * kTfStampMissing = "TF_STAMP_MISSING";
}  // namespace pose_reason

struct PoseTransformInput
{
  // **采集时刻**，不是处理时刻。TF 必须按这个时刻查。
  double stamp_s = std::numeric_limits<double>::quiet_NaN();
  nvwa::facts::Vec3 position_camera;
  bool rotation_available = false;
  nvwa::facts::Matrix3 rotation_camera_logo{{
    {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}};
};

struct PoseTransformResult
{
  // 数值永远与 frame_id 同源：没转成功就是光轴系的原值，不是 NaN，
  // 也不是"转了一部分"的混合体。
  nvwa::facts::Vec3 position;
  bool position_in_base = false;
  nvwa::facts::Matrix3 rotation{{
    {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}};
  bool rotation_in_base = false;
  // `rotation` 是不是 frame_id 下的**真实测量**。
  // false 时调用方必须把它当作无效（写 NaN），**不许**发单位矩阵冒充姿态 ——
  // 倾角二义/无候选姿态时默认值恰好是 identity，直接拷出去等于凭空造了一个"正对着"的姿态。
  bool rotation_valid = false;
  // 绕当前 frame z 轴的朝向角。基线下的竖立平面 Logo 会让它退化 -> valid=false。
  double yaw_rad = std::numeric_limits<double>::quiet_NaN();
  bool yaw_valid = false;
  std::string frame_id = nvwa::facts::kCameraOpticalFrame;
  std::string reason = pose_reason::kNoExtrinsic;
  std::string detail;  // 人类可读的补充（例如外参不可用的具体原因）
};

// TF 查询接口：生产接 tf2，单测注入假实现。
// 返回 true 表示**按 stamp_s 那一刻**查到了可信变换；失败时通过 detail 说明原因。
using ExtrinsicProvider = std::function<bool(
  double stamp_s, nvwa::facts::CameraExtrinsic & extrinsic, std::string & detail)>;

struct PoseTransformPolicy
{
  // true = 只信运行时 TF。TF 查不到就保持光轴系，**不回退**静态外参：
  // 运维写 camera_mount.source=tf 就是在声明"以 TF 为准"，偷偷换个来源更危险。
  bool prefer_tf = false;
};

// `static_extrinsic` 仅在 prefer_tf=false 时使用。
PoseTransformResult transform_pose_to_base(
  const PoseTransformInput & input, const ExtrinsicProvider & provider,
  const nvwa::facts::CameraExtrinsic & static_extrinsic,
  const PoseTransformPolicy & policy);

}  // namespace nvwa::servo
