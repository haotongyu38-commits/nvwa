// 配置校验单测：伺服控制参数错误必须在启动前失败，不能静默替换。
#include <gtest/gtest.h>

#include <string>

#include "nvwa_tr_servo/servo_config.hpp"

namespace
{
nvwa::servo::ServoConfig valid_config()
{
  nvwa::servo::ServoConfig config;
  config.enable_range_loop = false;
  config.pid_yaw.out_limit = 0.4;
  config.pid_range.out_limit = 0.15;
  return config;
}
}  // namespace

TEST(ServoConfigTest, DefaultSafeShapeCanBeValidatedAfterRequiredLimitsAreSet)
{
  const auto config = valid_config();
  std::string error;
  EXPECT_TRUE(nvwa::servo::validate_servo_config(config, error)) << error;
}

TEST(ServoConfigTest, RejectsUnsupportedSerialBaudInsteadOfSilentlyUsing115200)
{
  auto config = valid_config();
  config.serial_baud = 123456;
  std::string error;
  EXPECT_FALSE(nvwa::servo::validate_servo_config(config, error));
  EXPECT_NE(error.find("serial.baud"), std::string::npos);
}

TEST(ServoConfigTest, RejectsNanControlLimit)
{
  auto config = valid_config();
  config.max_wz_radps = std::numeric_limits<double>::quiet_NaN();
  std::string error;
  EXPECT_FALSE(nvwa::servo::validate_servo_config(config, error));
  EXPECT_NE(error.find("control.max_wz_radps"), std::string::npos);
}

// ---------------------------------------------------------------------------
// Pose 模式的配置校验
// ---------------------------------------------------------------------------
namespace
{
nvwa::servo::ServoConfig pose_config()
{
  auto config = valid_config();
  config.detector_type = "pose";
  config.pose_keypoint_count = 8;
  config.logo_landmarks = {
    {0, -0.100, -0.050}, {1, 0.100, -0.050}, {2, 0.100, 0.050}, {3, -0.100, 0.050},
    {4, -0.050, 0.000}, {5, 0.050, 0.000}, {6, 0.000, -0.030}, {7, 0.000, 0.030},
  };
  config.logo_reference_id = 0;
  return config;
}
}  // namespace

TEST(ServoConfigTest, RejectsUnknownDetectorType)
{
  auto config = valid_config();
  config.detector_type = "yolo";
  std::string error;
  EXPECT_FALSE(nvwa::servo::validate_servo_config(config, error));
  EXPECT_NE(error.find("detector_type"), std::string::npos) << error;
}

// 关键点编号与坐标数不是一对 → 映射必错，必须拒绝启动
TEST(ServoConfigTest, PoseModeRequiresKeypointCoordinates)
{
  auto config = valid_config();
  config.detector_type = "pose";
  config.pose_keypoint_count = 8;
  // logo_landmarks 留空
  std::string error;
  EXPECT_FALSE(nvwa::servo::validate_servo_config(config, error));
  EXPECT_NE(error.find("logo_model.keypoints"), std::string::npos) << error;
}

TEST(ServoConfigTest, PoseModeRejectsKeypointCountMismatch)
{
  auto config = pose_config();
  config.pose_keypoint_count = 9;  // 训练是 9 点，配置给了 8 个坐标
  std::string error;
  EXPECT_FALSE(nvwa::servo::validate_servo_config(config, error));
  EXPECT_NE(error.find("1:1"), std::string::npos) << error;
}

// 实机上不允许关掉跳变检查：等于放任单帧错解直接驱动底盘
TEST(ServoConfigTest, PoseModeRejectsDisabledJumpCheck)
{
  auto config = pose_config();
  config.pose_max_jump_m = 0.0;
  std::string error;
  EXPECT_FALSE(nvwa::servo::validate_servo_config(config, error));
  EXPECT_NE(error.find("max_jump"), std::string::npos) << error;
}

TEST(ServoConfigTest, PoseModeRejectsInlierLimitBelowPointLimit)
{
  auto config = pose_config();
  config.pose_min_points = 6;
  config.pose_min_inliers = 4;
  std::string error;
  EXPECT_FALSE(nvwa::servo::validate_servo_config(config, error));
  EXPECT_NE(error.find("min_inliers"), std::string::npos) << error;
}

TEST(ServoConfigTest, WellFormedPoseConfigValidates)
{
  const auto config = pose_config();
  std::string error;
  EXPECT_TRUE(nvwa::servo::validate_servo_config(config, error)) << error;
}

// detect 路径的距离靠 logo_width_m 反推，pose 路径来自 PnP ——
// 两者前置条件不同，不能共用"必须有 logo_width_m"这一条检查。
TEST(ServoConfigTest, PoseModeDoesNotRequireLogoWidth)
{
  auto config = pose_config();
  config.enable_range_loop = true;
  config.logo_width_m = 0.0;
  std::string error;
  EXPECT_TRUE(nvwa::servo::validate_servo_config(config, error)) << error;
}

TEST(ServoConfigTest, DetectModeStillRequiresLogoWidthForRangeLoop)
{
  auto config = valid_config();
  config.enable_range_loop = true;
  config.logo_width_m = 0.0;
  std::string error;
  EXPECT_FALSE(nvwa::servo::validate_servo_config(config, error));
  EXPECT_NE(error.find("logo_width_m"), std::string::npos) << error;
}

TEST(ServoConfigTest, RejectsOutOfRangeJointConfirmFrames)
{
  auto config = pose_config();
  config.joint_confirm_frames = 0;
  std::string error;
  EXPECT_FALSE(nvwa::servo::validate_servo_config(config, error));
  EXPECT_NE(error.find("joint_confirm_frames"), std::string::npos) << error;
}
