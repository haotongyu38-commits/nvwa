// 头部相机外参标定（相机 -> base_link）。
//
// 方法：**地面平放一块 ArUco 板，中心对准底盘原点**
// --------------------------------------------------
// 不需要机械臂、不需要反复量距：
// 1. 板平放在地面，板中心放在"底盘原点在地面的投影"处（x=y=0, z=0）；
// 2. 板的一条边与底盘 x 轴平行（用卷尺/激光辅助，**这一步的人工误差会直接变成 yaw 误差**）；
// 3. 每帧由 ArUco + solvePnP 得 T_camera_board，再由已知的 T_base_board 反解 T_base_camera；
// 4. 多帧做旋转平均 + 平移逐轴中位数，并报告**重复性**。
//
// 能自证什么、不能自证什么（重要，必须原样印在现场日志里）
// ------------------------------------------------------
// * 能自证：多帧解出的外参是否一致（rms_m / rotation_spread_deg）。不一致说明内参错、
//   板被碰了，或某帧 PnP 解岔了。
// * **不能自证**：板本身摆得正不正。摆放偏差会**原样**进入标定结果。所以板必须用
//   水平仪放平、用卷尺量准中心位置；脚本把"你声明的板位姿"打印出来让人确认，
//   而不是假装验证过。
#pragma once

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/objdetect/aruco_dictionary.hpp>

namespace nvwa::bringup
{
struct ExtrinsicsOptions {
  std::string rgb_topic = "/nuwa/camera_head/rgb";
  std::string camera_info_topic = "/nuwa/camera_head/camera_info";
  std::string dictionary = "DICT_4X4_50";
  int tag_id = 0;
  double tag_size = 0.08;
  int samples = 20;
  double tag_x = 0.0;
  double tag_y = 0.0;
  double tag_yaw = 0.0;
  std::optional<double> expected_height;
  std::optional<std::filesystem::path> save;
};

std::optional<cv::aruco::PredefinedDictionaryType> aruco_dictionary_from_name(
  const std::string & name);

std::vector<std::string> aruco_dictionary_names();

std::vector<cv::Point3f> marker_object_corners(double tag_size);

int run_extrinsics_calibration(const ExtrinsicsOptions & options);
}  // namespace nvwa::bringup
