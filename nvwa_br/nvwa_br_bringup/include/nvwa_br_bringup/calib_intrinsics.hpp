// 内参标定 / **校验**（棋盘格）。
//
// 这个工具到底解决什么问题
// ------------------------
// D435i 出厂已标定，正常情况下不需要也不应该重标。真正的风险是：
// **配置里的内参与实际分辨率是否匹配**。把 848x480 的内参套在 1920x1080 图上，
// 2D 框与 3D 点会整体错位 2.26 倍，而运行时一句话都不报（`--verify-only` 就是查这个）。
//
// 因此两件事：
// 1. 用棋盘格实测一组内参（用于"怀疑出厂值被改过"的场合）；
// 2. 把实测值与驱动 `camera_info` 报的值对拍，并做"物理合理性"检查
//    （f/W 是否落在常见视场范围内）。第 2 条才是日常最常用的那一半。
//
// 判据（来自 nvwa::facts::calibration::IntrinsicsResult::ok）：
// 重投影 RMS <= 0.5 px 且视角数 >= 8。RMS 超过 1 px 通常意味着标定板不平、
// 图像模糊，或内角点数量填错 —— 后者是最高频的低级错误。
#pragma once

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace nvwa::bringup
{
struct IntrinsicsOptions {
  std::string rgb_topic = "/nuwa/camera_head/rgb";
  std::string camera_info_topic = "/nuwa/camera_head/camera_info";
  int columns = 8;
  int rows = 5;
  double square_size = 0.025;
  int min_views = 10;
  bool verify_only = false;
  std::optional<std::filesystem::path> save;
};

std::vector<cv::Point3f> chessboard_object_points(int columns, int rows, double square_size);

int run_intrinsics_calibration(const IntrinsicsOptions & options);
}  // namespace nvwa::bringup
