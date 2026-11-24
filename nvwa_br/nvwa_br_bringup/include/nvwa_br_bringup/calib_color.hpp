// 色度阈值标定（红/蓝判据 + 半红半蓝面的验证）。
//
// 为什么这件事比"随手填个阈值"重要
// -------------------------------
// 术语 13 规定塔顶 **4 个侧面半红半蓝、2 个顶面一红一蓝**，3.5.6 规定得分归**顶面颜色**。
// 也就是说：把"半红半蓝的侧面"误判成"纯红顶面"，就是直接把 40/80 分送给对方。
// 本工具验证两个层面：
// 1. 单色阈值（camera.chromaticity）：什么算红、什么算蓝；
// 2. 面级判据（camera.face.pure_dominance）：纯色面与半红半蓝面**必须分得开**。
//
// 三种采样方式
// ------------
// * `--red`/`--blue`/`--background`/`--mixed`：离线图片（最常用：先把数据集采下来再慢慢调）；
// * `--live`：从话题实时抓帧，按 r/b/g/m 分别采红/蓝/背景/半个侧面，q 结束。
#pragma once

#include <array>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "nvwa_facts/color.hpp"

namespace nvwa::bringup
{
struct ColorOptions {
  std::vector<std::filesystem::path> red;
  std::vector<std::filesystem::path> blue;
  std::vector<std::filesystem::path> mixed;
  std::vector<std::filesystem::path> background;
  bool live = false;
  std::string rgb_topic = "/nuwa/camera_head/rgb";
  std::array<int, 4> roi{{200, 150, 300, 300}};
  int min_sum = 60;
  double margin = 0.02;
  double percentile = 5.0;
  std::optional<std::filesystem::path> save;
};

std::vector<nvwa::facts::color::Rgb> sample_center(
  const cv::Mat & bgr, double fraction = 0.4);

std::vector<nvwa::facts::color::Rgb> sample_roi(
  const cv::Mat & bgr, const std::array<int, 4> & roi);

int run_color_calibration(const ColorOptions & options);
}  // namespace nvwa::bringup
