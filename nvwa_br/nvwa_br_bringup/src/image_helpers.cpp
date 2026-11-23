#include "nvwa_br_bringup/image_helpers.hpp"

#include <opencv2/imgproc.hpp>

namespace nvwa::bringup
{
namespace
{
bool check_shape(const sensor_msgs::msg::Image & message, std::string & error)
{
  if (message.width == 0 || message.height == 0 || message.data.empty()) {
    error = "图像消息为空（width=" + std::to_string(message.width) + " height=" +
      std::to_string(message.height) + " bytes=" + std::to_string(message.data.size()) + "）";
    return false;
  }
  return true;
}

cv::Mat view_of(const sensor_msgs::msg::Image & message, int type)
{
  const int rows = static_cast<int>(message.height);
  const int cols = static_cast<int>(message.width);
  const std::size_t step = message.step;
  return cv::Mat(rows, cols, type, const_cast<uint8_t *>(message.data.data()),
    static_cast<std::size_t>(step));
}
}  // namespace

bool to_bgr8(const sensor_msgs::msg::Image & message, cv::Mat & out, std::string & error)
{
  error.clear();
  if (!check_shape(message, error)) {
    return false;
  }
  const std::string & encoding = message.encoding;
  if (encoding == "bgr8") {
    out = view_of(message, CV_8UC3).clone();
    return true;
  }
  if (encoding == "rgb8") {
    cv::cvtColor(view_of(message, CV_8UC3), out, cv::COLOR_RGB2BGR);
    return true;
  }
  if (encoding == "bgra8" || encoding == "rgba8") {
    const cv::Mat view = view_of(message, CV_8UC4);
    cv::cvtColor(
      view, out, encoding == "bgra8" ? cv::COLOR_BGRA2BGR : cv::COLOR_RGBA2BGR);
    return true;
  }
  if (encoding == "mono8") {
    cv::cvtColor(view_of(message, CV_8UC1), out, cv::COLOR_GRAY2BGR);
    return true;
  }
  error = "不支持的图像编码 " + encoding + "（需要 bgr8/rgb8/bgra8/rgba8/mono8）";
  return false;
}

bool to_mono8(const sensor_msgs::msg::Image & message, cv::Mat & out, std::string & error)
{
  error.clear();
  cv::Mat bgr;
  if (!to_bgr8(message, bgr, error)) {
    return false;
  }
  cv::cvtColor(bgr, out, cv::COLOR_BGR2GRAY);
  return true;
}

bool to_depth_meters(
  const sensor_msgs::msg::Image & message, cv::Mat & out, std::string & error)
{
  error.clear();
  if (!check_shape(message, error)) {
    return false;
  }
  const std::string & encoding = message.encoding;
  if (encoding == "16UC1") {
    // 16 位无符号、单位毫米：先转 float32 再乘 0.001。
    // 顺序不能反：对 16UC1 做 convertTo 到整数类型时 saturate_cast 会把
    // 不足 1 mm 的小数截掉，量测静默变粗；convertTo(CV_32F, 0.001) 一步到位。
    view_of(message, CV_16UC1).convertTo(out, CV_32F, 0.001);
    return true;
  }
  if (encoding == "32FC1") {
    // 已经是米制。仍然 convertTo 一次，目的是拿到**连续且拥有内存**的 Mat：
    // 直接 clone 也行，但 convertTo 顺带把可能的 padding 抹平。
    view_of(message, CV_32FC1).convertTo(out, CV_32F, 1.0);
    return true;
  }
  if (encoding == "64FC1") {
    view_of(message, CV_64FC1).convertTo(out, CV_32F, 1.0);
    return true;
  }
  error = "不支持的深度编码 " + encoding + "（需要 16UC1 / 32FC1 / 64FC1）";
  return false;
}

double valid_depth_ratio(const cv::Mat & depth_meters, double min_depth, double max_depth)
{
  if (depth_meters.empty() || depth_meters.type() != CV_32FC1) {
    return 0.0;
  }
  std::size_t total = 0;
  std::size_t valid = 0;
  for (int row = 0; row < depth_meters.rows; ++row) {
    const float * line = depth_meters.ptr<float>(row);
    for (int column = 0; column < depth_meters.cols; ++column) {
      ++total;
      const double value = static_cast<double>(line[column]);
      // NaN（结构光失效的像素）在这个比较里自然为 false，不需要额外判断。
      if (value > min_depth && value < max_depth) {
        ++valid;
      }
    }
  }
  if (total == 0) {
    return 0.0;
  }
  return static_cast<double>(valid) / static_cast<double>(total);
}
}  // namespace nvwa::bringup
