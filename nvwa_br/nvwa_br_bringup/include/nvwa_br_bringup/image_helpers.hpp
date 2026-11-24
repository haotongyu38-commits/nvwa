// ROS 图像消息 -> cv::Mat 的最小转换层。
//
// 为什么不用 cv_bridge
// --------------------
// 系统里有两个 OpenCV：`/usr/local` 的 4.10（推理与全部图像处理都用它）和
// 发行版自带的 4.5.4。`cv_bridge` 是照 4.5.4 编译的，同一个进程里同时出现
// 两个版本的 `cv::Mat` / `cv::String` 会出现 ABI 混用（表现为随机的段错误或
// "莫名其妙的内存被写坏"）。因此这里按 sensor_msgs::Image 的内存布局手工包装，
// 与 nvwa_tr_servo 的 to_bgr_mat() 同一写法。
//
// 另一条纪律：**返回的 cv::Mat 拥有自己的内存**（必要时 clone）。
// 现场工具会把帧缓存到回调之外（"按一下存一帧"），如果只持有一层包在
// message->data 上的视图，消息一释放 Mat 就指向已回收的内存 —— 存出来是花屏，
// 而且错误现场离原因很远。
#pragma once

#include <string>

#include <opencv2/core.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace nvwa::bringup
{
bool to_bgr8(const sensor_msgs::msg::Image & message, cv::Mat & out, std::string & error);

bool to_mono8(const sensor_msgs::msg::Image & message, cv::Mat & out, std::string & error);

bool to_depth_meters(
  const sensor_msgs::msg::Image & message, cv::Mat & out, std::string & error);

double valid_depth_ratio(const cv::Mat & depth_meters, double min_depth, double max_depth);
}  // namespace nvwa::bringup
