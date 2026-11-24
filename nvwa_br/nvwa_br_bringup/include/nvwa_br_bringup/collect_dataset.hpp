// 数据集采集：RGB + 深度 + 内参 + 里程计 + TF，一次存成可离线回放的"一帧一目录"。
//
// 为什么不能只存 RGB
// ------------------
// 这套系统的所有判据都依赖三样东西同时成立：**2D 框、3D 点、时间戳**。
// 只存图片等于把"2D/3D 是否对齐""时间是否同步"这两个最容易出错的地方排除在外，
// 而它们恰恰是现场事故的主要来源。所以每帧必须存：
//
// * `rgb.png`              —— 2D 判定与颜色阈值调参；
// * `depth.npy`            —— float32 米制深度（**不是** PointCloud2）；
// * `camera_info.yaml`     —— 那一帧的真实内参（含 stamp）；
// * `odom.yaml` / `tf.yaml` —— 底盘位姿与 base<-camera 的外参链；
// * `label.yaml`           —— 人工标注/备注 + 同步统计。
//
// 为什么存深度图而不是点云
// ------------------------
// PointCloud2 的逐点读取在脚本里非常慢，而且它的 frame_id 经常和真实驱动不一致 ——
// "点云到底在哪个坐标系"这一整类事故就是这么来的。深度图和彩色图是同一次
// align_depth 的产物，天然同帧、同内参、同光学系。
//
// 采集时的三条纪律（工具检查前两条）
// ----------------------------------
// 1. **时间同步**：RGB 与深度差 > 60 ms 的帧直接丢弃并计数（否则 2D 框与 3D 点
//    不是同一瞬间；60 ms 在底盘 0.5 m/s 时对应 3 cm 位移）；
// 2. **分辨率必须一致**：不一致说明驱动没做 align_depth，这种数据不是"能凑合"，
//    而是**不可用**；
// 3. **锁曝光/锁白平衡、操作类场景静止 ≥300 ms（I1）**：这两条只能靠人。
#pragma once

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace nvwa::bringup
{
struct DatasetOptions {
  std::optional<std::filesystem::path> out;
  std::string rgb_topic = "/nuwa/camera_head/rgb";
  std::string depth_topic = "/nuwa/camera_head/depth";
  std::string info_topic = "/nuwa/camera_head/camera_info";
  std::string odom_topic = "/nuwa/br/odometry";
  std::string base_frame = "base_link";
  std::string camera_frame = "head_camera_link";
  double rate = 2.0;
  double duration = 60.0;
  bool manual = false;
  std::string note;
  double sync_s = 0.060;
  double min_depth = 0.10;
  double max_depth = 4.00;
  bool rosbag = false;
};

bool write_npy_f32(
  const std::filesystem::path & path, const cv::Mat & matrix, std::string & error);

int run_dataset_collection(const DatasetOptions & options);
}  // namespace nvwa::bringup
