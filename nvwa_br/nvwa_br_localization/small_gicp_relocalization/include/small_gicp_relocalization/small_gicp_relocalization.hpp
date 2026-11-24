// Copyright 2025 Lihan Chen
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef SMALL_GICP_RELOCALIZATION__SMALL_GICP_RELOCALIZATION_HPP_
#define SMALL_GICP_RELOCALIZATION__SMALL_GICP_RELOCALIZATION_HPP_

#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "pcl/io/pcd_io.h"
#include "pcl/point_cloud.h"
#include "rclcpp/callback_group.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "small_gicp/ann/kdtree_omp.hpp"
#include "small_gicp/factors/gicp_factor.hpp"
#include "small_gicp/pcl/pcl_point.hpp"
#include "small_gicp/registration/reduction_omp.hpp"
#include "small_gicp/registration/registration.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

namespace small_gicp_relocalization
{

class SmallGicpRelocalizationNode : public rclcpp::Node
{
public:
  explicit SmallGicpRelocalizationNode(const rclcpp::NodeOptions & options);
  ~SmallGicpRelocalizationNode() override;

private:
  // ---- ROS 回调（全部保持“短平快”，不做配准）----
  void registeredPcdCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
  // 2 Hz：只把累积点云“交接”给后台线程，本身几乎不耗时
  void triggerRegistration();
  // 20 Hz：只读取最新结果并发 TF，永远不会被 GICP 阻塞
  void publishTransform();

  // ---- A06 分层计时 ----
  // 上游原来的 663.9 ms 从体素降采样之前开始计，把四段混成一个数字，
  // 导致"到底是迭代慢还是预处理慢"无法判断。这里分开记，并发布 P50/P95/P99。
  struct StageTiming
  {
    double downsample_ms = 0.0;
    double covariance_ms = 0.0;
    double kdtree_ms = 0.0;
    double align_ms = 0.0;
  };
  void recordTiming(const StageTiming & sample);
  double timingPercentile(const std::vector<double> & samples, double p) const;
  static constexpr std::size_t kTimingCapacity = 120;

  std::vector<double> t_down_, t_cov_, t_tree_, t_align_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr gicp_timing_pub_;

  // ---- 后台配准线程 ----
  void registrationLoop();
  void processRegistration(const pcl::PointCloud<pcl::PointXYZ> & cloud);
  // 惰性构建 target_ / target_tree_（需要 odom<-lidar 外参 TF，故不在构造函数里死等）
  bool prepareTarget();

  void loadGlobalMap(const std::string & file_name);

  // ---- 参数 ----
  int num_threads_;
  int num_neighbors_;
  int max_iterations_;
  int registration_period_ms_;
  int tf_publish_period_ms_;
  int max_accumulated_points_;
  int min_source_points_;
  float global_leaf_size_;
  float registered_leaf_size_;
  float max_dist_sq_;
  double tf_publish_lookahead_;
  double tf_lookup_timeout_;
  double max_correction_translation_;
  double max_correction_rotation_deg_;
  double timestamp_warn_threshold_;
  double accumulation_window_sec_;  // 只累积最近这段时间内的扫描，防止配准落后时攒出“过期点云”
  double map_bounds_margin_;        // 越界保护容差 [m]
  std::vector<double> init_pose_;
  // [x, y, yaw]：先验 PCD 坐标系到 Nav2 栅格 map 坐标系的固定二维刚体变换。
  // 实车默认单位变换；仿真 rmuc_2025 的 PCD 与 PGM 坐标轴不同，必须显式配置。
  std::vector<double> prior_pcd_to_map_pose_;
  Eigen::Isometry3d prior_pcd_to_map_ = Eigen::Isometry3d::Identity();

  std::string map_frame_;
  std::string odom_frame_;
  std::string prior_pcd_file_;
  std::string base_frame_;
  std::string robot_base_frame_;
  std::string lidar_frame_;
  std::string current_scan_frame_id_;
  std::string input_cloud_topic_;

  // ---- 线程间共享状态 ----
  std::mutex cloud_mutex_;   // 保护 accumulated_cloud_ / last_scan_time_ / current_scan_frame_id_
  std::mutex result_mutex_;  // 保护 result_t_ / previous_result_t_ / has_result_
  std::mutex job_mutex_;     // 保护任务交接（pending_cloud_ / job_ready_ / stop_）
  std::condition_variable job_cv_;
  std::thread registration_thread_;
  bool stop_ = false;
  bool job_ready_ = false;
  bool has_result_ = false;

  // 首次（或手动给过初始位姿后的第一次）配准允许大修正：初值差几米也能一次性拉回来。
  // 之后才用 max_correction_* 做跳变门限，防止单帧跑飞。
  std::atomic<bool> force_accept_next_fix_{true};
  int consecutive_failures_ = 0;  // 只在配准线程里读写
  bool has_result_valid_ = false;  // 是否有过一次成功的 GICP 结果（只在配准线程里读写）

  pcl::PointCloud<pcl::PointXYZ>::Ptr accumulated_cloud_;
  pcl::PointCloud<pcl::PointXYZ>::Ptr pending_cloud_;
  rclcpp::Time last_scan_time_;
  rclcpp::Time buffer_start_stamp_;  // 当前累积窗口的起始扫描时间
  // result_t_ 用于发布 Nav2 的 map -> odom；previous_result_t_ 保留在先验 PCD
  // 坐标系下，仅作为下一轮 GICP 的初值。两者不能混用。
  Eigen::Isometry3d result_t_;
  Eigen::Isometry3d previous_result_t_;

  // 只被 TF 定时器线程访问
  rclcpp::Time last_published_stamp_;
  bool has_published_ = false;

  // ---- 地图与配准对象（只被后台线程 + 构造函数访问）----
  pcl::PointCloud<pcl::PointXYZ>::Ptr global_map_;
  pcl::PointCloud<pcl::PointCovariance>::Ptr target_;

  // 先验地图在 target_ 坐标系下的包围盒，用于“越界保护”
  Eigen::Vector3d map_min_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d map_max_ = Eigen::Vector3d::Zero();
  bool has_map_bounds_ = false;

  std::shared_ptr<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>> target_tree_;
  std::shared_ptr<
    small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP>>
    register_;

  // ---- ROS 接口 ----
  rclcpp::CallbackGroup::SharedPtr scan_cb_group_;
  rclcpp::CallbackGroup::SharedPtr registration_cb_group_;
  rclcpp::CallbackGroup::SharedPtr transform_cb_group_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pcd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;

  rclcpp::TimerBase::SharedPtr transform_timer_;
  rclcpp::TimerBase::SharedPtr register_timer_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__SMALL_GICP_RELOCALIZATION_HPP_
