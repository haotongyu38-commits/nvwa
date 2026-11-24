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

// 多线程设计说明（重要）：
//   1. 订阅回调、配准触发定时器、TF 发布定时器彼此独立，各自放在互斥回调组里，
//      配合 MultiThreadedExecutor 使用。
//   2. 真正的 GICP 计算放在独立的后台线程 registration_thread_ 中执行，
//      ROS 回调里永远不做点云配准，因此无论一次配准耗时 50 ms 还是 2 s，
//      map->odom 的 TF 都能稳定按 20 Hz 发布，不会因为配准卡住而“断联”。
//   3. small_gicp 内部的体素降采样 / 协方差估计 / KdTree 构建 / GICPFactor 归约
//      全部使用 num_threads_ 个 OpenMP 线程（num_threads<=0 时取硬件线程数）。
//   4. TF 时间戳不再使用“最后一帧扫描时间 + 0.1 s”的硬编码，而是每次发布都取
//      now() + tf_publish_lookahead，保证下游按 now() 查询 map->odom 时总能命中
//      缓冲区，不会再出现 “extrapolation into the future”。

#include "small_gicp_relocalization/small_gicp_relocalization.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <memory>
#include <string>

#include "pcl/common/common.h"
#include "pcl/common/transforms.h"
#include "pcl_conversions/pcl_conversions.h"
#include "small_gicp/pcl/pcl_registration.hpp"
#include "small_gicp/util/downsampling_omp.hpp"
#include "tf2_eigen/tf2_eigen.hpp"

namespace small_gicp_relocalization
{

namespace
{
constexpr double kDegToRad = M_PI / 180.0;

int resolveThreadCount(int num_threads)
{
  if (num_threads > 0) {
    return num_threads;
  }
  const unsigned int hw = std::thread::hardware_concurrency();
  return hw == 0 ? 4 : static_cast<int>(hw);
}
}  // namespace

SmallGicpRelocalizationNode::SmallGicpRelocalizationNode(const rclcpp::NodeOptions & options)
: Node("small_gicp_relocalization", options)
{
  // ---------------------------------------------------------------- 参数声明
  this->declare_parameter("num_threads", 0);                 // <=0: 自动取硬件线程数
  this->declare_parameter("num_neighbors", 20);
  this->declare_parameter("max_iterations", 10);
  this->declare_parameter("registration_period_ms", 500);    // 配准触发周期
  this->declare_parameter("tf_publish_period_ms", 50);       // map->odom 发布周期
  this->declare_parameter("max_accumulated_points", 400000);  // 累积点云上限，防止耗时爆炸
  this->declare_parameter("min_source_points", 100);          // 少于该点数不做配准
  this->declare_parameter("global_leaf_size", 0.25);
  this->declare_parameter("registered_leaf_size", 0.25);
  this->declare_parameter("max_dist_sq", 1.0);
  this->declare_parameter("tf_publish_lookahead", 0.05);
  this->declare_parameter("tf_lookup_timeout", 1.0);
  this->declare_parameter("max_correction_translation", 1.0);    // 单次配准最大平移修正 [m]
  this->declare_parameter("max_correction_rotation_deg", 30.0);  // 单次配准最大旋转修正 [deg]
  this->declare_parameter("timestamp_warn_threshold", 1.0);       // 点云落后时钟超过该值才告警 [s]
  this->declare_parameter("accumulation_window_sec", 0.5);         // 只累积最近这段时间内的扫描
  this->declare_parameter("map_bounds_margin", 3.0);               // 越界保护容差 [m]
  this->declare_parameter("map_frame", "map");
  this->declare_parameter("odom_frame", "odom");
  this->declare_parameter("base_frame", "");
  this->declare_parameter("robot_base_frame", "");
  this->declare_parameter("lidar_frame", "");
  this->declare_parameter("prior_pcd_file", "");
  this->declare_parameter("init_pose", std::vector<double>{0., 0., 0., 0., 0., 0.});
  this->declare_parameter("prior_pcd_to_map_pose", std::vector<double>{0., 0., 0.});
  this->declare_parameter("input_cloud_topic", "registered_scan");

  this->get_parameter("num_threads", num_threads_);
  this->get_parameter("num_neighbors", num_neighbors_);
  this->get_parameter("max_iterations", max_iterations_);
  this->get_parameter("registration_period_ms", registration_period_ms_);
  this->get_parameter("tf_publish_period_ms", tf_publish_period_ms_);
  this->get_parameter("max_accumulated_points", max_accumulated_points_);
  this->get_parameter("min_source_points", min_source_points_);
  this->get_parameter("global_leaf_size", global_leaf_size_);
  this->get_parameter("registered_leaf_size", registered_leaf_size_);
  this->get_parameter("max_dist_sq", max_dist_sq_);
  this->get_parameter("tf_publish_lookahead", tf_publish_lookahead_);
  this->get_parameter("tf_lookup_timeout", tf_lookup_timeout_);
  this->get_parameter("max_correction_translation", max_correction_translation_);
  this->get_parameter("max_correction_rotation_deg", max_correction_rotation_deg_);
  this->get_parameter("timestamp_warn_threshold", timestamp_warn_threshold_);
  this->get_parameter("accumulation_window_sec", accumulation_window_sec_);
  this->get_parameter("map_bounds_margin", map_bounds_margin_);
  this->get_parameter("map_frame", map_frame_);
  this->get_parameter("odom_frame", odom_frame_);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("lidar_frame", lidar_frame_);
  this->get_parameter("prior_pcd_file", prior_pcd_file_);
  this->get_parameter("init_pose", init_pose_);
  this->get_parameter("prior_pcd_to_map_pose", prior_pcd_to_map_pose_);
  this->get_parameter("input_cloud_topic", input_cloud_topic_);

  num_threads_ = resolveThreadCount(num_threads_);
  num_neighbors_ = std::max(num_neighbors_, 1);
  max_iterations_ = std::max(max_iterations_, 1);
  registration_period_ms_ = std::max(registration_period_ms_, 10);
  tf_publish_period_ms_ = std::max(tf_publish_period_ms_, 10);
  max_accumulated_points_ = std::max(max_accumulated_points_, 1000);
  min_source_points_ = std::max(min_source_points_, 10);
  global_leaf_size_ = std::max(global_leaf_size_, 0.01F);
  registered_leaf_size_ = std::max(registered_leaf_size_, 0.01F);
  accumulation_window_sec_ = std::max(accumulation_window_sec_, 0.05);

  if (prior_pcd_to_map_pose_.size() >= 3) {
    prior_pcd_to_map_.translation() << prior_pcd_to_map_pose_[0], prior_pcd_to_map_pose_[1], 0.0;
    prior_pcd_to_map_.linear() =
      Eigen::AngleAxisd(prior_pcd_to_map_pose_[2], Eigen::Vector3d::UnitZ()).toRotationMatrix();
  }

  // [x, y, z, roll, pitch, yaw] - init_pose parameters
  if (!init_pose_.empty() && init_pose_.size() >= 6) {
    result_t_.translation() << init_pose_[0], init_pose_[1], init_pose_[2];
    result_t_.linear() =
      Eigen::AngleAxisd(init_pose_[5], Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(init_pose_[4], Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(init_pose_[3], Eigen::Vector3d::UnitX()).toRotationMatrix();
  }
  {
    std::lock_guard<std::mutex> lock(result_mutex_);
    // target 在 prepareTarget() 中已转换到 Nav2 map 坐标。GICP 的初值与
    // 输出都因此是 map->odom，不能再把它反变换回 PCD 坐标。
    previous_result_t_ = result_t_;
    // 即使还没完成第一次配准，也先按初始位姿发布 map->odom，
    // 保证 map 与 odom 之间的 TF 树从启动第一秒就是连通的。
    has_result_ = true;
  }

  accumulated_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  global_map_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  register_ = std::make_shared<
    small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP>>();

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

  // 只加载文件，不再在构造函数里无限等待 TF（否则 TF 没起来时整个节点都起不来）
  loadGlobalMap(prior_pcd_file_);
  if (global_map_->empty()) {
    RCLCPP_ERROR(
      this->get_logger(),
      "先验点云地图为空，将只发布 init_pose 的 map->odom。请检查 prior_pcd_file: '%s'",
      prior_pcd_file_.c_str());
  }

  // ------------------ 回调组-----------------
  scan_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  registration_cb_group_ =
    this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  transform_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  rclcpp::SubscriptionOptions scan_sub_options;
  scan_sub_options.callback_group = scan_cb_group_; 

  pcd_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    input_cloud_topic_, rclcpp::QoS(10),
    std::bind(&SmallGicpRelocalizationNode::registeredPcdCallback, this, std::placeholders::_1),
    scan_sub_options);

  initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "initialpose", rclcpp::QoS(10),
    std::bind(&SmallGicpRelocalizationNode::initialPoseCallback, this, std::placeholders::_1),
    scan_sub_options);

  // 触发定时器与 TF 发布定时器分属不同回调组，互不阻塞
  gicp_timing_pub_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    "/br/localization/gicp_timing", 10);
  t_down_.reserve(kTimingCapacity);
  t_cov_.reserve(kTimingCapacity);
  t_tree_.reserve(kTimingCapacity);
  t_align_.reserve(kTimingCapacity);

  register_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(registration_period_ms_),
    std::bind(&SmallGicpRelocalizationNode::triggerRegistration, this), registration_cb_group_);

  transform_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(tf_publish_period_ms_),
    std::bind(&SmallGicpRelocalizationNode::publishTransform, this), transform_cb_group_);

  // ------------------------- 后台配准线程-----------------------------
  registration_thread_ = std::thread(&SmallGicpRelocalizationNode::registrationLoop, this);

  RCLCPP_INFO(                 
    this->get_logger(),
    "small_gicp_relocalization 启动: threads=%d, registration=%.1f Hz, tf=%.1f Hz, "
    "global_leaf=%.2f, registered_leaf=%.2f, max_dist_sq=%.2f",
    num_threads_, 1000.0 / registration_period_ms_, 1000.0 / tf_publish_period_ms_,
    global_leaf_size_, registered_leaf_size_, max_dist_sq_);
}

SmallGicpRelocalizationNode::~SmallGicpRelocalizationNode()
{
  {
    std::lock_guard<std::mutex> lock(job_mutex_);
    stop_ = true;
  }
  job_cv_.notify_all();
  if (registration_thread_.joinable()) {
    registration_thread_.join();
  }
}

void SmallGicpRelocalizationNode::loadGlobalMap(const std::string & file_name)
{
  if (file_name.empty()) {
    RCLCPP_ERROR(this->get_logger(), "prior_pcd_file 为空，无法加载先验地图");
    return;
  }

  try {
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(file_name, *global_map_) == -1) {
      RCLCPP_ERROR(this->get_logger(), "Couldn't read PCD file: %s", file_name.c_str());
      return;
    }
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(this->get_logger(), "读取 PCD 文件 %s 失败: %s", file_name.c_str(), ex.what());
    return;
  }

  RCLCPP_INFO(
    this->get_logger(), "Loaded global map '%s' with %zu points", file_name.c_str(),
    global_map_->points.size());
}

void SmallGicpRelocalizationNode::registeredPcdCallback(
  const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  pcl::PointCloud<pcl::PointXYZ> scan;
  try {
    pcl::fromROSMsg(*msg, scan);
  } catch (const std::exception & ex) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000, "点云转换失败，丢弃该帧: %s", ex.what());
    return;
  }

  std::lock_guard<std::mutex> lock(cloud_mutex_);
  const rclcpp::Time scan_stamp(msg->header.stamp, this->get_clock()->get_clock_type());
  last_scan_time_ = msg->header.stamp;
  current_scan_frame_id_ = msg->header.frame_id;

  // 时间戳自检：点云与节点时钟偏差过大时告警。
  // 几百毫秒属于正常的链路处理延迟（Gazebo / point_lio / loam_interface 都要时间），
  // 只有超过 1 s 才更像是时钟源不一致（PTP/NTP、use_sim_time 混用）。
  const double stamp_offset = (this->now() - scan_stamp).seconds();
  if (std::abs(stamp_offset) > timestamp_warn_threshold_) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 3000,
      "点云比节点时钟旧 %.3f s（stamp=%.3f, now=%.3f）。几百毫秒属于处理延迟；"
      "超过 1 s 请检查雷达/IMU 时钟同步（PTP/NTP）或 use_sim_time 是否一致",
      stamp_offset, scan_stamp.seconds(), this->now().seconds());
  }

  // 累积窗口：只保留最近 accumulation_window_sec_ 的扫描。
  // 之前是“超过点数上限就丢掉新帧”，一旦配准耗时超过触发周期，缓冲区里就全是旧点云，
  // GICP 拿着一份十几秒前、带运动拖影的点云去配准 → 必然配偏 → 表现就是点云漂移、车乱跑。
  if (accumulated_cloud_->empty()) {
    buffer_start_stamp_ = scan_stamp;
  } else if ((scan_stamp - buffer_start_stamp_).seconds() > accumulation_window_sec_) {
    accumulated_cloud_->clear();
    buffer_start_stamp_ = scan_stamp;
  }

  if (static_cast<int>(accumulated_cloud_->size() + scan.size()) > max_accumulated_points_) {
    accumulated_cloud_->clear();
    buffer_start_stamp_ = scan_stamp;
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "累积点数超过 %d，丢弃旧点云、以最新数据重新累积（配准跟不上时请调大 "
      "registered_leaf_size 或 global_leaf_size）",
      max_accumulated_points_);
  }

  *accumulated_cloud_ += scan;
}

void SmallGicpRelocalizationNode::triggerRegistration()
{
  {
    std::lock_guard<std::mutex> job_lock(job_mutex_);
    if (job_ready_) {
      // 后台线程还没取走上一次任务，继续累积，避免丢数据
      return;
    }
  }

  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud;
  {
    std::lock_guard<std::mutex> cloud_lock(cloud_mutex_);
    if (accumulated_cloud_->empty()) {
      return;
    }
    cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    cloud->swap(*accumulated_cloud_);
  }

  {
    std::lock_guard<std::mutex> job_lock(job_mutex_);
    pending_cloud_ = cloud;
    job_ready_ = true;
  }
  job_cv_.notify_one();
}

void SmallGicpRelocalizationNode::registrationLoop()
{
  while (rclcpp::ok()) {
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud;
    {
      std::unique_lock<std::mutex> lock(job_mutex_);
      job_cv_.wait(lock, [this] { return stop_ || job_ready_; });
      if (stop_) {
        return;
      }
      cloud = pending_cloud_;
      pending_cloud_.reset();
      job_ready_ = false;
    }

    if (!cloud || cloud->empty()) {
      continue;
    }
    try {
      processRegistration(*cloud);
    } catch (const std::exception & ex) {
      RCLCPP_ERROR(this->get_logger(), "GICP 配准抛出异常，已跳过本帧: %s", ex.what());
    }
  }
}

bool SmallGicpRelocalizationNode::prepareTarget()
{
  if (target_ && !target_->empty()) {
    return true;
  }

  if (global_map_->empty()) {
    RCLCPP_ERROR_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "先验地图为空，无法配准，请确认 prior_pcd_file='%s' 是否存在", prior_pcd_file_.c_str());
    return false;
  }

  // NOTE: 先验 pcd 以 `lidar_odom` 为基准，按 odom<-lidar 外参搬到 `odom` 坐标系，
  // 与 loam_interface 输出的 registered_scan 保持同一坐标系。
  Eigen::Affine3d odom_to_lidar_odom = Eigen::Affine3d::Identity();
  if (!base_frame_.empty() && !lidar_frame_.empty()) {
    try {
      const auto tf_stamped = tf_buffer_->lookupTransform(
        base_frame_, lidar_frame_, tf2::TimePointZero, tf2::durationFromSec(tf_lookup_timeout_));
      odom_to_lidar_odom = tf2::transformToEigen(tf_stamped.transform);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "等待 TF %s <- %s 失败（%s），先验地图暂不构建，稍后重试", base_frame_.c_str(),
        lidar_frame_.c_str(), ex.what());
      return false;
    }
  }

  // prior PCD 与 registered_scan 不同：前者保存于建图坐标，后者是 odom
  // 坐标下的全局配准扫描。先把 prior PCD 转到 Nav2 map 坐标，再应用雷达外参，
  // 这样 GICP 的 target/source 才在同一坐标系。以前只在发布 TF 时转换，导致
  // GICP 实际在两个坐标系之间找对应点，表现为永远“不收敛”。
  
  const Eigen::Matrix4f pcd_to_odom =
    (odom_to_lidar_odom * prior_pcd_to_map_).matrix().cast<float>();
  auto map_in_odom = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  pcl::transformPointCloud(*global_map_, *map_in_odom, pcd_to_odom);

  auto target = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *map_in_odom, global_leaf_size_, num_threads_);

  if (!target || target->empty()) {
    RCLCPP_ERROR_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "先验地图降采样后为空（global_leaf_size=%.2f），无法配准", global_leaf_size_);
    return false;
  }

  small_gicp::estimate_covariances_omp(*target, num_neighbors_, num_threads_);
  auto target_tree = std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
    target, small_gicp::KdTreeBuilderOMP(num_threads_));

  // 记录先验地图包围盒：后面用它做“越界保护”，
  // 防止一次错误配准把机器人送到地图外面（nav2 会报 Robot is out of bounds of the costmap!）
  // 注意：target 是 PointCovariance，不能用 (cloud, PointXYZ, PointXYZ) 那个重载，
  // 否则模板参数推导冲突（deduced conflicting types for PointT）。
  Eigen::Vector4f min_pt;
  Eigen::Vector4f max_pt;
  pcl::getMinMax3D(*target, min_pt, max_pt);
  map_min_ << min_pt.x(), min_pt.y(), min_pt.z();
  map_max_ << max_pt.x(), max_pt.y(), max_pt.z();
  has_map_bounds_ = true;

  target_ = target;
  target_tree_ = target_tree;

  RCLCPP_INFO(
    this->get_logger(), "先验地图就绪: %zu 点 -> %zu 点 (global_leaf_size=%.2f, threads=%d)",
    global_map_->size(), target_->size(), global_leaf_size_, num_threads_);
  RCLCPP_INFO(
    this->get_logger(), "先验地图范围: x[%.1f, %.1f] y[%.1f, %.1f]，初始位姿请落在这个范围内",
    map_min_.x(), map_max_.x(), map_min_.y(), map_max_.y());
  return true;
}

void SmallGicpRelocalizationNode::processRegistration(const pcl::PointCloud<pcl::PointXYZ> & cloud)
{
  if (!prepareTarget()) {
    return;
  }

  const auto t_start = std::chrono::steady_clock::now();

  StageTiming stage;

  // 体素降采样（多线程），把这一轮累积的点云压到可配准的规模
  auto t_stage = std::chrono::steady_clock::now();
  auto source = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    cloud, registered_leaf_size_, num_threads_);
  stage.downsample_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - t_stage).count();

  if (!source || static_cast<int>(source->size()) < min_source_points_) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000, "扫描点云过少（%zu 点 < %d），跳过本次配准",
      source ? source->size() : 0, min_source_points_);
    return;
  }

  // 协方差估计 + KdTree 构建（都是多线程）
  t_stage = std::chrono::steady_clock::now();
  small_gicp::estimate_covariances_omp(*source, num_neighbors_, num_threads_);
  stage.covariance_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - t_stage).count();

  t_stage = std::chrono::steady_clock::now();
  auto source_tree = std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
    source, small_gicp::KdTreeBuilderOMP(num_threads_));
  stage.kdtree_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - t_stage).count();

  register_->reduction.num_threads = num_threads_;
  register_->rejector.max_dist_sq = max_dist_sq_;
  register_->optimizer.max_iterations = max_iterations_;

  Eigen::Isometry3d init_guess = Eigen::Isometry3d::Identity();
  {
    std::lock_guard<std::mutex> lock(result_mutex_);
    init_guess = previous_result_t_;
  }

  t_stage = std::chrono::steady_clock::now();
  auto result = register_->align(*target_, *source, *target_tree_, init_guess);
  stage.align_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - t_stage).count();
  recordTiming(stage);

  if (!result.converged || !result.T_target_source.matrix().allFinite()) {
    if (!has_result_valid_) {
      ++consecutive_failures_;
      if (consecutive_failures_ == 3) {
        const double ip_x = init_pose_.size() >= 6 ? init_pose_[0] : 0.0;
        const double ip_y = init_pose_.size() >= 6 ? init_pose_[1] : 0.0;
        const double ip_yaw = init_pose_.size() >= 6 ? init_pose_[5] : 0.0;
        RCLCPP_ERROR(
          this->get_logger(),
          "GICP 连续 3 次未收敛且从未成功过：初始位姿很可能不对，机器人会被定位到 map 里"
          "错误的位置（典型症状：\"Starting point in lethal space\"）。"
          "请在 RViz 用 2D Pose Estimate 给一次初始位姿，或把 init_pose 设成启动车位姿"
          "（当前 x=%.2f, y=%.2f, yaw=%.2f）",
          ip_x, ip_y, ip_yaw);
      }
    }
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "GICP 未收敛（source=%zu, target=%zu, iter=%zu, inliers=%zu, error=%.3f, "
      "estimate=[%.2f, %.2f, %.1f deg]），保留上一次的 map->odom",
      source->size(), target_->size(), result.iterations, result.num_inliers, result.error,
      result.T_target_source.translation().x(), result.T_target_source.translation().y(),
      Eigen::AngleAxisd(result.T_target_source.linear()).angle() / kDegToRad);
    return;
  }
  consecutive_failures_ = 0;

  // 结果合理性检查：单帧跳变过大说明配准跑飞了，直接丢弃，避免 TF 出现“瞬移”。
  // 但“首次成功”不受门限约束——初值差几米时，GICP 求出的正是那个大修正，
  // 如果也被 0.6 m 的门限挡住，就永远拉不回来了。
  const Eigen::Isometry3d delta = init_guess.inverse() * result.T_target_source;
  const double translation = delta.translation().norm();
  const double rotation = Eigen::AngleAxisd(delta.linear()).angle();
  const bool first_fix = force_accept_next_fix_.load();

  if (
    !first_fix && (translation > max_correction_translation_ ||
                   rotation > max_correction_rotation_deg_ * kDegToRad)) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "配准结果跳变过大（平移 %.3f m，旋转 %.1f deg），丢弃该结果", translation,
      rotation / kDegToRad);
    return;
  }

  // 越界保护：把当前扫描质心变换到 map 系，如果落在先验地图包围盒之外，
  // 说明这次配准把机器人扔出了地图（nav2 会报 Robot is out of bounds of the costmap!），直接丢弃。
  if (has_map_bounds_ && !source->points.empty()) {
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    for (const auto & p : source->points) {
      centroid += Eigen::Vector3d(p.x, p.y, p.z);
    }
    centroid /= static_cast<double>(source->points.size());
    const Eigen::Vector3d c_in_map = result.T_target_source * centroid;
    const double margin = map_bounds_margin_;
    if (
      c_in_map.x() < map_min_.x() - margin || c_in_map.x() > map_max_.x() + margin ||
      c_in_map.y() < map_min_.y() - margin || c_in_map.y() > map_max_.y() + margin) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "配准结果把机器人定位到了先验地图之外 (%.1f, %.1f)，范围 x[%.1f,%.1f] y[%.1f,%.1f]，"
        "丢弃该结果",
        c_in_map.x(), c_in_map.y(), map_min_.x(), map_max_.x(), map_min_.y(), map_max_.y());
      return;
    }
  }

  force_accept_next_fix_.store(false);

  {
    std::lock_guard<std::mutex> lock(result_mutex_);
    previous_result_t_ = result.T_target_source;
    // target 已在 prepareTarget() 中转成 Nav2 map 坐标，GICP 输出就是
    // Nav2 所需的 map->odom，不可再次叠加 prior_pcd_to_map_。
    result_t_ = result.T_target_source;
    has_result_ = true;
  }
  has_result_valid_ = true;

  if (first_fix && (translation > 0.2 || rotation > 0.1)) {
    RCLCPP_INFO(
      this->get_logger(), "首次配准成功，map->odom 一次性修正 %.2f m / %.1f deg", translation,
      rotation / kDegToRad);
  }

  const double elapsed_ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_start).count();
  RCLCPP_INFO_THROTTLE(
    this->get_logger(), *this->get_clock(), 5000,
    "GICP 配准完成: source=%zu, target=%zu, 耗时 %.1f ms (%d 线程) | "
    "分段 down=%.1f cov=%.1f tree=%.1f align=%.1f | P95 合计=%.1f ms",
    source->size(), target_->size(), elapsed_ms, num_threads_,
    stage.downsample_ms, stage.covariance_ms, stage.kdtree_ms, stage.align_ms,
    timingPercentile(t_down_, 0.95) + timingPercentile(t_cov_, 0.95) +
    timingPercentile(t_tree_, 0.95) + timingPercentile(t_align_, 0.95));
}

void SmallGicpRelocalizationNode::recordTiming(const StageTiming & sample)
{
  auto push = [](std::vector<double> & v, double value) {
      if (value < 0.0 || !std::isfinite(value)) {
        return;  // 负值/非有限值不许进统计
      }
      if (v.size() >= kTimingCapacity) {
        v.erase(v.begin());
      }
      v.push_back(value);
    };
  push(t_down_, sample.downsample_ms);
  push(t_cov_, sample.covariance_ms);
  push(t_tree_, sample.kdtree_ms);
  push(t_align_, sample.align_ms);

  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = this->now();
  array.header.frame_id = "map";

  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = "small_gicp_relocalization/timing";
  status.hardware_id = base_frame_;
  // 预处理占大头就给 WARN：说明该调源点云规模，而不是调迭代次数
  const double preprocess =
    timingPercentile(t_down_, 0.95) + timingPercentile(t_cov_, 0.95) +
    timingPercentile(t_tree_, 0.95);
  const double p95_total = preprocess + timingPercentile(t_align_, 0.95);
  status.level = p95_total > 250.0 ?
    diagnostic_msgs::msg::DiagnosticStatus::WARN : diagnostic_msgs::msg::DiagnosticStatus::OK;
  status.message = p95_total > 250.0 ?
    "P95 超出 2 Hz 预算（250 ms）" : "P95 在预算内";

  auto kv = [&status](const std::string & key, double value) {
      diagnostic_msgs::msg::KeyValue item;
      item.key = key;
      item.value = std::to_string(value);
      status.values.push_back(item);
    };
  kv("downsample_ms_p50", timingPercentile(t_down_, 0.50));
  kv("downsample_ms_p95", timingPercentile(t_down_, 0.95));
  kv("downsample_ms_p99", timingPercentile(t_down_, 0.99));
  kv("covariance_ms_p50", timingPercentile(t_cov_, 0.50));
  kv("covariance_ms_p95", timingPercentile(t_cov_, 0.95));
  kv("kdtree_ms_p50", timingPercentile(t_tree_, 0.50));
  kv("kdtree_ms_p95", timingPercentile(t_tree_, 0.95));
  kv("align_ms_p50", timingPercentile(t_align_, 0.50));
  kv("align_ms_p95", timingPercentile(t_align_, 0.95));
  kv("align_ms_p99", timingPercentile(t_align_, 0.99));
  kv("preprocess_ms_p95", preprocess);
  kv("total_ms_p95", p95_total);
  kv("samples", static_cast<double>(t_align_.size()));

  array.status.push_back(status);
  gicp_timing_pub_->publish(array);
}

double SmallGicpRelocalizationNode::timingPercentile(
  const std::vector<double> & samples, double p) const
{
  if (samples.empty()) {
    return 0.0;
  }
  std::vector<double> sorted(samples);
  std::sort(sorted.begin(), sorted.end());
  if (p <= 0.0) {
    return sorted.front();
  }
  if (p >= 1.0) {
    return sorted.back();
  }
  const double idx = p * static_cast<double>(sorted.size() - 1);
  const auto lo = static_cast<std::size_t>(idx);
  const auto hi = std::min(lo + 1, sorted.size() - 1);
  const double w = idx - static_cast<double>(lo);
  return sorted[lo] * (1.0 - w) + sorted[hi] * w;
}

void SmallGicpRelocalizationNode::publishTransform()
{
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  {
    std::lock_guard<std::mutex> lock(result_mutex_);
    if (!has_result_) {
      return;
    }
    transform = result_t_;
  }

  // 用 now() + lookahead 作为时间戳：map->odom 的值在下一次配准前是不变的，
  // 因此按系统时间持续推进时间戳是安全的，而且能保证下游按 now() 查询时永远命中缓冲区。
  rclcpp::Time stamp = this->now() + rclcpp::Duration::from_seconds(tf_publish_lookahead_);
  if (has_published_ && stamp <= last_published_stamp_) {
    stamp = last_published_stamp_ + rclcpp::Duration(0, 1);
  }
  last_published_stamp_ = stamp;
  has_published_ = true;

  geometry_msgs::msg::TransformStamped transform_stamped;
  transform_stamped.header.stamp = stamp;
  transform_stamped.header.frame_id = map_frame_;
  transform_stamped.child_frame_id = odom_frame_;

  const Eigen::Vector3d translation = transform.translation();
  const Eigen::Quaterniond rotation(transform.rotation());

  transform_stamped.transform.translation.x = translation.x();
  transform_stamped.transform.translation.y = translation.y();
  transform_stamped.transform.translation.z = translation.z();
  transform_stamped.transform.rotation.x = rotation.x();
  transform_stamped.transform.rotation.y = rotation.y();
  transform_stamped.transform.rotation.z = rotation.z();
  transform_stamped.transform.rotation.w = rotation.w();

  tf_broadcaster_->sendTransform(transform_stamped);
}

void SmallGicpRelocalizationNode::initialPoseCallback(
  const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
  RCLCPP_INFO(
    this->get_logger(), "Received initial pose: [x: %f, y: %f, z: %f]", msg->pose.pose.position.x,
    msg->pose.pose.position.y, msg->pose.pose.position.z);

  std::string scan_frame_id;
  {
    std::lock_guard<std::mutex> lock(cloud_mutex_);
    scan_frame_id = current_scan_frame_id_;
  }
  if (scan_frame_id.empty()) {
    RCLCPP_WARN(this->get_logger(), "还没有收到扫描点云，忽略本次初始位姿");
    return;
  }

  Eigen::Isometry3d map_to_robot_base = Eigen::Isometry3d::Identity();
  map_to_robot_base.translation() << msg->pose.pose.position.x, msg->pose.pose.position.y,
    msg->pose.pose.position.z;
  map_to_robot_base.linear() = Eigen::Quaterniond(
                                 msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                                 msg->pose.pose.orientation.y, msg->pose.pose.orientation.z)
                                 .toRotationMatrix();

  try {
    auto transform =
      tf_buffer_->lookupTransform(robot_base_frame_, scan_frame_id, tf2::TimePointZero);
    const Eigen::Isometry3d robot_base_to_odom = tf2::transformToEigen(transform.transform);
    const Eigen::Isometry3d map_to_odom = map_to_robot_base * robot_base_to_odom;

    std::lock_guard<std::mutex> lock(result_mutex_);
    result_t_ = map_to_odom;
    // target 已转换到 Nav2 map，下次 GICP 直接使用该 map->odom 初值。
    previous_result_t_ = map_to_odom;
    has_result_ = true;
    // 手动给的位姿本身是粗的，允许下一次 GICP 结果做一次大修正
    force_accept_next_fix_.store(true);

    const double yaw = map_to_robot_base.linear().eulerAngles(0, 1, 2).z();
    RCLCPP_INFO(
      this->get_logger(),
      "确认定位没问题后，可以把这行固化到 nav2_params.yaml（启动时车别动）："
      "init_pose: [%.3f, %.3f, 0.0, 0.0, 0.0, %.3f]",
      msg->pose.pose.position.x, msg->pose.pose.position.y, yaw);
  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN(
      this->get_logger(), "Could not transform initial pose from %s to %s: %s",
      robot_base_frame_.c_str(), scan_frame_id.c_str(), ex.what());
  }
}

}  // namespace small_gicp_relocalization

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(small_gicp_relocalization::SmallGicpRelocalizationNode)
