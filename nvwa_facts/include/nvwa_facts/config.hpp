// 配置加载与**规则一致性校验**。
//
// 设计要点
// --------
// 1. 配置里**不重复写规则常量**（350/200/180/500/900...）。这些一律来自 rules.hpp，
//    本模块在 validate() 里做交叉校验：如果 YAML 里的阈值与规则表矛盾，直接抛错。
//    目的：改规则时只改一处，不会出现"配置文件说 0.20 格距、规则说 233 mm"这种撕裂。
// 2. 每个配置块解析成独立的 struct，字段访问比 "dict['a']['b']" 安全得多，
//    而且拼写错误会在加载期就报错，而不是等到赛场上某一帧。
// 3. VisionConfig::raw 保留原始 YAML 节点，便于新增字段时先跑起来再逐步类型化。
//
// 错误语义：解析/校验失败抛 config::ConfigError（对应 Python 的 ValueError），
// 找不到配置文件抛 config::ConfigFileNotFound（对应 FileNotFoundError）。
#pragma once

#include <array>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "nvwa_facts/rules.hpp"
#include "nvwa_facts/types.hpp"

namespace nvwa::facts
{
namespace config
{
class ConfigError : public std::runtime_error
{
public:
  explicit ConfigError(const std::string & message);
};

class ConfigFileNotFound : public std::runtime_error
{
public:
  explicit ConfigFileNotFound(const std::string & message);
};

std::string resolve_config_path(const std::optional<std::string> & explicit_path = std::nullopt);

// ---------------------------------------------------------------------------
// 相机
// ---------------------------------------------------------------------------
struct CameraChannelConfig {
  // 相机型号（声明式，诊断/日志用）：azure_kinect / realsense_d455 / ...。
  // 空串 = 未声明。它不改变算法，只让"这台相机是哪台、话题该看哪套"可追溯。
  std::string type;
  std::string rgb_topic;
  std::string depth_topic;
  std::string points_topic;
  std::string info_topic;  // camera_info 话题
  CameraIntrinsics intrinsics;
};

struct FaceColorThresholds {
  double pure_dominance = 0.85;
  double mixed_low = 0.35;
  double mixed_high = 0.65;
  double min_coverage = 0.60;
  int min_samples = 20;
};

struct ChromaticityThresholds {
  int min_sum = 40;                 // 冷启动最低亮度；过亮/过暗场景应做自标定而非只调这里
  double red_r_min = 0.42;
  double red_r_minus_g_min = 0.10;
  double red_r_minus_b_min = 0.06;  // 红同时压过蓝（灰弃权）；0.06 比 0.10 宽松，配合自标定
  double blue_b_min = 0.38;
  double blue_b_minus_r_min = 0.10;
  double blue_b_minus_g_min = 0.06;  // 蓝同时压过绿（灰弃权）
};

// 颜色自标定（应对光照/白平衡变化）：从当前光照下的红/蓝参考面采样，写入参考色度。
// 有参考后 classify() 改为"到参考色度的距离"分类，不再依赖固定门限，对整体明暗/色偏鲁棒。
// 采样来源：calib_color 工具，或 replay 的 --red-ref/--blue-ref 图片。
struct ColorCalibration {
  std::vector<std::array<int, 3>> red_samples;   // 多个红参考像素（RGB）
  std::vector<std::array<int, 3>> blue_samples;  // 多个蓝参考像素（RGB）
  bool empty() const { return red_samples.empty() && blue_samples.empty(); }
};

struct CameraConfigSet {
  CameraChannelConfig head;
  CameraChannelConfig wrist;
  ChromaticityThresholds chromaticity;
  ColorCalibration color_calibration;
  FaceColorThresholds face;
  std::array<double, 4> roi_normalized{{0.0, 0.0, 1.0, 1.0}};
  int min_component_pixels = 60;
};

// ---------------------------------------------------------------------------
// 点云
// ---------------------------------------------------------------------------
struct GroundFilterConfig {
  int max_iterations = 80;
  double distance_threshold = 0.005;
  Vec3 normal_hint{0.0, 0.0, 1.0};
  double max_angle_deg = 20.0;
  double min_inlier_ratio = 0.20;
};

struct PointCloudConfig {
  Vec3 roi_min;
  Vec3 roi_max;
  GroundFilterConfig ground;
  double voxel_size = 0.005;
  int k_neighbors = 8;
  double stddev_multiplier = 1.5;
};

// ---------------------------------------------------------------------------
// 算子门限
// ---------------------------------------------------------------------------
struct BoxOperatorConfig {
  double plane_rms_max_m = 0.003;
  double edge_tolerance_m = 0.020;
  double max_view_angle_deg = 60.0;
  int min_top_pixels = 3000;
  double top_band_m = 0.012;
  double stack_layer_tolerance_m = 0.020;
  int min_points = 24;
};

struct TopOperatorConfig {
  double face_plane_rms_max_m = 0.004;
  double min_view_angle_deg = 25.0;
  double max_view_angle_deg = 55.0;
  double mixed_face_angle_deg = 25.0;
  int min_points_per_face = 40;
  int min_visible_faces = 2;
  double flip_tolerance_deg = 8.0;
};

struct SlotOperatorConfig {
  double height_tolerance_m = 0.015;
  double edge_tolerance_m = 0.025;
  double center_tolerance_m = 0.010;
  double max_verticality_deg = 3.0;
  double max_view_angle_deg = 55.0;
  int min_points = 120;
  double layer_height_bin_m = 0.005;
};

struct HoleOperatorConfig {
  double radius_tolerance_m = 0.002;
  double circle_rms_max_m = 0.002;
  double distance_threshold_m = 0.004;
  double max_view_angle_deg = 25.0;
  int min_points = 24;
};

struct BallOperatorConfig {
  double radius_tolerance_m = 0.003;
  double min_inlier_ratio = 0.60;
  double max_outlier_ratio_for_fit = 0.40;
  int min_points = 30;
};

struct LogoOperatorConfig {
  double min_score = 0.80;
  double max_age_ms = 250.0;
};

struct TransferOperatorConfig {
  int max_components = 6;
  int min_pixels = 200;
  double cluster_tolerance_m = 0.030;
  int max_stack_layers = 2;
  double stack_gap_m = 0.120;
};

struct CuboidOperatorConfig {
  int canny_low = 50;
  int canny_high = 150;
  double min_edge_length_px = 20.0;
  double side_offset_px = 4.0;
  double plane_rms_max_m = 0.004;
  double min_plane_angle_deg = 20.0;
  int min_points_per_plane = 12;
  int min_top_points = 24;

  // --- M9：几何中心估计（不再用被遮挡点云的质心） ---
  double min_top_visible_ratio = 0.55;
  double max_edge_ratio_error = 0.15;
  double edge_obb_tolerance_m = 0.030;
  int min_center_constraints = 2;
  int min_observable_edges = 2;
  double max_center_uncertainty_m = 0.005;
};

struct LayerAlignmentConfig {
  double center_tolerance_m = 0.010;
  double max_delta_yaw_deg = 3.0;
  double max_tilt_deg = 3.0;
  double min_support_overlap_ratio = 0.80;

  // --- M9：对应棱线的边线对齐 ---
  double edge_max_error_m = 0.010;
  double edge_angle_error_deg = 3.0;
  int min_edge_matches = 2;
  double pair_xy_radius_m = 0.400;
  double pair_dz_tolerance_m = 0.050;
  double max_pair_stamp_delta_s = 0.030;
  double pair_center_uncertainty_max_m = 0.005;
  bool require_edge_evidence = true;
};

struct TopOrientationConfig {
  int pure_red_normal_sign = 0;
  double min_horizontal_projection = 0.30;
  double min_red_blue_separation_m = 0.02;
  double flip_tolerance_deg = 8.0;

  // ---- 采样证据边界（P0-02）----
  // 数值均为**开发初值**，没有真机率定；改这些数必须同时更新
  // docs/audit/top_orientation_evidence.md 并重跑对应测试。
  double rgbd_sync_tolerance_s = 0.012;      // RGB/Depth 采集时差上限
  double face_plane_tolerance_m = 0.010;     // 点到顶面平面的距离上限
  double face_edge_m = 0.200;                // 塔顶边长（术语 12：200mm）
  // 顶面边缘内缩，避开棱线混色。**注意：它不参与几何上界**。
  // 改造前上限是 半对角线-内缩 = 121 mm，而真实方脸顶点在 141 mm，内缩把四个角
  // 判成了面外（实测丢掉 15% 的真实点）；法向给不出面内转角，任何径向内缩都
  // 无法区分"角"与"面外"。现在上界恒为外接圆 141 mm，本字段仅作说明用途。
  double face_edge_inset_m = 0.020;
  int min_face_points = 120;                 // 顶面平面带内最少点数
  int min_color_points = 40;                 // 红/蓝各自最少点数
  double min_color_coverage = 0.20;          // (红+蓝)/顶面点 的下限
};

struct OperatorsConfig {
  BoxOperatorConfig box;
  TopOperatorConfig top;
  SlotOperatorConfig slot;
  HoleOperatorConfig hole;
  BallOperatorConfig ball;
  LogoOperatorConfig logo;
  TransferOperatorConfig transfer;
  CuboidOperatorConfig cuboid;
  LayerAlignmentConfig layer_alignment;
  TopOrientationConfig top_orientation;
};

using OperatorConfig = std::variant<
  BoxOperatorConfig, TopOperatorConfig, SlotOperatorConfig, HoleOperatorConfig,
  BallOperatorConfig, LogoOperatorConfig, TransferOperatorConfig, CuboidOperatorConfig,
  LayerAlignmentConfig, TopOrientationConfig>;

// ---------------------------------------------------------------------------
// 视角规划器与节拍账
// ---------------------------------------------------------------------------
struct ViewPlannerConfig {
  double arm_reach_m = 0.95;
  double min_clearance_m = 0.10;
  std::vector<double> candidate_azimuths_deg{0.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0};
  std::vector<double> candidate_radii_m{0.75, 1.25};
  int max_view_attempts = 3;
  std::map<std::string, double> cost_weights;
  std::map<std::string, double> confidence_target;
};

struct BudgetConfig {
  double speed_ground_mps = 0.80;
  double speed_ramp_mps = 0.35;
  double speed_stair_mps = 0.15;
  double move_to_transfer_m = 3.00;
  double move_to_build_m = 1.20;
  bool climb_ramp_once = true;
  bool climb_stair_once = true;
  double pick_s = 8.0;
  double flip_s = 8.0;
  double place_layer_s = 9.0;
  double verify_layer_s = 3.0;
  double verify_tower_s = 5.0;
  double turn_s = 3.0;
  double stone_pick_s = 10.0;
  double stone_align_s = 18.0;
  double retry_penalty_s = 15.0;
};

// ---------------------------------------------------------------------------
// 世界槽位与基座
// ---------------------------------------------------------------------------
struct PedestalConfig {
  std::string id;
  Vec3 center_map;
  double rim_z_m = 0.0;
  double outer_radius_m = 0.0;

  Vec3 to_slot_center() const;
};

struct TrackingConfig {
  std::string backend = "botsort";
  int frame_rate = 15;
  double high_threshold = 0.50;
  double low_threshold = 0.20;
  double new_track_threshold = 0.55;
  double match_threshold = 0.75;
  double association_distance_m = 0.14;
  int min_confirmation_frames = 2;
  int max_missed_frames = 8;
  double ema_alpha = 0.55;
  // 允许 EMA 融合的相邻观测最大间隔（>0 显式指定；<=0 表示按 frame_rate 自动推导）。
  //
  // 超过它的两次观测属于"断链"：把很旧的那次 EMA 进来，只会得到一条
  // "时刻很旧、位置掺了旧数据"的事实 —— 龄期门控随后把它判为过期（conf=0 /
  // graspable=false），表现为"能看到方块但永远不可抓"。断链时按新目标处理，
  // 用当前帧的真实时刻与原始位置，不融合。
  //
  // **为什么默认自动推导而不是写死**：这个阈值必须与相机实际帧率同量级。
  // 写死一个数就会踩到"相机 5 FPS 而阈值按 30 FPS 设"的坑——那样每次观测间隔
  // 都超过阈值，轨迹每帧都被重置，多帧确认永远凑不满。自动推导见
  // PieceTracker::blend_gap_threshold()：kBlendGapFrames / frame_rate。
  double blend_max_gap_s = 0.0;
  // EMA 融合允许引入的最大"有效龄期"（秒；0 = 不限）。
  //
  // 语义：新鲜度是硬要求（I2 龄期门控），平滑只是质量优化，两者冲突时**让平滑退让**。
  // 融合后的有效时刻必然比当前帧旧 (1-alpha)/alpha*dt：
  //   30 FPS -> 27 ms，15 FPS -> 55 ms，5 FPS -> 164 ms。
  // 如果它超过了 scheme.pose_max_age_s，融合出来的事实一出就被判过期，
  // 等于用平滑换来了"永远不可抓"。因此超过预算时**不融合**，直接报当前帧原始观测。
  // 由 VisionPipeline 用 pose_max_age_s 自动填充，一般不需要手写。
  double max_blend_lag_s = 0.0;
};

struct EventConfig {
  double low_confidence_threshold = 0.50;
  double low_confidence_repeat_s = 2.0;
  double prediction_mismatch_cooldown_s = 1.0;
};

struct Extrinsic {
  Vec3 translation;
  std::array<double, 3> rpy{{0.0, 0.0, 0.0}};
};

// ---------------------------------------------------------------------------
// 根配置
// ---------------------------------------------------------------------------
struct VisionConfig {
  YAML::Node raw;
  std::string base_frame = "base_link";
  std::string head_frame = "head_camera_link";
  std::string wrist_frame = "wrist_camera_link";
  Extrinsic head_to_base;
  CameraConfigSet cameras;
  PointCloudConfig point_cloud;
  OperatorsConfig operators;
  ViewPlannerConfig view;
  BudgetConfig budget;
  std::vector<TowerSlot> towers;
  std::vector<PedestalConfig> pedestals;
  std::map<std::string, std::vector<std::string>> world_slots;
  TrackingConfig tracking;
  EventConfig events;
  double static_before_measurement_s = 0.30;
  double pose_max_age_s = 0.10;
  std::map<std::string, double> ttls;
  TeamColor team = TeamColor::RED;

  static VisionConfig from_yaml(
    const std::optional<std::string> & path = std::nullopt, TeamColor team = TeamColor::RED);

  void validate() const;

  const PedestalConfig & pedestal(const std::string & pedestal_id) const;
  const TowerSlot & tower(const std::string & slot_id) const;

  OperatorConfig operator_config(const std::string & name) const;

  double layer_height(LayerRole role) const;
};
}  // namespace config
}  // namespace nvwa::facts
