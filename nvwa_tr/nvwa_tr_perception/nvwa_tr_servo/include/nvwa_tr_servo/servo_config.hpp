// servo 配置：从 YAML 读，缺项走默认值，范围非法**直接报错**（不静默纠正）。
//
// 为什么不做"越界就夹住"：伺服要动底盘，参数写错（比如 kp 少写一个小数点）
// 时宁可起不来，也不要用一个"被悄悄改成合法值"的参数跑起来。
// 唯一例外是死区/限幅这类**安全上限**：它们被夹到保守值并打警告，因为
// "更保守"永远不会造成事故。
#pragma once

#include <string>
#include <vector>

#include "nvwa_tr_servo/logo_model.hpp"
#include "nvwa_tr_servo/pid.hpp"
#include "nvwa_tr_servo/yolo_postproc.hpp"

namespace nvwa::servo
{
struct ServoConfig
{
  // ---- 模型 ----
  std::string model_path;
  int input_size = 640;
  int class_filter = 0;
  int num_threads = 0;
  std::string model_backend{"tensorrt"};
  std::string model_device{"gpu"};
  int model_cuda_device_id = 0;
  std::string model_engine_cache_dir;
  std::vector<std::string> class_names{"logo"};
  PostprocConfig postproc;

  // ---- 检测器类型 ----
  std::string detector_type{"detect"};

  // ---- Pose 解码 ----
  int pose_keypoint_count = 8;
  float pose_keypoint_conf = 0.30F;

  // ---- PnP 门控 ----
  int pose_min_points = 4;
  int pose_min_inliers = 4;
  double pose_max_reprojection_error_px = 3.0;
  double pose_min_coverage = 0.15;
  double pose_min_planarity = 0.05;
  double pose_max_jump_m = 0.30;
  double pose_max_jump_deg = 20.0;
  double pose_ambiguity_margin_px = 0.5;

  // ---- logo 几何模型（关键点编号 ↔ 米制坐标）----
  std::vector<LogoLandmark> logo_landmarks;
  int logo_reference_id = -1;
  double logo_min_span_m = 0.02;
  bool logo_metric_ready = false;

  // ---- 相机安装标定（光轴系 -> 车体系，审查项 3）----
  // declared=false：没有可信安装标定，位姿只能按 camera_optical_frame 原样发布，
  // 且**禁止**把它的 x 当车体前向、y 当车体左向（那正是改造前的错）。
  // 相机外参（R3.1）：完整刚体变换 base_link <- camera_optical_frame。
  // 只给 yaw/pitch 不再够用 —— 缺平移会带来与安装偏移等量的系统误差。
  bool camera_mount_declared = false;
  std::string camera_mount_source = "static";  // "static"（离线实测）| "tf"（运行时查询）
  double camera_mount_x_m = 0.0;
  double camera_mount_y_m = 0.0;
  double camera_mount_z_m = 0.0;
  double camera_mount_roll_deg = 0.0;
  double camera_mount_yaw_deg = 0.0;
  double camera_mount_pitch_deg = 0.0;
  std::string camera_mount_origin;  // TF 目标帧对 或 标定文件名；为空则外参不可追溯、不可用
  std::string camera_mount_target_frame = "base_link";
  std::string camera_mount_source_frame = "camera_optical_frame";

  // ---- 双闭环行为 ----
  double inhibit_forward_angle_deg = 10.0;
  double approach_slowdown_m = 0.15;
  double approach_max_vx_mps = 0.05;
  int joint_confirm_frames = 3;

  // ---- 话题 ----
  std::string image_topic{"/nuwa/camera_head/rgb"};
  std::string camera_info_topic{"/nuwa/camera_head/camera_info"};
  std::string offset_topic{"/nuwa/vision/logo_offset"};
  std::string pose_status_topic{"/nuwa/vision/logo_pose_status"};
  std::string velocity_topic{"/nuwa/br/cmd_vel_servo"};
  std::string twist_topic{"/nuwa/br/cmd_vel_logo"};

  // ---- 输入有效性 ----
  int stale_image_ms = 300;
  int min_stable_frames = 3;
  int lost_timeout_ms = 200;

  // ---- 内参（没有 camera_info 时使用）----
  double fx = 600.0;
  double fy = 600.0;
  double cx = 320.0;
  double cy = 240.0;
  int width = 640;
  int height = 480;

  // ---- logo 几何 ----
  double logo_width_m = 0.0;
  double min_width_px = 20.0;
  double max_reprojection_error_px = 3.0;
  double target_range_m = 0.8;
  double range_tolerance_m = 0.03;

  // ---- 闭环 ----
  PidConfig pid_yaw;
  PidConfig pid_range;
  double yaw_deadband_deg = 0.5;
  double max_wz_radps = 0.4;
  double max_vx_mps = 0.15;
  bool invert_yaw = false;
  bool enable_range_loop = true;

  // ---- 串口 ----
  bool serial_enabled = false;
  std::string serial_mode{"struct"};
  std::string serial_device{"/dev/ttyUSB0"};
  int serial_baud = 115200;
  double velocity_rate_hz = 20.0;
  double offset_rate_hz = 20.0;

  // ---- 其它 ----
  bool enable = true;
  bool mock = false;
  double mock_target_bearing_rad = 0.15;
  double mock_target_range_m = 1.0;
  double mock_start_bearing_rad = -0.10;
};

std::string resolve_model_path(const std::string & configured);

bool load_servo_config(const std::string & config_path, ServoConfig & config, std::string & error);

bool validate_servo_config(const ServoConfig & config, std::string & error);
}  // namespace nvwa::servo
