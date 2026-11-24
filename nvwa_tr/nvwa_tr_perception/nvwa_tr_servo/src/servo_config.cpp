#include "nvwa_tr_servo/servo_config.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>

#include <cstdlib>
#include <cmath>
#include <fstream>
#include <sstream>

namespace nvwa::servo
{
namespace
{
template<typename T>
bool read_optional(const YAML::Node & node, const char * key, T & value, std::string & error)
{
  if (!node || !node[key]) {
    return true;
  }
  try {
    value = node[key].as<T>();
    return true;
  } catch (const std::exception & exception) {
    error = std::string("字段 ") + key + " 类型不对：" + exception.what();
    return false;
  }
}

bool read_pid(const YAML::Node & section, PidConfig & pid, std::string & error)
{
  if (!section) {
    return true;
  }
  return read_optional(section, "kp", pid.kp, error) &&
         read_optional(section, "ki", pid.ki, error) &&
         read_optional(section, "kd", pid.kd, error) &&
         read_optional(section, "out_limit", pid.out_limit, error) &&
         read_optional(section, "deadband", pid.deadband, error) &&
         read_optional(section, "i_limit", pid.i_limit, error) &&
         read_optional(section, "d_filter_hz", pid.d_filter_hz, error) &&
         read_optional(section, "slew_limit_per_s", pid.slew_limit_per_s, error) &&
         read_optional(section, "max_dt_s", pid.max_dt_s, error);
}

bool is_supported_serial_baud(int baud)
{
  switch (baud) {
    case 9600:
    case 19200:
    case 38400:
    case 57600:
    case 115200:
    case 230400:
    case 460800:
    case 921600:
      return true;
    default:
      return false;
  }
}

std::string resolve_path(const std::string & config_path)
{
  if (!config_path.empty()) {
    return config_path;
  }
  if (const char * from_env = std::getenv("MEIC_SERVO_CONFIG")) {
    if (from_env[0] != '\0') {
      return std::string(from_env);
    }
  }
  try {
    const std::string share = ament_index_cpp::get_package_share_directory("nvwa_tr_servo");
    return share + "/config/servo.yaml";
  } catch (const std::exception &) {
    // 没装进 ament index（例如直接在源码树里跑）：退回相对路径
  }
  return "src/custom/control/nvwa_tr_servo/config/servo.yaml";
}
}  // namespace

std::string resolve_model_path(const std::string & configured)
{
  if (!configured.empty()) {
    return configured;
  }
  // 部署后的常规位置：ament install 的 share/<pkg>/models/
  // 顺序有讲究：fp32 优先（TensorRT 后端的 I/O 契约要求 FP32），fp16 只作兜底
  // （fp16 在 OpenCV/ORT 上用得了，但在 TRT 上会被判 I/O 不兼容）。
  try {
    const std::string share = ament_index_cpp::get_package_share_directory("nvwa_tr_servo");
    for (const char * name : {"/models/logo_yolo_fp32.onnx", "/models/logo_yolo.onnx"}) {
      const std::string candidate = share + name;
      if (std::ifstream(candidate).good()) {
        return candidate;
      }
    }
  } catch (const std::exception &) {
    // 没装进 ament index（源码树里直接跑）：继续用下面的相对路径
  }
  for (const char * name : {"/models/logo_yolo_fp32.onnx", "/models/logo_yolo.onnx"}) {
    const std::string local = std::string("src/custom/control/nvwa_tr_servo") + name;
    if (std::ifstream(local).good()) {
      return local;
    }
  }
  return std::string();
}

bool load_servo_config(const std::string & config_path, ServoConfig & config, std::string & error)
{
  const std::string path = resolve_path(config_path);
  if (!std::ifstream(path).good()) {
    error = "找不到配置文件：" + path;
    return false;
  }

  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const std::exception & exception) {
    error = std::string("解析 YAML 失败：") + exception.what();
    return false;
  }

  const YAML::Node model = root["model"];
  if (!read_optional(model, "path", config.model_path, error) ||
    !read_optional(model, "input_size", config.input_size, error) ||
    !read_optional(model, "class_filter", config.class_filter, error) ||
    !read_optional(model, "num_threads", config.num_threads, error) ||
    !read_optional(model, "backend", config.model_backend, error) ||
    !read_optional(model, "device", config.model_device, error) ||
    !read_optional(model, "cuda_device_id", config.model_cuda_device_id, error) ||
    !read_optional(model, "engine_cache_dir", config.model_engine_cache_dir, error) ||
    !read_optional(model, "detector_type", config.detector_type, error))
  {
    return false;
  }
  if (model && model["class_names"]) {
    try {
      config.class_names = model["class_names"].as<std::vector<std::string>>();
    } catch (const std::exception & exception) {
      error = std::string("class_names 解析失败：") + exception.what();
      return false;
    }
  }
  const YAML::Node postproc = root["postproc"];
  if (!read_optional(postproc, "conf_threshold", config.postproc.conf_threshold, error) ||
    !read_optional(postproc, "iou_threshold", config.postproc.iou_threshold, error) ||
    !read_optional(postproc, "max_detections", config.postproc.max_detections, error) ||
    !read_optional(postproc, "has_objectness", config.postproc.has_objectness, error))
  {
    return false;
  }

  const YAML::Node topics = root["topics"];
  if (!read_optional(topics, "image", config.image_topic, error) ||
    !read_optional(topics, "camera_info", config.camera_info_topic, error) ||
    !read_optional(topics, "logo_offset", config.offset_topic, error) ||
    !read_optional(topics, "servo_velocity", config.velocity_topic, error) ||
    !read_optional(topics, "twist", config.twist_topic, error) ||
    !read_optional(topics, "pose_status", config.pose_status_topic, error))
  {
    return false;
  }

  const YAML::Node input = root["input"];
  if (!read_optional(input, "stale_image_ms", config.stale_image_ms, error) ||
    !read_optional(input, "min_stable_frames", config.min_stable_frames, error) ||
    !read_optional(input, "lost_timeout_ms", config.lost_timeout_ms, error))
  {
    return false;
  }

  const YAML::Node intrinsics = root["intrinsics"];
  if (!read_optional(intrinsics, "fx", config.fx, error) ||
    !read_optional(intrinsics, "fy", config.fy, error) ||
    !read_optional(intrinsics, "cx", config.cx, error) ||
    !read_optional(intrinsics, "cy", config.cy, error) ||
    !read_optional(intrinsics, "width", config.width, error) ||
    !read_optional(intrinsics, "height", config.height, error))
  {
    return false;
  }

  const YAML::Node geometry = root["geometry"];
  if (!read_optional(geometry, "logo_width_m", config.logo_width_m, error) ||
    !read_optional(geometry, "min_width_px", config.min_width_px, error) ||
    !read_optional(geometry, "max_reprojection_error_px", config.max_reprojection_error_px, error) ||
    !read_optional(geometry, "target_range_m", config.target_range_m, error) ||
    !read_optional(geometry, "range_tolerance_m", config.range_tolerance_m, error))
  {
    return false;
  }

  if (!read_pid(root["pid_yaw"], config.pid_yaw, error) ||
    !read_pid(root["pid_range"], config.pid_range, error))
  {
    return false;
  }
  const YAML::Node control = root["control"];
  if (!read_optional(control, "yaw_deadband_deg", config.yaw_deadband_deg, error) ||
    !read_optional(control, "max_wz_radps", config.max_wz_radps, error) ||
    !read_optional(control, "max_vx_mps", config.max_vx_mps, error) ||
    !read_optional(control, "invert_yaw", config.invert_yaw, error) ||
    !read_optional(control, "enable_range_loop", config.enable_range_loop, error) ||
    !read_optional(control, "inhibit_forward_angle_deg", config.inhibit_forward_angle_deg, error) ||
    !read_optional(control, "approach_slowdown_m", config.approach_slowdown_m, error) ||
    !read_optional(control, "approach_max_vx_mps", config.approach_max_vx_mps, error) ||
    !read_optional(control, "joint_confirm_frames", config.joint_confirm_frames, error))
  {
    return false;
  }

  // ---- Pose 解码与 PnP 门控 ----
  const YAML::Node pose = root["pose"];
  if (!read_optional(pose, "keypoint_count", config.pose_keypoint_count, error) ||
    !read_optional(pose, "keypoint_conf", config.pose_keypoint_conf, error) ||
    !read_optional(pose, "min_points", config.pose_min_points, error) ||
    !read_optional(pose, "min_inliers", config.pose_min_inliers, error) ||
    !read_optional(pose, "max_reprojection_error_px", config.pose_max_reprojection_error_px, error) ||
    !read_optional(pose, "min_coverage", config.pose_min_coverage, error) ||
    !read_optional(pose, "min_planarity", config.pose_min_planarity, error) ||
    !read_optional(pose, "max_jump_m", config.pose_max_jump_m, error) ||
    !read_optional(pose, "max_jump_deg", config.pose_max_jump_deg, error) ||
    !read_optional(pose, "ambiguity_margin_px", config.pose_ambiguity_margin_px, error))
  {
    return false;
  }

  // ---- logo 几何模型：关键点编号 ↔ 米制坐标 ----
  const YAML::Node logo = root["logo_model"];
  if (logo) {
    if (!read_optional(logo, "reference_id", config.logo_reference_id, error) ||
      !read_optional(logo, "min_span_m", config.logo_min_span_m, error))
    {
      return false;
    }
    const YAML::Node keypoints = logo["keypoints"];
    if (keypoints) {
      if (!keypoints.IsSequence()) {
        error = "logo_model.keypoints 必须是列表（每项含 id / x_m / y_m）";
        return false;
      }
      config.logo_landmarks.clear();
      for (const YAML::Node & item : keypoints) {
        LogoLandmark landmark;
        if (!read_optional(item, "id", landmark.id, error) ||
          !read_optional(item, "x_m", landmark.x_m, error) ||
          !read_optional(item, "y_m", landmark.y_m, error))
        {
          return false;
        }
        config.logo_landmarks.push_back(landmark);
      }
    }
  }

  // ---- 相机安装标定 ----
  const YAML::Node mount = root["camera_mount"];
  if (mount) {
    if (!read_optional(mount, "declared", config.camera_mount_declared, error) ||
      !read_optional(mount, "source", config.camera_mount_source, error) ||
      !read_optional(mount, "x_m", config.camera_mount_x_m, error) ||
      !read_optional(mount, "y_m", config.camera_mount_y_m, error) ||
      !read_optional(mount, "z_m", config.camera_mount_z_m, error) ||
      !read_optional(mount, "roll_deg", config.camera_mount_roll_deg, error) ||
      !read_optional(mount, "yaw_deg", config.camera_mount_yaw_deg, error) ||
      !read_optional(mount, "pitch_deg", config.camera_mount_pitch_deg, error) ||
      !read_optional(mount, "origin", config.camera_mount_origin, error) ||
      !read_optional(mount, "target_frame", config.camera_mount_target_frame, error) ||
      !read_optional(mount, "source_frame", config.camera_mount_source_frame, error))
    {
      return false;
    }
    if (!std::isfinite(config.camera_mount_x_m) || !std::isfinite(config.camera_mount_y_m) ||
      !std::isfinite(config.camera_mount_z_m) || !std::isfinite(config.camera_mount_roll_deg) ||
      !std::isfinite(config.camera_mount_yaw_deg) || !std::isfinite(config.camera_mount_pitch_deg))
    {
      error = "camera_mount 的平移与三轴角度必须全为有限数";
      return false;
    }
    if (config.camera_mount_source != "static" && config.camera_mount_source != "tf") {
      // 来源只允许两种。写错就报错，不许静默当成 static 用 ——
      // 那会让运维以为在用 TF，实际用的是写死的数。
      error = "camera_mount.source 只能是 static 或 tf，收到：" + config.camera_mount_source;
      return false;
    }
  }

  const YAML::Node serial = root["serial"];
  if (!read_optional(serial, "enabled", config.serial_enabled, error) ||
    !read_optional(serial, "device", config.serial_device, error) ||
    !read_optional(serial, "mode", config.serial_mode, error) ||
    !read_optional(serial, "baud", config.serial_baud, error) ||
    !read_optional(serial, "velocity_rate_hz", config.velocity_rate_hz, error) ||
    !read_optional(serial, "offset_rate_hz", config.offset_rate_hz, error))
  {
    return false;
  }

  const YAML::Node runtime = root["runtime"];
  if (!read_optional(runtime, "enable", config.enable, error) ||
    !read_optional(runtime, "mock", config.mock, error) ||
    !read_optional(runtime, "mock_target_bearing_rad", config.mock_target_bearing_rad, error) ||
    !read_optional(runtime, "mock_target_range_m", config.mock_target_range_m, error) ||
    !read_optional(runtime, "mock_start_bearing_rad", config.mock_start_bearing_rad, error))
  {
    return false;
  }

  return validate_servo_config(config, error);
}

bool validate_servo_config(const ServoConfig & config, std::string & error)
{
  std::ostringstream issues;
  const auto require_finite = [&issues](double value, const char * name) {
      if (!std::isfinite(value)) {
        issues << name << " 必须是有限数；";
      }
    };
  const auto require_finite_pid = [&require_finite](const PidConfig & pid, const char * name) {
      require_finite(pid.kp, (std::string(name) + ".kp").c_str());
      require_finite(pid.ki, (std::string(name) + ".ki").c_str());
      require_finite(pid.kd, (std::string(name) + ".kd").c_str());
      require_finite(pid.out_limit, (std::string(name) + ".out_limit").c_str());
      require_finite(pid.deadband, (std::string(name) + ".deadband").c_str());
      require_finite(pid.i_limit, (std::string(name) + ".i_limit").c_str());
      require_finite(pid.d_filter_hz, (std::string(name) + ".d_filter_hz").c_str());
      require_finite(pid.slew_limit_per_s, (std::string(name) + ".slew_limit_per_s").c_str());
      require_finite(pid.max_dt_s, (std::string(name) + ".max_dt_s").c_str());
    };
  require_finite(config.postproc.conf_threshold, "postproc.conf_threshold");
  require_finite(config.postproc.iou_threshold, "postproc.iou_threshold");
  require_finite(config.fx, "intrinsics.fx");
  require_finite(config.fy, "intrinsics.fy");
  require_finite(config.cx, "intrinsics.cx");
  require_finite(config.cy, "intrinsics.cy");
  require_finite(config.logo_width_m, "geometry.logo_width_m");
  require_finite(config.min_width_px, "geometry.min_width_px");
  require_finite(config.max_reprojection_error_px, "geometry.max_reprojection_error_px");
  require_finite(config.target_range_m, "geometry.target_range_m");
  require_finite(config.range_tolerance_m, "geometry.range_tolerance_m");
  require_finite(config.yaw_deadband_deg, "control.yaw_deadband_deg");
  require_finite(config.max_wz_radps, "control.max_wz_radps");
  require_finite(config.max_vx_mps, "control.max_vx_mps");
  require_finite(config.velocity_rate_hz, "serial.velocity_rate_hz");
  require_finite(config.offset_rate_hz, "serial.offset_rate_hz");
  require_finite_pid(config.pid_yaw, "pid_yaw");
  require_finite_pid(config.pid_range, "pid_range");
  if (config.input_size < 128 || config.input_size > 2048) {
    issues << "model.input_size 应在 128–2048，实际 " << config.input_size << "；";
  }
  if (
    config.model_backend != "auto" && config.model_backend != "tensorrt" &&
    config.model_backend != "opencv" && config.model_backend != "ort")
  {
    issues << "model.backend 只能是 auto/tensorrt/opencv/ort，实际 "
           << config.model_backend << "；";
  }
  if (config.model_device != "cpu" && config.model_device != "gpu") {
    issues << "model.device 只能是 cpu 或 gpu，实际 " << config.model_device << "；";
  }
  if (config.model_backend == "tensorrt" && config.model_device != "gpu") {
    issues << "model.backend=tensorrt 必须配 model.device=gpu；";
  }
  if (config.model_backend == "opencv" && config.model_device != "cpu") {
    issues << "model.backend=opencv 只支持 model.device=cpu；";
  }
  if (config.model_cuda_device_id < 0) {
    issues << "model.cuda_device_id 必须 >=0；";
  }
  if (config.class_names.empty()) {
    issues << "model.class_names 不可为空（必须与 ONNX 检测头类别数一致）；";
  }
  if (config.class_filter < -1 ||
    (config.class_filter >= 0 && static_cast<size_t>(config.class_filter) >= config.class_names.size()))
  {
    issues << "model.class_filter 必须为 -1 或 class_names 的有效下标；";
  }
  if (config.postproc.conf_threshold <= 0.0F || config.postproc.conf_threshold >= 1.0F) {
    issues << "postproc.conf_threshold 应在 (0,1)，实际 " << config.postproc.conf_threshold << "；";
  }
  if (config.postproc.iou_threshold <= 0.0F || config.postproc.iou_threshold >= 1.0F) {
    issues << "postproc.iou_threshold 应在 (0,1)，实际 " << config.postproc.iou_threshold << "；";
  }
  if (config.postproc.max_detections < 1 || config.postproc.max_detections > 64) {
    issues << "postproc.max_detections 应在 1–64，实际 " << config.postproc.max_detections << "；";
  }
  if (config.min_stable_frames < 1 || config.min_stable_frames > 30) {
    issues << "input.min_stable_frames 应在 1–30，实际 " << config.min_stable_frames << "；";
  }
  if (config.stale_image_ms <= 0 || config.lost_timeout_ms <= 0) {
    issues << "input.stale_image_ms / lost_timeout_ms 必须 >0；";
  }
  if (config.fx <= 1.0 || config.fy <= 1.0) {
    issues << "intrinsics.fx/fy 必须 >1（否则像素差无法折算角度）；";
  }
  if (config.max_wz_radps <= 0.0 || config.max_vx_mps <= 0.0) {
    issues << "control.max_wz_radps / max_vx_mps 必须 >0；";
  }
  if (config.pid_yaw.out_limit <= 0.0) {
    issues << "pid_yaw.out_limit 必须 >0（实机不给限幅等于没有安全边界）；";
  }
  if (config.pid_range.out_limit <= 0.0) {
    issues << "pid_range.out_limit 必须 >0（实机不给限幅等于没有安全边界）；";
  }
  if (config.velocity_rate_hz <= 0.0 || config.offset_rate_hz <= 0.0) {
    issues << "serial.velocity_rate_hz / offset_rate_hz 必须 >0；";
  }
  if (config.serial_enabled && config.serial_device.empty()) {
    issues << "serial.enabled=true 但 serial.device 为空；";
  }
  if (config.serial_mode != "struct" && config.serial_mode != "framed") {
    issues << "serial.mode 只能是 struct 或 framed，实际 " << config.serial_mode << "；";
  }
  if (!is_supported_serial_baud(config.serial_baud)) {
    issues << "serial.baud 不受支持（仅 9600/19200/38400/57600/115200/230400/460800/921600），实际 "
           << config.serial_baud << "；";
  }
  // ---- 检测器类型与 Pose 相关 ----
  const bool pose_mode = config.detector_type == "pose";
  if (config.detector_type != "detect" && !pose_mode) {
    issues << "model.detector_type 只能是 detect 或 pose，实际 " << config.detector_type << "；";
  }
  if (pose_mode) {
    if (config.pose_keypoint_count < 4 || config.pose_keypoint_count > 32) {
      issues << "pose.keypoint_count 应在 4–32，实际 " << config.pose_keypoint_count << "；";
    }
    if (static_cast<int>(config.logo_landmarks.size()) != config.pose_keypoint_count) {
      issues << "pose.keypoint_count=" << config.pose_keypoint_count << " 但 logo_model.keypoints 有 "
             << config.logo_landmarks.size()
             << " 个（必须 1:1，否则关键点到米制坐标的映射是错的）；";
    }
    if (config.pose_min_points < 4) {
      issues << "pose.min_points 必须 >=4（平面 PnP 下限），实际 " << config.pose_min_points << "；";
    }
    if (config.pose_min_inliers < config.pose_min_points) {
      issues << "pose.min_inliers 不得小于 pose.min_points；";
    }
    if (!(config.pose_keypoint_conf > 0.0F && config.pose_keypoint_conf < 1.0F)) {
      issues << "pose.keypoint_conf 应在 (0,1)，实际 " << config.pose_keypoint_conf << "；";
    }
    if (!(config.pose_min_coverage > 0.0 && config.pose_min_coverage <= 1.0)) {
      issues << "pose.min_coverage 应在 (0,1]，实际 " << config.pose_min_coverage << "；";
    }
    if (!(config.pose_min_planarity > 0.0 && config.pose_min_planarity <= 1.0)) {
      issues << "pose.min_planarity 应在 (0,1]，实际 " << config.pose_min_planarity << "；";
    }
    // 实机上不允许关掉跳变检查：关掉等于放任单帧错解直接驱动底盘。
    if (config.pose_max_jump_m <= 0.0 || config.pose_max_jump_deg <= 0.0) {
      issues << "pose.max_jump_m / max_jump_deg 必须 >0（实机不允许关闭跳变检查）；";
    }
  }
  if (config.joint_confirm_frames < 1 || config.joint_confirm_frames > 30) {
    issues << "control.joint_confirm_frames 应在 1–30，实际 " << config.joint_confirm_frames << "；";
  }
  if (config.approach_max_vx_mps < 0.0 || config.inhibit_forward_angle_deg < 0.0 ||
    config.approach_slowdown_m < 0.0)
  {
    issues << "control.approach_max_vx_mps / inhibit_forward_angle_deg / approach_slowdown_m 不得为负；";
  }
  // detect 路径的距离靠 logo_width_m 反推，pose 路径的距离来自 PnP —— 两者的前置条件不同，
  // 不能共用一条"必须有 logo_width_m"的检查。
  if (!pose_mode && config.enable_range_loop && config.logo_width_m <= 0.0 && !config.mock) {
    issues << "control.enable_range_loop=true 但 geometry.logo_width_m<=0（无法估距离，请关掉距离闭环）；";
  }
  const std::string text = issues.str();
  if (!text.empty()) {
    error = "配置校验失败：" + text;
    return false;
  }
  error.clear();
  return true;
}
}  // namespace nvwa::servo
