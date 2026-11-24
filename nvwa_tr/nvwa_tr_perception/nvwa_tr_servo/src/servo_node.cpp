// logo 视觉伺服节点：图像 -> YOLO 检测 -> 四角点算中心 -> 像素差 -> PID -> 速度指令。
//
// 分层（与仓库里其它包的约定一致）
// ------------------------------
// * **事实**：`LogoOffset`（像素差、角点、状态）—— 谁都能订阅，不含控制量；
// * **指令**：`ServoVelocity`（请求，带 engaged 语义，超时即停）。
//   **不直接发 cmd_vel**：由 nvwa_velocity_arbiter 统一放行（见 velocity_arbiter.hpp）。
// * **下发**：串口帧（0x20 速度 / 0x21 像素差），格式见 docs/serial_protocol.md。
//
// 安全边界（每一条都写成独立判断，不做"隐含假设"）
// ------------------------------------------------
// 1. 图像过期（> stale_image_ms）-> 立即 LOST + 零速；
// 2. 丢目标（> lost_timeout_ms）-> 零速 + PID 复位；
// 3. 连续 min_stable_frames 帧才允许发力（单帧误检不得推动底盘）；
// 4. 一切输出都经 out_limit / max_wz / max_vx 三重限幅；
// 5. 模型没加载、串口打不开、内参缺失 -> 降级而不是崩溃，且日志只说一次。
//
// 符号约定（写错就"越修越偏"，所以显式写出来）
// ------------------------------------------
//   设机器人朝向 psi、目标方位 theta（都按 ROS 习惯逆时针为正），
//   目标相对机器人的方位角 = theta - psi；它 >0 表示目标在**左侧**，
//   而图像 u 向右为正，所以 **dx = fx * tan(psi - theta)**，即 yaw_err = psi - theta。
//   于是：
//     dx_px > 0（logo 在画面右侧）-> 目标在右 -> 需要**右转**（顺时针）；
//     ROS 的 +wz 是**逆时针**，因此 wz = -(yaw PID 输出)。
//   若相机镜像安装（图像左右与实际相反），把 control.invert_yaw 置 true，等价于再取反一次。
//   mock 沙盘的积分方向也按这条约定实现，否则会"越修越偏"（第一版就踩了这个坑）。
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "nvwa_interfaces/msg/logo_offset.hpp"
#include "nvwa_interfaces/msg/logo_pose_status.hpp"
#include "nvwa_interfaces/msg/relative_target_pose.hpp"
#include "nvwa_interfaces/msg/servo_velocity.hpp"
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "nvwa_facts/camera_frame.hpp"
#include "nvwa_tr_servo/pose_transform.hpp"
#include "nvwa_tr_servo/relative_pose_message.hpp"
#include "nvwa_tr_servo/logo_pose_fact.hpp"
#include "nvwa_tr_servo/alignment_controller.hpp"
#include "nvwa_tr_servo/geometry.hpp"
#include "nvwa_tr_servo/logo_detector.hpp"
#include "nvwa_tr_servo/logo_model.hpp"
#include "nvwa_tr_servo/logo_pose.hpp"
#include "nvwa_tr_servo/pid.hpp"
#include "nvwa_tr_servo/pose_decode.hpp"
#include "nvwa_tr_servo/pose_pnp.hpp"
#include "nvwa_tr_servo/servo_state.hpp"
#include "nvwa_tr_servo/serial_port.hpp"
#include "nvwa_tr_servo/serial_protocol.hpp"
#include "nvwa_tr_servo/servo_config.hpp"
#include "nvwa_tr_servo/usart.hpp"

namespace nvwa::servo
{
namespace
{
double now_seconds(rclcpp::Node & node)
{
  return static_cast<double>(node.get_clock()->now().nanoseconds()) * 1e-9;
}

// 控制看门狗必须使用单调时钟：仿真 / rosbag 暂停时 ROS 时间可能不走，不能因此让上一条
// 非零速度一直有效。图像的 stamp 仍用 ROS 时间比较；"多久没收到回调"是本地实时问题。
double steady_seconds()
{
  using Clock = std::chrono::steady_clock;
  return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}
}  // namespace

class LogoServoNode : public rclcpp::Node
{
public:
  LogoServoNode()
  : rclcpp::Node("logo_servo_node")
  {
    // 参数优先于 YAML：命令行/launch 可以在不改文件的情况下覆盖关键项
    config_path_ = declare_parameter<std::string>("config_path", "");
    mock_ = declare_parameter<bool>("mock", false);
    enable_ = declare_parameter<bool>("enable", true);
    const std::string model_override = declare_parameter<std::string>("model_path", "");
    const std::string backend_override = declare_parameter<std::string>("model_backend", "");
    const std::string device_override = declare_parameter<std::string>("model_device", "");
    const std::string serial_override = declare_parameter<std::string>("serial_device", "");
    serial_on_override_ = declare_parameter<bool>("serial_enabled", false);

    if (!mock_ && model_override.empty()) {
      model_override_ = "";
    } else {
      model_override_ = model_override;
    }
    if (!serial_override.empty()) {
      serial_override_ = serial_override;
    }
    model_backend_override_ = backend_override;
    model_device_override_ = device_override;
  }

  bool initialize()
  {
    std::string error;
    if (!load_servo_config(config_path_, config_, error)) {
      RCLCPP_ERROR(get_logger(), "%s", error.c_str());
      return false;
    }
    // 相机外参：完整六自由度。只给角度不给平移，等于把坐标系原点搞错。
    nvwa::facts::CameraExtrinsicConfig mount_config;
    mount_config.declared = config_.camera_mount_declared;
    mount_config.source = config_.camera_mount_source;
    mount_config.x_m = config_.camera_mount_x_m;
    mount_config.y_m = config_.camera_mount_y_m;
    mount_config.z_m = config_.camera_mount_z_m;
    mount_config.roll_deg = config_.camera_mount_roll_deg;
    mount_config.pitch_deg = config_.camera_mount_pitch_deg;
    mount_config.yaw_deg = config_.camera_mount_yaw_deg;
    mount_config.origin = config_.camera_mount_origin;
    camera_extrinsic_ = nvwa::facts::make_extrinsic(mount_config);
    pose_transform_policy_.prefer_tf = (config_.camera_mount_source == "tf");
    if (pose_transform_policy_.prefer_tf) {
      // 按采集时刻查 TF，绝不退化成"最新变换"
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
      tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
      RCLCPP_INFO(get_logger(),
        "相机外参来源 = tf（%s <- %s，按采集时刻查询）；查不到时保持 camera_optical_frame",
        config_.camera_mount_target_frame.c_str(), config_.camera_mount_source_frame.c_str());
    }
    if (camera_extrinsic_.usable()) {
      RCLCPP_INFO(get_logger(),
        "相机外参可用：t=(%.3f, %.3f, %.3f) m, rpy=(%.2f°, %.2f°, %.2f°) 来源=%s -> 位姿按 base_link(x前/y左/z上) 发布",
        camera_extrinsic_.base_from_camera_m.x, camera_extrinsic_.base_from_camera_m.y,
        camera_extrinsic_.base_from_camera_m.z, config_.camera_mount_roll_deg,
        config_.camera_mount_pitch_deg, config_.camera_mount_yaw_deg,
        camera_extrinsic_.origin.c_str());
    } else if (pose_transform_policy_.prefer_tf) {
      RCLCPP_INFO(get_logger(),
        "相机外参按 TF 运行时查询，静态部分不可用（%s）；TF 失败时位姿保持 camera_optical_frame",
        camera_extrinsic_.unusable_reason.c_str());
    } else {
      RCLCPP_WARN(get_logger(),
        "相机安装外参不可用（%s）：位姿按 camera_optical_frame 原样发布(x右/y下/z前)，"
        "**禁止**把 x 当前向、y 当左向使用",
        camera_extrinsic_.unusable_reason.c_str());
    }
    if (!model_override_.empty()) {
      config_.model_path = model_override_;
    }
    if (!model_backend_override_.empty()) {
      config_.model_backend = model_backend_override_;
    }
    if (!model_device_override_.empty()) {
      config_.model_device = model_device_override_;
    }
    if (!serial_override_.empty()) {
      config_.serial_device = serial_override_;
    }
    if (serial_on_override_) {
      config_.serial_enabled = true;
    }
    if (mock_) {
      config_.mock = true;
    }
    config_.enable = config_.enable && enable_;
    // ROS 参数覆盖发生在 YAML 解析之后，必须重新校验；否则 `model_backend:=拼错`
    // 会绕开 load_servo_config() 的安全检查并在启动阶段表现为难懂的后端错误。
    if (!validate_servo_config(config_, error)) {
      RCLCPP_ERROR(get_logger(), "%s", error.c_str());
      return false;
    }

    // PID 的死区与限幅直接由"对齐判据"驱动，避免两处阈值打架
    config_.pid_yaw.deadband = config_.yaw_deadband_deg * M_PI / 180.0;
    config_.pid_yaw.out_limit = config_.max_wz_radps;
    config_.pid_range.out_limit = config_.max_vx_mps;
    config_.pid_range.deadband = config_.range_tolerance_m;
    yaw_pid_.set_config(config_.pid_yaw);
    range_pid_.set_config(config_.pid_range);

    intrinsics_.fx = config_.fx;
    intrinsics_.fy = config_.fy;
    intrinsics_.cx = config_.cx;
    intrinsics_.cy = config_.cy;
    intrinsics_.width = config_.width;
    intrinsics_.height = config_.height;

    if (!initialize_pose_chain()) {
      return false;
    }

    if (!config_.mock) {
      // 留空则回退到包内 models/logo_yolo.onnx；再没有才报"推理不可用"
      config_.model_path = resolve_model_path(config_.model_path);
      LogoDetector::Config detector_config;
      detector_config.model_path = config_.model_path;
      detector_config.input_size = config_.input_size;
      detector_config.postproc = config_.postproc;
      detector_config.postproc.class_filter = config_.class_filter;
      detector_config.class_names = config_.class_names;
      detector_config.num_threads = config_.num_threads;
      detector_config.backend = config_.model_backend;
      detector_config.device = config_.model_device;
      detector_config.cuda_device_id = config_.model_cuda_device_id;
      detector_config.engine_cache_dir = config_.model_engine_cache_dir;
      std::string detector_error;
      if (detector_.load(detector_config, detector_error)) {
        model_ready_ = true;
        RCLCPP_INFO(
          get_logger(), "模型已加载：%s（后端 %s，输入 %d，类别 %zu 个，OpenCV %s）",
          config_.model_path.c_str(), to_string(detector_.backend()).c_str(),
          detector_.config().input_size, config_.class_names.size(),
          LogoDetector::opencv_version().c_str());
        // pose + TensorRT 现在**已支持**：LogoDetector::forward_raw 通过
        // TRTInstance::forward_raw 拿原始张量再走 decode_yolo_pose。
        // 原先这里的"明确失败"是因为 TRT 后端拿不到关键点张量。
      } else {
        RCLCPP_ERROR(get_logger(), "推理不可用：%s", detector_error.c_str());
      }
      input_size_ = detector_.config().input_size;
    }

    if (config_.serial_enabled) {
      std::string serial_error;
      if (config_.serial_mode == "struct") {
        // 结构体直发：一次 write = 一帧 16 字节，下位机只要对齐 sizeof(SendData)
        if (usart_.init(config_.serial_device, config_.serial_baud, serial_error)) {
          serial_ok_ = true;
          RCLCPP_INFO(
            get_logger(), "串口已打开 %s @ %d，模式=结构体直发（%zu 字节/帧，magic 0x%02X）",
            config_.serial_device.c_str(), config_.serial_baud, sizeof(SendData),
            static_cast<unsigned>(kSendMagic));
        } else {
          RCLCPP_WARN(get_logger(), "串口不可用，降级为只发 ROS：%s", serial_error.c_str());
        }
      } else if (serial_.open(config_.serial_device, config_.serial_baud, serial_error)) {
        serial_ok_ = true;
        RCLCPP_INFO(
          get_logger(), "串口已打开 %s @ %d，模式=CRC 帧（协议见 docs/serial_protocol.md）",
          config_.serial_device.c_str(), config_.serial_baud);
      } else {
        RCLCPP_WARN(get_logger(), "串口不可用，降级为只发 ROS：%s", serial_error.c_str());
      }
    }

    offset_pub_ = create_publisher<nvwa_interfaces::msg::LogoOffset>(config_.offset_topic, 10);
    velocity_pub_ = create_publisher<nvwa_interfaces::msg::ServoVelocity>(config_.velocity_topic, 10);
    relative_pose_pub_ = create_publisher<nvwa_interfaces::msg::RelativeTargetPose>(
      "/nuwa/vision/logo_relative_pose", 10);
    if (config_.detector_type == "pose") {
      pose_status_pub_ = create_publisher<nvwa_interfaces::msg::LogoPoseStatus>(
        config_.pose_status_topic, 10);
    }

    if (config_.mock) {
      RCLCPP_INFO(
        get_logger(),
        "mock 模式：目标方位 %.3f rad、距离 %.2f m；机器人一阶积分模型，用于验证 PID/协议链路",
        config_.mock_target_bearing_rad, config_.mock_target_range_m);
      bearing_ = config_.mock_start_bearing_rad;
      mock_range_ = config_.mock_target_range_m;
      const auto period = std::chrono::milliseconds(33);  // ~30 Hz
      mock_timer_ = create_wall_timer(period, [this]() {on_mock_tick();});
      return true;
    }

    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      config_.image_topic, 5,
      [this](sensor_msgs::msg::Image::ConstSharedPtr message) {on_image(message);});
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      config_.camera_info_topic, 5,
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr message) {on_info(*message);});

    // 相机完全断流时不会再进 on_image()，所以不能只在回调里检查 stale。这个定时器是
    // ROS / 串口两条输出的节点侧失效保护；下位机看门狗只能作为最后一道防线。
    // 初始化为启动时刻而不是 0：首个看门狗周期应该报告"启动后尚未收到图像"，
    // 不能把单调时钟 epoch 误打印成十亿毫秒，掩盖真正的断流时长。
    last_image_steady_s_ = steady_seconds();
    last_detection_steady_s_ = last_image_steady_s_;
    safety_timer_ = create_wall_timer(
      std::chrono::milliseconds(50), [this]() {on_input_watchdog();});

    RCLCPP_INFO(
      get_logger(), "已启动：图像 %s，像素差 %s，速度 %s，串口=%s",
      config_.image_topic.c_str(), config_.offset_topic.c_str(), config_.velocity_topic.c_str(),
      config_.serial_enabled ? (serial_ok_ ? "启用" : "启用但未打开") : "关闭");
    return true;
  }

private:
  // ------------------------------------------------------------------
  // 输入
  // ------------------------------------------------------------------
  void on_info(const sensor_msgs::msg::CameraInfo & message)
  {
    if (message.k[0] <= 0.0 || message.k[4] <= 0.0) {
      return;
    }
    intrinsics_.fx = message.k[0];
    intrinsics_.fy = message.k[4];
    intrinsics_.cx = message.k[2];
    intrinsics_.cy = message.k[5];
    intrinsics_.width = static_cast<int>(message.width);
    intrinsics_.height = static_cast<int>(message.height);
    // 畸变系数（PnP 用）。d 可为空（无畸变）。拷贝到成员，不在回调外引用消息缓冲。
    if (!message.d.empty()) {
      dist_coeffs_ = cv::Mat(1, static_cast<int>(message.d.size()), CV_64F);
      for (std::size_t index = 0; index < message.d.size(); ++index) {
        dist_coeffs_.at<double>(0, static_cast<int>(index)) = message.d[index];
      }
    } else {
      dist_coeffs_ = cv::Mat();
    }
    if (!intrinsics_from_info_logged_) {
      intrinsics_from_info_logged_ = true;
      RCLCPP_INFO(
        get_logger(), "内参来自 camera_info：fx=%.1f cx=%.1f（像素差以此为中线）",
        intrinsics_.fx, intrinsics_.cx);
    }
  }

  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr & message)
  {
    last_image_steady_s_ = steady_seconds();
    const double stamp_s = static_cast<double>(message->header.stamp.sec) +
      static_cast<double>(message->header.stamp.nanosec) * 1e-9;
    const double now_s = now_seconds(*this);
    const double age_ms = (now_s - stamp_s) * 1000.0;
    const double dt = last_frame_s_ > 0.0 ? stamp_s - last_frame_s_ : 0.0;
    last_frame_s_ = stamp_s;

    if (!config_.enable) {
      stop_and_publish(ServoState::kIdle, stamp_s, now_s);
      return;
    }
    if (age_ms > config_.stale_image_ms || age_ms < -50.0) {
      // 图像已经过期（相机掉线/发布端卡住）或来自未来（时钟错位/异常发布者）：都不能
      // 拿来控制底盘。给未来时间戳开 50 ms 容差，覆盖正常的时钟量化与传输抖动。
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "图像时间异常（年龄 %.0f ms，允许 [-50,%d] ms），按丢目标处理",
        age_ms, config_.stale_image_ms);
      handle_lost(stamp_s, now_s);
      return;
    }
    if (!model_ready_) {
      stop_and_publish(ServoState::kIdle, stamp_s, now_s);
      return;
    }

    // 手工把 Image 包成 cv::Mat（零拷贝）。不用 cv_bridge 的原因见 logo_detector.hpp：
    // cv_bridge 链接的是系统 OpenCV 4.5.4，而推理需要 >=4.8，同进程混两个版本风险太大。
    cv::Mat bgr;
    if (!to_bgr_mat(*message, bgr)) {
      handle_lost(stamp_s, now_s);
      return;
    }
    if (config_.detector_type == "pose") {
      handle_pose_frame(bgr, stamp_s, now_s, dt);
      return;
    }
    const std::vector<Detection> detections = detector_.detect(bgr);
    // 越界置信度是"布局或类别数不匹配"的早期信号：整帧都被判越界时必须报出来，
    // 否则表现为"一直 UNKNOWN/一直丢目标"，而日志里什么线索都没有
    const int out_of_range = detector_.last_stats().rejected_out_of_range;
    if (out_of_range > 0 && out_of_range != last_out_of_range_reported_) {
      last_out_of_range_reported_ = out_of_range;
      RCLCPP_ERROR(
        get_logger(),
        "解码丢弃了 %d 个候选（置信度不在 (0,1]）：模型类别数与 model.class_names 不匹配，"
        "或 ONNX 布局不是 Ultralytics 导出格式", out_of_range);
    }
    if (detector_.last_error() != last_reported_detector_error_) {
      last_reported_detector_error_ = detector_.last_error();
      if (!last_reported_detector_error_.empty()) {
        RCLCPP_ERROR(get_logger(), "推理异常：%s", last_reported_detector_error_.c_str());
      }
    }
    if (detections.empty()) {
      handle_lost(stamp_s, now_s);
      return;
    }
    // 多目标时取**离画面中心最近**的那个：对齐任务里"最近的"才是当前该对的那个，
    // 取分数最高会把远处的另一个 logo 拉进来。
    const Detection * best = nullptr;
    double best_distance = 0.0;
    for (const auto & detection : detections) {
      const double cx = (detection.box.x1 + detection.box.x2) / 2.0;
      const double cy = (detection.box.y1 + detection.box.y2) / 2.0;
      const double distance = std::hypot(cx - intrinsics_.cx, cy - intrinsics_.cy);
      if (best == nullptr || distance < best_distance) {
        best = &detection;
        best_distance = distance;
      }
    }
    const AlignmentSample sample = solve_alignment(
      best->box, intrinsics_, config_.logo_width_m, config_.min_width_px);
    run_control(sample, best->score, best->class_id, stamp_s, now_s, dt);
  }

  // ------------------------------------------------------------------
  // 闭环核心（真实模式与 mock 模式共用同一条路径）
  // ------------------------------------------------------------------
  void run_control(
    const AlignmentSample & sample, double score, int class_id,
    double stamp_s, double now_s, double dt)
  {
    last_detection_s_ = now_s;
    last_detection_steady_s_ = steady_seconds();
    ++stable_frames_;
    const double yaw_err = config_.invert_yaw ? -sample.yaw_err_rad : sample.yaw_err_rad;
    const double deadband_rad = config_.yaw_deadband_deg * M_PI / 180.0;

    double wz = 0.0;
    double vx = 0.0;
    bool engaged = false;
    ServoState state = ServoState::kAcquiring;

    if (stable_frames_ >= config_.min_stable_frames) {
      // 目标在右（yaw_err>0）-> 右转 -> 负 wz（ROS 的 +wz 是逆时针）
      const double yaw_output = yaw_pid_.update(yaw_err, dt);
      wz = -yaw_output;
      engaged = true;
      state = ServoState::kTracking;

      const bool range_valid = std::isfinite(sample.range_m) && config_.enable_range_loop;
      double range_error = 0.0;
      if (range_valid) {
        range_error = sample.range_m - config_.target_range_m;
        vx = range_pid_.update(range_error, dt);  // 太远 -> 正 vx（向前）
      }
      const bool yaw_aligned = std::fabs(yaw_err) <= deadband_rad;
      // 语义收紧（原实现是 `!range_valid || |err|<=tol`）：
      // 距离环启用但距离**不可观测**时，绝不允许宣布完成 —— 旧写法会让车停在任意
      // 距离并在 LogoOffset.state 里报 ALIGNED，是现场最难发现的一类错误。
      // 距离环关闭时同样不算完成：仅转向是**显式的部分完成态**，报 HORIZONTAL_ONLY。
      const bool range_aligned = config_.enable_range_loop && range_valid &&
        std::fabs(range_error) <= config_.range_tolerance_m;
      if (yaw_aligned && range_aligned) {
        state = ServoState::kAligned;
        wz = 0.0;
        vx = 0.0;
      } else if (yaw_aligned) {
        state = ServoState::kHorizontalOnly;
      }
    }

    if (state != state_) {
      RCLCPP_INFO(
        get_logger(), "状态 -> %s（dx=%.1f px, yaw_err=%.2f deg）", state_name(state),
        sample.dx_px, sample.yaw_err_rad * 180.0 / M_PI);
      state_ = state;
    }
    publish_offset(sample, score, class_id, state, stamp_s, now_s);
    // 像素差链路没有 PnP：事实必须显式说"没有 PnP"，而不是悄悄退化成方位估计。
    publish_relative_pose(
      bearing_only_fact(sample, intrinsics_, fact_inputs(), "PNP_NOT_IN_PIXEL_PATH"),
      sample, stamp_s, now_s);
    publish_velocity(state, engaged, vx, wz, sample, stamp_s, now_s);
  }

  void handle_lost(double stamp_s, double now_s)
  {
    stable_frames_ = 0;
    const double now_steady_s = steady_seconds();
    const double since_detection_ms = last_detection_steady_s_ > 0.0 ?
      (now_steady_s - last_detection_steady_s_) * 1000.0 : 1e9;
    const ServoState state = since_detection_ms > config_.lost_timeout_ms ?
      ServoState::kLost : ServoState::kAcquiring;
    if (state != state_) {
      RCLCPP_INFO(get_logger(), "状态 -> %s（%.0f ms 无有效检测）", state_name(state), since_detection_ms);
      state_ = state;
    }
    if (state == ServoState::kLost) {
      // 从"有目标"掉到"没目标"时复位 PID：不复位会让积分项带着上次的偏差冲出去
      yaw_pid_.reset();
      range_pid_.reset();
      if (align_) {
        align_->reset();
      }
      // 目标丢失后不能拿旧的 PnP 解做跳变/二义性参考，否则恢复的第一帧会被误拒
      reset_pose_measurement();
    }
    if (config_.detector_type == "pose") {
      publish_pose_status_lost(stamp_s, now_s);
    }
    stop_and_publish(state, stamp_s, now_s);
  }

  // ------------------------------------------------------------------
  // YOLO11 Pose 链路
  // ------------------------------------------------------------------
  bool initialize_pose_chain()
  {
    if (config_.detector_type != "pose") {
      return true;
    }
    if (config_.mock) {
      RCLCPP_ERROR(
        get_logger(),
        "runtime.mock 与 model.detector_type=pose 不兼容：mock 沙盘模拟的是像素差链路，"
        "用它验证 PnP 只会得到假结论");
      return false;
    }

    pose_decode_ = PoseDecodeConfig{};
    pose_decode_.num_classes = static_cast<int>(config_.class_names.size());
    pose_decode_.keypoint_count = config_.pose_keypoint_count;
    pose_decode_.keypoint_conf_threshold = config_.pose_keypoint_conf;
    pose_decode_.conf_threshold = config_.postproc.conf_threshold;
    pose_decode_.iou_threshold = config_.postproc.iou_threshold;
    pose_decode_.max_detections = config_.postproc.max_detections;
    pose_decode_.has_objectness = config_.postproc.has_objectness;
    pose_decode_.class_filter = config_.class_filter;

    pose_pnp_config_ = PosePnpConfig{};
    pose_pnp_config_.min_points = config_.pose_min_points;
    pose_pnp_config_.min_inliers = config_.pose_min_inliers;
    pose_pnp_config_.max_rms_px = config_.pose_max_reprojection_error_px;
    pose_pnp_config_.min_coverage = config_.pose_min_coverage;
    pose_pnp_config_.min_planarity = config_.pose_min_planarity;
    pose_pnp_config_.max_jump_m = config_.pose_max_jump_m;
    pose_pnp_config_.max_jump_deg = config_.pose_max_jump_deg;
    pose_pnp_config_.ambiguity_margin_px = config_.pose_ambiguity_margin_px;

    LogoModelConfig model_config;
    model_config.expected_keypoints = config_.pose_keypoint_count;
    model_config.min_span_m = config_.logo_min_span_m;
    std::string model_error;
    if (!build_logo_model(
        config_.logo_landmarks, config_.logo_reference_id, model_config, logo_model_, model_error))
    {
      RCLCPP_ERROR(get_logger(), "logo 几何模型无效：%s", model_error.c_str());
      return false;
    }
    if (!logo_model_.has_reference()) {
      RCLCPP_ERROR(
        get_logger(),
        "pose 模式必须指定 logo_model.reference_id：距离与水平误差都以该关键点为口径，"
        "不指定就没有唯一口径（不会替你选一个默认点）");
      return false;
    }
    config_.logo_metric_ready = logo_model_.metric_ready;

    pose_object_points_.clear();
    pose_object_points_.reserve(logo_model_.landmarks.size());
    for (const LogoLandmark & landmark : logo_model_.landmarks) {
      pose_object_points_.push_back(cv::Point3f(
          static_cast<float>(landmark.x_m), static_cast<float>(landmark.y_m), 0.0F));
    }
    pose_reference_ = cv::Point3f(
      static_cast<float>(logo_model_.reference_x_m),
      static_cast<float>(logo_model_.reference_y_m), 0.0F);

    if (!config_.logo_metric_ready) {
      if (config_.enable_range_loop) {
        RCLCPP_ERROR(
          get_logger(),
          "control.enable_range_loop=true 但 logo 关键点米制尺寸缺失（%s）："
          "距离不可观测却要求距离闭环，只会永远到不了完成态。"
          "要么把 logo_model.keypoints 填成实测米制坐标，要么把 enable_range_loop 设为 "
          "false（仅转向，状态最多 HORIZONTAL_ONLY）。",
          logo_model_.reason.c_str());
        return false;
      }
      RCLCPP_WARN(
        get_logger(),
        "logo 关键点米制尺寸缺失（%s）：按 enable_range_loop=false 运行，"
        "水平可追但**不会**宣布完成", logo_model_.reason.c_str());
    }

    align_ = std::make_unique<AlignmentController>(config_);
    RCLCPP_INFO(
      get_logger(),
      "Pose 链路就绪：关键点 %d 个，参考点 id=%d，跨度 %.3f m%s，距离环=%s",
      config_.pose_keypoint_count, logo_model_.reference_id, logo_model_.span_m,
      config_.logo_metric_ready ? "" : "（尺寸未标定：距离不可观测）",
      (config_.enable_range_loop && config_.logo_metric_ready) ? "启用" : "关闭");
    return true;
  }

  void reset_pose_measurement()
  {
    last_pnp_ = PnpResult{};
    pose_measurement_valid_ = false;
    pose_usable_keypoints_ = 0;
    pose_distance_m_ = std::numeric_limits<double>::quiet_NaN();
    pose_reason_.clear();
  }

  void handle_pose_frame(const cv::Mat & bgr, double stamp_s, double now_s, double dt)
  {
    const std::vector<PoseDetection> detections = detector_.detect_pose(bgr, pose_decode_);
    if (detector_.last_error() != last_reported_detector_error_) {
      last_reported_detector_error_ = detector_.last_error();
      if (!last_reported_detector_error_.empty()) {
        RCLCPP_ERROR(get_logger(), "推理异常：%s", last_reported_detector_error_.c_str());
      }
    }
    const PoseDecodeStats stats = detector_.last_pose_stats();
    if (stats.attribute_mismatch > 0 && !pose_layout_reported_) {
      pose_layout_reported_ = true;
      // 这一条是最贵的错误：解出来的框可能完全正常，只是姿态全错
      RCLCPP_ERROR(
        get_logger(),
        "Pose 张量属性数与配置不符（期望 4+%zu+3*%d=%d）：部署的 ONNX 可能不是 Pose 导出，"
        "或 pose.keypoint_count 与训练时 kpt_shape 不一致",
        config_.class_names.size(), config_.pose_keypoint_count,
        pose_attribute_count(pose_decode_));
    }
    if (detections.empty()) {
      handle_lost(stamp_s, now_s);
      return;
    }

    // 与 detect 路径同一条选目标策略：取离画面中心最近的
    const PoseDetection * best = nullptr;
    double best_distance = 0.0;
    for (const PoseDetection & detection : detections) {
      const double cx = (detection.box.x1 + detection.box.x2) / 2.0;
      const double cy = (detection.box.y1 + detection.box.y2) / 2.0;
      const double distance = std::hypot(cx - intrinsics_.cx, cy - intrinsics_.cy);
      if (best == nullptr || distance < best_distance) {
        best = &detection;
        best_distance = distance;
      }
    }

    // bbox 事实：LogoOffset 的字段语义与 detect 模式**完全一致**（仍旧是检测框），
    // 米制距离与双闭环状态只出现在 LogoPoseStatus 里。
    const AlignmentSample sample = solve_alignment(
      best->box, intrinsics_, config_.logo_width_m, config_.min_width_px);

    const double nan = std::numeric_limits<double>::quiet_NaN();
    std::vector<Point2> image_points;
    image_points.reserve(pose_object_points_.size());
    int usable = 0;
    for (std::size_t index = 0; index < pose_object_points_.size(); ++index) {
      const bool ok = index < best->keypoints.size() && best->keypoints[index].usable();
      if (ok) {
        image_points.push_back(Point2{best->keypoints[index].u, best->keypoints[index].v});
        ++usable;
      } else {
        // 用 NaN 而不是 0：解算侧据此跳过。填 0 等于在左上角伪造一个观测点。
        image_points.push_back(Point2{nan, nan});
      }
    }

    const PnpResult * previous = last_pnp_.valid ? &last_pnp_ : nullptr;
    const PnpResult pnp = solve_logo_pnp_planar(
      image_points, pose_object_points_, pose_reference_, intrinsics_, dist_coeffs_,
      pose_pnp_config_, previous);
    last_pnp_ = pnp;

    // 水平误差来自**固定参考点**的投影，而不是检测框中心：框会随视角变形漂移，
    // 固定点在图像上的位置才与相对方位一一对应。
    double horizontal_px = 0.0;
    if (pnp.valid) {
      const std::vector<cv::Point3f> single{pose_reference_};
      std::vector<cv::Point2f> projected;
      const cv::Mat camera_matrix = (cv::Mat_<double>(3, 3) <<
          intrinsics_.fx, 0.0, intrinsics_.cx,
          0.0, intrinsics_.fy, intrinsics_.cy,
          0.0, 0.0, 1.0);
      cv::projectPoints(single, pnp.rvec, pnp.tvec, camera_matrix, dist_coeffs_, projected);
      horizontal_px = projected.empty() ? 0.0 :
        (static_cast<double>(projected[0].x) - intrinsics_.cx);
    } else {
      // PnP 失败：退回纯方位（框中心），距离保持 NaN（不可观测，不是 0）
      horizontal_px = (best->box.x1 + best->box.x2) / 2.0 - intrinsics_.cx;
    }
    pose_horizontal_px_ = horizontal_px;
    pose_horizontal_angle_ = std::atan2(horizontal_px, intrinsics_.fx);
    pose_distance_m_ = pnp.valid ? pnp.range_m : nan;
    pose_reason_ = pnp.reason;
    pose_usable_keypoints_ = usable;
    pose_measurement_valid_ = true;

    last_detection_s_ = now_s;
    last_detection_steady_s_ = steady_seconds();
    ++stable_frames_;

    AlignmentInput input;
    input.target_id = "logo";
    input.horizontal_px = pose_horizontal_px_;
    input.horizontal_angle_rad = pose_horizontal_angle_;
    input.distance_m = pose_distance_m_;
    // 采集期内不发力：控制器看到 measurement_valid=false 会输出 ACQUIRING + 零速，
    // 与 detect 路径的 min_stable_frames 语义保持一致。
    input.measurement_valid = stable_frames_ >= config_.min_stable_frames;
    input.dt_s = dt;
    const AlignmentOutput output = align_->update(input, config_);

    if (output.state != state_) {
      const std::string distance = pnp.valid ? std::to_string(pnp.range_m) + " m" : "未知";
      RCLCPP_INFO(
        get_logger(),
        "状态 -> %s（%s；水平 %.1f px / %.2f deg，距离 %s，关键点 %d/%d，内点 %d）",
        state_name(output.state), output.reason.c_str(), pose_horizontal_px_,
        pose_horizontal_angle_ * 180.0 / M_PI, distance.c_str(), usable,
        config_.pose_keypoint_count, pnp.inliers);
      state_ = output.state;
    }

    publish_offset(sample, best->score, best->class_id, output.state, stamp_s, now_s);
    // 单一权威（P0-04）：两个话题都从同一个 fact 派生，禁止各自再算一遍。
    const LogoPoseFact fact = derive_logo_pose_fact(pnp, sample, intrinsics_, fact_inputs());
    publish_pose_status(fact, pnp, usable, output, stamp_s, now_s);
    publish_relative_pose(fact, sample, stamp_s, now_s);
    publish_velocity(
      output.state, output.engaged, output.vx_mps, output.wz_radps, sample, stamp_s, now_s);
  }

  LogoPoseFactInputs fact_inputs() const
  {
    LogoPoseFactInputs inputs;
    inputs.reference_object_m = cv::Vec3d(pose_reference_.x, pose_reference_.y, pose_reference_.z);
    inputs.logo_width_m = config_.logo_width_m;
    inputs.min_width_px = config_.min_width_px;
    return inputs;
  }

  void publish_pose_status(
    const LogoPoseFact & fact, const PnpResult & pnp, int usable,
    const AlignmentOutput & output, double stamp_s, double now_s)
  {
    if (!pose_status_pub_) {
      return;
    }
    const double nan = std::numeric_limits<double>::quiet_NaN();
    nvwa_interfaces::msg::LogoPoseStatus message;
    message.header.stamp = stamp_to_msg(stamp_s);
    // 本消息的 x_m/y_m/z_m 定义就是 OpenCV 光轴系(x右/y下/z前)，标签必须同源；
    // 改造前写的是 camera_head_link（车体链路名），属于坐标标签撒谎。
    message.header.frame_id = nvwa::facts::kCameraOpticalFrame;
    message.target_id = "logo";
    message.age_s = static_cast<float>(now_s - stamp_s);
    message.fresh = pose_measurement_valid_;
    // 唯一权威：measurement_valid 与位姿都取自 fact，不再与 PnP 各算一遍。
    message.measurement_valid = fact.valid;
    // 倾角二义性时 reason 非空但 valid=true：消费方要按 reason 决定能不能用 yaw
    message.reason = fact.valid ? fact.reason : (fact.reason.empty() ? pose_reason_ : fact.reason);

    const double target_distance = align_ ? align_->target_distance_m() : nan;
    message.distance_m = pose_distance_m_;
    message.target_distance_m = static_cast<float>(target_distance);
    message.distance_error_m = std::isfinite(pose_distance_m_) && std::isfinite(target_distance) ?
      static_cast<float>(pose_distance_m_ - target_distance) : static_cast<float>(nan);

    message.horizontal_px = static_cast<float>(pose_horizontal_px_);
    message.horizontal_angle_rad = static_cast<float>(pose_horizontal_angle_);

    message.usable_keypoints = static_cast<uint8_t>(std::min(usable, 255));
    message.pnp_inliers = static_cast<uint8_t>(std::min(pnp.inliers, 255));
    message.reprojection_error_px = static_cast<float>(pnp.rms_px);
    message.coverage = static_cast<float>(pnp.coverage);
    message.planarity = static_cast<float>(pnp.planarity);
    message.pnp_solutions = static_cast<uint8_t>(std::min(pnp.solutions, 255));

    message.horizontal_aligned = output.horizontal_aligned;
    message.distance_aligned = output.distance_aligned;
    message.joint_aligned = output.joint_aligned;
    message.range_loop_active = align_ && align_->range_loop_active(config_);
    message.state = static_cast<uint8_t>(output.state);
    message.alignment_reason = output.reason;

    if (fact.valid && !fact.bearing_only) {
      message.x_m = fact.x_m;
      message.y_m = fact.y_m;
      message.z_m = fact.z_m;
      // 倾角二义性时 yaw 是 NaN —— 不要在这里补一个看起来正常的数
      message.yaw_rad = fact.yaw_rad;
    } else {
      message.x_m = nan;
      message.y_m = nan;
      message.z_m = nan;
      message.yaw_rad = nan;
    }

    message.backend = static_cast<uint8_t>(detector_.backend());
    message.detector_type = config_.detector_type;
    pose_status_pub_->publish(message);
  }

  void publish_pose_status_lost(double stamp_s, double now_s)
  {
    if (!pose_status_pub_) {
      return;
    }
    const double nan = std::numeric_limits<double>::quiet_NaN();
    nvwa_interfaces::msg::LogoPoseStatus message;
    message.header.stamp = stamp_to_msg(stamp_s);
    // 本消息的 x_m/y_m/z_m 定义就是 OpenCV 光轴系(x右/y下/z前)，标签必须同源；
    // 改造前写的是 camera_head_link（车体链路名），属于坐标标签撒谎。
    message.header.frame_id = nvwa::facts::kCameraOpticalFrame;
    message.target_id = "logo";
    message.age_s = static_cast<float>(now_s - stamp_s);
    message.fresh = false;
    message.measurement_valid = false;
    message.reason = "NO_POSE_DETECTION";
    message.distance_m = static_cast<float>(nan);
    message.target_distance_m = static_cast<float>(align_ ? align_->target_distance_m() : nan);
    message.distance_error_m = static_cast<float>(nan);
    message.horizontal_px = static_cast<float>(nan);
    message.horizontal_angle_rad = static_cast<float>(nan);
    message.usable_keypoints = 0;
    message.pnp_inliers = 0;
    message.reprojection_error_px = static_cast<float>(nan);
    message.coverage = static_cast<float>(nan);
    message.planarity = static_cast<float>(nan);
    message.pnp_solutions = 0;
    message.horizontal_aligned = false;
    message.distance_aligned = false;
    message.joint_aligned = false;
    message.range_loop_active = align_ && align_->range_loop_active(config_);
    message.state = static_cast<uint8_t>(ServoState::kLost);
    message.alignment_reason = "NO_MEASUREMENT";
    message.x_m = nan;
    message.y_m = nan;
    message.z_m = nan;
    message.yaw_rad = nan;
    message.backend = static_cast<uint8_t>(detector_.backend());
    message.detector_type = config_.detector_type;
    pose_status_pub_->publish(message);
  }

  void stop_and_publish(ServoState state, double stamp_s, double now_s)
  {
    if (state != state_) {
      RCLCPP_INFO(get_logger(), "状态 -> %s（停车）", state_name(state));
      state_ = state;
    }
    AlignmentSample empty;
    // LogoOffset 是事实话题，不能在 LOST 后保留上一条 valid/ALIGNED 消息。否则消费方会
    // 把过期对齐结果当成当前事实；同时给 MCU 发零偏差 + LOST 状态，便于它独立降级。
    publish_offset(empty, 0.0, -1, state, stamp_s, now_s);
    publish_velocity(state, false, 0.0, 0.0, empty, stamp_s, now_s);
    // 相对位姿在丢失/停车时也要显式失效，不能让消费方沿用上一个 valid 位姿。
    // 丢失/停车：所有测量字段显式失效（含 rotation_target 全 NaN）。
    nvwa_interfaces::msg::RelativeTargetPose lost =
      nvwa::servo::make_lost_relative_pose();
    lost.header.stamp = stamp_to_msg(stamp_s);
    lost.header.frame_id = nvwa::facts::pose_frame_id(camera_extrinsic_);
    relative_pose_pub_->publish(lost);
  }

  void on_input_watchdog()
  {
    if (config_.mock) {
      return;
    }
    const double stamp_s = now_seconds(*this);
    if (!config_.enable) {
      stop_and_publish(ServoState::kIdle, stamp_s, stamp_s);
      return;
    }
    const double now_steady_s = steady_seconds();
    const double quiet_ms = last_image_steady_s_ > 0.0 ?
      (now_steady_s - last_image_steady_s_) * 1000.0 : 1e9;
    if (quiet_ms > config_.stale_image_ms) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "%.0f ms 未收到图像回调（阈值 %d ms），看门狗停车",
        quiet_ms, config_.stale_image_ms);
      handle_lost(stamp_s, stamp_s);
    }
  }

  // ------------------------------------------------------------------
  // 输出
  // ------------------------------------------------------------------
  void publish_offset(
    const AlignmentSample & sample, double score, int class_id, ServoState state,
    double stamp_s, double now_s)
  {
    nvwa_interfaces::msg::LogoOffset message;
    message.header.stamp = stamp_to_msg(stamp_s);
    // 像素偏差 + 图像角点，只在光轴系有意义
    message.header.frame_id = nvwa::facts::kCameraOpticalFrame;
    message.valid = std::isfinite(sample.dx_px) && sample.width_px > 0.0;
    message.class_name = message.valid ? detector_class_name(class_id) : "";
    if (message.valid) {
      message.corners.resize(4);
      for (size_t index = 0; index < 4; ++index) {
        message.corners[index].x = sample.corners[index].x;
        message.corners[index].y = sample.corners[index].y;
        message.corners[index].z = 0.0;
      }
    }
    message.center.x = sample.center.x;
    message.center.y = sample.center.y;
    message.center.z = 0.0;
    message.width_px = static_cast<float>(sample.width_px);
    message.height_px = static_cast<float>(sample.height_px);
    message.score = static_cast<float>(score);
    message.dx_px = static_cast<float>(sample.dx_px);
    message.dy_px = static_cast<float>(sample.dy_px);
    message.yaw_err_rad = static_cast<float>(sample.yaw_err_rad);
    message.pitch_err_rad = static_cast<float>(sample.pitch_err_rad);
    message.range_m = std::isfinite(sample.range_m) ? static_cast<float>(sample.range_m) : NAN;
    message.state = static_cast<uint8_t>(state);
    offset_pub_->publish(message);

    // 串口：像素差单独成帧（0x21），**只在 framed 模式**下发。    // struct 模式里 dx/dy 已经在 SendData 里，再发 0x21 会让下位机收到两种格式混流。
    if (serial_ok_ && config_.serial_mode == "framed" &&
      rate_allow(now_s, last_offset_tx_s_, config_.offset_rate_hz))
    {
      serial::OffsetPayload payload;
      payload.dx_px = clamp_i16(sample.dx_px);
      payload.dy_px = clamp_i16(sample.dy_px);
      payload.width_px = static_cast<uint16_t>(std::min(65535.0, std::max(0.0, sample.width_px)));
      payload.score_255 = static_cast<uint8_t>(std::min(255.0, std::max(0.0, score * 255.0)));
      payload.state = static_cast<uint8_t>(state);
      write_serial(serial::encode_offset(next_seq(), payload));
      last_offset_tx_s_ = now_s;
    }
  }

  // TF 查询：按**采集时刻**查，查不到就返回 false（上层据此保持光轴系）。
  nvwa::servo::ExtrinsicProvider make_tf_provider()
  {
    return [this](
             double stamp_s, nvwa::facts::CameraExtrinsic & out, std::string & detail) {
      if (!tf_buffer_) {
        detail = "TF_BUFFER_MISSING";
        return false;
      }
      try {
        const auto transform = tf_buffer_->lookupTransform(
          config_.camera_mount_target_frame, config_.camera_mount_source_frame,
          stamp_to_msg(stamp_s));
        nvwa::facts::tf::Transform rigid =
          nvwa::facts::tf::Transform::from_quaternion(
            nvwa::facts::Vec3{transform.transform.translation.x,
              transform.transform.translation.y, transform.transform.translation.z},
            transform.transform.rotation.x, transform.transform.rotation.y,
            transform.transform.rotation.z, transform.transform.rotation.w);
        out = nvwa::facts::make_extrinsic_from_transform(
          rigid, "tf:" + config_.camera_mount_target_frame + "<-" + config_.camera_mount_source_frame);
        if (!out.usable()) {
          detail = out.unusable_reason.empty() ? "TF_TRANSFORM_UNUSABLE" : out.unusable_reason;
          return false;
        }
        return true;
      } catch (const tf2::TransformException & error) {
        // 关键：不许 catch 之后改用"最新可用变换"或静态外参 —— 那会把运动中的旧
        // 变换当成当前真值。这里如实报错，上层保持 camera_optical_frame。
        detail = error.what();
        return false;
      }
    };
  }

  void publish_relative_pose(
    const LogoPoseFact & fact, const AlignmentSample & sample, double stamp_s, double now_s)
  {
    // 字段映射统一由 relative_pose_fields() 给出（改造前这里无条件跑
    // bearing_only_pose()，valid 恒 false、x/y 恒 NaN，哪怕 PnP 明明成功）。
    const RelativePoseFields fields = relative_pose_fields(fact);

    // R3.1：位置与姿态走**同一个**外参变换，frame_id 由变换结果决定。
    // 之前是"位置转一下、yaw 原样透传"，两个字段实际上处在不同坐标系。
    nvwa::servo::PoseTransformInput pose_input;
    pose_input.stamp_s = stamp_s;  // 采集时刻 —— TF 必须按它查，不是处理时刻
    pose_input.position_camera = nvwa::facts::Vec3{fields.x_m, fields.y_m, fields.z_m};
    pose_input.rotation_available = fact.rotation_valid;
    if (fact.rotation_valid) {
      pose_input.rotation_camera_logo = fact.rotation_camera_logo;
    }
    const nvwa::servo::PoseTransformResult pose = nvwa::servo::transform_pose_to_base(
      pose_input, make_tf_provider(), camera_extrinsic_, pose_transform_policy_);

    // 装配交给纯函数（R3.1.1）：姿态不可观测时 rotation_target 必须全 NaN，
    // 不许把默认单位矩阵当测量值发出去。
    nvwa_interfaces::msg::RelativeTargetPose message =
      nvwa::servo::make_relative_pose_message(fact, pose);
    message.header.stamp = stamp_to_msg(stamp_s);
    relative_pose_pub_->publish(message);
    (void)sample;
    (void)now_s;
  }

  void publish_velocity(
    ServoState state, bool engaged, double vx, double wz, const AlignmentSample & sample,
    double stamp_s, double now_s)
  {
    nvwa_interfaces::msg::ServoVelocity message;
    message.header.stamp = stamp_to_msg(stamp_s);
    message.header.frame_id = "base_link";
    message.state = static_cast<uint8_t>(state);
    message.engaged = engaged;
    message.vx_mps = static_cast<float>(vx);
    message.vy_mps = 0.0F;
    message.wz_radps = static_cast<float>(wz);
    message.dx_px = static_cast<float>(sample.dx_px);
    message.dy_px = static_cast<float>(sample.dy_px);
    message.yaw_err_rad = static_cast<float>(sample.yaw_err_rad);
    message.range_m = std::isfinite(sample.range_m) ? static_cast<float>(sample.range_m) : NAN;
    message.seq = seq_;
    velocity_pub_->publish(message);

    // 整改（对齐工作书「唯一的 cmd_vel 出口是 velocity_arbiter」）：
    // 本节点不再直接发 Twist。上面那条 ServoVelocity 是**请求**，
    // 由 nvwa_br_navigation/nvwa_align_request_bridge 送入仲裁器后才变成 cmd_vel。
    // mock 沙盘需要"上一帧请求了什么"（真正下发什么由仲裁器决定）。
    last_published_vx_ = engaged ? vx : 0.0;
    last_published_wz_ = engaged ? wz : 0.0;

    // ---- 结构体直发模式（serial.mode: struct，默认）----
    // 速度与像素差在同一帧里一次 write 说完，下位机不需要拼包，也不需要 CRC 状态机。
    // 这里必须 return：否则同一次控制周期会再走下面的 framed 分支，
    // 让下位机收到两种格式混流（帧长不同 → 解析器错位）。
    if (config_.serial_enabled && config_.serial_mode == "struct") {
      if (rate_allow(now_s, last_velocity_tx_s_, config_.velocity_rate_hz)) {
        SendData frame{};
        frame.magic = kSendMagic;
        frame.seq = next_seq();
        uint16_t flags = 0;
        if (engaged) {
          flags |= 0x0001;                     // bit0 engaged：下面速度有效
        }
        if (config_.enable_range_loop) {
          flags |= 0x0002;                     // bit1 距离闭环生效
        }
        if (model_ready_ || config_.mock) {
          flags |= 0x0004;                     // bit2 推理可用
        }
        if (state == ServoState::kAligned) {
          flags |= 0x0008;                     // bit3 已进入对齐死区
        }
        frame.flags = flags;
        frame.vx_mmps = clamp_i16(vx * 1000.0);
        frame.wz_mradps = clamp_i16(wz * 1000.0);
        frame.dx_px = clamp_i16(sample.dx_px);
        frame.dy_px = clamp_i16(sample.dy_px);
        frame.width_px = static_cast<uint16_t>(
          std::min(65535.0, std::max(0.0, sample.width_px)));
        frame.score_255 = 0;
        frame.state = static_cast<uint8_t>(state);
        std::string serial_error;
        if (serial_ok_ && !usart_.send(frame, serial_error)) {
          if (usart_.send_errors() <= 3) {
            RCLCPP_WARN(get_logger(), "%s", serial_error.c_str());
          }
        }
        last_velocity_tx_s_ = now_s;
      }
      return;
    }

    if (serial_ok_ && config_.serial_mode == "framed" &&
      rate_allow(now_s, last_velocity_tx_s_, config_.velocity_rate_hz))
    {
      serial::VelocityPayload payload;
      payload.vx_mmps = clamp_i16(vx * 1000.0);
      payload.vy_mmps = 0;
      payload.wz_mradps = clamp_i16(wz * 1000.0);
      uint16_t flags = 0;
      if (engaged) {
        flags |= 0x0001;  // bit0: engaged
      }
      if (config_.enable_range_loop) {
        flags |= 0x0002;  // bit1: 距离闭环生效
      }
      if (model_ready_ || config_.mock) {
        flags |= 0x0004;  // bit2: 推理可用
      }
      payload.flags = flags;
      write_serial(serial::encode_velocity(next_seq(), payload));
      last_velocity_tx_s_ = now_s;
    }
  }

  // ------------------------------------------------------------------
  // mock：闭环沙盘（目标固定，机器人只受本节点输出的 wz/vx 驱动）
  // ------------------------------------------------------------------
  void on_mock_tick()
  {
    const double now_s = now_seconds(*this);
    const double dt = last_frame_s_ > 0.0 ? now_s - last_frame_s_ : 0.0;
    last_frame_s_ = now_s;
    if (!config_.enable) {
      stop_and_publish(ServoState::kIdle, now_s, now_s);
      return;
    }

    // 一阶积分模型：机器人按**上一条实际下发**的指令运动
    bearing_ += last_published_wz_ * dt;
    mock_range_ = std::max(0.2, mock_range_ - last_published_vx_ * dt);

    // 误差定义：error = 机器人朝向 - 目标方位。与真实图像的约定一致：
    // 目标在机器人左侧时 dx<0（见文件头的符号推导），因此 dx = fx*tan(psi - theta)
    const double error = bearing_ - config_.mock_target_bearing_rad;
    AlignmentSample sample;
    const double width_px = intrinsics_.fx * (config_.logo_width_m > 0.0 ? config_.logo_width_m : 0.20) /
      std::max(0.2, mock_range_);
    const double height_px = width_px * 0.6;
    // tan 在 ±90° 附近发散：mock 里把方位差夹到 ±60°（真实相机也看不到视野外的东西）
    const double clamped = std::max(-1.0472, std::min(1.0472, error));
    const double dx = intrinsics_.fx * std::tan(clamped);
    const double cx = intrinsics_.cx + dx;
    const double cy = intrinsics_.cy;
    sample.center = Point2{cx, cy};
    const BBoxPx box{cx - width_px / 2.0, cy - height_px / 2.0, cx + width_px / 2.0, cy + height_px / 2.0};
    sample.corners = corners_of(box);
    sample.width_px = width_px;
    sample.height_px = height_px;
    sample.dx_px = dx;
    sample.dy_px = 0.0;
    sample.yaw_err_rad = std::atan(dx / intrinsics_.fx);
    sample.pitch_err_rad = 0.0;
    sample.range_m = config_.logo_width_m > 0.0 ?
      intrinsics_.fx * config_.logo_width_m / std::max(1.0, width_px) : mock_range_;

    // 下发量由 publish_velocity() 记录到 last_published_*，下一帧的积分模型直接用它
    run_control(sample, 0.9, config_.class_filter, now_s, now_s, dt);
  }

  // ------------------------------------------------------------------
  // 小工具
  // ------------------------------------------------------------------
  bool to_bgr_mat(const sensor_msgs::msg::Image & message, cv::Mat & out)
  {
    const std::string & encoding = message.encoding;
    if (message.width == 0 || message.height == 0 || message.data.empty()) {
      return false;
    }
    const int rows = static_cast<int>(message.height);
    const int cols = static_cast<int>(message.width);
    const int step = static_cast<int>(message.step);
    // ---- 输入尺寸校验（不可省）----
    // 直接用 message.data + step 包 cv::Mat 是零拷贝，但也意味着**任何字段不自洽都会造成越界读**：
    // step < 每行真实字节数 -> 行间错位；data.size() < step*rows -> 读到缓冲区外。
    // 图像来自同机 ROS 话题，但仿真桥/第三方驱动写错步长是常见事，这类越界不会崩在明显处，
    // 而是"偶发段错误"或算出荒唐位姿，最终变成对着空气打方向。所以先算清需求再包。
    const int channels_by_encoding =
      (encoding == "bgr8" || encoding == "rgb8") ? 3 :
      (encoding == "bgra8" || encoding == "rgba8") ? 4 :
      (encoding == "mono8") ? 1 : 0;
    if (channels_by_encoding == 0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "不支持的图像编码 %s（需要 bgr8/rgb8/bgra8/rgba8/mono8）",
        encoding.c_str());
      return false;
    }
    const size_t min_row_bytes = static_cast<size_t>(cols) * static_cast<size_t>(channels_by_encoding);
    const size_t min_buffer =
      static_cast<size_t>(step) * static_cast<size_t>(rows - 1) + min_row_bytes;
    if (step < static_cast<int>(min_row_bytes) || message.data.size() < min_buffer) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "图像字段不自洽：step=%d 需要 >=%zu，data=%zu 需要 >=%zu（%dx%d %s）——丢弃本帧",
        step, min_row_bytes, message.data.size(), min_buffer, cols, rows, encoding.c_str());
      return false;
    }
    // 注意：ROS 的 Image 约定 step 是"每行字节数"，padding 必须带上，否则图像会错行
    if (encoding == "bgr8") {
      out = cv::Mat(rows, cols, CV_8UC3, const_cast<uint8_t *>(message.data.data()), step);
      return true;
    }
    if (encoding == "rgb8") {
      const cv::Mat view(rows, cols, CV_8UC3, const_cast<uint8_t *>(message.data.data()), step);
      cv::cvtColor(view, out, cv::COLOR_RGB2BGR);
      return true;
    }
    if (encoding == "bgra8" || encoding == "rgba8") {
      const cv::Mat view(rows, cols, CV_8UC4, const_cast<uint8_t *>(message.data.data()), step);
      cv::cvtColor(
        view, out, encoding == "bgra8" ? cv::COLOR_BGRA2BGR : cv::COLOR_RGBA2BGR);
      return true;
    }
    if (encoding == "mono8") {
      const cv::Mat view(rows, cols, CV_8UC1, const_cast<uint8_t *>(message.data.data()), step);
      cv::cvtColor(view, out, cv::COLOR_GRAY2BGR);
      return true;
    }
    return false;
  }

  static builtin_interfaces::msg::Time stamp_to_msg(double stamp_s)
  {
    builtin_interfaces::msg::Time stamp;
    stamp.sec = static_cast<int32_t>(stamp_s);
    stamp.nanosec = static_cast<uint32_t>((stamp_s - stamp.sec) * 1e9);
    return stamp;
  }

  static int16_t clamp_i16(double value)
  {
    if (!std::isfinite(value)) {
      return 0;
    }
    return static_cast<int16_t>(std::max(-32768.0, std::min(32767.0, value)));
  }

  static bool rate_allow(double now_s, double last_s, double rate_hz)
  {
    if (rate_hz <= 0.0) {
      return false;
    }
    return last_s <= 0.0 || (now_s - last_s) >= (1.0 / rate_hz);
  }

  uint8_t next_seq() { return static_cast<uint8_t>(seq_++); }

  std::string detector_class_name(int class_id)
  {
    if (config_.mock) {
      return config_.class_names.empty() ? "logo" : config_.class_names.front();
    }
    return detector_.class_name(class_id);
  }

  void write_serial(const std::vector<uint8_t> & frame)
  {
    if (!serial_.is_open()) {
      const double now_steady_s = steady_seconds();
      if (now_steady_s - last_serial_open_attempt_s_ < 1.0) {
        return;
      }
      last_serial_open_attempt_s_ = now_steady_s;
      std::string open_error;
      serial_ok_ = serial_.open(config_.serial_device, config_.serial_baud, open_error);
      if (!serial_ok_) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000, "串口重连失败：%s", open_error.c_str());
        return;
      }
      RCLCPP_INFO(get_logger(), "串口已重连 %s @ %d", config_.serial_device.c_str(), config_.serial_baud);
    }
    std::string error;
    if (!serial_.write(frame, error)) {
      serial_ok_ = false;
      // 只报前几次，避免串口拔掉后每帧刷屏把别的日志冲掉
      if (serial_.write_errors() <= 3) {
        RCLCPP_WARN(get_logger(), "%s", error.c_str());
      }
    }
  }

  // ---- 参数与配置 ----
  std::string config_path_;
  std::string model_override_;
  std::string model_backend_override_;
  std::string model_device_override_;
  std::string serial_override_;
  bool serial_on_override_ = false;
  bool mock_ = false;
  bool enable_ = true;
  ServoConfig config_;
  Intrinsics intrinsics_;
  // 相机外参（R3.1）：完整刚体变换 base_link <- camera_optical_frame。
  // 不可用时位姿只能按 camera_optical_frame 发布（见 camera_frame.hpp）。
  nvwa::facts::CameraExtrinsic camera_extrinsic_;
  nvwa::servo::PoseTransformPolicy pose_transform_policy_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  // ---- 组件 ----
  LogoDetector detector_;

  // ---- YOLO11 Pose 链路（detector_type=detect 时全部不启用）----
  std::unique_ptr<AlignmentController> align_;
  LogoModel logo_model_;
  PoseDecodeConfig pose_decode_;
  PosePnpConfig pose_pnp_config_;
  std::vector<cv::Point3f> pose_object_points_;
  cv::Point3f pose_reference_{0.0F, 0.0F, 0.0F};
  PnpResult last_pnp_;
  bool pose_measurement_valid_ = false;
  bool pose_layout_reported_ = false;
  int pose_usable_keypoints_ = 0;
  double pose_horizontal_px_ = 0.0;
  double pose_horizontal_angle_ = 0.0;
  double pose_distance_m_ = std::numeric_limits<double>::quiet_NaN();
  std::string pose_reason_;
  rclcpp::Publisher<nvwa_interfaces::msg::LogoPoseStatus>::SharedPtr pose_status_pub_;
  Pid yaw_pid_{PidConfig{}};
  Pid range_pid_{PidConfig{}};
  SerialPort serial_;
  Usart usart_;
  bool model_ready_ = false;
  bool serial_ok_ = false;
  int input_size_ = 640;

  // ---- 状态 ----
  ServoState state_ = ServoState::kIdle;
  int stable_frames_ = 0;
  double last_frame_s_ = 0.0;
  double last_detection_s_ = 0.0;
  double last_image_steady_s_ = 0.0;
  double last_detection_steady_s_ = 0.0;
  double last_velocity_tx_s_ = 0.0;
  double last_offset_tx_s_ = 0.0;
  double last_serial_open_attempt_s_ = 0.0;
  uint32_t seq_ = 0;
  bool intrinsics_from_info_logged_ = false;
  std::string last_reported_detector_error_;
  int last_out_of_range_reported_ = -1;

  // ---- mock 沙盘 ----
  double bearing_ = 0.0;
  double mock_range_ = 1.0;
  double last_published_wz_ = 0.0;
  double last_published_vx_ = 0.0;
  rclcpp::TimerBase::SharedPtr mock_timer_;

  // ---- ROS 接口 ----
  rclcpp::Publisher<nvwa_interfaces::msg::LogoOffset>::SharedPtr offset_pub_;
  rclcpp::Publisher<nvwa_interfaces::msg::ServoVelocity>::SharedPtr velocity_pub_;
  rclcpp::Publisher<nvwa_interfaces::msg::RelativeTargetPose>::SharedPtr relative_pose_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::TimerBase::SharedPtr safety_timer_;

  cv::Mat dist_coeffs_;
};
}  // namespace nvwa::servo

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<nvwa::servo::LogoServoNode>();
  if (!node->initialize()) {
    RCLCPP_ERROR(node->get_logger(), "初始化失败：节点退出（不会用错误参数去驱动底盘）");
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
