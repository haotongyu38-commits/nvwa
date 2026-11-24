// 感知节点：把 ROS 世界翻译成算法输入，把算法结果翻译成 ROS 事实。
//
// 输入形态：**优先深度图，其次点云**
// ---------------------------------
// 这是性能与正确性的双重选择：
//
// 1. **性能**。逐点遍历 PointCloud2 的代价比"深度图 -> ROI 反投影"高两个数量级
//    （848x480 全幅实测：反投影整条路含连通域 3–6 ms，逐点读点云 400 ms 量级）。
// 2. **正确性**。深度图与彩色图是同一次 align_depth 的产物，天然同帧、同内参、
//    同一个光学系，因此不会出现"点云是哪个坐标系"的整类事故 —— 那类事故的代价很具体：
//    把相机系投影公式套在 base_link 点云上、又乘一次外参，位姿整体错 1.3 m（正好是相机高度）
//    且没有任何报错，赛场上表现为"抓空"。
//
// 必须守住的不变量（D1–D5 / E1）
// -----------------------------
// * **D1** 坐标系只变换一次：深度反投影固定产出"相机光学系"数组，用 TF 一次转到
//   base_link，并用 tf::require_frame 断言帧名；
// * **D2** 内参不硬编码：订阅 camera_info 覆盖，分辨率变化告警；
// * **D3** 图像/深度/点云必须同帧：三条流的 header.stamp 相差 <= 60 ms；
// * **D4** 静止时长不接受自报：由 StationarityMonitor 从里程计**自己量**；
// * **D5** 请求有有效期限：带 timeout_ms，处理一次即消费；
// * **E1** track_id 不覆盖 slot_id：两个字段都发。
//
// 时间基准
// --------
// 一律使用 **ROS 时钟**（now()）与消息里的 header.stamp，**禁止**引入 std::chrono 的
// steady_clock 参与任何判据：steady_clock 是"开机以来的秒数"，与 header.stamp 不同纪元，
// 两者相减得到任意值 —— "位姿龄期 <= 100 ms"这类 I2 判据会随机通过/随机失败，
// 比完全不检查更危险（因为看起来"有检查"）。
#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <map>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/string.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "nvwa_facts/config.hpp"
#include "nvwa_facts/tf.hpp"
#include "nvwa_facts/types.hpp"
#include "nvwa_br_perception_core/cuboid.hpp"
#include "nvwa_br_perception_core/geometry_evidence.hpp"
#include "nvwa_br_perception_core/geometry_segmentation.hpp"
#include "nvwa_br_perception_core/input_rate.hpp"
#include "nvwa_br_perception_core/rgbd_pairing_queue.hpp"
#include "nvwa_br_perception_core/layer_alignment.hpp"
#include "nvwa_br_perception_core/pipeline.hpp"
#include "nvwa_br_perception_core/preprocess.hpp"
#include "nvwa_br_perception_core/top_orientation.hpp"
#include "nvwa_br_perception_core/tower_affiliation.hpp"
#include "nvwa_br_detector/convert.hpp"
#include "nvwa_br_detector/request_guard.hpp"
#include "nvwa_br_detector/handheld_preview_guard.hpp"
#include "nvwa_interfaces/msg/stone_detection_array.hpp"
#include "nvwa_interfaces/msg/stone_observation_array.hpp"
#include "nvwa_interfaces/msg/block.hpp"
#include "nvwa_interfaces/msg/block_array.hpp"
#include "nvwa_interfaces/msg/cuboid_observation.hpp"
#include "nvwa_interfaces/msg/layer_alignment.hpp"
#include "nvwa_br_detector/logo_source_merge.hpp"
#include "nvwa_interfaces/msg/logo_offset.hpp"
#include "nvwa_interfaces/msg/top_orientation.hpp"
#include "nvwa_interfaces/msg/tower_affiliation.hpp"
#include "nvwa_interfaces/msg/slot_record.hpp"
#include "nvwa_interfaces/msg/slot_record_array.hpp"
#include "nvwa_interfaces/msg/tower.hpp"
#include "nvwa_interfaces/msg/tower_array.hpp"
#include "nvwa_interfaces/msg/vision_event.hpp"
#include "nvwa_interfaces/msg/vision_event_array.hpp"
#include "nvwa_interfaces/msg/color_candidate_debug.hpp"
#include "nvwa_interfaces/msg/color_candidate_debug_array.hpp"
#include "nvwa_interfaces/msg/vision_diagnostic.hpp"
#include "nvwa_interfaces/msg/vision_diagnostic_array.hpp"
#include "nvwa_interfaces/msg/vision_input_rate.hpp"
#include "nvwa_interfaces/srv/request_scan.hpp"

namespace nvwa::detector
{
namespace common = nvwa::facts;
namespace core = nvwa::perception;

// ---------------------------------------------------------------------------
// 限频告警（§8：不用可变全局状态）
// ---------------------------------------------------------------------------
class ThrottledWarn
{
public:
  void warn(
    const rclcpp::Logger & logger, const std::string & key, const std::string & message,
    double now_s);

  double period_s = 5.0;

private:
  std::map<std::string, double> last_s_;
};

// ---------------------------------------------------------------------------
// 消息 <-> 图像（**不用 cv_bridge**）
// ---------------------------------------------------------------------------
bool image_to_bgr(
  const sensor_msgs::msg::Image & message, cv::Mat & out, ThrottledWarn & warner, double now_s);

bool depth_to_meters(
  const sensor_msgs::msg::Image & message, cv::Mat & out, ThrottledWarn & warner, double now_s);

bool point_cloud_to_points(
  const sensor_msgs::msg::PointCloud2 & message, std::vector<common::Vec3> & out,
  ThrottledWarn & warner, double now_s);

// ---------------------------------------------------------------------------
// 消息 -> 事实（调试窗口的订阅模式用）
// ---------------------------------------------------------------------------
PieceFacts piece_facts_from_msg(const nvwa_interfaces::msg::Block & item);
TowerFacts tower_facts_from_msg(const nvwa_interfaces::msg::Tower & item);
SlotFacts slot_facts_from_msg(const nvwa_interfaces::msg::SlotRecord & item);
EventFacts event_facts_from_msg(const nvwa_interfaces::msg::VisionEvent & item);

// ---------------------------------------------------------------------------
// 节点
// ---------------------------------------------------------------------------
class MeicVisionNode : public rclcpp::Node
{
public:
  explicit MeicVisionNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  static constexpr double SYNC_TOLERANCE_S = 0.060;
  // 深度历史窗口深度。5 Hz 下 16 帧 = 3.2 s，足够覆盖"请求处理比采集慢几帧"
  // 的错位；再多也没有意义（D3 容差只有 60 ms）。
  static constexpr std::size_t DEPTH_HISTORY_SIZE = 16;
  static constexpr double DEFAULT_REQUEST_TIMEOUT_MS = 300.0;

private:
  // ---- 回调的异常闸门 ----
  template<typename Function>
  void guard(const char * what, Function && function)
  {
    try {
      function();
    } catch (const common::tf::FrameMismatch & error) {
      RCLCPP_ERROR(get_logger(), "%s：帧名不符（P0 级）：%s", what, error.what());
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_logger(), "%s 回调异常：%s", what, error.what());
    } catch (...) {
      RCLCPP_ERROR(get_logger(), "%s 回调捕获到未知异常", what);
    }
  }

  // ---- 参数 ----
  void declare_parameters();
  void load_config();

  // ---- 订阅回调 ----
  void on_head_image(const sensor_msgs::msg::Image::ConstSharedPtr & message);
  void on_wrist_image(const sensor_msgs::msg::Image::ConstSharedPtr & message);
  void on_head_depth(const sensor_msgs::msg::Image::ConstSharedPtr & message);
  // 帧级同步判定改为**按 stamp 双向配对**：深度帧可能晚于 RGB 到达，若在 RGB 回调里
  // 立即判"最近深度"会把"还没到的同帧深度"误判成失配。此函数在 RGB 和深度回调都触发，
  // 只在"深度流已越过 RGB 的 ±60ms 窗口"时才最终判失配。
  void attempt_sync_pairing();
  void record_sync_events(const std::vector<core::PairEvent> & events);
  void on_wrist_depth(const sensor_msgs::msg::Image::ConstSharedPtr & message);
  void on_head_info(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & message);
  void on_wrist_info(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & message);
  void on_head_cloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & message);
  void on_logo_offset(const nvwa_interfaces::msg::LogoOffset::ConstSharedPtr & message);

  void on_logo_pose(const geometry_msgs::msg::PoseStamped::ConstSharedPtr & message);

  void on_odometry(const nav_msgs::msg::Odometry::ConstSharedPtr & message);
  void on_request(const std_msgs::msg::String::ConstSharedPtr & message);
  void on_request_scan(
    const std::shared_ptr<nvwa_interfaces::srv::RequestScan::Request> request,
    std::shared_ptr<nvwa_interfaces::srv::RequestScan::Response> response);

  // ---- 主循环 ----
  void tick();

  // ---- 请求 ----
  std::optional<ScanRequest> admit(const JsonValue & payload, const char * source);
  void handle_request(const ScanRequest & request);
  using StoneDetections = nvwa_interfaces::msg::StoneDetectionArray;
  using StoneObservations = nvwa_interfaces::msg::StoneObservationArray;
  void observe_stone_transfer(const ScanRequest & request);
  bool stone_enabled_ = false;
  bool stone_calibrated_ = false;
  bool stone_domain_validated_ = false;
  // 证据化门控的原因：布尔开关本身**不足以**证明标定/域验证成立，
  // 必须同时给得出证据文件且内容与当前相机、当前模型一致。
  std::string stone_calibration_reason_ = "CALIBRATION_EVIDENCE_MISSING";
  std::string stone_domain_reason_ = "DOMAIN_EVIDENCE_MISSING";
  double stone_odom_s_ = 0.0;
  std::string stone_model_sha_;
  StoneDetections::ConstSharedPtr stone_proposal_;
  rclcpp::Subscription<StoneDetections>::SharedPtr stone_sub_;
  rclcpp::Publisher<StoneObservations>::SharedPtr stone_pub_;
  struct StoneRgb { std_msgs::msg::Header header; uint32_t width, height; };
  std::deque<StoneRgb> stone_rgb_;
  std::deque<sensor_msgs::msg::CameraInfo::ConstSharedPtr> stone_info_;
  struct StoneTrack { common::Vec3 origin, center; double stamp, rgb_stamp; unsigned hits; uint64_t id; };
  std::vector<StoneTrack> stone_tracks_;
  std::string stone_zone_;
  uint64_t next_stone_id_ = 0;
  void observe_transfer(const ScanRequest & request);
  void observe_slot(const ScanRequest & request);
  void observe_top(const ScanRequest & request);
  void observe_hole(const ScanRequest & request);
  void observe_ball(const ScanRequest & request);
  void observe_logo(const ScanRequest & request);
  void observe_tower_top(const ScanRequest & request);

  // ---- 点云 / 坐标工具 ----
  bool check_aligned(const char * which, const cv::Mat & depth);
  std::optional<std::vector<common::Vec3>> base_points(const char * which, double * stamp_out);
  std::optional<common::Vec3> map_point_to_base(
    const common::Vec3 & point, std::optional<double> stamp_s = std::nullopt);
  // ROI 深度取点结果：ok=false 时 reason 给出具体失败原因（不再笼统 NO_ROI_DEPTH）。
  struct RoiDepthResult {
    std::vector<common::Vec3> points;
    double stamp_s = 0.0;
    bool ok = false;
    std::string reason;
    core::DepthStatistics depth_stats;  // 有效比例/点数/距离（供调试输出）

    // ---- 局部 RGB-D 实例分割 + 几何证据（T3/T6a 整改）----
    // **颜色连通域不是物体**：现场截图里背景横幅被连通成了一块 1081x648 的"候选"。
    // 这里把颜色候选切成深度连续的三维实例，并只保留有观测支持的几何。
    core::SegmentationResult segmentation;
    // 一个颜色连通域常常包含**多个**三维实例：
    // 同色横幅+前景块（现场最常见）、两个同色件叠放、件与桌面同色。
    // 每个可用实例都要单独成为候选，否则同色前景块永远测不到。
    struct Instance {
      std::array<int, 4> bbox{{0, 0, 0, 0}};
      std::vector<common::Vec3> points;          // 相机光学系
      core::GeometryEvidence evidence;
      double depth_median_m = std::numeric_limits<double>::quiet_NaN();
      int color_hit_count = 0;
      core::SegmentationTrace trace;
      // bbox 相对二值掩膜（行优先，1=实例像素）。来源：SegmentedObject::points 的像素坐标。
      // 用 bbox 相对而非全幅，保证 debug 数据有界（实例 bbox 远小于 720P 全幅）。
      std::vector<std::uint8_t> mask;
    };
    std::vector<Instance> instances;               // 通过几何证据的可用实例（按点数降序）
    int instance_count = 0;                        // = instances.size()（0 = 只有颜色）
  };
  RoiDepthResult roi_points_camera_frame(
    const std::array<int, 4> & bbox, double image_stamp,
    const core::ColorComponentMask * mask = nullptr);
  core::ColorProbe make_color_probe();
  core::DepthSampler make_depth_sampler();
  void publish_layer_alignments(
    const std::vector<common::ObservedCuboid> & cuboids, const std::string & tower_slot,
    int required_pairs = 0, double stamp_s = 0.0);
  void publish_top_orientation_invalid(
    const std::string & slot_id, const std::string & reason);
  // geometry_observed_at_s：拟合顶面平面所用的那批点云的**采集时刻**。
  // 没有它就无法证明"用来算几何的帧"和"用来取颜色的帧"是同一帧（R3.2）。
  void publish_top_orientation(
    const core::OperatorResult & result, const std::string & slot_id,
    double geometry_observed_at_s);
  void publish_tower_affiliation(const common::TowerObservation & tower);
  // 只读调试流（T4）：生产 observe_transfer 的候选 + 阶段诊断，同一采集 stamp。
  // 默认 2 Hz 限流、有界队列；不改事实准入语义、不写世界状态、不触发任务事件。
  void publish_transfer_debug(
    const std::string & request_id, double stamp_s, const std::string & frame_id,
    const std::vector<nvwa_interfaces::msg::ColorCandidateDebug> & candidates,
    const std::vector<nvwa_interfaces::msg::VisionDiagnostic> & stages);
  // 只发布阶段性诊断（无颜色候选的算子：SLOT/TOP/HOLE/BALL/LOGO 用）。
  // already_throttled：调用方已经做过 2Hz 限流（transfer 路径）时传 true，
  // 避免"先限流、再限流"把诊断整个吞掉（transfer 诊断曾因此一条都发不出）。
  void publish_debug_diagnostics(
    const std::string & request_id, double stamp_s, const std::string & frame_id,
    const std::vector<nvwa_interfaces::msg::VisionDiagnostic> & stages,
    bool already_throttled = false);
  // 用真实采集时刻 + 本地接收时刻 + 处理时刻组装时间契约（R3.2）。
  // 处理时刻固定取 now_s()，调用方只负责给准采集时刻 —— 不给就保持 NaN。
  common::ObservationTime make_observation_time(double observed_s, double received_s) const;

  std::vector<common::ObservedCuboid> rebuild_tower_layers(
    const std::string & tower_slot, const common::Vec3 & tower_center_base,
    const std::vector<common::Vec3> & tower_points, double base_z, double stamp_s);

  std::map<std::string, common::TowerAlignmentSnapshot> tower_alignments_;
  std::map<std::string, std::uint64_t> tower_alignment_generation_;
  std::optional<common::LayerAlignment> last_transfer_alignment_;

  // ---- TF ----
  std::optional<common::tf::Transform> lookup(
    const std::string & target, const std::string & source, std::optional<double> stamp_s = std::nullopt,
    double timeout_s = 0.05);
  std::optional<common::tf::Transform> static_fallback(
    const std::string & target, const std::string & source);

  // ---- 发布 ----
  void publish(const common::PerceptionSnapshot & snapshot);

  // ---- 时间 ----
  double now_s() const { return this->now().seconds(); }
  static double stamp_of(const std_msgs::msg::Header & header);

  // ---- 图像槽 ----
  struct ImageSlot {
    common::ImageFrame frame;
    double stamp_s = 0.0;
    double received_s = std::numeric_limits<double>::quiet_NaN();  // 本地收到时刻
  };
  struct DepthSlot {
    builtin_interfaces::msg::Time capture_stamp;
    cv::Mat meters;
    // 与 meters **同帧**的 DepthImage（core 纯函数用）。在 to_depth_slot 里构建一次，
    // 避免 roi_points_camera_frame 每个颜色候选都把整幅 1280×720 深度复制一遍（P1/8）。
    core::DepthImage image;
    double stamp_s = 0.0;
    double received_s = std::numeric_limits<double>::quiet_NaN();
    std::string frame_id;
  };

  struct CloudSlot {
    std::vector<common::Vec3> points;
    double stamp_s = 0.0;
    std::string frame_id;
  };
  struct LogoSlot {
    bool valid = false;
    std::string class_name;
    double score = 0.0;
    double yaw_err_rad = 0.0;
    double pitch_err_rad = 0.0;
    double range_m = 0.0;
    std::uint8_t state = 0;
    double stamp_s = 0.0;
    std::string frame_id;
  };

  // LogoSlot 是私有嵌套类型，转换函数也必须是成员（自由函数访问不到）。
  nvwa::detector::LogoSourceSample source_sample_of(
    const std::optional<LogoSlot> & slot) const;


  std::optional<ImageSlot> to_image_slot(const sensor_msgs::msg::Image & message);
  std::optional<DepthSlot> to_depth_slot(const sensor_msgs::msg::Image & message);
  common::CameraIntrinsics apply_info(
    const sensor_msgs::msg::CameraInfo & message, const common::CameraIntrinsics & previous,
    const char * tag);

  // ---- 配置与状态 ----
  std::vector<common::VisionEvent> pending_request_events_;

  common::config::VisionConfig config_;
  std::unique_ptr<core::VisionPipeline> pipeline_;
  std::unique_ptr<core::ImagePreprocessor> image_processor_;

  // ---- TF ----
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  common::tf::Transform head_to_base_;
  bool static_fallback_warned_ = false;
  bool odom_seen_ = false;
  ThrottledWarn warner_;

  // ---- 参数 ----
  std::string team_name_;
  std::string odom_topic_;
  std::string map_frame_;
  std::string head_rgb_topic_;
  std::string head_depth_topic_;
  std::string head_info_topic_;
  std::string head_points_topic_;
  std::string wrist_rgb_topic_;
  std::string wrist_depth_topic_;
  std::string wrist_info_topic_;
  std::string wrist_points_topic_;
  std::string logo_offset_topic_;
  std::string logo_pose_topic_;
  bool use_depth_image_ = true;
  double scan_idle_hz_ = 5.0;
  double scan_boost_hz_ = 20.0;
  bool publish_json_ = false;
  // 几何闸门：颜色候选必须切出可用三维实例才允许进入生产事实。
  // 默认开。**关掉只用于 A/B 对照**（"不关的话能出多少假框"），
  // 绝不允许为了让验收通过而关掉——那等于把背景当方块。
  bool require_geometry_ = true;
  // 台架只读几何预览，不发布任何正式机器人方块事实。
  bool camera_only_preview_ = false;
  bool publish_debug_ = true;     // T4：只读调试流（候选+诊断），默认开但 2 Hz 限流
  double debug_publish_at_ = 0.0;  // 上次发布时刻，用于限流
  double log_period_s_ = 5.0;

  // ---- 帧名与内参 ----
  std::string base_frame_;
  std::string head_frame_;
  std::string wrist_frame_;
  common::CameraIntrinsics head_intrinsics_;
  common::CameraIntrinsics wrist_intrinsics_;

  // ---- 数据槽（每条流只留最新一帧）----
  std::optional<ImageSlot> head_image_;
  std::optional<ImageSlot> wrist_image_;
  std::optional<DepthSlot> head_depth_;
  // 头部深度历史，供 D3 就近配对。
  // 只留最新一帧时，请求处理慢于采集就会错开 200~400 ms（实测），被同步容差
  // 整帧丢弃——而真正"同帧"的那一帧其实就在队列里，只是被覆盖掉了。
  std::deque<DepthSlot> head_depth_history_;
  // 待同步判定的 RGB 采集时刻：深度帧未覆盖其 ±60ms 窗口前，先挂起不判失配。
  core::RgbdPairingQueue sync_pairing_{32, SYNC_TOLERANCE_S, 0.8, 0.15};
  // 深度帧解码失败计数：以前解码失败是静默的，导致"话题有数据但永远没有深度帧"，
  // 上层只能兜底成 NO_DEPTH_FRAME，真实原因被吞掉。
  long head_depth_decode_fail_ = 0;
  // 回调**入口**计数：区分"回调没被调用"（订阅/发现问题）和"调用了但解码失败"。
  // 这两种情况现在都会表现成 NO_DEPTH_FRAME，但根因完全不同。
  long head_depth_rx_ = 0;
  std::optional<DepthSlot> wrist_depth_;
  std::optional<CloudSlot> head_cloud_;
  std::optional<LogoSlot> logo_;

  // 单目 9 点 PnP 的位姿事实（meic_logo_pnp 发布）。和 logo_ 是**两个源**，
  // 融合规则见 logo_source_merge.hpp：分歧时谁都不用。
  std::optional<LogoSlot> logo_pose_;
  std::map<std::string, common::PieceObservation> piece_cache_;

  // ---- 请求准入 ----
  std::set<std::string> allowed_zones_;
  RateLimiter limiter_;
  // 最近一次收到扫描请求的时刻（秒）。用于"请求活跃期内保持 boost 节拍"。
  double last_request_at_ = -1.0;
  double boost_hold_s_ = 0.5;
  std::size_t rejected_requests_ = 0;
  std::optional<ScanRequest> request_;
  double request_deadline_ = 0.0;
  double next_scan_at_ = 0.0;

  // ---- 仪表盘日志 ----
  double last_log_at_ = 0.0;
  std::vector<std::string> last_log_signature_;
  bool last_log_signature_valid_ = false;

  // ---- 发布器 ----
  rclcpp::Publisher<nvwa_interfaces::msg::BlockArray>::SharedPtr blocks_pub_;
  rclcpp::Publisher<nvwa_interfaces::msg::TowerArray>::SharedPtr towers_pub_;
  rclcpp::Publisher<nvwa_interfaces::msg::SlotRecordArray>::SharedPtr world_pub_;
  rclcpp::Publisher<nvwa_interfaces::msg::VisionEventArray>::SharedPtr events_pub_;
  rclcpp::Publisher<nvwa_interfaces::msg::CuboidObservation>::SharedPtr cuboids_pub_;
  rclcpp::Publisher<nvwa_interfaces::msg::LayerAlignment>::SharedPtr layer_alignment_pub_;
  rclcpp::Publisher<nvwa_interfaces::msg::TopOrientation>::SharedPtr top_orientation_pub_;
  rclcpp::Publisher<nvwa_interfaces::msg::TowerAffiliation>::SharedPtr tower_affiliation_pub_;
  rclcpp::Publisher<nvwa_interfaces::msg::ColorCandidateDebugArray>::SharedPtr debug_candidates_pub_;
  rclcpp::Publisher<nvwa_interfaces::msg::VisionDiagnosticArray>::SharedPtr debug_diagnostics_pub_;
  rclcpp::Publisher<nvwa_interfaces::msg::VisionInputRate>::SharedPtr input_rate_pub_;
  std::map<std::string, rclcpp::Publisher<std_msgs::msg::String>::SharedPtr> json_pubs_;

  // ---- 订阅器与定时器 ----
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  rclcpp::Service<nvwa_interfaces::srv::RequestScan>::SharedPtr request_service_;
  rclcpp::TimerBase::SharedPtr tick_timer_;

  // ---- 节点侧输入实况（T8：区分"相机没出图 / 节点收不到 / 处理不过来"）----
  // 必须由节点自己统计：`ros2 topic hz` 看不到丢在 DDS 里的帧。
  core::InputRateMonitor input_rate_;
  double input_rate_published_at_s_ = 0.0;
  void publish_input_rate();
};

int run_node(int argc, char ** argv);
}  // namespace nvwa::detector
