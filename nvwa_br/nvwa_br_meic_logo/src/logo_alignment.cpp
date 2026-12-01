#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <nvwa_interfaces/msg/logo_corners.hpp>
#include <nvwa_interfaces/msg/logo_detection.hpp>
#include <nvwa_interfaces/msg/logo_alignment.hpp>
#include <nvwa_common/logo_alignment.hpp>
#include <nvwa_common/logo_camera_binding.hpp>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
using Corners = nvwa_interfaces::msg::LogoCorners;
using Alignment = nvwa_interfaces::msg::LogoAlignment;
class LogoAlignmentNode final : public rclcpp::Node
{
public:
  LogoAlignmentNode() : Node("br_meic_logo_alignment")
  {
    camera_frame_ = declare_parameter<std::string>("camera_frame", "");
    camera_binding_.setExpectedFrame(camera_frame_);
    if (camera_frame_.empty())
      RCLCPP_ERROR(get_logger(), "camera_frame must be set to the calibrated Logo observation camera");
    target_u_ = declare_parameter<double>("target_u_px", -1.);
    target_v_ = declare_parameter<double>("target_v_px", -1.);
    max_age_ = declare_parameter<double>("max_observation_age_s", .15);
    min_conf_ = declare_parameter<double>("min_confidence", .8);
    if (!std::isfinite(max_age_) || max_age_ <= 0 || !std::isfinite(min_conf_) || min_conf_ < 0 || min_conf_ > 1 ||
        !nvwa::validLogoTargetPixel(target_u_) || !nvwa::validLogoTargetPixel(target_v_))
      throw std::invalid_argument("Invalid logo alignment parameters");
    pub_ = create_publisher<Alignment>("/br/vision/meic_logo_alignment", 1);
    auto info_topic = declare_parameter<std::string>("camera_info_topic", "/br/camera/color/camera_info");
    auto corners_topic = declare_parameter<std::string>("corners_topic", "/br/vision/meic_logo_corners");
    info_ = create_subscription<sensor_msgs::msg::CameraInfo>(info_topic, rclcpp::SensorDataQoS(),
                                                              [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m)
                                                              {
                                                                if (m->header.frame_id != camera_frame_)
                                                                  return;
                                                                const auto stamp = int64_t(m->header.stamp.sec) * 1000000000LL + m->header.stamp.nanosec;
                                                                const auto ros_now = now().nanoseconds();
                                                                if (m->header.stamp.sec < 0 || m->header.stamp.nanosec >= 1000000000u || stamp <= 0 ||
                                                                    stamp > ros_now || ros_now - stamp > 500000000LL)
                                                                {
                                                                  camera_binding_.invalidate();
                                                                  width_ = height_ = 0;
                                                                  last_stamp_ = last_info_stamp_ = 0;
                                                                  invalidate("INVALID_CAMERA_INFO_TIMESTAMP");
                                                                  return;
                                                                }
                                                                if (stamp <= last_info_stamp_)
                                                                  return;
                                                                const auto update = camera_binding_.update(m->header.frame_id, m->width, m->height, stamp);
                                                                if (update == nvwa::LogoCameraInfoUpdate::Invalid)
                                                                {
                                                                  invalidate("INVALID_CAMERA_INFO_DIMENSIONS");
                                                                  last_stamp_ = 0;
                                                                  return;
                                                                }
                                                                if (update == nvwa::LogoCameraInfoUpdate::ResolutionChanged)
                                                                {
                                                                  invalidate("CAMERA_RESOLUTION_CHANGED");
                                                                  last_stamp_ = 0;
                                                                }
                                                                frame_ = camera_frame_;
                                                                width_ = camera_binding_.width();
                                                                height_ = camera_binding_.height();
                                                                last_info_stamp_ = stamp;
                                                              });
    const auto source = declare_parameter<std::string>("observation_source", "corners");
    if (source == "bbox")
      box_sub_ = create_subscription<nvwa_interfaces::msg::LogoDetection>("/br/vision/meic_logo_detection", rclcpp::QoS(1).best_effort(), [this](nvwa_interfaces::msg::LogoDetection::ConstSharedPtr m)
                                                                          { handleBox(*m); });
    else if (source == "corners")
      sub_ = create_subscription<Corners>(corners_topic, rclcpp::QoS(1).best_effort(),
                                          [this](Corners::ConstSharedPtr m)
                                          { handle(*m); });
    else
      throw std::invalid_argument("Unknown logo observation source");
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]
                               {
      if(!active_)return;
      const double age=(now().nanoseconds()-last_stamp_)*1e-9;
      const double elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-receipt_).count();
      if(age<0||age>max_age_||elapsed>max_age_)invalidate("OBSERVATION_TIMEOUT"); });
  }

private:
  void invalidate(const std::string &reason)
  {
    Alignment m;
    m.header = last_header_;
    m.observation_sequence = sequence_;
    m.image_width = width_;
    m.image_height = height_;
    m.valid = false;
    m.reason = reason;
    active_ = false;
    pub_->publish(m);
  }
  bool accept(const std_msgs::msg::Header &h)
  {
    if (h.frame_id.empty() || !camera_binding_.matches(h.frame_id, width_, height_) ||
        h.stamp.sec < 0 || h.stamp.nanosec >= 1000000000u)
      return false;
    const int64_t ns = int64_t(h.stamp.sec) * 1000000000LL + h.stamp.nanosec;
    const double age = (now().nanoseconds() - ns) * 1e-9;
    if (!camera_binding_.acceptsObservation(h.frame_id, ns) || ns <= last_stamp_ || age < 0 || age > max_age_)
      return false;
    last_stamp_ = ns;
    last_header_ = h;
    ++sequence_;

    return true;
  }
  void handleBox(const nvwa_interfaces::msg::LogoDetection &m)
  {
    if (!accept(m.header))
      return;
    if (!m.valid || m.image_width != width_ || m.image_height != height_ || !std::isfinite(m.confidence) ||
        m.confidence < min_conf_ || m.confidence > 1 || !std::isfinite(m.x1) || !std::isfinite(m.x2) ||
        !std::isfinite(m.y1) || !std::isfinite(m.y2) || m.x1 < 0 || m.y1 < 0 || m.x2 >= width_ || m.y2 >= height_ || m.x2 <= m.x1 || m.y2 <= m.y1)
    {
      invalidate("NO_VALID_LOGO_BOX");
      return;
    }
    output(m.header, Eigen::Vector2d((m.x1 + m.x2) * .5, (m.y1 + m.y2) * .5), m.confidence, "BBOX_CENTER_ONLY");
  }
  void handle(const Corners &m)
  {
    if (!accept(m.header))
      return;
    if (m.label != "MEIC_LOGO" || !std::isfinite(m.confidence) || m.confidence < min_conf_ || m.confidence > 1)
    {
      invalidate("NO_VALID_LOGO");
      return;
    }
    std::array<Eigen::Vector2d, 4> points;
    for (int i = 0; i < 4; ++i)
      points[i] = Eigen::Vector2d(m.corners[i].x, m.corners[i].y);
    const auto center = nvwa::logoCenter(points, width_, height_);
    if (!center)
    {
      invalidate("INVALID_LOGO_GEOMETRY");
      return;
    }
    output(m.header, *center, m.confidence, "CORNER_DIAGONAL_CENTER");
  }
  void output(const std_msgs::msg::Header &h, const Eigen::Vector2d &center, float confidence, const std::string &reason)
  {
    const double u = target_u_ < 0 ? (width_ - 1) * .5 : target_u_, v = target_v_ < 0 ? (height_ - 1) * .5 : target_v_;
    if (u >= width_ || v >= height_)
    {
      invalidate("INVALID_TARGET_PIXEL");
      return;
    }
    Alignment out;
    out.header = h;
    out.observation_sequence = sequence_;
    out.image_width = width_;
    out.image_height = height_;
    out.center_u_px = center.x();
    out.center_v_px = center.y();
    out.target_u_px = u;
    out.target_v_px = v;
    out.error_x_px = center.x() - u;
    out.error_y_px = center.y() - v;
    out.confidence = confidence;
    out.valid = true;
    out.reason = reason;
    receipt_ = std::chrono::steady_clock::now();
    active_ = true;
    pub_->publish(out);
  }
  double target_u_, target_v_, max_age_, min_conf_;
  std::string camera_frame_, frame_;
  nvwa::LogoCameraBinding camera_binding_;
  uint32_t width_ = 0, height_ = 0;
  uint64_t sequence_ = 0;
  int64_t last_stamp_ = 0, last_info_stamp_ = 0;
  bool active_ = false;
  std_msgs::msg::Header last_header_;
  std::chrono::steady_clock::time_point receipt_{};
  rclcpp::Publisher<Alignment>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_;
  rclcpp::Subscription<Corners>::SharedPtr sub_;
  rclcpp::Subscription<nvwa_interfaces::msg::LogoDetection>::SharedPtr box_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LogoAlignmentNode>());
  rclcpp::shutdown();
}
