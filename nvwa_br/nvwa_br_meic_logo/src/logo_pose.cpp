#include <rclcpp/rclcpp.hpp>
#include <nvwa_interfaces/msg/logo_corners.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <Eigen/Geometry>
#include <opencv2/calib3d.hpp>
#include <algorithm>
#include <cmath>
#include <string>
#include <stdexcept>
#include <vector>
using Corners = nvwa_interfaces::msg::LogoCorners;
class LogoPoseNode : public rclcpp::Node
{
public:
  LogoPoseNode() : Node("br_meic_logo_pose")
  {
    camera_frame_ = declare_parameter<std::string>("camera_frame", "");
    max_age_s_ = declare_parameter<double>("max_observation_age_s", .15);
    if (!std::isfinite(max_age_s_) || max_age_s_ <= 0 || max_age_s_ > 1.)
      throw std::invalid_argument("Invalid Logo pose observation age");
    if (camera_frame_.empty())
      RCLCPP_WARN(get_logger(), "camera_frame is required; Logo pose stays disabled");
    width_ = declare_parameter<double>("logo_width_m", 0.0);
    height_ = declare_parameter<double>("logo_height_m", 0.0);
    min_conf_ = declare_parameter<double>("min_confidence", 0.8);
    max_error_ = declare_parameter<double>("max_reprojection_error_px", 4.0);
    camera_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        declare_parameter<std::string>("camera_info_topic", "/br/camera/color/camera_info"), rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg)
        {
          if (camera_frame_.empty() || msg->header.frame_id != camera_frame_)
            return;
          const auto stamp = int64_t(msg->header.stamp.sec) * 1000000000LL + msg->header.stamp.nanosec;
          const auto ros_now = now().nanoseconds();
          if (msg->header.stamp.sec < 0 || msg->header.stamp.nanosec >= 1000000000u || stamp <= 0 ||
              stamp > ros_now || ros_now - stamp > 500000000LL ||
              !msg->width || !msg->height || msg->width > 4096 || msg->height > 4096 ||
              (msg->distortion_model != "plumb_bob" && msg->distortion_model != "rational_polynomial") ||
              (!msg->d.empty() && msg->d.size() != 4 && msg->d.size() != 5 && msg->d.size() != 8 && msg->d.size() != 12 && msg->d.size() != 14))
          {
            ready_ = false;
            return;
          }
          // Duplicate/out-of-order CameraInfo is not a calibration failure.
          if (stamp <= last_info_stamp_)
            return;
          cv::Mat K = cv::Mat::eye(3, 3, CV_64F);
          bool finite = true;
          for (int i = 0; i < 9; ++i)
          {
            if (!std::isfinite(msg->k[i]))
              finite = false;
            K.at<double>(i / 3, i % 3) = msg->k[i];
          }
          if (!finite || K.at<double>(0, 0) <= 0 || K.at<double>(1, 1) <= 0 ||
              !std::all_of(msg->d.begin(), msg->d.end(), [](double v)
                           { return std::isfinite(v); }))
          {
            ready_ = false;
            return;
          }
          K_ = K;
          D_ = msg->d.empty() ? cv::Mat::zeros(1, 5, CV_64F) : cv::Mat(msg->d).clone().reshape(1, 1);
          frame_ = camera_frame_;
          last_info_stamp_ = stamp;
          ready_ = true;
        });
    corners_ = create_subscription<Corners>("/br/vision/meic_logo_corners", 10,
                                            [this](Corners::ConstSharedPtr msg)
                                            { handle(*msg); });
    pose_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/br/vision/meic_logo_pose", 10);
    if (width_ <= 0 || height_ <= 0)
      RCLCPP_WARN(get_logger(), "MEIC dimensions missing: pose disabled");
  }

private:
  void handle(const Corners &msg)
  {
    const auto stamp = int64_t(msg.header.stamp.sec) * 1000000000LL + msg.header.stamp.nanosec;
    const auto ros_now = now().nanoseconds();
    if (!ready_ || camera_frame_.empty() || width_ <= 0 || height_ <= 0 || msg.label != "MEIC_LOGO" ||
        !std::isfinite(msg.confidence) || msg.confidence < min_conf_ || msg.confidence > 1 ||
        msg.header.frame_id != camera_frame_ || msg.header.stamp.sec < 0 ||
        msg.header.stamp.nanosec >= 1000000000u || stamp <= last_stamp_ || stamp <= 0 ||
        stamp > ros_now || ros_now - stamp > int64_t(max_age_s_ * 1e9))
      return;
    last_stamp_ = stamp;
    // A calibrated BR camera observes the MEIC LOGO on TR; this is BR-side perception.
    const double x = width_ / 2, y = height_ / 2;
    std::vector<cv::Point3d> xyz{{-x, -y, 0}, {x, -y, 0}, {x, y, 0}, {-x, y, 0}};
    std::vector<cv::Point2d> uv;
    for (const auto &p : msg.corners)
    {
      if (!std::isfinite(p.x) || !std::isfinite(p.y))
        return;
      uv.emplace_back(p.x, p.y);
    }
    std::vector<cv::Mat> rotations, translations;
    int count = cv::solvePnPGeneric(xyz, uv, K_, D_, rotations, translations, false, cv::SOLVEPNP_IPPE);
    struct Solution
    {
      double e;
      cv::Mat R, t;
    };
    std::vector<Solution> candidates;
    for (int i = 0; i < count; ++i)
    {
      cv::Mat R;
      cv::Rodrigues(rotations[i], R);
      bool visible = true;
      for (const auto &p : xyz)
      {
        cv::Mat pos = (cv::Mat_<double>(3, 1) << p.x, p.y, p.z);
        cv::Mat transformed = R * pos + translations[i];
        if (transformed.at<double>(2, 0) <= 0)
          visible = false;
      }
      if (!visible)
        continue;
      std::vector<cv::Point2d> reprojected;
      cv::projectPoints(xyz, rotations[i], translations[i], K_, D_, reprojected);
      double error = 0;
      for (int k = 0; k < 4; ++k)
      {
        auto d = uv[k] - reprojected[k];
        error += d.dot(d);
      }
      candidates.push_back({std::sqrt(error / 4.), R, translations[i]});
    }
    if (candidates.empty())
      return;
    std::sort(candidates.begin(), candidates.end(),
              [](const auto &a, const auto &b)
              { return a.e < b.e; });
    if (candidates[0].e > max_error_ ||
        (candidates.size() > 1 && candidates[1].e - candidates[0].e < 0.3))
      return;
    Eigen::Matrix3d R;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j)
        R(i, j) = candidates[0].R.at<double>(i, j);
    Eigen::Quaterniond q(R);
    q.normalize();
    geometry_msgs::msg::PoseWithCovarianceStamped out;
    out.header = msg.header;
    auto t = candidates[0].t;
    out.pose.pose.position.x = t.at<double>(0);
    out.pose.pose.position.y = t.at<double>(1);
    out.pose.pose.position.z = t.at<double>(2);
    out.pose.pose.orientation.x = q.x();
    out.pose.pose.orientation.y = q.y();
    out.pose.pose.orientation.z = q.z();
    out.pose.pose.orientation.w = q.w();
    for (int i = 0; i < 6; ++i)
      out.pose.covariance[7 * i] = 1.0; // uncalibrated conservative
    pose_->publish(out);                // NEVER publishes motor velocity
  }
  double width_ = 0, height_ = 0, min_conf_ = 0.8, max_error_ = 4.0, max_age_s_ = .15;
  bool ready_ = false;
  std::string camera_frame_, frame_;
  int64_t last_info_stamp_ = 0, last_stamp_ = 0;
  cv::Mat K_ = cv::Mat::eye(3, 3, CV_64F), D_ = cv::Mat::zeros(1, 5, CV_64F);
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_;
  rclcpp::Subscription<Corners>::SharedPtr corners_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_;
};
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LogoPoseNode>());
  rclcpp::shutdown();
}
