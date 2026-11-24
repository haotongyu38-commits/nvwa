#include <rclcpp/rclcpp.hpp>
#include <nvwa_interfaces/msg/logo_corners.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <Eigen/Geometry>
#include <opencv2/calib3d.hpp>
#include <algorithm>
#include <cmath>
using Corners = nvwa_interfaces::msg::LogoCorners;
class LogoPoseNode : public rclcpp::Node
{
public:
  LogoPoseNode() : Node("meic_logo_pose")
  {
    width_ = declare_parameter<double>("logo_width_m", 0.0);
    height_ = declare_parameter<double>("logo_height_m", 0.0);
    min_conf_ = declare_parameter<double>("min_confidence", 0.8);
    max_error_ = declare_parameter<double>("max_reprojection_error_px", 4.0);
    camera_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        "/tr/camera/camera_info", 10,
        [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg)
        {
          for (int i = 0; i < 9; ++i)
            K_.at<double>(i / 3, i % 3) = msg->k[i];
          D_ = cv::Mat(msg->d).clone().reshape(1, 1);
          frame_ = msg->header.frame_id;
          ready_ = K_.at<double>(0, 0) > 0 && K_.at<double>(1, 1) > 0;
        });
    corners_ = create_subscription<Corners>("/tr/vision/meic_logo_corners", 10,
                                            [this](Corners::ConstSharedPtr msg)
                                            { handle(*msg); });
    pose_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/tr/vision/meic_logo_pose", 10);
    if (width_ <= 0 || height_ <= 0)
      RCLCPP_WARN(get_logger(), "MEIC dimensions missing: pose disabled");
  }

private:
  void handle(const Corners &msg)
  {
    if (!ready_ || width_ <= 0 || height_ <= 0 || msg.label != "MEIC_LOGO" ||
        msg.confidence < min_conf_ || msg.header.frame_id != frame_)
      return;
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
  double width_ = 0, height_ = 0, min_conf_ = 0.8, max_error_ = 4.0;
  bool ready_ = false;
  std::string frame_;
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
