#include <rclcpp/rclcpp.hpp>
#include <nvwa_interfaces/msg/logo_corners.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <Eigen/Geometry>
#include <opencv2/calib3d.hpp>
#include <algorithm>
#include <limits>
#include <string>
#include <cmath>
using Corners=nvwa_interfaces::msg::LogoCorners;
class LogoPoseNode : public rclcpp::Node {
public:
  LogoPoseNode():Node("br_meic_logo_pose") {
    width_=declare_parameter<double>("logo_width_m",0.0);
    height_=declare_parameter<double>("logo_height_m",0.0);
    min_conf_=declare_parameter<double>("min_confidence",0.8);
    max_error_=declare_parameter<double>("max_reprojection_error_px",4.0);
    camera_=create_subscription<sensor_msgs::msg::CameraInfo>(
      "/br/camera/camera_info",10,
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
        for(int i=0;i<9;++i)K_.at<double>(i/3,i%3)=msg->k[i];
        D_=cv::Mat(msg->d).clone().reshape(1,1);
        frame_=msg->header.frame_id;
        ready_=K_.at<double>(0,0)>0 && K_.at<double>(1,1)>0;
      });
    corners_=create_subscription<Corners>("/br/vision/meic_logo_corners",10,
      [this](Corners::ConstSharedPtr msg){handle(*msg);});
    pose_=create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/br/vision/meic_logo_pose",10);
    state_=create_publisher<std_msgs::msg::String>("/br/vision/meic_logo_quality",10);
    if(width_<=0||height_<=0)RCLCPP_WARN(get_logger(),"MEIC dimensions missing: pose disabled");
  }
private:
  void status(const std::string& value) {
    std_msgs::msg::String s;s.data=value;state_->publish(s);
  }
  void handle(const Corners& msg) {
    if(!ready_||width_<=0||height_<=0||msg.label!="MEIC_LOGO"||
       msg.confidence<min_conf_||msg.header.frame_id!=frame_)return;
    // A calibrated BR camera observes the MEIC LOGO on TR; this is BR-side perception.
    // 4 点模型：上游点数必须正好 4，否则 OpenCV 断言/越界。
    // 这里显式拒解并给出状态，而不是让 solvePnP 在库内部崩掉。
    if(msg.corners.size()!=4){status("INVALID_CORNER_COUNT");return;}
    const double x=width_/2,y=height_/2;
    std::vector<cv::Point3d> xyz{{-x,-y,0},{x,-y,0},{x,y,0},{-x,y,0}};
    std::vector<cv::Point2d> uv;
    for(const auto& p:msg.corners) {
      if(!std::isfinite(p.x)||!std::isfinite(p.y))return;
      uv.emplace_back(p.x,p.y);
    }
    std::vector<cv::Mat> rotations,translations;
    int count=cv::solvePnPGeneric(xyz,uv,K_,D_,rotations,translations,false,cv::SOLVEPNP_IPPE);
    struct Solution {double e;cv::Mat R,t;};
    std::vector<Solution> candidates;
    for(int i=0;i<count;++i) {
      cv::Mat R;cv::Rodrigues(rotations[i],R);
      bool visible=true;
      for(const auto& p:xyz){
        cv::Mat pos=(cv::Mat_<double>(3,1)<<p.x,p.y,p.z);
        cv::Mat transformed=R*pos+translations[i];
        if(transformed.at<double>(2,0)<=0)visible=false;
      }
      if(!visible)continue;
      std::vector<cv::Point2d> reprojected;
      cv::projectPoints(xyz,rotations[i],translations[i],K_,D_,reprojected);
      double error=0;
      for(int k=0;k<4;++k){auto d=uv[k]-reprojected[k];error+=d.dot(d);}
      candidates.push_back({std::sqrt(error/double(uv.size())),R,translations[i]});
    }
    if(candidates.empty())return;
    std::sort(candidates.begin(),candidates.end(),
      [](const auto& a,const auto& b){return a.e<b.e;});
    if(candidates[0].e>max_error_){status("HIGH_REPROJECTION_ERROR");return;}
    // 两个解重投影几乎一样（轴对齐方形目标 + 单目）→ 二义性未消解。
    // 必须显式上报 AMBIGUOUS：静默 return 会让下游把"拒解"当成"没看到"。
    if(candidates.size()>1&&candidates[1].e-candidates[0].e<0.3){
      status("AMBIGUOUS_TWO_SOLUTIONS");return;
    }
    Eigen::Matrix3d R;
    for(int i=0;i<3;++i)for(int j=0;j<3;++j)
      R(i,j)=candidates[0].R.at<double>(i,j);
    Eigen::Quaterniond q(R);q.normalize();
    geometry_msgs::msg::PoseWithCovarianceStamped out;
    out.header=msg.header;
    auto t=candidates[0].t;
    out.pose.pose.position.x=t.at<double>(0);
    out.pose.pose.position.y=t.at<double>(1);
    out.pose.pose.position.z=t.at<double>(2);
    out.pose.pose.orientation.x=q.x();
    out.pose.pose.orientation.y=q.y();
    out.pose.pose.orientation.z=q.z();
    out.pose.pose.orientation.w=q.w();
    // 未标定的协方差填 NaN（= 未知），不要填 1.0：
    // 1.0 m² 会被下游 EKF 当成"1 m 标准差"这种**具体**精度，属于伪造测量质量。
    for(int i=0;i<36;++i)out.pose.covariance[i]=std::numeric_limits<double>::quiet_NaN();
    pose_->publish(out); // NEVER publishes motor velocity
  }
  double width_=0,height_=0,min_conf_=0.8,max_error_=4.0;
  bool ready_=false;
  std::string frame_;
  cv::Mat K_=cv::Mat::eye(3,3,CV_64F),D_=cv::Mat::zeros(1,5,CV_64F);
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_;
  rclcpp::Subscription<Corners>::SharedPtr corners_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_;
};
int main(int argc,char** argv){
  rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<LogoPoseNode>());rclcpp::shutdown();
}
