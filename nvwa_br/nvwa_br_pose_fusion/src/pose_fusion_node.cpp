#include <rclcpp/rclcpp.hpp>
#include <nvwa_interfaces/msg/cuboid_keypoints.hpp>
#include <nvwa_interfaces/msg/cuboid_pose.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <nvwa_common/geometry.hpp>
#include <nvwa_common/rgbd.hpp>
#include <nvwa_common/depth_surface.hpp>
#include <nvwa_common/plane_geometry.hpp>
#include <nvwa_common/corner_matcher.hpp>
#include <nvwa_common/pose_fusion.hpp>
#include <opencv2/calib3d.hpp>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <cstring>
#include <memory>
#include <string>
#include <vector>
using Keypoints=nvwa_interfaces::msg::CuboidKeypoints;
using Image=sensor_msgs::msg::Image;
using CameraInfo=sensor_msgs::msg::CameraInfo;
class BRPoseFusion final : public rclcpp::Node {
 public:
  BRPoseFusion():Node("br_pose_fusion") {
    const std::string key_topic=declare_parameter<std::string>(
      "keypoints_topic","/br/vision/cuboid_keypoints");
    const std::string info_topic=declare_parameter<std::string>(
      "camera_info_topic","/br/camera/color/camera_info");
    const std::string depth_topic=declare_parameter<std::string>(
      "aligned_depth_topic","/br/camera/aligned_depth");
    max_age_=declare_parameter<double>("max_depth_age_s",0.055);
    depth_scale_=declare_parameter<double>("depth_scale_16uc1_m",0.001);
    // R8：重投影 >3px 必须降级。上游默认 6px 比 R8 规则宽一倍，
    // 会把"看着还行"的位姿当合格结果放给世界模型，所以这里收回 3.0。
    max_reproj_=declare_parameter<double>("max_reprojection_rmse_px",3.0);
    symmetry_margin_px_=declare_parameter<double>("symmetry_margin_px",3.0);
    max_depth_residual_m_=declare_parameter<double>("max_depth_residual_m",0.05);
    rich_pub_=create_publisher<nvwa_interfaces::msg::CuboidPose>(
      "/br/vision/cuboid_poses",10);
    pose_pub_=create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/br/vision/cuboid_pose",10);
    state_pub_=create_publisher<std_msgs::msg::String>(
      "/br/vision/cuboid_pose_quality",10);
    info_sub_=create_subscription<CameraInfo>(info_topic,rclcpp::SensorDataQoS(),
      [this](CameraInfo::ConstSharedPtr m){onCameraInfo(*m);});
    depth_sub_=create_subscription<Image>(depth_topic,rclcpp::SensorDataQoS(),
      [this](Image::ConstSharedPtr m){last_depth_=m;});
    key_sub_=create_subscription<Keypoints>(key_topic,10,
      [this](Keypoints::ConstSharedPtr m){onKeypoints(*m);});
    RCLCPP_INFO(get_logger(),"BR C++ RGB-D cuboid pose estimation ready (inputs required)");
  }
 private:
  void status(const std::string& value) {
    std_msgs::msg::String s;s.data=value;state_pub_->publish(s);
  }
  static double stamp(const builtin_interfaces::msg::Time& s) {
    return double(s.sec)+double(s.nanosec)*1e-9;
  }
  void onCameraInfo(const CameraInfo& c) {
    if(c.header.frame_id.empty() || c.k[0]<=0 || c.k[4]<=0)return;
    if(c.distortion_model!="plumb_bob" && c.distortion_model!="rational_polynomial"){
      status("INVALID_CAMERA_MODEL");return;
    }
    K_=nvwa::CameraIntrinsics{c.k[0],c.k[4],c.k[2],c.k[5]};
    frame_=c.header.frame_id;
    calibrated_width_=c.width;calibrated_height_=c.height;
    intrinsics_cv_=(cv::Mat_<double>(3,3)<<c.k[0],0,c.k[2],0,c.k[4],c.k[5],0,0,1);
    distortion_=c.d.empty()?cv::Mat():cv::Mat(c.d).clone().reshape(1,1);
  }
  std::optional<nvwa::DepthFrame> decodeDepth(const Image& m) const {
    if(m.width==0 || m.height==0 || m.is_bigendian)return std::nullopt;
    size_t bytes=0;
    if(m.encoding=="32FC1")bytes=4;
    else if(m.encoding=="16UC1")bytes=2;
    else return std::nullopt;
    if(m.step<size_t(m.width)*bytes || m.data.size()<size_t(m.step)*m.height)
      return std::nullopt;
    nvwa::DepthFrame result;
    result.width=m.width;result.height=m.height;
    result.meters.resize(size_t(m.width)*m.height);
    for(size_t y=0;y<result.height;++y)
      for(size_t x=0;x<result.width;++x) {
        const uint8_t* ptr=m.data.data()+y*m.step+x*bytes;
        float value=0;
        if(bytes==4){std::memcpy(&value,ptr,4);}
        else {uint16_t u=0;std::memcpy(&u,ptr,2);value=float(u)*depth_scale_;}
        result.meters[y*result.width+x]=value;
      }
    return result;
  }
  void onKeypoints(const Keypoints& m) {
    if(!K_.valid()||m.header.frame_id!=frame_||m.class_id>2||
       m.confidence<0.5f){status("INVALID_KEYPOINT_INPUT");return;}
    const double edge=m.class_id==2?0.20:0.35;
    const auto cad=nvwa::cuboidCorners(edge);
    const bool rectified=(distortion_.empty() || cv::norm(distortion_,cv::NORM_INF)<1e-9);
    std::vector<cv::Point3d> model;
    std::vector<cv::Point2d> pixels;
    std::array<Eigen::Vector2d,8> uv;
    std::array<double,8> conf;
    std::vector<nvwa::CornerMeasurement> evidence;
    for(size_t i=0;i<8;++i) {
      const auto& q=m.keypoints[i];
      uv[i]={q.x,q.y};conf[i]=m.keypoint_confidence[i];
      nvwa::CornerMeasurement e;e.point_object=cad[i];
      if(conf[i]>=0.3 && uv[i].allFinite()) {
        e.yolo_pixel=uv[i];e.weight_2d=conf[i];
        model.emplace_back(cad[i].x(),cad[i].y(),cad[i].z());
        pixels.emplace_back(q.x,q.y);
      }
      evidence.push_back(e);
    }
    if(model.size()<4){status("INSUFFICIENT_2D_KEYPOINTS");return;}
    cv::Mat rvec,tvec;
    // PnP uses R8 bottom-center object coordinates; distorted pixel points.
    bool solved=cv::solvePnPRansac(model,pixels,intrinsics_cv_,distortion_,rvec,tvec,
                                  false,100,6.0,0.995,cv::noArray(),cv::SOLVEPNP_EPNP);
    if(!solved){status("PNP_FAILED");return;}
    cv::solvePnPRefineLM(model,pixels,intrinsics_cv_,distortion_,rvec,tvec);
    cv::Mat rotation;cv::Rodrigues(rvec,rotation);
    Eigen::Isometry3d initial=Eigen::Isometry3d::Identity();
    for(int i=0;i<3;++i) {
      initial.translation()[i]=tvec.at<double>(i,0);
      for(int j=0;j<3;++j)initial.linear()(i,j)=rotation.at<double>(i,j);
    }
    int accepted_depth_corners=0;
    // Depth is only accepted when from the SAME camera and within timestamp gate.
    if(last_depth_ && last_depth_->width==calibrated_width_ && last_depth_->height==calibrated_height_ && last_depth_->header.frame_id==frame_ &&
       std::abs(stamp(m.header.stamp)-stamp(last_depth_->header.stamp))<=max_age_ &&
       rectified) {
      // This prototype uses rectified image pixels for backprojection.
      auto depth=decodeDepth(*last_depth_);
      if(depth) {
        nvwa::PixelRoi roi{int(m.bbox.x_offset),int(m.bbox.y_offset),
                           int(m.bbox.width),int(m.bbox.height)};
        try {
          auto cloud=nvwa::extractForegroundRoi(*depth,K_,roi,.1f,4.f,.25f,.08f,2);
          if(cloud.accepted>=180) {
            auto planes=nvwa::extractPlanes(cloud.points_camera,3,.007,50);
            if(planes.size()==3){
              std::array<nvwa::Plane,3> equations;
              for(int i=0;i<3;++i)
                equations[i]<<planes[i].normal,planes[i].offset;
              auto corner=nvwa::intersectThreePlanes(equations);
              if(corner) {
                // A plane intersection is not necessarily physically visible!
                size_t support=0;
                for(const auto& p:cloud.points_camera)
                  if((p-*corner).norm()<.035)++support;
                if(support>=3) {
                  auto matches=nvwa::associateCorners({*corner},cad,uv,conf,K_,initial,
                                                        .085,40);
                  if(matches.valid){
                    const auto idx=matches.pairs.front().model_index;
                    evidence[size_t(idx)].depth_corner_camera=*corner;
                    evidence[size_t(idx)].weight_3d=1e4;
                    ++accepted_depth_corners;
                  }
                }
              }
            }
          }
        } catch(const std::exception& e) {
          RCLCPP_DEBUG(get_logger(),"Depth rejected: %s",e.what());
        }
      }
    }
    // The current analytic refinement uses a pinhole projection model.
    // With nonzero lens distortion do NOT feed raw keypoints to that solver.
    nvwa::PoseFusionResult refined;
    if(rectified) refined=nvwa::refinePose(evidence,K_,initial);
    const auto pose=refined.valid?refined.camera_object:initial;
    cv::Mat optimized_R(3,3,CV_64F);
    for(int i=0;i<3;++i)for(int j=0;j<3;++j)
      optimized_R.at<double>(i,j)=pose.linear()(i,j);
    cv::Mat optimized_rvec;
    cv::Rodrigues(optimized_R,optimized_rvec);
    cv::Mat optimized_tvec=(cv::Mat_<double>(3,1)<<
      pose.translation().x(),pose.translation().y(),pose.translation().z());
    std::vector<cv::Point2d> projected;
    cv::projectPoints(model,optimized_rvec,optimized_tvec,intrinsics_cv_,distortion_,projected);
    double sq=0;
    for(size_t i=0;i<pixels.size();++i){
      auto diff=projected[i]-pixels[i];
      sq+=diff.dot(diff);
    }
    double rmse=std::sqrt(sq/double(model.size()));
    if(!std::isfinite(rmse)||rmse>max_reproj_){
      status("HIGH_REPROJECTION_ERROR");return;
    }

    // ---- R8：纯色方块绕竖直轴 90° 对称，yaw 只有模 90° 的意义 ----
    // 单解求解器会任选一个代表元，两个解的重投影几乎一样；不显式检查就会把
    // "数学上任一解"当成"唯一解"发出去，位姿整体转 90° 也没人发现。
    {
      Eigen::Matrix3d Rz;
      Rz<<0,-1,0, 1,0,0, 0,0,1;
      const Eigen::Matrix3d alt_R=Eigen::Matrix3d(pose.linear())*Rz;
      cv::Mat alt_rmat(3,3,CV_64F),alt_rvec;
      for(int i=0;i<3;++i)for(int j=0;j<3;++j)alt_rmat.at<double>(i,j)=alt_R(i,j);
      cv::Rodrigues(alt_rmat,alt_rvec);
      std::vector<cv::Point2d> alt_proj;
      cv::projectPoints(model,alt_rvec,optimized_tvec,intrinsics_cv_,distortion_,alt_proj);
      double alt_sq=0;
      for(size_t i=0;i<pixels.size();++i){
        auto diff=alt_proj[i]-pixels[i];alt_sq+=diff.dot(diff);
      }
      const double alt_rmse=std::sqrt(alt_sq/double(model.size()));
      if(std::isfinite(alt_rmse)&&alt_rmse<=max_reproj_&&
         std::abs(alt_rmse-rmse)<symmetry_margin_px_) {
        // 只有深度能消解：重投影对整体转 90° 基本不敏感。
        bool depth_resolves=false;
        for(const auto& e:evidence) {
          if(!e.depth_corner_camera)continue;
          const Eigen::Vector3d predicted=alt_R*e.point_object+pose.translation();
          if((predicted-e.depth_corner_camera.value()).norm()>max_depth_residual_m_)
            depth_resolves=true;
        }
        if(!depth_resolves){status("AMBIGUOUS_YAW_SYMMETRY");return;}
      }
    }

    // ---- 深度证伪：深度是"证伪器"，不是"第二个测量" ----
    // 只要有一个已测量的角点与位姿预测差超过 50mm，就不能说"几何融合"。
    bool depth_consistent=true;
    for(const auto& e:evidence) {
      if(!e.depth_corner_camera)continue;
      const Eigen::Vector3d predicted=pose.linear()*e.point_object+pose.translation();
      if((predicted-e.depth_corner_camera.value()).norm()>max_depth_residual_m_)
        depth_consistent=false;
    }
    Eigen::Quaterniond q(pose.linear());q.normalize();
    geometry_msgs::msg::PoseWithCovarianceStamped out;
    out.header=m.header;
    out.pose.pose.position.x=pose.translation().x();
    out.pose.pose.position.y=pose.translation().y();
    out.pose.pose.position.z=pose.translation().z();
    out.pose.pose.orientation.x=q.x();
    out.pose.pose.orientation.y=q.y();
    out.pose.pose.orientation.z=q.z();
    out.pose.pose.orientation.w=q.w();
    // 未标定就不许编数字：填 NaN = UNKNOWN。
    // 填 1.0 会被下游当成"标准差 1 m"这种具体精度，违反"不可观测即 UNKNOWN"。
    for(size_t i=0;i<36;++i)out.pose.covariance[i]=std::numeric_limits<double>::quiet_NaN();
    pose_pub_->publish(out); // old single-object compatibility topic
    nvwa_interfaces::msg::CuboidPose detail;
    detail.header=m.header;
    detail.detection_index=m.detection_index;
    detail.frame_detection_count=m.frame_detection_count;
    detail.class_id=m.class_id;
    detail.detection_confidence=m.confidence;
    detail.bbox=m.bbox;
    detail.pose=out.pose;
    detail.reprojection_rmse_px=static_cast<float>(rmse);
    detail.measured_3d_corner_count=static_cast<uint8_t>(accepted_depth_corners);
    detail.quality=!depth_consistent?"PNP_ONLY_DEPTH_REJECTED":
      (accepted_depth_corners>0 && refined.valid?"GEOMETRIC_FUSION":"PNP_ONLY");
    detail.pose_valid=true;
    if(rectified && last_depth_ && last_depth_->header.frame_id==frame_ &&
       last_depth_->width==calibrated_width_ && last_depth_->height==calibrated_height_ &&
       std::abs(stamp(m.header.stamp)-stamp(last_depth_->header.stamp))<=max_age_){
      const auto depth=decodeDepth(*last_depth_);
      if(depth){
        const auto surface=nvwa::checkDepthSurface(*depth,K_,pose,edge);
        detail.depth_surface_evaluated=surface.evaluated;
        detail.depth_surface_supported=surface.supported;
        detail.depth_expected_samples=static_cast<uint32_t>(surface.expected);
        detail.depth_surface_coverage=surface.coverage;
        detail.depth_occlusion_ratio=surface.occlusion;
        detail.depth_surface_rmse_m=surface.rmse_m;
        for(int i=0;i<6;++i){
          const auto& face=surface.faces[i];
          if(face.supported)detail.depth_face_supported_mask|=uint8_t(1u<<i);
          detail.depth_face_expected_samples[i]=face.expected;
          detail.depth_face_coverage[i]=face.coverage;
          detail.depth_face_occlusion_ratio[i]=face.occlusion;
        }
      }
    }
    rich_pub_->publish(detail);
    status(detail.quality);
  }
  nvwa::CameraIntrinsics K_;
  std::string frame_;
  uint32_t calibrated_width_=0,calibrated_height_=0;
  cv::Mat intrinsics_cv_,distortion_;
  double max_age_=0.055,depth_scale_=0.001,max_reproj_=3.0;
  double symmetry_margin_px_=3.0,max_depth_residual_m_=0.05;
  Image::ConstSharedPtr last_depth_;
  rclcpp::Subscription<CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<Keypoints>::SharedPtr key_sub_;
  rclcpp::Publisher<nvwa_interfaces::msg::CuboidPose>::SharedPtr rich_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
};
int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<BRPoseFusion>());
  rclcpp::shutdown();
}
