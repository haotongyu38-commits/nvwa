#include <rclcpp/rclcpp.hpp>
#include <nvwa_interfaces/msg/cuboid_keypoints.hpp>
#include <nvwa_interfaces/msg/cuboid_pose.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nvwa_common/geometry.hpp>
#include <nvwa_common/rgbd.hpp>
#include <nvwa_common/acquisition_cache.hpp>
#include <nvwa_common/depth_surface.hpp>
#include <nvwa_common/face_corner_fit.hpp>
#include <nvwa_common/corner_matcher.hpp>
#include <nvwa_common/pose_fusion.hpp>
#include <nvwa_common/pose_hypothesis.hpp>
#include <map>
#include <opencv2/calib3d.hpp>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <cstdlib>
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
    max_age_=declare_parameter<double>("max_depth_age_s",0.020);
    depth_scale_=declare_parameter<double>("depth_scale_16uc1_m",0.001);
    max_reproj_=declare_parameter<double>("max_reprojection_rmse_px",3.0);
    if(!std::isfinite(max_reproj_)||max_reproj_<=0)throw std::invalid_argument("Invalid reprojection threshold");
    if(!std::isfinite(max_age_)||max_age_<0||max_age_>.1||!std::isfinite(depth_scale_)||depth_scale_<=0)throw std::invalid_argument("Invalid depth timing or scale");
    rich_pub_=create_publisher<nvwa_interfaces::msg::CuboidPose>(
      "/br/vision/cuboid_poses",10);
    pose_pub_=create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/br/vision/cuboid_pose",10);
    state_pub_=create_publisher<std_msgs::msg::String>(
      "/br/vision/cuboid_pose_quality",10);
    diagnose_=declare_parameter<bool>("publish_hypothesis_diagnostics",true);
    if(diagnose_)hypothesis_pub_=create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/br/diagnostics/pnp_hypotheses",10);
    info_sub_=create_subscription<CameraInfo>(info_topic,rclcpp::SensorDataQoS(),
      [this](CameraInfo::ConstSharedPtr m){onCameraInfo(*m);});
    depth_sub_=create_subscription<Image>(depth_topic,rclcpp::SensorDataQoS(),
      [this](Image::ConstSharedPtr m){
        if(m->header.stamp.sec<0||m->header.stamp.nanosec>=1000000000u)return;
        depth_cache_.insert(m->header.frame_id,stampNs(m->header.stamp),CachedDepth{m,{},false});
      });
    key_sub_=create_subscription<Keypoints>(key_topic,10,
      [this](Keypoints::ConstSharedPtr m){try{onKeypoints(*m);}catch(const std::exception& e){status("POSE_PROCESSING_ERROR");RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),2000,"%s",e.what());}});
    RCLCPP_INFO(get_logger(),"BR C++ RGB-D cuboid pose estimation ready (inputs required)");
  }
 private:
  void status(const std::string& value) {
    std_msgs::msg::String s;s.data=value;state_pub_->publish(s);
  }
  void reportHypotheses(const Keypoints& m,const std::vector<nvwa::PoseHypothesis>& candidates,
      double edge,const nvwa::PoseChoice& choice){
    if(!hypothesis_pub_)return;
    const auto d=nvwa::describePoseHypotheses(candidates,edge,max_reproj_);
    diagnostic_msgs::msg::DiagnosticArray out;out.header=m.header;
    diagnostic_msgs::msg::DiagnosticStatus s;s.name="br_pose_fusion/pnp_hypotheses";s.hardware_id=m.header.frame_id;
    s.level=!choice.index?s.ERROR:(d.symmetry_relabel_pairs||d.distinct_geometry_pairs?s.WARN:s.OK);
    s.message=choice.reason;
    auto add=[&](const std::string& key,const std::string& value){diagnostic_msgs::msg::KeyValue v;v.key=key;v.value=value;s.values.push_back(std::move(v));};
    add("detection_index",std::to_string(m.detection_index));
    add("class_id",std::to_string(m.class_id));
    add("generated_candidates",std::to_string(candidates.size()));
    add("eligible_candidates",std::to_string(d.eligible));
    add("duplicate_label_pairs",std::to_string(d.duplicate_label_pairs));
    add("symmetry_relabel_pairs",std::to_string(d.symmetry_relabel_pairs));
    add("distinct_geometry_pairs",std::to_string(d.distinct_geometry_pairs));
    add("max_equivalent_rotation_deg",std::to_string(d.max_equivalent_rotation_deg));
    add("selected_index",choice.index?std::to_string(*choice.index):"NONE");
    add("semantic_orientation_verified","false");
    out.status.push_back(std::move(s));hypothesis_pub_->publish(out);
  }
  static int64_t stampNs(const builtin_interfaces::msg::Time& s){return int64_t(s.sec)*1000000000LL+s.nanosec;}
  struct CachedDepth {Image::ConstSharedPtr image;std::optional<nvwa::DepthFrame> decoded;bool attempted=false;};
  struct Calibration {
    nvwa::CameraIntrinsics K;
    uint32_t width=0,height=0;
    int64_t stamp=0;
    std::string model;
    std::vector<double> d;
    cv::Mat intrinsics,distortion;
  };
  void onCameraInfo(const CameraInfo& c) {
    if(c.header.frame_id.empty())return;
    if(c.header.stamp.sec<0||c.header.stamp.nanosec>=1000000000u||stampNs(c.header.stamp)<=0)return;
    auto old=calibrations_.find(c.header.frame_id);
    const auto stamp=stampNs(c.header.stamp);
    if(old!=calibrations_.end()&&stamp<old->second.stamp)return;
    auto invalid=[&]{calibrations_.erase(c.header.frame_id);depth_cache_.eraseFrame(c.header.frame_id);status("INVALID_CAMERA_MODEL");};
    const nvwa::CameraIntrinsics K{c.k[0],c.k[4],c.k[2],c.k[5]};
    if(!c.width||!c.height||c.width>4096||c.height>4096||!K.valid()||
       (c.distortion_model!="plumb_bob"&&c.distortion_model!="rational_polynomial")||
       (!c.d.empty()&&c.d.size()!=4&&c.d.size()!=5&&c.d.size()!=8&&c.d.size()!=12&&c.d.size()!=14)||
       !std::all_of(c.d.begin(),c.d.end(),[](double d){return std::isfinite(d);})) {invalid();return;}
    if(old==calibrations_.end()&&calibrations_.size()>=8)return;
    if(old!=calibrations_.end()){
      const auto& p=old->second;
      if(p.width!=c.width||p.height!=c.height||p.K.fx!=K.fx||p.K.fy!=K.fy||p.K.cx!=K.cx||p.K.cy!=K.cy||
         p.d!=c.d||p.model!=c.distortion_model)depth_cache_.eraseFrame(c.header.frame_id);
    }
    Calibration v;v.K=K;v.width=c.width;v.height=c.height;v.stamp=stamp;v.model=c.distortion_model;v.d=c.d;
    v.intrinsics=(cv::Mat_<double>(3,3)<<K.fx,0,K.cx,0,K.fy,K.cy,0,0,1);
    v.distortion=c.d.empty()?cv::Mat():cv::Mat(c.d).clone().reshape(1,1);
    calibrations_[c.header.frame_id]=std::move(v);
  }
  std::optional<nvwa::DepthFrame> decodeDepth(const Image& m) const {
    if(m.width==0 || m.height==0 ||m.width>4096||m.height>4096||m.is_bigendian)return std::nullopt;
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
    if(m.header.stamp.sec<0||m.header.stamp.nanosec>=1000000000u)return;
    const auto acquisition=stampNs(m.header.stamp),age=now().nanoseconds()-acquisition;
    const auto calibration=calibrations_.find(m.header.frame_id);
    if(acquisition<=0||age<0||age>350000000LL||calibration==calibrations_.end()||m.class_id>2||
       !std::isfinite(m.confidence)||m.confidence<0.5f||m.confidence>1.f){status("INVALID_KEYPOINT_INPUT");return;}
    const auto& cal=calibration->second;
    if(std::llabs(cal.stamp-acquisition)>500000000LL){status("STALE_CAMERA_INFO");return;}
    const auto& K_=cal.K;const auto& intrinsics_cv_=cal.intrinsics;const auto& distortion_=cal.distortion;
    const auto& frame_=m.header.frame_id;const auto calibrated_width_=cal.width,calibrated_height_=cal.height;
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
      if(std::isfinite(conf[i])&&conf[i]>=0.3&&conf[i]<=1&&uv[i].allFinite()) {
        e.yolo_pixel=uv[i];e.weight_2d=conf[i];
        model.emplace_back(cad[i].x(),cad[i].y(),cad[i].z());
        pixels.emplace_back(q.x,q.y);
      }
      evidence.push_back(e);
    }
    if(model.size()<4){status("INSUFFICIENT_2D_KEYPOINTS");return;}
    int accepted_depth_corners=0;
    nvwa::FaceCornerFit fitted;
    const nvwa::DepthFrame* depth=nullptr;
    double depth_offset_ms=0;
    std_msgs::msg::Header depth_header;
    if(rectified){
      auto entry=depth_cache_.nearest(frame_,acquisition,int64_t(std::llround(max_age_*1e9)));
      if(entry&&entry->value.image->width==calibrated_width_&&entry->value.image->height==calibrated_height_){
        auto& cached=entry->value;
        if(!cached.attempted){cached.decoded=decodeDepth(*cached.image);cached.attempted=true;}
        if(cached.decoded){depth=&*cached.decoded;depth_offset_ms=(entry->stamp_ns-acquisition)*1e-6;depth_header=cached.image->header;}
      }
    }
    std::vector<cv::Mat> rotations,translations;
    cv::Mat rv,tv;
    if(cv::solvePnPRansac(model,pixels,intrinsics_cv_,distortion_,rv,tv,
                         false,100,6.0,0.995,cv::noArray(),cv::SOLVEPNP_EPNP)){
      rotations.push_back(rv);translations.push_back(tv);
    }
    // Enumerate SQPnP candidates in addition to the robust seed. A planar
    // visible subset may have a second physical pose with similar image error.
    std::vector<cv::Mat> alternative_r,alternative_t;
    cv::solvePnPGeneric(model,pixels,intrinsics_cv_,distortion_,alternative_r,alternative_t,false,cv::SOLVEPNP_SQPNP);
    rotations.insert(rotations.end(),alternative_r.begin(),alternative_r.end());
    translations.insert(translations.end(),alternative_t.begin(),alternative_t.end());
    std::vector<nvwa::PoseHypothesis> hypotheses;
    if(rotations.size()!=translations.size()||rotations.size()>16){status("PNP_HYPOTHESIS_LIMIT");return;}
    for(size_t j=0;j<rotations.size();++j){
      cv::Mat r,t;
      rotations[j].convertTo(r,CV_64F);translations[j].convertTo(t,CV_64F);
      cv::solvePnPRefineLM(model,pixels,intrinsics_cv_,distortion_,r,t);
      cv::Mat R;cv::Rodrigues(r,R);
      nvwa::PoseHypothesis h;
      for(int i=0;i<3;++i){
        h.pose.translation()[i]=t.at<double>(i);
        for(int k=0;k<3;++k)h.pose.linear()(i,k)=R.at<double>(i,k);
      }
      std::vector<cv::Point2d> projected;
      cv::projectPoints(model,r,t,intrinsics_cv_,distortion_,projected);
      double sq=0;
      for(size_t i=0;i<pixels.size();++i){const auto e=projected[i]-pixels[i];sq+=e.dot(e);}
      h.reprojection_px=std::sqrt(sq/pixels.size());
      if(depth&&std::isfinite(h.reprojection_px)&&h.reprojection_px<=max_reproj_)
        h.surface=nvwa::checkDepthSurface(*depth,K_,h.pose,edge);
      hypotheses.push_back(std::move(h));
    }
    const auto choice=nvwa::choosePoseHypothesis(hypotheses,edge,max_reproj_);
    reportHypotheses(m,hypotheses,edge,choice);
    if(!choice.index){status(choice.reason);return;}
    const auto initial=hypotheses[*choice.index].pose;
    if(depth){
      fitted=nvwa::fitVisibleCuboidCorners(*depth,K_,initial,edge);
      for(size_t i=0;i<8;++i)if(fitted.corners[i]&&std::isfinite(conf[i])&&conf[i]>=.3&&conf[i]<=1&&uv[i].allFinite()){
        const auto& p=*fitted.corners[i];
        const Eigen::Vector2d pixel(K_.fx*p.x()/p.z()+K_.cx,K_.fy*p.y()/p.z()+K_.cy);
        if((pixel-uv[i]).norm()>40)continue;
        evidence[i].depth_corner_camera=p;evidence[i].weight_3d=1e4;
        ++accepted_depth_corners;
      }
    }
    // The current analytic refinement uses a pinhole projection model.
    // With nonzero lens distortion do NOT feed raw keypoints to that solver.
    nvwa::PoseFusionResult refined;
    if(rectified) refined=nvwa::refinePose(evidence,K_,initial);
    bool fusion_ok=accepted_depth_corners>0&&refined.valid&&refined.used_3d==accepted_depth_corners&&refined.corner_rmse_m<=.015&&refined.reprojection_rmse_px<=max_reproj_;
    if(fusion_ok&&depth&&!nvwa::checkDepthSurface(*depth,K_,refined.camera_object,edge).supported)fusion_ok=false;
    const auto pose=fusion_ok?refined.camera_object:initial;
    for(const auto& p:cad)if(!(pose*p).allFinite()||(pose*p).z()<=.05){status("INVALID_POSE_CHEIRALITY");return;}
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
    // Conservative diagnostic covariance (NOT calibrated statistical precision).
    out.pose.covariance.fill(std::numeric_limits<double>::quiet_NaN());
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
    detail.measured_3d_corner_count=static_cast<uint8_t>(fusion_ok?accepted_depth_corners:0);
    detail.quality=fusion_ok?"GEOMETRIC_FUSION":accepted_depth_corners>0?"PNP_ONLY_DEPTH_REJECTED":"PNP_ONLY";
    detail.measured_corner_rmse_m=fusion_ok?refined.corner_rmse_m:std::numeric_limits<float>::quiet_NaN();
    for(int i=0;i<6;++i)if(fitted.planes[i]){
      detail.fitted_plane_mask|=uint8_t(1u<<i);
      detail.fitted_plane_rmse_m[i]=fitted.planes[i]->rmse;
    }
    for(int i=0;i<8;++i)if(fusion_ok&&evidence[i].depth_corner_camera)detail.measured_corner_mask|=uint8_t(1u<<i);
    detail.rectified_evidence=rectified;
    if(rectified){
      detail.rectified_intrinsics={K_.fx,K_.fy,K_.cx,K_.cy};
      for(int i=0;i<8;++i)if(evidence[i].yolo_pixel){
        detail.evidence_keypoint_mask|=uint8_t(1u<<i);
        detail.evidence_pixels[i].x=uv[i].x();detail.evidence_pixels[i].y=uv[i].y();detail.evidence_confidence[i]=conf[i];
      }
    }
    if(depth)detail.depth_acquisition_header=depth_header;
    for(int i=0;i<8;++i)if(fusion_ok&&evidence[i].depth_corner_camera){
      const auto& p=*evidence[i].depth_corner_camera;
      detail.measured_corners_camera[i].x=p.x();detail.measured_corners_camera[i].y=p.y();detail.measured_corners_camera[i].z=p.z();
    }
    detail.pose_valid=true;
    detail.depth_frame_matched=depth!=nullptr;
    detail.depth_time_offset_ms=depth?depth_offset_ms:std::numeric_limits<float>::quiet_NaN();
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
    rich_pub_->publish(detail);
    status(detail.quality);
  }
  std::map<std::string,Calibration> calibrations_;
  double max_age_=0.020,depth_scale_=0.001,max_reproj_=3.0;
  nvwa::AcquisitionCache<CachedDepth> depth_cache_{16};
  rclcpp::Subscription<CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<Keypoints>::SharedPtr key_sub_;
  rclcpp::Publisher<nvwa_interfaces::msg::CuboidPose>::SharedPtr rich_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  bool diagnose_=true;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr hypothesis_pub_;
};
int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<BRPoseFusion>());
  rclcpp::shutdown();
}
