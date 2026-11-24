#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <nvwa_interfaces/msg/cuboid_keypoints.hpp>
#include <nvwa_interfaces/msg/cuboid_pose.hpp>
#include <nvwa_interfaces/msg/top_face_observation.hpp>
#include <nvwa_common/top_face.hpp>
#include <nvwa_common/top_orientation.hpp>
#include <Eigen/Geometry>
#include <opencv2/imgproc.hpp>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <vector>

using Image=sensor_msgs::msg::Image;
using Keypoints=nvwa_interfaces::msg::CuboidKeypoints;
using Pose=nvwa_interfaces::msg::CuboidPose;
using Face=nvwa_interfaces::msg::TopFaceObservation;
namespace {
double stampSec(const builtin_interfaces::msg::Time& t) {
  return static_cast<double>(t.sec)+static_cast<double>(t.nanosec)*1e-9;
}
std::string key(const std_msgs::msg::Header& h,uint32_t idx) {
  return h.frame_id+":"+std::to_string(h.stamp.sec)+":"+std::to_string(h.stamp.nanosec)+
         ":"+std::to_string(idx);
}
bool visibleTop(const Pose& m,double threshold) {
  const auto& q=m.pose.pose.orientation;
  const auto& p=m.pose.pose.position;
  Eigen::Quaterniond rot(q.w,q.x,q.y,q.z);
  if(!rot.coeffs().allFinite()||std::abs(rot.norm()-1.0)>0.05) return false;
  Eigen::Vector3d top(0,0,0.2);
  Eigen::Vector3d center(p.x,p.y,p.z);
  Eigen::Vector3d camera_top=center+rot*top;
  if(!camera_top.allFinite()||camera_top.norm()<1e-4)return false;
  return (rot*Eigen::Vector3d::UnitZ()).dot(-camera_top.normalized())>threshold;
}
cv::Mat asBgr(const Image& image) {
  if(image.width==0||image.height==0||image.is_bigendian||
     (image.encoding!="bgr8"&&image.encoding!="rgb8")||
     image.step<size_t(image.width)*3||
     image.data.size()<size_t(image.step)*image.height) return {};
  cv::Mat wrapped(int(image.height),int(image.width),CV_8UC3,
                  const_cast<uint8_t*>(image.data.data()),image.step);
  cv::Mat out;
  if(image.encoding=="rgb8")cv::cvtColor(wrapped,out,cv::COLOR_RGB2BGR);
  else out=wrapped.clone();
  return out;
}
}
class TopFaceNode final:public rclcpp::Node {
public:
  TopFaceNode():Node("br_top_face") {
    auto topic=declare_parameter<std::string>("image_topic","/br/camera/color/image_raw");
    // Color must come from the exact acquisition, not a nearby RGB frame.
    visibility_=declare_parameter<double>("min_top_visibility_cos",0.18);
    split_model_verified_=declare_parameter<bool>("opposite_red_blue_split_model_verified",false);
    min_conf_=declare_parameter<double>("min_semantic_confidence",0.45);
    output_=create_publisher<Face>("/br/vision/top_face_observations",10);
    images_=create_subscription<Image>(topic,rclcpp::SensorDataQoS(),
      [this](Image::ConstSharedPtr m){images_cache_.push_back(m);prune();process();});
    kpts_=create_subscription<Keypoints>("/br/vision/cuboid_keypoints",10,
      [this](Keypoints::ConstSharedPtr m){keypoints_cache_.push_back(m);prune();process();});
    poses_=create_subscription<Pose>("/br/vision/cuboid_poses",10,
      [this](Pose::ConstSharedPtr m){pose_cache_.push_back(m);prune();process();});
  }
private:
  void prune(){
    while(images_cache_.size()>8)images_cache_.pop_front();
    while(keypoints_cache_.size()>64)keypoints_cache_.pop_front();
    while(pose_cache_.size()>64)pose_cache_.pop_front();
    // A bounded set prevents unbounded memory when running long matches.
    if(seen_.size()>500)seen_.clear();
  }
  void process(){
    for(const auto& p:pose_cache_) {
      if(p->class_id!=2||!p->pose_valid||p->header.frame_id.empty())continue;
      const auto id=key(p->header,p->detection_index);
      if(seen_.count(id))continue;
      Keypoints::ConstSharedPtr kp;
      for(const auto& k:keypoints_cache_)
        if(k->class_id==2&&k->detection_index==p->detection_index &&
           key(k->header,k->detection_index)==id){kp=k;break;}
      if(!kp)continue;
      Image::ConstSharedPtr img;
      for(const auto& i:images_cache_)
        if(i->header.frame_id==p->header.frame_id &&
           i->header.stamp.sec==p->header.stamp.sec &&
           i->header.stamp.nanosec==p->header.stamp.nanosec){
           img=i;break;
        }
      if(!img)continue;
      seen_.insert(id);
      auto bgr=asBgr(*img);
      if(bgr.empty())continue;
      const auto& q=p->pose.pose.orientation;
      const auto& pos=p->pose.pose.position;
      Eigen::Quaterniond rot(q.w,q.x,q.y,q.z);
      if(!rot.coeffs().allFinite()||std::abs(rot.norm()-1)>.05)continue;
      Eigen::Isometry3d camera_object=Eigen::Isometry3d::Identity();
      camera_object.linear()=rot.normalized().toRotationMatrix();
      camera_object.translation()=Eigen::Vector3d(pos.x,pos.y,pos.z);
      Face result;
      result.header=p->header;result.detection_index=p->detection_index;
      result.class_id=2;result.camera_pose=p->pose;
      result.orientation="UNKNOWN";
      result.mixed_red_direction_faces.fill(-1);
      const auto faces=nvwa::cuboidFaces();
      std::vector<nvwa::FaceColorObservation> observations;
      for(int face=0;face<6;++face){
        result.face_colors[face]="UNKNOWN";
        if(!(p->depth_face_supported_mask&(1u<<face))||p->depth_face_expected_samples[face]<30||
           !std::isfinite(p->depth_face_coverage[face])||p->depth_face_coverage[face]<.8||
           p->depth_face_coverage[face]>1||!std::isfinite(p->depth_face_occlusion_ratio[face])||
           p->depth_face_occlusion_ratio[face]<0||p->depth_face_occlusion_ratio[face]>.05)continue;
        if(nvwa::faceVisibilityCos(camera_object,face,.2)<visibility_)continue;
        std::array<cv::Point2f,4> polygon;
        bool valid=true;
        for(int j=0;j<4;++j){
          const int k=faces[face].corners[j];
          if(!std::isfinite(kp->keypoint_confidence[k])||kp->keypoint_confidence[k]<.5f)valid=false;
          polygon[j]={kp->keypoints[k].x,kp->keypoints[k].y};
        }
        if(!valid)continue;
        auto state=nvwa::estimateTopFaceBgr(bgr,polygon);
        if(!state.valid||state.confidence<min_conf_)continue;
        auto color=nvwa::FaceColor::Unknown;
        if(state.orientation=="RED_UP")color=nvwa::FaceColor::Red;
        else if(state.orientation=="BLUE_UP")color=nvwa::FaceColor::Blue;
        else if(state.red_fraction>=.25&&state.blue_fraction>=.25&&
                state.red_fraction+state.blue_fraction>=.85)color=nvwa::FaceColor::Mixed;
        if(color==nvwa::FaceColor::Unknown)continue;
        result.face_colors[face]=color==nvwa::FaceColor::Red?"RED":
          color==nvwa::FaceColor::Blue?"BLUE":"MIXED";
        result.face_confidences[face]=state.confidence;
        int direction=-1;
        // Only use directional inference when the actual physical color model is approved.
        if(split_model_verified_&&color==nvwa::FaceColor::Mixed&&p->depth_surface_supported&&
           state.confidence>=.85&&state.red_fraction>=.35&&state.blue_fraction>=.35){
          const auto d=nvwa::mixedRedDirection(face,state.orientation);
          if(d)direction=*d;
        }
        result.mixed_red_direction_faces[face]=direction;
        observations.push_back({face,color,direction});
        if(face==4){
          result.orientation=state.orientation;result.confidence=state.confidence;
          result.red_fraction=state.red_fraction;result.blue_fraction=state.blue_fraction;
          result.pure_face_measured=color==nvwa::FaceColor::Red||color==nvwa::FaceColor::Blue;
        }
      }
      if(observations.empty())continue;
      const auto hypotheses=split_model_verified_?nvwa::redFaceHypotheses(observations):std::vector<int>{};
      if(split_model_verified_&&hypotheses.empty())continue;
      result.red_face_hypotheses.assign(hypotheses.begin(),hypotheses.end());
      // Legacy valid means a directly observed CAD +Z face only.
      result.valid=result.orientation!="UNKNOWN";
      output_->publish(result);
    }
  }
  bool split_model_verified_=false;
  double visibility_=0.18,min_conf_=0.45;
  std::deque<Image::ConstSharedPtr> images_cache_;
  std::deque<Keypoints::ConstSharedPtr> keypoints_cache_;
  std::deque<Pose::ConstSharedPtr> pose_cache_;
  std::set<std::string> seen_;
  rclcpp::Subscription<Image>::SharedPtr images_;
  rclcpp::Subscription<Keypoints>::SharedPtr kpts_;
  rclcpp::Subscription<Pose>::SharedPtr poses_;
  rclcpp::Publisher<Face>::SharedPtr output_;
};
int main(int argc,char**argv){
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<TopFaceNode>());
  rclcpp::shutdown();
  return 0;
}
