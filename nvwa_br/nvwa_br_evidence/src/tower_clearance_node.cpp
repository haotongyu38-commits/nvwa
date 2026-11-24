#include <rclcpp/rclcpp.hpp>
#include <nvwa_interfaces/msg/tower_layer_evidence_array.hpp>
#include <nvwa_interfaces/msg/tower_clearance_evidence.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <nvwa_common/task_clearance.hpp>
#include <nvwa_common/acquisition_cache.hpp>
#include <yaml-cpp/yaml.h>
#include <cstring>
#include <map>
#include <memory>
using Input=nvwa_interfaces::msg::TowerLayerEvidenceArray;
using Report=nvwa_interfaces::msg::TowerClearanceEvidence;
using Image=sensor_msgs::msg::Image;
class ClearanceNode final:public rclcpp::Node{
public:
  ClearanceNode():Node("br_tower_clearance"){
    const auto path=declare_parameter<std::string>("regions_yaml","");
    if(path.empty())throw std::invalid_argument("Measured task regions YAML required");
    auto root=YAML::LoadFile(path);
    if(root["frame_id"].as<std::string>()!="map"||!root["measured_config"].as<bool>())throw std::invalid_argument("Unmeasured task regions");
    const auto sites=root["sites"];
    if(!sites.IsSequence()||sites.size()!=8)throw std::invalid_argument("Eight measured regions required");
    for(const auto& s:sites){
      const int id=s["id"].as<int>();
      nvwa::ClearanceRegion r;r.min=xyz(s["min_xyz_m"]);r.max=xyz(s["max_xyz_m"]);
      if(id<1||id>8||regions_.count(id)||(r.max.array()<=r.min.array()).any())throw std::invalid_argument("Invalid site region");
      regions_[id]=r;
    }
    buffer_=std::make_shared<tf2_ros::Buffer>(get_clock());
    listener_=std::make_shared<tf2_ros::TransformListener>(*buffer_);
    pub_=create_publisher<Report>("/br/vision/tower_clearance_evidence",10);
    info_=create_subscription<sensor_msgs::msg::CameraInfo>(declare_parameter<std::string>("camera_info_topic","/br/camera/color/camera_info"),rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m){
        if(m->header.frame_id.empty())return;
        if(camera_&&(camera_->header.frame_id!=m->header.frame_id||camera_->width!=m->width||camera_->height!=m->height||camera_->k!=m->k||camera_->d!=m->d))cache_.clear();
        camera_=m;
      });
    depth_=create_subscription<Image>(declare_parameter<std::string>("aligned_depth_topic","/br/camera/aligned_depth"),rclcpp::SensorDataQoS(),
      [this](Image::ConstSharedPtr m){
        if(m->header.stamp.sec<0||m->header.stamp.nanosec>=1000000000u)return;
        cache_.insert(m->header.frame_id,ns(m->header.stamp),m);
      });
    candidates_=create_subscription<Input>("/br/vision/tower_layer_candidates",10,[this](Input::ConstSharedPtr m){check(*m);});
    scale_=declare_parameter<double>("depth_scale_16uc1_m",.001);
    if(!std::isfinite(scale_)||scale_<=0)throw std::invalid_argument("Invalid depth scale");
  }
private:
  static int64_t ns(const builtin_interfaces::msg::Time& t){return int64_t(t.sec)*1000000000LL+t.nanosec;}
  static Eigen::Vector3d xyz(const YAML::Node& n){
    if(!n.IsSequence()||n.size()!=3)throw std::invalid_argument("Invalid xyz");
    Eigen::Vector3d v(n[0].as<double>(),n[1].as<double>(),n[2].as<double>());
    if(!v.allFinite())throw std::invalid_argument("Nonfinite xyz");return v;
  }
  std::optional<nvwa::DepthFrame> decode(const Image& m){
    const size_t bytes=m.encoding=="32FC1"?4:m.encoding=="16UC1"?2:0;
    if(!bytes||m.is_bigendian||!m.width||!m.height||m.width>4096||m.height>4096||
       m.step<size_t(m.width)*bytes||m.data.size()<size_t(m.step)*m.height)return std::nullopt;
    nvwa::DepthFrame d;d.width=m.width;d.height=m.height;d.meters.resize(d.width*d.height);
    for(size_t y=0;y<d.height;++y)for(size_t x=0;x<d.width;++x){
      const auto* p=m.data.data()+y*m.step+x*bytes;float z=0;
      if(bytes==4)std::memcpy(&z,p,4);else{uint16_t u;std::memcpy(&u,p,2);z=u*scale_;}
      d.meters[y*d.width+x]=z;
    }
    return d;
  }
  void check(const Input& in){
    Report out;out.header=in.header;out.site_id=in.site_id;out.source_camera_frame=in.source_camera_frame;
    auto reject=[&](const std::string& reason){out.reason=reason;pub_->publish(out);};
    if(in.header.frame_id!="map"||in.site_id!=in.tower_id||!regions_.count(in.site_id)||
       in.evidence_origin!="pose_assembly_candidate"||!in.known_site||!in.camera_to_map_tf_verified||
       in.header.stamp.sec<0||in.header.stamp.nanosec>=1000000000u){reject("INVALID_CANDIDATE");return;}
    const auto age=(now().nanoseconds()-ns(in.header.stamp))*1e-9;
    if(age<0||age>.5){reject("STALE_CANDIDATE");return;}
    if(!camera_||camera_->header.frame_id!=in.source_camera_frame||
       std::any_of(camera_->d.begin(),camera_->d.end(),[](double d){return !std::isfinite(d)||std::abs(d)>1e-9;})){
      reject("RECTIFIED_CAMERA_REQUIRED");return;
    }
    // Exact acquisition only. A nearby moving-camera depth frame is not proof of free space.
    const auto entry=cache_.nearest(in.source_camera_frame,ns(in.header.stamp),0);
    if(!entry||entry->value->width!=camera_->width||entry->value->height!=camera_->height){reject("NO_EXACT_DEPTH");return;}
    auto d=decode(*entry->value);if(!d){reject("INVALID_DEPTH");return;}
    Eigen::Isometry3d camera_map=Eigen::Isometry3d::Identity();
    try{
      const auto tf=buffer_->lookupTransform(in.source_camera_frame,"map",
        rclcpp::Time(in.header.stamp,get_clock()->get_clock_type()),rclcpp::Duration::from_seconds(.02));
      const auto& q=tf.transform.rotation;const auto& p=tf.transform.translation;
      Eigen::Quaterniond rot(q.w,q.x,q.y,q.z);
      if(!rot.coeffs().allFinite()||std::abs(rot.norm()-1)>.05){reject("INVALID_TF");return;}
      camera_map.linear()=rot.normalized().toRotationMatrix();camera_map.translation()=Eigen::Vector3d(p.x,p.y,p.z);
    }catch(const tf2::TransformException&){reject("TF_UNAVAILABLE");return;}
    std::vector<nvwa::TaskLayerEvidence> layers;
    for(const auto& m:in.measured_layers_bottom_to_top){
      nvwa::TaskLayerEvidence l;l.type=m.class_name;l.confidence=m.confidence;l.reprojection_px=m.reprojection_rmse_px;
      const auto& q=m.object_pose_map.orientation;const auto& p=m.object_pose_map.position;
      Eigen::Quaterniond rot(q.w,q.x,q.y,q.z);
      if(!rot.coeffs().allFinite()||std::abs(rot.norm()-1)>.05){reject("INVALID_LAYER_POSE");return;}
      l.pose.linear()=rot.normalized().toRotationMatrix();l.pose.translation()=Eigen::Vector3d(p.x,p.y,p.z);
      layers.push_back(l);
    }
    nvwa::CameraIntrinsics K{camera_->k[0],camera_->k[4],camera_->k[2],camera_->k[5]};
    const auto w=nvwa::checkTaskClearance(regions_.at(in.site_id),layers,*d,K,camera_map);
    out.sampled=w.sampled;out.excluded_model=w.excluded_model;out.free_samples=w.free;out.unknown_samples=w.unknown;
    out.evaluated=w.evaluated;out.all_samples_free=w.all_samples_free;
    out.reason=w.all_samples_free?"SAMPLED_CLEARANCE_ONLY":"CLEARANCE_UNKNOWN";pub_->publish(out);
  }
  double scale_=.001;std::map<int,nvwa::ClearanceRegion> regions_;
  nvwa::AcquisitionCache<Image::ConstSharedPtr> cache_{16};
  sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_;
  std::shared_ptr<tf2_ros::Buffer> buffer_;std::shared_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Publisher<Report>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_;
  rclcpp::Subscription<Image>::SharedPtr depth_;
  rclcpp::Subscription<Input>::SharedPtr candidates_;
};
int main(int argc,char** argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<ClearanceNode>());}catch(const std::exception& e){RCLCPP_FATAL(rclcpp::get_logger("br_tower_clearance"),"%s",e.what());rclcpp::shutdown();return 1;}rclcpp::shutdown();return 0;}
