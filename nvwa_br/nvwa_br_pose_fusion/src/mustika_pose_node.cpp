#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <nvwa_interfaces/msg/mustika_detection.hpp>
#include <nvwa_interfaces/msg/mustika_pose.hpp>
#include <nvwa_common/mustika_fit.hpp>
#include <nvwa_common/acquisition_cache.hpp>
#include <nvwa_interfaces/msg/mustika_placement_evidence.hpp>
#include <nvwa_interfaces/msg/mustika_stage_status.hpp>
#include <nvwa_interfaces/msg/main_task_status.hpp>
#include <nvwa_interfaces/msg/localization_health.hpp>
#include <nvwa_common/material_recipe.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <Eigen/Geometry>
#include <cstring>
#include <memory>
#include <map>
#include <chrono>
using Image=sensor_msgs::msg::Image;
using Info=sensor_msgs::msg::CameraInfo;
using Detection=nvwa_interfaces::msg::MustikaDetection;
using Pose=nvwa_interfaces::msg::MustikaPose;
class MustikaNode final:public rclcpp::Node{
public:
  MustikaNode():Node("br_mustika_pose"){
    radius_=declare_parameter<double>("measured_radius_m",0.);
    scale_=declare_parameter<double>("depth_scale_16uc1_m",.001);
    age_=declare_parameter<double>("max_depth_skew_s",.020);
    if(!std::isfinite(radius_)||radius_<.03||radius_>.25||!std::isfinite(scale_)||scale_<=0||
       !std::isfinite(age_)||age_<0||age_>.020)throw std::invalid_argument("Measured radius and valid depth configuration required");
    enable_placement_=declare_parameter<bool>("enable_placement_evidence",false);
    if(enable_placement_){
      buffer_=std::make_shared<tf2_ros::Buffer>(get_clock());
      listener_=std::make_shared<tf2_ros::TransformListener>(*buffer_);
      placement_=create_publisher<Evidence>("/br/diagnostics/mustika_placement_evidence",10);
      selection_sub_=create_subscription<Selection>("/br/diagnostics/main_task_status",10,[this](Selection::ConstSharedPtr m){
        if(!fresh(m->header)||m->header.frame_id!="map"||!m->diagnostic_only||m->execution_authorized)return;
        if(m->phase=="INTERRUPTED"||m->phase=="INTERRUPTED_STOP_UNCONFIRMED"||m->phase=="FAULT_OR_INTERRUPTED"){
          faulted_=true;selection_.reset();stage_.reset();return;
        }
        if(m->phase!="SELECTED"||m->task!="COLLECT_MUSTIKA"||!m->automatic_plan||
           !m->sequence||!m->world_revision||m->sequence<=last_selection_)return;
        nvwa::MaterialRecipe recipe{m->task,m->identity,m->goal_id,m->rule_id,m->target_up_color,m->target_id,m->objects,m->source_item_ids,
          m->destination_id,{m->destination_min.x,m->destination_min.y,m->destination_min.z},
          {m->destination_max.x,m->destination_max.y,m->destination_max.z},m->radius_m,m->measured_destination};
        if(!nvwa::validMaterialRecipe(recipe)||std::abs(m->radius_m-radius_)>.005)return;
        last_selection_=m->sequence;selection_=m;
      });
      stage_sub_=create_subscription<Stage>("/br/diagnostics/mustika_stage",10,[this](Stage::ConstSharedPtr m){
        if(!fresh(m->header)||m->header.frame_id!="map"||!m->diagnostic_only||m->execution_authorized||
           ns(m->header.stamp)<=last_stage_stamp_)return;
        last_stage_stamp_=ns(m->header.stamp);stage_.reset();
        if(m->stage=="VERIFY"&&m->possession_known&&!m->holding&&m->mission_sequence&&m->stage_sequence)
          stage_=m;
      });
      health_sub_=create_subscription<Health>("/br/localization/health",10,[this](Health::ConstSharedPtr m){health_=m;health_receipt_=std::chrono::steady_clock::now();});
      fault_sub_=create_subscription<std_msgs::msg::String>("/br/mission/fault",10,[this](std_msgs::msg::String::ConstSharedPtr){
        faulted_=true;selection_.reset();stage_.reset();
      });
    }
    pub_=create_publisher<Pose>("/br/vision/mustika_pose",1);
    info_=create_subscription<Info>(declare_parameter<std::string>("camera_info_topic","/br/camera/color/camera_info"),rclcpp::SensorDataQoS(),[this](Info::ConstSharedPtr m){
      if(m->header.frame_id.empty())return;
      const auto it=cameras_.find(m->header.frame_id);
      if(it==cameras_.end()&&cameras_.size()>=16)return;
      if(it!=cameras_.end()){
        const auto& old=it->second;
        if(old->width!=m->width||old->height!=m->height||old->k!=m->k||old->d!=m->d||
           old->distortion_model!=m->distortion_model)cache_.eraseFrame(m->header.frame_id);
      }
      cameras_[m->header.frame_id]=m;
    });
    depth_=create_subscription<Image>(declare_parameter<std::string>("aligned_depth_topic","/br/camera/aligned_depth"),rclcpp::SensorDataQoS(),[this](Image::ConstSharedPtr m){
      if(m->header.stamp.sec<0||m->header.stamp.nanosec>=1000000000u)return;
      cache_.insert(m->header.frame_id,ns(m->header.stamp),m);
    });
    detections_=create_subscription<Detection>("/br/vision/mustika_detection",rclcpp::QoS(1).best_effort(),[this](Detection::ConstSharedPtr m){process(*m);});
    timer_=create_wall_timer(std::chrono::milliseconds(25),[this]{
      if(active_&&(std::chrono::duration<double>(std::chrono::steady_clock::now()-receipt_).count()>.2||
         now().nanoseconds()-last_ns_>200000000LL||now().nanoseconds()<last_ns_)){
        Pose out;out.header=last_header_;out.radius_m=radius_;out.reason="OBSERVATION_TIMEOUT";active_=false;pub_->publish(out);
      }
    });
  }
private:
  using Evidence=nvwa_interfaces::msg::MustikaPlacementEvidence;
  using Selection=nvwa_interfaces::msg::MainTaskStatus;
  using Stage=nvwa_interfaces::msg::MustikaStageStatus;
  using Health=nvwa_interfaces::msg::LocalizationHealth;
  bool fresh(const std_msgs::msg::Header& h){
    const auto t=ns(h.stamp),age=now().nanoseconds()-t;
    return h.stamp.sec>=0&&h.stamp.nanosec<1000000000u&&t>0&&age>=0&&age<=500000000LL;
  }
  // Diagnostic geometry only: the source ID is the frozen allocation, NOT a
  // visually observed identity. Real inventory/empty destination is not proven here.
  void publishPlacement(const Pose& pose,bool exact){
    if(!enable_placement_||faulted_||!selection_||!stage_)return;
    const auto& s=*stage_;const auto& p=*selection_;
    const auto t=ns(pose.header.stamp),started=ns(s.header.stamp);
    if(s.mission_sequence!=p.sequence||s.operation_id!=p.identity||s.destination_id!=p.destination_id||
       s.source_item_id!=p.source_item_ids.front()||started<ns(p.header.stamp)||t<=started||
       t-started>5000000000LL||!fresh(pose.header))return;
    Evidence out;out.header=pose.header;out.header.frame_id="map";out.first_evidence_header=out.header;
    out.mission_sequence=p.sequence;out.operation_id=p.identity;out.destination_id=p.destination_id;
    out.source_item_id=s.source_item_id;out.radius_m=radius_;out.confidence=pose.confidence;
    if(exact&&pose.valid&&health_&&fresh(health_->header)&&health_->header.frame_id=="map"&&
       std::abs(ns(health_->header.stamp)-t)<=250000000LL&&now().nanoseconds()-ns(health_->header.stamp)<=250000000LL&&
       std::chrono::duration<double>(std::chrono::steady_clock::now()-health_receipt_).count()<=.25&&
       health_->odom_valid&&health_->global_pose_valid&&std::isfinite(health_->position_std_m)&&
       health_->position_std_m>=0&&health_->position_std_m<=.05&&std::isfinite(health_->yaw_std_rad)&&
       health_->yaw_std_rad>=0&&health_->yaw_std_rad<=.0872664626){
      try{
        const auto tf=buffer_->lookupTransform("map",pose.header.frame_id,rclcpp::Time(pose.header.stamp));
        const auto& q=tf.transform.rotation;const auto& v=tf.transform.translation;
        Eigen::Quaterniond rot(q.w,q.x,q.y,q.z);
        const Eigen::Vector3d trans(v.x,v.y,v.z),center(pose.center_camera.x,pose.center_camera.y,pose.center_camera.z);
        if(rot.coeffs().allFinite()&&std::abs(rot.norm()-1.)<.001&&trans.allFinite()&&center.allFinite()){
          const Eigen::Vector3d c=rot.normalized()*center+trans;
          out.center_map.x=c.x();out.center_map.y=c.y();out.center_map.z=c.z();
          const Eigen::Vector3d lo(p.destination_min.x,p.destination_min.y,p.destination_min.z);
          const Eigen::Vector3d hi(p.destination_max.x,p.destination_max.y,p.destination_max.z);
          // Reserve the fit tolerance on top of the measured sphere radius.
          const double margin=std::max(radius_,p.radius_m)+.012;
          out.independently_verified=c.allFinite()&&(c.array()-margin>=lo.array()).all()&&(c.array()+margin<=hi.array()).all();
        }
      }catch(const tf2::TransformException&){}
    }
    placement_->publish(out);
  }
  static int64_t ns(const builtin_interfaces::msg::Time& s){return int64_t(s.sec)*1000000000LL+s.nanosec;}
  std::optional<nvwa::DepthFrame> decode(const Image& m){
    const size_t bytes=m.encoding=="32FC1"?4:m.encoding=="16UC1"?2:0;
    if(!bytes||m.is_bigendian||!m.width||!m.height||m.width>4096||m.height>4096||
       m.step<size_t(m.width)*bytes||m.data.size()<size_t(m.step)*m.height)return std::nullopt;
    nvwa::DepthFrame d;d.width=m.width;d.height=m.height;d.meters.resize(d.width*d.height);
    for(size_t y=0;y<d.height;++y)for(size_t x=0;x<d.width;++x){
      const auto* p=m.data.data()+y*m.step+x*bytes;float value=0;
      if(bytes==4)std::memcpy(&value,p,4);else{uint16_t u;std::memcpy(&u,p,2);value=u*scale_;}
      d.meters[y*d.width+x]=value;
    }
    return d;
  }
  void process(const Detection& m){
    if(m.header.frame_id.empty()||m.header.stamp.sec<0||m.header.stamp.nanosec>=1000000000u)return;
    const auto stamp=ns(m.header.stamp),lag=now().nanoseconds()-stamp;
    if(stamp<=0||lag<0||lag>200000000LL||(m.header.frame_id==last_header_.frame_id&&stamp<=last_ns_))return;
    last_ns_=stamp;last_header_=m.header;active_=false;
    Pose out;out.header=m.header;out.radius_m=radius_;out.confidence=m.confidence;
    auto reject=[&](const std::string& reason){out.reason=reason;pub_->publish(out);publishPlacement(out,false);};
    if(!m.valid||!std::isfinite(m.confidence)||m.confidence<.8||m.confidence>1){reject("NO_VALID_DETECTION");return;}
    const auto camera_it=cameras_.find(m.header.frame_id);
    const auto camera=camera_it==cameras_.end()?Info::ConstSharedPtr{}:camera_it->second;
    if(!camera||camera->width!=m.image_width||camera->height!=m.image_height||
       std::any_of(camera->d.begin(),camera->d.end(),[](double d){return !std::isfinite(d)||std::abs(d)>1e-9;})){
      reject("MATCHED_RECTIFIED_CAMERA_REQUIRED");return;
    }
    const auto* e=cache_.nearest(m.header.frame_id,stamp,int64_t(std::llround(age_*1e9)));
    if(!e||e->value->width!=m.image_width||e->value->height!=m.image_height){reject("NO_MATCHED_DEPTH");return;}
    const auto d=decode(*e->value);if(!d){reject("INVALID_DEPTH");return;}
    const nvwa::CameraIntrinsics K{camera->k[0],camera->k[4],camera->k[2],camera->k[5]};
    const auto r=nvwa::localizeMustika(*d,K,m.x1,m.y1,m.x2,m.y2,radius_);
    out.depth_skew_ms=(e->stamp_ns-stamp)*1e-6;out.surface_coverage=r.coverage;out.occlusion_ratio=r.occlusion;
    out.expected_samples=r.samples;out.matched_samples=r.matched;out.reason=r.reason;
    if(r.valid){
      out.center_camera.x=r.center.x();out.center_camera.y=r.center.y();out.center_camera.z=r.center.z();
      out.surface_rmse_m=r.rmse_m;out.information_condition=r.condition;out.valid=true;
      active_=true;receipt_=std::chrono::steady_clock::now();
    }
    pub_->publish(out);
    publishPlacement(out,e->stamp_ns==stamp);
  }
  bool enable_placement_=false,faulted_=false;
  uint64_t last_selection_=0;int64_t last_stage_stamp_=0;
  Selection::ConstSharedPtr selection_;Stage::ConstSharedPtr stage_;Health::ConstSharedPtr health_;
  std::chrono::steady_clock::time_point health_receipt_{};
  std::shared_ptr<tf2_ros::Buffer> buffer_;std::shared_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Publisher<Evidence>::SharedPtr placement_;
  rclcpp::Subscription<Selection>::SharedPtr selection_sub_;
  rclcpp::Subscription<Stage>::SharedPtr stage_sub_;
  rclcpp::Subscription<Health>::SharedPtr health_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr fault_sub_;
  double radius_,scale_,age_;bool active_=false;int64_t last_ns_=0;std_msgs::msg::Header last_header_;
  std::chrono::steady_clock::time_point receipt_{};
  nvwa::AcquisitionCache<Image::ConstSharedPtr> cache_{16};std::map<std::string,Info::ConstSharedPtr> cameras_;
  rclcpp::Publisher<Pose>::SharedPtr pub_;rclcpp::Subscription<Info>::SharedPtr info_;
  rclcpp::Subscription<Image>::SharedPtr depth_;rclcpp::Subscription<Detection>::SharedPtr detections_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char** argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<MustikaNode>());}catch(const std::exception& e){RCLCPP_FATAL(rclcpp::get_logger("br_mustika_pose"),"%s",e.what());rclcpp::shutdown();return 1;}rclcpp::shutdown();return 0;}
