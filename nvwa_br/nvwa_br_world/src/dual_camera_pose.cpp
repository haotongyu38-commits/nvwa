#include <rclcpp/rclcpp.hpp>
#include <nvwa_interfaces/msg/cuboid_pose.hpp>
#include <nvwa_interfaces/msg/dual_camera_pose.hpp>
#include <nvwa_interfaces/msg/localization_health.hpp>
#include <nvwa_common/multi_camera_pose.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <map>
#include <set>
#include <memory>
#include <chrono>
#include <cstdlib>
#include <iterator>
using Pose=nvwa_interfaces::msg::CuboidPose;
using Output=nvwa_interfaces::msg::DualCameraPose;
using Health=nvwa_interfaces::msg::LocalizationHealth;
class DualCamera final:public rclcpp::Node{
  struct Item {Pose msg;nvwa::CameraCubeEvidence evidence;};
  struct Frame {uint32_t expected=0;bool invalid=false;std::map<uint32_t,Item> items;};
public:
  DualCamera():Node("br_dual_camera_pose"){
    frames_[0]=declare_parameter<std::string>("camera_a_frame","");
    frames_[1]=declare_parameter<std::string>("camera_b_frame","");
    if(frames_[0].empty()||frames_[1].empty()||frames_[0]==frames_[1])throw std::invalid_argument("Two distinct measured camera frames required");
    buffer_=std::make_shared<tf2_ros::Buffer>(get_clock());
    listener_=std::make_shared<tf2_ros::TransformListener>(*buffer_);
    pub_=create_publisher<Output>("/br/diagnostics/dual_camera_pose",10);
    health_=create_subscription<Health>("/br/localization/health",10,[this](Health::ConstSharedPtr m){health_value_=m;});
    subs_[0]=create_subscription<Pose>("/br/dual/a/cuboid_poses",50,[this](Pose::ConstSharedPtr m){receive(0,*m);});
    subs_[1]=create_subscription<Pose>("/br/dual/b/cuboid_poses",50,[this](Pose::ConstSharedPtr m){receive(1,*m);});
    timer_=create_wall_timer(std::chrono::milliseconds(20),[this]{flush();});
  }
private:
  static int64_t ns(const builtin_interfaces::msg::Time& t){
    if(t.sec<0||t.nanosec>=1000000000u)return -1;
    return int64_t(t.sec)*1000000000LL+t.nanosec;
  }
  bool healthy(){
    if(!health_value_||health_value_->header.frame_id!="map"||!health_value_->odom_valid||!health_value_->global_pose_valid)return false;
    const auto t=ns(health_value_->header.stamp),age=now().nanoseconds()-t;
    return t>0&&age>=0&&age<=500000000LL;
  }
  std::optional<Eigen::Isometry3d> tf(const std::string& frame,int64_t stamp){
    try{
      const auto t=buffer_->lookupTransform("map",frame,rclcpp::Time(stamp,get_clock()->get_clock_type()),rclcpp::Duration::from_seconds(.02));
      const auto& p=t.transform.translation;const auto& q=t.transform.rotation;
      Eigen::Quaterniond r(q.w,q.x,q.y,q.z);Eigen::Vector3d xyz(p.x,p.y,p.z);
      if(!xyz.allFinite()||!r.coeffs().allFinite()||std::abs(r.norm()-1)>.01)return std::nullopt;
      Eigen::Isometry3d out=Eigen::Isometry3d::Identity();out.linear()=r.normalized().toRotationMatrix();out.translation()=xyz;return out;
    }catch(const tf2::TransformException&){return std::nullopt;}
  }
  void receive(int cam,const Pose& m){
    if(!healthy()){groups_[0].clear();groups_[1].clear();return;}
    const auto stamp=ns(m.header.stamp),age=now().nanoseconds()-stamp;
    if(m.header.frame_id!=frames_[cam]||stamp<=last_closed_[cam]||stamp<=0||age<0||age>500000000LL)return;
    auto& gs=groups_[cam];if(!gs.count(stamp)&&gs.size()>=8){last_closed_[cam]=std::max(last_closed_[cam],gs.begin()->first);gs.erase(gs.begin());}
    if(stamp<=last_closed_[cam])return;
    auto& group=gs[stamp];
    if(group.invalid)return;
    if(!m.frame_detection_count||m.frame_detection_count>32||m.detection_index>=m.frame_detection_count||
       (group.expected&&group.expected!=m.frame_detection_count)||group.items.count(m.detection_index)){group.invalid=true;return;}
    group.expected=m.frame_detection_count;
    if(!m.pose_valid||m.class_id>2||!m.rectified_evidence||!m.depth_frame_matched||!m.depth_surface_supported||
       m.quality!="GEOMETRIC_FUSION"||!m.measured_corner_mask||
       !std::isfinite(m.detection_confidence)||m.detection_confidence<.8||m.detection_confidence>1||
       !std::isfinite(m.reprojection_rmse_px)||m.reprojection_rmse_px<0||m.reprojection_rmse_px>3||
       !std::isfinite(m.depth_time_offset_ms)||std::abs(m.depth_time_offset_ms)>20){group.invalid=true;return;}
    const auto depth_stamp=ns(m.depth_acquisition_header.stamp);
    if(m.depth_acquisition_header.frame_id!=m.header.frame_id||depth_stamp<=0||std::llabs(depth_stamp-stamp)>20000000LL){group.invalid=true;return;}
    const auto T=tf(m.header.frame_id,stamp),D=tf(m.header.frame_id,depth_stamp);
    if(!T||!D){group.invalid=true;return;}
    const auto& q=m.pose.pose.orientation;const auto& p=m.pose.pose.position;
    Eigen::Quaterniond r(q.w,q.x,q.y,q.z);Eigen::Vector3d xyz(p.x,p.y,p.z);
    if(!xyz.allFinite()||!r.coeffs().allFinite()||std::abs(r.norm()-1)>.01){group.invalid=true;return;}
    Eigen::Isometry3d local=Eigen::Isometry3d::Identity();local.linear()=r.normalized().toRotationMatrix();local.translation()=xyz;
    Item item;item.msg=m;auto& v=item.evidence;
    v.map_camera=*T;v.map_object=*T*local;v.K={m.rectified_intrinsics[0],m.rectified_intrinsics[1],m.rectified_intrinsics[2],m.rectified_intrinsics[3]};
    if(!v.K.valid()){group.invalid=true;return;}
    int measured=0;
    for(int j=0;j<8;++j){
      if(m.evidence_keypoint_mask&(1u<<j)){
        v.pixels[j]=Eigen::Vector2d(m.evidence_pixels[j].x,m.evidence_pixels[j].y);
        v.confidence[j]=m.evidence_confidence[j];
      }
      if(m.measured_corner_mask&(1u<<j)){
        const auto& a=m.measured_corners_camera[j];v.measured_map[j]=*D*Eigen::Vector3d(a.x,a.y,a.z);++measured;
      }
    }
    if(measured!=m.measured_3d_corner_count){group.invalid=true;return;}
    group.items.emplace(m.detection_index,std::move(item));
  }
  static bool complete(const Frame& f){return !f.invalid&&f.expected&&f.items.size()==f.expected;}
  void flush(){
    if(!healthy()){groups_[0].clear();groups_[1].clear();return;}
    const auto now_ns=now().nanoseconds();
    for(int i=0;i<2;++i)for(auto it=groups_[i].begin();it!=groups_[i].end();){
      if(now_ns-it->first>500000000LL||it->first>now_ns){last_closed_[i]=std::max(last_closed_[i],it->first);it=groups_[i].erase(it);}else ++it;
    }
    for(auto it=groups_[0].begin();it!=groups_[0].end();++it){
      if(!complete(it->second))continue;
      auto match=groups_[1].end();int matches=0;
      for(auto jt=groups_[1].begin();jt!=groups_[1].end();++jt)
        if(complete(jt->second)&&std::llabs(jt->first-it->first)<=20000000LL){match=jt;++matches;}
      if(matches!=1)continue;
      // Require a unique reverse time association too.
      int reverse=0;for(const auto& v:groups_[0])if(complete(v.second)&&std::llabs(v.first-match->first)<=20000000LL)++reverse;
      if(reverse!=1)continue;
      pair(it->second,match->second);
      last_closed_[0]=std::max(last_closed_[0],it->first);last_closed_[1]=std::max(last_closed_[1],match->first);
      groups_[1].erase(groups_[1].begin(),std::next(match));groups_[0].erase(groups_[0].begin(),std::next(it));return;
    }
  }
  void pair(const Frame& a,const Frame& b){
    for(const auto& [id,item]:a.items){
      const double edge=item.msg.class_id==2?.2:.35;
      auto compatible=[&](const Item& x,const Item& y){
        return x.msg.class_id==y.msg.class_id&&nvwa::equivalentCubeGeometry(x.evidence.map_object,y.evidence.map_object,edge,.04);
      };
      const Item* other=nullptr;int count=0;
      for(const auto& [j,v]:b.items)if(compatible(item,v)){other=&v;++count;}
      if(count!=1)continue;
      int reverse=0;for(const auto& [j,v]:a.items)if(compatible(v,*other))++reverse;
      if(reverse!=1)continue;
      const auto fit=nvwa::jointCubePose({item.evidence,other->evidence},edge);
      if(!fit.valid)continue;
      Output out;out.header.frame_id="map";
      out.header.stamp=ns(item.msg.header.stamp)>ns(other->msg.header.stamp)?item.msg.header.stamp:other->msg.header.stamp;
      out.camera_a_header=item.msg.header;out.camera_b_header=other->msg.header;
      out.camera_a_detection_index=id;out.camera_b_detection_index=other->msg.detection_index;
      out.class_id=item.msg.class_id;out.valid=true;out.diagnostic_only=true;out.reason="JOINT_RGBD_CANDIDATE";
      const auto p=fit.map_object.translation();const Eigen::Quaterniond q(fit.map_object.linear());
      out.pose_map.position.x=p.x();out.pose_map.position.y=p.y();out.pose_map.position.z=p.z();
      out.pose_map.orientation.x=q.x();out.pose_map.orientation.y=q.y();out.pose_map.orientation.z=q.z();out.pose_map.orientation.w=q.w();
      for(int i=0;i<2;++i){out.reprojection_rmse_px[i]=fit.pixel_rmse[i];out.measured_corner_rmse_m[i]=fit.corner_rmse[i];out.measured_corner_count[i]=fit.corner_count[i];}
      out.distinct_measured_corner_count=fit.distinct_measured_corners;out.information_condition=fit.condition;
      pub_->publish(out);
    }
  }
  std::array<std::string,2> frames_;std::array<std::map<int64_t,Frame>,2> groups_;
  std::array<int64_t,2> last_closed_{};
  std::shared_ptr<tf2_ros::Buffer> buffer_;std::shared_ptr<tf2_ros::TransformListener> listener_;
  Health::ConstSharedPtr health_value_;rclcpp::Subscription<Health>::SharedPtr health_;
  std::array<rclcpp::Subscription<Pose>::SharedPtr,2> subs_;rclcpp::Publisher<Output>::SharedPtr pub_;rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char** argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<DualCamera>());}catch(const std::exception& e){RCLCPP_FATAL(rclcpp::get_logger("br_dual_camera_pose"),"%s",e.what());rclcpp::shutdown();return 1;}rclcpp::shutdown();}
