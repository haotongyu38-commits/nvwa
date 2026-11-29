#include <rclcpp/rclcpp.hpp>
#include <nvwa_interfaces/msg/top_face_observation.hpp>
#include <nvwa_interfaces/msg/top_flip_plan.hpp>
#include <nvwa_interfaces/msg/cuboid_pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <nvwa_common/top_orientation.hpp>
#include <nvwa_common/top_color_evidence.hpp>
#include <nvwa_common/flip_grasp_geometry.hpp>
#include <nvwa_common/tower_tracks.hpp>
#include <nvwa_interfaces/msg/mission_directive.hpp>
#include <nvwa_interfaces/msg/tower_state.hpp>
#include <yaml-cpp/yaml.h>
#include <map>
#include <chrono>
#include <nvwa_common/flip_task_window.hpp>
#include <nvwa_common/repair_event_gate.hpp>
#include <nvwa_interfaces/msg/main_task_status.hpp>
#include <nvwa_interfaces/msg/mission_ack.hpp>
#include <std_msgs/msg/string.hpp>
#include <tuple>
#include <memory>
using Face=nvwa_interfaces::msg::TopFaceObservation;
using Pose=nvwa_interfaces::msg::CuboidPose;
using Plan=nvwa_interfaces::msg::TopFlipPlan;
using Color=nvwa::FaceColor;
class TopFlipNode final:public rclcpp::Node{
  using Key=std::tuple<std::string,int32_t,uint32_t,uint32_t>;
public:
  TopFlipNode():Node("br_top_flip"){
    verified_=declare_parameter<bool>("opposite_red_blue_split_model_verified",true);
    target_=declare_parameter<std::string>("target_up_color","RED_UP");
    if(target_!="RED_UP"&&target_!="BLUE_UP")throw std::invalid_argument("Invalid target color");
    const auto field=declare_parameter<std::string>("field_yaml","");
    if(!field.empty()){
      auto root=YAML::LoadFile(field);auto rows=root["tower_sites"];
      if(!root["frame_id"]||root["frame_id"].as<std::string>()!="map"||!rows||!rows.IsSequence()||rows.size()!=8)
        throw std::invalid_argument("Eight measured map-frame sites required");
      std::vector<nvwa::TowerSite> sites;
      for(const auto& row:rows){
        auto xyz=row["xyz_m"];
        if(!xyz||!xyz.IsSequence()||xyz.size()!=3)throw std::invalid_argument("Invalid site coordinates");
        nvwa::TowerSite s;s.id=row["id"].as<int>();
        s.xyz=Eigen::Vector3d(xyz[0].as<double>(),xyz[1].as<double>(),xyz[2].as<double>());
        s.association_radius_m=row["association_radius_m"]?row["association_radius_m"].as<double>():.65;
        if(!std::isfinite(s.association_radius_m))throw std::invalid_argument("Invalid radius");
        sites.push_back(s);
      }
      tracker_=std::make_unique<nvwa::SiteTowerTracker>(sites);
    }
    const auto grasp_path=declare_parameter<std::string>("grasp_yaml","");
    if(!grasp_path.empty())loadGrasp(grasp_path);
    refs_=create_subscription<nvwa_interfaces::msg::TowerState>("/br/tower/finished_reference",10,[this](nvwa_interfaces::msg::TowerState::ConstSharedPtr s){
      if(!s->verified||s->header.frame_id!="map"||s->tower_id<1||s->tower_id>8||s->site_id!=s->tower_id||s->state_version==0||
         !std::isfinite(s->confidence)||s->confidence<.8||s->confidence>1||
         (s->top_orientation!="RED_UP"&&s->top_orientation!="BLUE_UP"))return;
      auto it=references_.find(s->tower_id);
      if(it==references_.end()||s->state_version>it->second.state_version)references_[s->tower_id]=*s;
    });
    task_timeout_=declare_parameter<double>("repair_task_timeout_s",45.0);
    if(!std::isfinite(task_timeout_)||task_timeout_<=0)throw std::invalid_argument("Invalid task timeout");
    acks_=create_subscription<nvwa_interfaces::msg::MissionAck>("/br/mission/ack",10,[this](nvwa_interfaces::msg::MissionAck::ConstSharedPtr a){
      if(!bind_main_&&a->operation=="REPAIR_TOWER")window_.finish(a->sequence);
    });
    faults_=create_subscription<std_msgs::msg::String>("/br/mission/fault",10,[this](std_msgs::msg::String::ConstSharedPtr){window_.cancel();fault_latched_=true;});
    watchdog_=create_wall_timer(std::chrono::milliseconds(100),[this]{window_.expire(steadySeconds());});
    bind_main_=declare_parameter<bool>("bind_main_task",false);
    selection_=create_subscription<nvwa_interfaces::msg::MainTaskStatus>("/br/diagnostics/main_task_status",10,[this](nvwa_interfaces::msg::MainTaskStatus::ConstSharedPtr m){
      if(!bind_main_||fault_latched_||m->header.frame_id!="map"||!fresh(m->header)||!m->diagnostic_only||m->execution_authorized)return;
      if(m->phase=="INTERRUPTED"||m->phase=="INTERRUPTED_STOP_UNCONFIRMED"||m->phase=="FAULT_OR_INTERRUPTED"){window_.cancel();fault_latched_=true;return;}
      if(m->phase=="DONE"){window_.finish(m->sequence);return;}
      if(m->phase!="SELECTED"||m->task!="REPAIR_TOWER"||!m->automatic_plan||
         !nvwa::validRepairRecipe(m->target_id,m->reference_version,m->change_event_version,m->repair_action,m->identity,m->target_up_color))return;
      auto ref=references_.find(m->target_id);
      if(ref==references_.end()||ref->second.state_version!=m->reference_version||ref->second.top_orientation!=m->target_up_color)return;
      window_.expire(steadySeconds());
      window_.start({m->sequence,m->reference_version,m->target_id,m->identity,m->target_up_color},steadySeconds(),task_timeout_);
    });
    directives_=create_subscription<nvwa_interfaces::msg::MissionDirective>("/br/mission/directives",10,[this](nvwa_interfaces::msg::MissionDirective::ConstSharedPtr d){
      if(bind_main_||d->operation!="REPAIR_TOWER"||d->tower_id<1||d->tower_id>8||d->sequence==0||d->source_event_id.empty()||!fresh(d->header,false))return;
      if(fault_latched_)return;
      window_.expire(steadySeconds());
      auto ref=references_.find(d->tower_id);
      if(ref==references_.end())return;
      window_.start({d->sequence,ref->second.state_version,d->tower_id,d->source_event_id,ref->second.top_orientation},steadySeconds(),task_timeout_);
    });
    buffer_=std::make_shared<tf2_ros::Buffer>(get_clock());
    listener_=std::make_shared<tf2_ros::TransformListener>(*buffer_);
    pub_=create_publisher<Plan>("/br/vision/top_flip_candidates",10);
    poses_=create_subscription<Pose>("/br/vision/cuboid_poses",50,[this](Pose::ConstSharedPtr p){
      if(!fresh(p->header)||p->class_id!=2)return;
      auto k=key(p->header,p->detection_index);pose_cache_[k]=p;
      while(pose_cache_.size()>128)pose_cache_.erase(pose_cache_.begin());
      process(k);
    });
    faces_=create_subscription<Face>("/br/vision/top_face_observations",50,[this](Face::ConstSharedPtr f){
      if(!fresh(f->header)||f->class_id!=2)return;
      auto k=key(f->header,f->detection_index);face_cache_[k]=f;
      while(face_cache_.size()>128)face_cache_.erase(face_cache_.begin());
      process(k);
    });
  }
private:
  static Eigen::Vector3d xyz(const YAML::Node& n){
    if(!n||!n.IsSequence()||n.size()!=3)throw std::invalid_argument("Expected xyz vector");
    Eigen::Vector3d v(n[0].as<double>(),n[1].as<double>(),n[2].as<double>());
    if(!v.allFinite())throw std::invalid_argument("Nonfinite xyz");return v;
  }
  static nvwa::ClearanceBox box(const YAML::Node& n){
    nvwa::ClearanceBox b{xyz(n["min_xyz_m"]),xyz(n["max_xyz_m"])};
    if(!b.valid())throw std::invalid_argument("Invalid clearance box");return b;
  }
  void loadGrasp(const std::string& path){
    const auto root=YAML::LoadFile(path);
    if(root["frame_id"].as<std::string>()!="map")throw std::invalid_argument("Grasp config must use map");
    if(!root["measured_config"].as<bool>())return;
    if(!tracker_)throw std::invalid_argument("Measured grasp config needs field_yaml");
    const auto tool=root["tool"];
    auto scalar=[&](const char* key){
      const double x=tool[key].as<double>();
      if(!std::isfinite(x))throw std::invalid_argument("Nonfinite tool dimension");
      return x;
    };
    nvwa::FlipGraspConfig common;common.measured_config=true;
    common.min_jaw_opening_m=scalar("min_jaw_opening_m");
    common.max_jaw_opening_m=scalar("max_jaw_opening_m");
    common.jaw_approach_margin_m=scalar("jaw_approach_margin_m");
    common.rotating_envelope_radius_m=scalar("rotating_envelope_radius_m");
    common.clearance_m=scalar("clearance_m");common.max_lift_m=scalar("max_lift_m");
    const auto sites=root["sites"];
    if(!sites||!sites.IsSequence()||sites.size()!=8)throw std::invalid_argument("Eight grasp sites required");
    for(const auto& row:sites){
      const int id=row["id"].as<int>();
      if(id<1||id>8||grasp_configs_.count(id))throw std::invalid_argument("Invalid grasp site ID");
      auto c=common;c.support_z_m=row["support_z_m"].as<double>();
      if(!std::isfinite(c.support_z_m))throw std::invalid_argument("Invalid support height");
      c.workspace=box(row["workspace"]);
      const auto obstacles=row["obstacles"];
      if(!obstacles||!obstacles.IsSequence())throw std::invalid_argument("Explicit obstacle list required");
      for(const auto& obstacle:obstacles)c.obstacles.push_back(box(obstacle));
      grasp_configs_.emplace(id,std::move(c));
    }
  }
  template<class T> static void setXYZ(T& out,const Eigen::Vector3d& p){out.x=p.x();out.y=p.y();out.z=p.z();}
  static double steadySeconds(){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
  static Key key(const std_msgs::msg::Header& h,uint32_t i){return {h.frame_id,h.stamp.sec,h.stamp.nanosec,i};}
  bool fresh(const std_msgs::msg::Header& h,bool require_frame=true){
    if((require_frame&&h.frame_id.empty())||h.stamp.sec<0||h.stamp.nanosec>=1000000000u||
       (h.stamp.sec==0&&h.stamp.nanosec==0))return false;
    const double age=(now()-rclcpp::Time(h.stamp,get_clock()->get_clock_type())).seconds();
    return age>=-.05&&age<=.5;
  }
  static std::string name(Color c){
    return c==Color::Red?"RED_UP":c==Color::Blue?"BLUE_UP":c==Color::Mixed?"MIXED":"UNKNOWN";
  }
  void process(const Key& k){
    auto pi=pose_cache_.find(k);auto fi=face_cache_.find(k);
    if(pi==pose_cache_.end()||fi==face_cache_.end())return;
    auto p=pi->second;auto f=fi->second;pose_cache_.erase(pi);face_cache_.erase(fi);
    if(!fresh(p->header))return;
    Plan out;out.header=p->header;out.header.frame_id="map";
    out.source_camera_frame=p->header.frame_id;out.detection_index=p->detection_index;
    out.current_up_color="UNKNOWN";out.target_up_color=target_;out.execution_authorized=false;
    auto reject=[&](const std::string& why){out.reason=why;pub_->publish(out);};
    if(!verified_){reject("COLOR_MODEL_NOT_APPROVED");return;}
    if(!p->pose_valid||!p->depth_surface_evaluated||!p->depth_surface_supported||
       p->depth_expected_samples<30||!std::isfinite(p->depth_surface_coverage)||p->depth_surface_coverage<.8||
       p->depth_surface_coverage>1||!std::isfinite(p->depth_occlusion_ratio)||p->depth_occlusion_ratio<0||
       p->depth_occlusion_ratio>.05||!std::isfinite(p->reprojection_rmse_px)||
       p->reprojection_rmse_px<0||p->reprojection_rmse_px>4){reject("POSE_EVIDENCE_INSUFFICIENT");return;}
    const auto& a=p->pose.pose;const auto& b=f->camera_pose.pose;
    const Eigen::Vector3d pa(a.position.x,a.position.y,a.position.z),pb(b.position.x,b.position.y,b.position.z);
    const Eigen::Quaterniond qa(a.orientation.w,a.orientation.x,a.orientation.y,a.orientation.z),qb(b.orientation.w,b.orientation.x,b.orientation.y,b.orientation.z);
    if(!pa.allFinite()||!pb.allFinite()||!qa.coeffs().allFinite()||!qb.coeffs().allFinite()||
       std::abs(qa.norm()-1)>.05||std::abs(qb.norm()-1)>.05||(pa-pb).norm()>=.001||
       std::abs(qa.normalized().dot(qb.normalized()))<=.99999){reject("FACE_POSE_MISMATCH");return;}
    std::vector<nvwa::FaceColorObservation> obs;
    for(int i=0;i<6;++i){
      if(!(p->depth_face_supported_mask&(1u<<i))||p->depth_face_expected_samples[i]<30||
         !std::isfinite(p->depth_face_coverage[i])||p->depth_face_coverage[i]<.8||
         p->depth_face_coverage[i]>1||!std::isfinite(p->depth_face_occlusion_ratio[i])||
         p->depth_face_occlusion_ratio[i]<0||p->depth_face_occlusion_ratio[i]>.05)continue;
      if(!std::isfinite(f->face_confidences[i])||f->face_confidences[i]<.85||f->face_confidences[i]>1)continue;
      const auto& s=f->face_colors[i];
      Color c=s=="RED"?Color::Red:s=="BLUE"?Color::Blue:s=="MIXED"?Color::Mixed:Color::Unknown;
      if(c!=Color::Unknown)obs.push_back({i,c,c==Color::Mixed?f->mixed_red_direction_faces[i]:-1});
    }
    if(obs.empty()){reject("NO_RELIABLE_FACE");return;}
    const auto h=nvwa::redFaceHypotheses(obs);
    if(h.size()!=1||f->red_face_hypotheses.size()!=1||h.front()!=f->red_face_hypotheses.front()){
      reject("AMBIGUOUS_OR_CONFLICTING_PHYSICAL_FACE");return;
    }
    geometry_msgs::msg::PoseStamped in,mapped;in.header=p->header;in.pose=p->pose.pose;
    const auto& iq=in.pose.orientation;
    Eigen::Quaterniond input_q(iq.w,iq.x,iq.y,iq.z);
    if(!input_q.coeffs().allFinite()||std::abs(input_q.norm()-1)>.05){reject("INVALID_POSE");return;}
    try{mapped=buffer_->transform(in,"map",tf2::durationFromSec(.02));}
    catch(const tf2::TransformException&){reject("MAP_TF_UNAVAILABLE");return;}
    const auto& q=mapped.pose.orientation;const auto& t=mapped.pose.position;
    Eigen::Quaterniond rot(q.w,q.x,q.y,q.z);
    Eigen::Vector3d origin(t.x,t.y,t.z);
    if(!rot.coeffs().allFinite()||std::abs(rot.norm()-1)>.05||!origin.allFinite()){
      reject("INVALID_MAP_POSE");return;
    }
    Eigen::Matrix3d R=rot.normalized().toRotationMatrix();
    out.current_object_pose_map=mapped.pose;
    if(tracker_){
      const auto site=tracker_->siteFor(origin+R*Eigen::Vector3d(0,0,.1));
      if(!site){reject("AMBIGUOUS_TOWER_SITE");return;}
      out.tower_id=*site;
    }
    window_.expire(steadySeconds());
    if(fault_latched_){reject("MISSION_FAULT_LATCHED");return;}
    const auto& active=window_.active();
    if(active&&active->tower_id==out.tower_id){
      auto ref=references_.find(out.tower_id);
      if(ref==references_.end()||ref->second.state_version!=active->reference_version){
        window_.cancel();reject("FINISHED_REFERENCE_CHANGED");return;
      }
      out.mission_sequence=active->sequence;out.operation_id=active->operation_id;
      out.reference_version=active->reference_version;out.target_up_color=active->target_color;
    }
    out.current_up_color=name(nvwa::inferredUpColor(R,h));
    const auto plans=nvwa::planTopFlip(R,h,out.target_up_color=="RED_UP"?Color::Red:Color::Blue);
    if(plans.empty()){reject("NO_GEOMETRIC_PLAN");return;}
    const Eigen::Vector3d half(0,0,.1);
    const Eigen::Vector3d center=origin+R*half;
    for(const auto& candidate:plans){
      nvwa_interfaces::msg::TopFlipCandidate c;
      c.axis_map.x=candidate.axis_map.x();c.axis_map.y=candidate.axis_map.y();c.axis_map.z=candidate.axis_map.z();
      c.angle_rad=candidate.angle_rad;
      Eigen::Matrix3d goal=R;
      if(candidate.angle_rad>1e-7)goal=Eigen::AngleAxisd(candidate.angle_rad,candidate.axis_map)*R;
      Eigen::Vector3d position=center-goal*half;
      Eigen::Quaterniond g(goal);
      c.target_object_pose_map.position.x=position.x();c.target_object_pose_map.position.y=position.y();c.target_object_pose_map.position.z=position.z();
      c.target_object_pose_map.orientation.x=g.x();c.target_object_pose_map.orientation.y=g.y();
      c.target_object_pose_map.orientation.z=g.z();c.target_object_pose_map.orientation.w=g.w();
      c.static_grasp_screen_reason="UNVERIFIED_CONFIGURATION";
      if(candidate.angle_rad<=1e-7)c.static_grasp_screen_reason="NO_FLIP_REQUIRED";
      else if(auto config=grasp_configs_.find(out.tower_id);config!=grasp_configs_.end()){
        Eigen::Isometry3d object=Eigen::Isometry3d::Identity();
        object.linear()=R;object.translation()=origin;
        const auto gcheck=nvwa::screenFlipGrasp(object,candidate,config->second);
        c.static_grasp_screen_passed=gcheck.feasible;c.static_grasp_screen_reason=gcheck.reason;
        if(gcheck.feasible){
          setXYZ(c.jaw_axis_map,gcheck.jaw_axis_map);
          setXYZ(c.contact_a_map,gcheck.contact_a_map);setXYZ(c.contact_b_map,gcheck.contact_b_map);
          setXYZ(c.rotation_center_map,gcheck.rotation_center_map);
          c.jaw_opening_m=gcheck.jaw_opening_m;c.required_lift_m=gcheck.required_lift_m;
        }
      }
      out.candidates.push_back(c);
    }
    out.geometry_valid=true;out.reason="GEOMETRIC_CANDIDATES_ONLY";pub_->publish(out);
  }
  std::unique_ptr<nvwa::SiteTowerTracker> tracker_;
  std::map<int,nvwa::FlipGraspConfig> grasp_configs_;
  std::map<int,nvwa_interfaces::msg::TowerState> references_;
  nvwa::FlipTaskWindow window_;
  bool bind_main_=false;
  rclcpp::Subscription<nvwa_interfaces::msg::MainTaskStatus>::SharedPtr selection_;
  double task_timeout_=45.;bool fault_latched_=false;
  rclcpp::Subscription<nvwa_interfaces::msg::MissionAck>::SharedPtr acks_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr faults_;
  rclcpp::TimerBase::SharedPtr watchdog_;
  rclcpp::Subscription<nvwa_interfaces::msg::TowerState>::SharedPtr refs_;
  rclcpp::Subscription<nvwa_interfaces::msg::MissionDirective>::SharedPtr directives_;
  bool verified_=false;std::string target_;
  std::map<Key,Pose::ConstSharedPtr> pose_cache_;
  std::map<Key,Face::ConstSharedPtr> face_cache_;
  std::shared_ptr<tf2_ros::Buffer> buffer_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Publisher<Plan>::SharedPtr pub_;
  rclcpp::Subscription<Pose>::SharedPtr poses_;
  rclcpp::Subscription<Face>::SharedPtr faces_;
};
int main(int argc,char** argv){
  rclcpp::init(argc,argv);
  try{rclcpp::spin(std::make_shared<TopFlipNode>());}
  catch(const std::exception& e){RCLCPP_FATAL(rclcpp::get_logger("br_top_flip"),"%s",e.what());rclcpp::shutdown();return 1;}
  rclcpp::shutdown();return 0;
}
