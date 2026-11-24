#include <rclcpp/rclcpp.hpp>
#include <nvwa_interfaces/msg/tower_build_target.hpp>
#include <nvwa_interfaces/msg/tower_build_completion.hpp>
#include <nvwa_interfaces/msg/tower_verification_evidence.hpp>
#include <nvwa_interfaces/msg/tower_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <nvwa_common/build_reference_window.hpp>
#include <nvwa_common/tower_journal.hpp>
#include <yaml-cpp/yaml.h>
#include <chrono>
#include <filesystem>
#include <limits>
#include <memory>
using Target=nvwa_interfaces::msg::TowerBuildTarget;
using Completion=nvwa_interfaces::msg::TowerBuildCompletion;
using Evidence=nvwa_interfaces::msg::TowerVerificationEvidence;
using State=nvwa_interfaces::msg::TowerState;
class ReferenceBuilder final:public rclcpp::Node{
public:
  ReferenceBuilder():Node("br_finished_reference_builder"),
    window_(rules(declare_parameter<std::string>("rules_yaml",""))){
    publish_enabled_=declare_parameter<bool>("enable_reference_publication",false);
    timeout_=declare_parameter<double>("build_timeout_s",60.);
    if(!std::isfinite(timeout_)||timeout_<=0)throw std::invalid_argument("Invalid build timeout");
    const auto path=declare_parameter<std::string>("reference_store_path","");
    if(publish_enabled_){
      if(path.empty())throw std::invalid_argument("Dedicated persistent reference_store_path required");
      journal_=std::make_unique<nvwa::TowerJournal>(path);
      if(std::filesystem::exists(path)&&!journal_->load())throw std::runtime_error("Reference store corrupt: refusing new versions");
    }
    out_=create_publisher<State>("/br/tower/finished_reference",10);
    status_=create_publisher<std_msgs::msg::String>("/br/tower/reference_builder_status",10);
    targets_=create_subscription<Target>("/br/mission/build_target",10,[this](Target::ConstSharedPtr m){target(*m);});
    completions_=create_subscription<Completion>("/br/controller/build_completion",10,[this](Completion::ConstSharedPtr m){completion(*m);});
    vision_=create_subscription<Evidence>("/br/world/tower_verification_evidence",10,[this](Evidence::ConstSharedPtr m){observe(*m);});
    faults_=create_subscription<std_msgs::msg::String>("/br/mission/fault",10,[this](std_msgs::msg::String::ConstSharedPtr){fault_latched_=true;window_.cancel();report("MISSION_FAULT");});
    timer_=create_wall_timer(std::chrono::milliseconds(50),[this]{
      auto before=window_.phase();window_.tick(now().seconds(),steady());
      if(before!=window_.phase()&&window_.phase()==nvwa::BuildReferencePhase::Fault)report("REFERENCE_WINDOW_EXPIRED");
    });
    report(publish_enabled_?"REFERENCE_PUBLICATION_ENABLED":"SHADOW_ONLY");
  }
private:
  static nvwa::TowerRulebook rules(const std::string& path){
    if(path.empty())throw std::invalid_argument("Approved rules_yaml required");
    const auto root=YAML::LoadFile(path);
    if(!root["approved"]||!root["approved"].as<bool>()||!root["source_document"]||
       root["source_document"].as<std::string>().empty()||!root["source_revision"]||
       root["source_revision"].as<std::string>().empty())throw std::invalid_argument("Unapproved rulebook");
    nvwa::TowerRulebook r(true);
    if(!root["rules"].IsSequence()||!root["rules"].size())throw std::invalid_argument("No rules");
    for(const auto& row:root["rules"]){
      nvwa::TowerRule rule;rule.id=row["id"].as<std::string>();
      for(const auto& layer:row["layers_bottom_to_top"])rule.layers.push_back(layer.as<std::string>());
      if(row["allowed_top_directions"])for(const auto& dir:row["allowed_top_directions"])rule.allowed_top_directions.insert(dir.as<std::string>());
      r.add(std::move(rule));
    }
    return r;
  }
  static double steady(){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
  static double stamp(const std_msgs::msg::Header& h){
    if(h.stamp.sec<0||h.stamp.nanosec>=1000000000u)return -1;
    return h.stamp.sec+h.stamp.nanosec*1e-9;
  }
  bool fresh(const std_msgs::msg::Header& h){const double t=stamp(h),n=now().seconds();return t>0&&t<=n&&n-t<=.5;}
  void report(const std::string& text){std_msgs::msg::String s;s.data=text;status_->publish(s);}
  void target(const Target& m){
    if(fault_latched_||!fresh(m.header)||m.header.frame_id!="map")return;
    const auto& a=window_.target();
    if(m.cancel){
      if(m.mission_sequence==a.sequence&&m.site_id==a.site&&m.operation_id==a.operation_id){window_.cancel();report("BUILD_CANCELLED");}
      return;
    }
    nvwa::BuildTarget t{m.mission_sequence,m.site_id,m.operation_id,m.rule_id,m.target_up_color,m.target_layers_bottom_to_top};
    if(window_.start(t,now().seconds(),steady(),timeout_))report("WAITING_REAL_BUILD_COMPLETION");
  }
  void completion(const Completion& m){
    if(!fresh(m.header))return;
    nvwa::BuildCompletion c{m.mission_sequence,m.site_id,m.operation_id,stamp(m.header),
      m.controller_healthy,m.command_received,m.operation_completed,m.physical_result_verified,m.actuator_stopped};
    if(window_.completion(c,now().seconds(),steady()))report("WAITING_POST_ACTION_VISION");
    else if(window_.phase()==nvwa::BuildReferencePhase::Fault)report("CONTROLLER_FAULT");
  }
  void observe(const Evidence& m){
    const auto& s=m.state;
    if(fault_latched_||m.header.frame_id!="map"||s.header.frame_id!="map"||s.site_id!=s.tower_id||
       !fresh(m.header)||stamp(s.header)!=stamp(m.header))return;
    const auto& p=s.observed_pose.pose.position;const auto& q=s.observed_pose.pose.orientation;
    const double norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
    bool pose_ok=std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z)&&std::isfinite(norm)&&std::abs(norm-1)<.1;
    const bool evidence_ok=m.evidence_source=="task_exterior_v2"&&m.all_layers_visible&&m.geometry_consistent&&
      m.coordinate_frame_verified&&m.top_semantics_verified&&m.occlusion_free&&
      std::isfinite(m.reprojection_rmse_px)&&m.reprojection_rmse_px>=0&&m.reprojection_rmse_px<=3&&
      m.first_evidence_header.frame_id=="map";
    nvwa::BuildObservation o{s.site_id,stamp(m.header),s.confidence,s.top_orientation,s.layers_bottom_to_top,
      evidence_ok,pose_ok,stamp(m.first_evidence_header)};
    if(!window_.observe(o,now().seconds(),steady()))return;
    if(!publish_enabled_){report("READY_SHADOW_ONLY");window_.consume();return;}
    const auto& t=window_.target();
    uint64_t version=1;
    const auto old=journal_->entries().find(t.site);
    if(old!=journal_->entries().end()){
      if(old->second.version==std::numeric_limits<uint64_t>::max()){window_.cancel();report("VERSION_EXHAUSTED");return;}
      version=old->second.version+1;
    }
    State ref=s;ref.verified=true;ref.state_version=version;
    ref.build_mission_sequence=t.sequence;ref.build_operation_id=t.operation_id;
    nvwa::JournalTower record;record.site=t.site;record.version=version;record.stamp=o.stamp;record.confidence=o.confidence;record.top=o.top;record.layers=o.layers;
    try{
      if(!journal_->record(record)){window_.cancel();report("REFERENCE_STORE_REJECTED");return;}
      out_->publish(ref);window_.consume();report("REFERENCE_COMMITTED");
    }catch(const std::exception& e){window_.cancel();report("REFERENCE_STORE_FAILED");RCLCPP_ERROR(get_logger(),"%s",e.what());}
  }
  nvwa::BuildReferenceWindow window_;
  std::unique_ptr<nvwa::TowerJournal> journal_;
  bool publish_enabled_=false,fault_latched_=false;double timeout_=60.;
  rclcpp::Publisher<State>::SharedPtr out_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Subscription<Target>::SharedPtr targets_;
  rclcpp::Subscription<Completion>::SharedPtr completions_;
  rclcpp::Subscription<Evidence>::SharedPtr vision_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr faults_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char** argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<ReferenceBuilder>());}catch(const std::exception& e){RCLCPP_FATAL(rclcpp::get_logger("br_finished_reference_builder"),"%s",e.what());rclcpp::shutdown();return 1;}rclcpp::shutdown();return 0;}
