#include <rclcpp/rclcpp.hpp>
#include <nvwa_interfaces/msg/eight_tower_world.hpp>
#include <nvwa_interfaces/msg/mission_candidate_batch.hpp>
#include <nvwa_interfaces/msg/localization_health.hpp>
#include <nvwa_common/repair_opportunity.hpp>
#include <chrono>
#include <memory>
#include <set>
using World=nvwa_interfaces::msg::EightTowerWorld;
using Batch=nvwa_interfaces::msg::MissionCandidateBatch;
using Health=nvwa_interfaces::msg::LocalizationHealth;
using Tower=nvwa_interfaces::msg::TowerState;
namespace {
double stamp(const std_msgs::msg::Header& h){return double(h.stamp.sec)+h.stamp.nanosec*1e-9;}
bool fresh(const std_msgs::msg::Header& h,double now,double ttl=.5){
  return h.stamp.sec>=0&&h.stamp.nanosec<1000000000u&&stamp(h)>0&&now>=stamp(h)&&now-stamp(h)<=ttl;
}
nvwa::TowerFact fact(const Tower& t){
  return {t.tower_id,t.site_id,t.state_version,stamp(t.header),t.confidence,t.top_orientation,t.layers_bottom_to_top,t.verified};
}
}
class CandidateGate final:public rclcpp::Node{
public:
  CandidateGate():Node("br_mission_candidate_gate"){
    enabled_=declare_parameter<bool>("enable_shadow",false);
    pub_=create_publisher<Batch>("/br/diagnostics/mission_candidates",10);
    world_=create_subscription<World>("/br/world/eight_towers",10,[this](World::ConstSharedPtr m){
      if(m->header.frame_id!="map"||!fresh(m->header,now().seconds()))return;
      if(snapshot_&&(stamp(m->header)<=stamp(snapshot_->header)||m->world_revision<snapshot_->world_revision))return;
      snapshot_=m;
    });
    health_=create_subscription<Health>("/br/localization/health",10,[this](Health::ConstSharedPtr m){health_snapshot_=m;});
    estimates_=create_subscription<Batch>("/br/diagnostics/mission_estimates",10,[this](Batch::ConstSharedPtr m){process(*m);});
  }
private:
  void process(const Batch& in){
    const double t=now().seconds();
    if(!enabled_||in.header.frame_id!="map"||!fresh(in.header,t)||stamp(in.header)<=last_estimate_||
       in.candidates.size()>64||!in.approved_inputs||!in.safe_to_start||
       !snapshot_||!fresh(snapshot_->header,t)||!in.world_revision||in.world_revision!=snapshot_->world_revision||
       !health_snapshot_||!fresh(health_snapshot_->header,t)||!health_snapshot_->odom_valid||!health_snapshot_->global_pose_valid||
       !std::isfinite(in.remaining_s)||!std::isfinite(in.reserve_s)||in.reserve_s<0)return;
    last_estimate_=stamp(in.header);
    Batch out=in;out.header.stamp=now();out.remaining_s-=t-stamp(in.header);out.candidates.clear();
    if(out.remaining_s<=out.reserve_s)return;
    std::set<std::string> seen;
    for(const auto& m:in.candidates){
      if(!seen.insert(m.identity).second)return;
      // Only repair opportunities are integrated here. Build/transfer/ball
      // require their own inventory, destination and task evidence producers.
      if(m.task!="REPAIR_TOWER"||m.target_id<1||m.target_id>8)continue;
      const auto i=size_t(m.target_id-1);const auto& w=*snapshot_;
      if(!w.reference_exists[i]||w.observed[i].header.frame_id!="map"||
         w.finished_reference[i].header.frame_id!="map"||!fresh(w.observed[i].header,t,1.5))continue;
      nvwa::RepairOpportunity o{fact(w.finished_reference[i]),fact(w.observed[i]),
        w.change_event_version[i],w.observed_fresh[i],w.unresolved_change[i]};
      nvwa::MissionCandidate e{m.task,m.identity,m.target_id,m.expected_score,m.success_probability,m.travel_s,m.operation_s,
        m.legal,m.evidence_fresh,m.reachable,m.hardware_ready};
      auto c=nvwa::bindRepairOpportunity(o,e);
      if(c&&nvwa::rankMission({*c},out.remaining_s,out.reserve_s,true,true))out.candidates.push_back(m);
    }
    pub_->publish(out);
  }
  bool enabled_=false;double last_estimate_=0;
  World::ConstSharedPtr snapshot_;Health::ConstSharedPtr health_snapshot_;
  rclcpp::Publisher<Batch>::SharedPtr pub_;
  rclcpp::Subscription<World>::SharedPtr world_;
  rclcpp::Subscription<Health>::SharedPtr health_;
  rclcpp::Subscription<Batch>::SharedPtr estimates_;
};
int main(int argc,char** argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<CandidateGate>());rclcpp::shutdown();}
