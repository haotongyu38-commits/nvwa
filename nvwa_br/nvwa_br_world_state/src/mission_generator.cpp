#include <rclcpp/rclcpp.hpp>
#include <nvwa_common/mission_generation.hpp>
#include <nvwa_common/material_recipe.hpp>
#include <nvwa_interfaces/msg/mission_planning_snapshot.hpp>
#include <nvwa_interfaces/msg/mission_candidate_batch.hpp>
#include <nvwa_interfaces/msg/eight_tower_world.hpp>
#include <nvwa_interfaces/msg/localization_health.hpp>
#include <chrono>
#include <memory>
using World=nvwa_interfaces::msg::EightTowerWorld;
using Snapshot=nvwa_interfaces::msg::MissionPlanningSnapshot;
using Batch=nvwa_interfaces::msg::MissionCandidateBatch;
using Health=nvwa_interfaces::msg::LocalizationHealth;
namespace {
double stamp(const std_msgs::msg::Header& h){
  if(h.stamp.sec<0||h.stamp.nanosec>=1000000000u)return -1;
  return double(h.stamp.sec)+h.stamp.nanosec*1e-9;
}
nvwa::TowerFact fact(const nvwa_interfaces::msg::TowerState& t){
  return {t.tower_id,t.site_id,t.state_version,stamp(t.header),t.confidence,t.top_orientation,t.layers_bottom_to_top,t.verified};
}
}
class Generator final:public rclcpp::Node{
public:
  Generator():Node("br_mission_generator"){
    enabled_=declare_parameter<bool>("enable_shadow",false);
    pub_=create_publisher<Batch>("/br/diagnostics/mission_candidates",10);
    world_=create_subscription<World>("/br/world/eight_towers",10,[this](World::ConstSharedPtr m){
      if(m->header.frame_id!="map"||!nvwa::planningFresh(stamp(m->header),now().seconds())||!m->world_revision)return;
      if(w_&&(m->world_revision<w_->world_revision||stamp(m->header)<=stamp(w_->header)))return;
      w_=m;world_receipt_=std::chrono::steady_clock::now();
    });
    health_=create_subscription<Health>("/br/localization/health",10,[this](Health::ConstSharedPtr m){
      if(m->header.frame_id!="map"||!nvwa::planningFresh(stamp(m->header),now().seconds(),.25))return;
      if(h_&&stamp(m->header)<=stamp(h_->header))return;
      h_=m;health_receipt_=std::chrono::steady_clock::now();
    });
    input_=create_subscription<Snapshot>("/br/diagnostics/planning_snapshot",10,[this](Snapshot::ConstSharedPtr m){process(*m);});
  }
private:
  static double elapsed(std::chrono::steady_clock::time_point p){
    return std::chrono::duration<double>(std::chrono::steady_clock::now()-p).count();
  }
  void process(const Snapshot& in){
    const double now_s=now().seconds(),t=stamp(in.header);
    if(!enabled_||in.header.frame_id!="map"||!nvwa::planningFresh(t,now_s)||t<=last_input_||
       in.goals.size()>64||in.inventory.size()>256)return;
    last_input_=t;
    // Preserve acquisition time: delayed generation must not rejuvenate an old plan.
    Batch out;out.header=in.header;out.world_revision=in.world_revision;
    // Publish an empty, non-approved batch to invalidate any buffered candidate
    // when a fresh input loses its safety/evidence prerequisites.
    if(!w_||!h_||!in.world_revision||in.world_revision!=w_->world_revision||
       !nvwa::planningFresh(stamp(w_->header),now_s)||elapsed(world_receipt_)>.5||
       !nvwa::planningFresh(stamp(h_->header),now_s,.25)||elapsed(health_receipt_)>.25||
       !h_->odom_valid||!h_->global_pose_valid||!std::isfinite(h_->position_std_m)||
       h_->position_std_m<0||h_->position_std_m>.05||!std::isfinite(h_->yaw_std_rad)||
       h_->yaw_std_rad<0||h_->yaw_std_rad>.0872664626||
       !in.approved_inputs||!in.safe_to_start||!std::isfinite(in.remaining_s)||
       !std::isfinite(in.reserve_s)||in.reserve_s<0||in.remaining_s-(now_s-t)<=in.reserve_s){pub_->publish(out);return;}
    std::array<nvwa::PlanningSite,8> sites;
    for(size_t i=0;i<8;++i){
      auto& s=sites[i];
      s.reference_exists=w_->reference_exists[i];s.observed_fresh=w_->observed_fresh[i];s.unresolved=w_->unresolved_change[i];
      const auto& a=w_->finished_reference[i];const auto& b=w_->observed[i];
      const bool valid=a.header.frame_id=="map"&&b.header.frame_id=="map"&&
        a.tower_id==int(i+1)&&b.tower_id==int(i+1);
      s.repair={fact(a),fact(b),w_->change_event_version[i],valid&&s.observed_fresh,s.unresolved};
    }
    std::vector<nvwa::InventoryFact> inventory;
    for(const auto& i:in.inventory)
      inventory.push_back({i.item_id,i.object,stamp(i.header),i.available,
        i.verified&&i.header.frame_id=="map"&&stamp(i.header)<=t});
    std::vector<nvwa::MissionGoal> goals;
    for(const auto& g:in.goals)
      goals.push_back({g.goal_id,g.task,g.rule_id,g.target_up_color,g.repair_action,g.target_id,g.objects,
        stamp(g.header),g.expected_score,g.success_probability,g.travel_s,g.operation_s,
        g.approved&&g.header.frame_id=="map"&&stamp(g.header)<=t,g.destination_verified,g.destination_empty,g.reachable,g.hardware_ready});
    out.remaining_s=in.remaining_s;out.reserve_s=in.reserve_s;
    const double remaining_now=in.remaining_s-(now_s-t);
    out.approved_inputs=true;out.safe_to_start=true;
    for(const auto& generated:nvwa::generateMissionTasks(goals,inventory,sites,now_s,remaining_now,out.reserve_s,true,true,true)){
      const auto& c=generated.candidate;nvwa_interfaces::msg::MissionCandidate m;
      m.task=c.task;m.identity=c.identity;m.target_id=c.target_id;m.expected_score=c.expected_score;
      m.success_probability=c.success_probability;m.travel_s=c.travel_s;m.operation_s=c.operation_s;
      m.legal=c.legal;m.evidence_fresh=c.evidence_fresh;m.reachable=c.reachable;m.hardware_ready=c.hardware_ready;
      m.goal_id=generated.goal_id;m.rule_id=generated.rule_id;m.target_up_color=generated.top;
      m.objects=generated.objects;m.source_item_ids=generated.source_ids;
      if(m.task=="REPAIR_TOWER"){
        const auto& s=sites.at(size_t(m.target_id-1));
        m.reference_version=s.repair.reference.version;m.change_event_version=s.repair.event_version;
        m.repair_action=nvwa::repairSuggestion(s.repair.reference,s.repair.observed,true,true);
        m.target_up_color=s.repair.reference.top;
      }
      if(m.task=="COLLECT_MUSTIKA"){
        const auto g=std::find_if(in.goals.begin(),in.goals.end(),[&](const auto& x){return x.goal_id==m.goal_id;});
        if(g==in.goals.end())continue;
        m.destination_id=g->destination_id;m.destination_min=g->destination_min;m.destination_max=g->destination_max;
        m.radius_m=g->radius_m;m.measured_destination=g->measured_destination;
        nvwa::MaterialRecipe r{m.task,m.identity,m.goal_id,m.rule_id,m.target_up_color,m.target_id,m.objects,m.source_item_ids,m.destination_id,{m.destination_min.x,m.destination_min.y,m.destination_min.z},{m.destination_max.x,m.destination_max.y,m.destination_max.z},m.radius_m,m.measured_destination};
        if(!nvwa::validMaterialRecipe(r))continue;
      }
      out.candidates.push_back(std::move(m));
    }
    pub_->publish(out);
  }
  bool enabled_=false;double last_input_=0;
  World::ConstSharedPtr w_;Health::ConstSharedPtr h_;
  std::chrono::steady_clock::time_point world_receipt_{},health_receipt_{};
  rclcpp::Publisher<Batch>::SharedPtr pub_;rclcpp::Subscription<World>::SharedPtr world_;
  rclcpp::Subscription<Health>::SharedPtr health_;rclcpp::Subscription<Snapshot>::SharedPtr input_;
};
int main(int argc,char** argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<Generator>());rclcpp::shutdown();}
