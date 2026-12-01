#include <behaviortree_cpp_v3/bt_factory.h>
#include <rclcpp/rclcpp.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nvwa_common/main_task_window.hpp>
#include <nvwa_common/material_recipe.hpp>
#include <nvwa_common/repair_event_gate.hpp>
#include <nvwa_interfaces/msg/eight_tower_world.hpp>
#include <nvwa_interfaces/msg/mission_candidate_batch.hpp>
#include <nvwa_interfaces/msg/main_task_feedback.hpp>
#include <nvwa_interfaces/msg/main_task_status.hpp>
#include <nvwa_interfaces/msg/localization_health.hpp>
#include <nvwa_interfaces/msg/mission_directive.hpp>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <memory>
using Batch = nvwa_interfaces::msg::MissionCandidateBatch;
using Feedback = nvwa_interfaces::msg::MainTaskFeedback;
using Status = nvwa_interfaces::msg::MainTaskStatus;
using Health = nvwa_interfaces::msg::LocalizationHealth;
using World = nvwa_interfaces::msg::EightTowerWorld;
namespace
{
  double stamp(const std_msgs::msg::Header &h) { return double(h.stamp.sec) + h.stamp.nanosec * 1e-9; }
  bool fresh(const std_msgs::msg::Header &h, double now)
  {
    return h.stamp.sec >= 0 && h.stamp.nanosec < 1000000000u && stamp(h) > 0 && now >= stamp(h) && now - stamp(h) <= .5;
  }
  double steady() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
  nvwa::MaterialRecipe recipe(const nvwa_interfaces::msg::MissionCandidate &m)
  {
    return {m.task, m.identity, m.goal_id, m.rule_id, m.target_up_color, m.target_id, m.objects, m.source_item_ids, m.destination_id, {m.destination_min.x, m.destination_min.y, m.destination_min.z}, {m.destination_max.x, m.destination_max.y, m.destination_max.z}, m.radius_m, m.measured_destination};
  }
  struct Shared
  {
    rclcpp::Node *node = nullptr;
    nvwa::MainTaskWindow window;
    std::optional<Batch> batch;
    std::optional<Health> health;
    std::optional<World> world;
    bool auto_plan = false;
    nvwa::MaterialSourceLedger ledger;
    std::optional<nvwa_interfaces::msg::MissionCandidate> selected_recipe;
    bool enabled = false, latched = false;
    double last_batch_stamp = 0;
    nvwa::DeferredRepairWindow deferred;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr scheduling;
    rclcpp::Publisher<Status>::SharedPtr pub;
    bool healthy() const
    {
      return health && health->header.frame_id == "map" && fresh(health->header, node->now().seconds()) && health->odom_valid && health->global_pose_valid;
    }
    void reportScheduling(const std::string &reason)
    {
      std_msgs::msg::String m;
      m.data = reason;
      if (deferred.intent())
        m.data += ":" + *deferred.intent();
      scheduling->publish(m);
    }
    void observeRunningBatch(const Batch &b)
    {
      if (!auto_plan || !window.active() || window.active()->candidate.task == "REPAIR_TOWER")
        return;
      const double now = node->now().seconds();
      std::vector<nvwa::MissionCandidate> repair;
      std::set<std::string> ids;
      bool valid = b.approved_inputs && b.safe_to_start && healthy();
      for (const auto &c : b.candidates)
      {
        if (c.identity.empty() || !ids.insert(c.identity).second)
        {
          valid = false;
          break;
        }
        if (c.task != "REPAIR_TOWER" || !repairReady(c, b.world_revision))
          continue;
        repair.push_back({c.task, c.identity, c.target_id, c.expected_score, c.success_probability, c.travel_s, c.operation_s,
                          c.legal, c.evidence_fresh, c.reachable, c.hardware_ready});
      }
      const auto best = nvwa::rankMission(repair, b.remaining_s - (now - stamp(b.header)), b.reserve_s, valid, valid);
      if (deferred.observe(best, b.world_revision, stamp(b.header), window))
        reportScheduling("REPAIR_DEFERRED_UNTIL_VERIFIED_TASK_BOUNDARY");
      else if (!deferred.intent())
        reportScheduling("NO_CURRENT_DEFERRED_REPAIR");
    }
    bool worldReady(uint64_t revision) const
    {
      return world && revision && world->world_revision == revision && world->header.frame_id == "map" &&
             fresh(world->header, node->now().seconds());
    }
    bool repairReady(const nvwa_interfaces::msg::MissionCandidate &c, uint64_t revision) const
    {
      if (!nvwa::validRepairRecipe(c.target_id, c.reference_version, c.change_event_version, c.repair_action, c.identity, c.target_up_color) ||
          !c.objects.empty() || !c.source_item_ids.empty() || !world || world->world_revision != revision ||
          world->header.frame_id != "map" || !fresh(world->header, node->now().seconds()))
        return false;
      const size_t i = c.target_id - 1;
      const auto &a = world->finished_reference[i];
      const auto &b = world->observed[i];
      auto fact = [](const auto &t)
      { return nvwa::TowerFact{t.tower_id, t.site_id, t.state_version, stamp(t.header), t.confidence, t.top_orientation, t.layers_bottom_to_top, t.verified}; };
      if (!world->reference_exists[i] || !world->observed_fresh[i] || a.header.frame_id != "map" || b.header.frame_id != "map" ||
          !world->unresolved_change[i] || a.state_version != c.reference_version || world->change_event_version[i] != c.change_event_version ||
          a.top_orientation != c.target_up_color || !fresh(b.header, node->now().seconds()))
        return false;
      return nvwa::repairSuggestion(fact(a), fact(b), true, true) == c.repair_action;
    }
    void publish(const std::string &phase)
    {
      Status m;
      m.header.stamp = node->now();
      m.header.frame_id = "map";
      m.sequence = window.sequence();
      m.world_revision = window.revision();
      m.phase = phase;
      m.execution_authorized = false;
      m.diagnostic_only = true;
      m.reason = window.reason();
      if (window.active())
      {
        const auto &r = *window.active();
        m.identity = r.candidate.identity;
        m.task = r.candidate.task;
        m.target_id = r.candidate.target_id;
        m.utility = r.utility;
      }
      if (auto_plan && selected_recipe)
      {
        const auto &r = *selected_recipe;
        m.automatic_plan = true;
        m.goal_id = r.goal_id;
        m.rule_id = r.rule_id;
        m.target_up_color = r.target_up_color;
        m.objects = r.objects;
        m.source_item_ids = r.source_item_ids;
        m.destination_id = r.destination_id;
        m.destination_min = r.destination_min;
        m.destination_max = r.destination_max;
        m.radius_m = r.radius_m;
        m.measured_destination = r.measured_destination;
        m.reference_version = r.reference_version;
        m.change_event_version = r.change_event_version;
        m.repair_action = r.repair_action;
      }
      pub->publish(m);
    }
  };
  class SelectTask final : public BT::SyncActionNode
  {
  public:
    SelectTask(const std::string &n, const BT::NodeConfiguration &c, std::shared_ptr<Shared> s) : BT::SyncActionNode(n, c), s_(std::move(s)) {}
    static BT::PortsList providedPorts() { return {}; }
    BT::NodeStatus tick() override
    {
      if (!s_->enabled || s_->latched || !s_->batch || !s_->healthy())
        return BT::NodeStatus::FAILURE;
      const auto b = *s_->batch;
      s_->batch.reset();
      const double now = s_->node->now().seconds();
      if (!fresh(b.header, now) || !s_->window.acceptsBatchStamp(stamp(b.header)) || !b.approved_inputs || !b.safe_to_start ||
          (s_->auto_plan && !s_->worldReady(b.world_revision)))
        return BT::NodeStatus::FAILURE;
      std::vector<nvwa::MissionCandidate> items;
      std::set<std::string> ids;
      for (const auto &c : b.candidates)
      {
        if (c.identity.empty() || !ids.insert(c.identity).second)
          return BT::NodeStatus::FAILURE;
        if (s_->auto_plan && (c.task == "REPAIR_TOWER" ? !s_->repairReady(c, b.world_revision) : !s_->ledger.available(recipe(c))))
          continue;
        items.push_back({c.task, c.identity, c.target_id, c.expected_score, c.success_probability, c.travel_s, c.operation_s, c.legal, c.evidence_fresh, c.reachable, c.hardware_ready});
      }
      if (!s_->window.select(items, b.world_revision, now, steady(), b.remaining_s - (now - stamp(b.header)), b.reserve_s, true, true))
        return BT::NodeStatus::FAILURE;
      s_->selected_recipe.reset();
      if (s_->auto_plan)
      {
        const auto it = std::find_if(b.candidates.begin(), b.candidates.end(), [&](const auto &c)
                                     { return c.identity == s_->window.active()->candidate.identity; });
        if (it == b.candidates.end() || (it->task == "REPAIR_TOWER" ? !s_->repairReady(*it, b.world_revision) : !s_->ledger.claim(recipe(*it))))
        {
          s_->window.interrupt();
          s_->latched = true;
          s_->publish("FAULT_OR_INTERRUPTED");
          return BT::NodeStatus::FAILURE;
        }
        s_->selected_recipe = *it;
      }
      if (s_->deferred.intent())
      {
        const bool selected = s_->window.active()->candidate.identity == *s_->deferred.intent();
        s_->reportScheduling(selected ? "DEFERRED_REPAIR_REVALIDATED_AND_SELECTED" : "FRESH_PLAN_SELECTED_OTHER_TASK");
        s_->deferred.clear();
      }
      s_->publish("SELECTED");
      return BT::NodeStatus::SUCCESS;
    }

  private:
    std::shared_ptr<Shared> s_;
  };
  class RunTask final : public BT::StatefulActionNode
  {
  public:
    RunTask(const std::string &n, const BT::NodeConfiguration &c, std::shared_ptr<Shared> s) : BT::StatefulActionNode(n, c), s_(std::move(s)) {}
    static BT::PortsList providedPorts() { return {}; }
    BT::NodeStatus onStart() override
    {
      if (!s_->window.active() || !nvwa::supportedMissionTask(s_->window.active()->candidate.task))
        return BT::NodeStatus::FAILURE;
      s_->publish("AWAIT_TASK_ADAPTER");
      return BT::NodeStatus::RUNNING;
    }
    BT::NodeStatus onRunning() override
    {
      if (s_->window.phase() == nvwa::MainTaskPhase::Done)
      {
        if (s_->deferred.requiresFreshPlan(s_->window))
          s_->reportScheduling("VERIFIED_BOUNDARY_REQUIRE_FRESH_PLAN");
        s_->batch.reset();
        s_->publish("DONE");
        s_->window.consume();
        s_->selected_recipe.reset();
        return BT::NodeStatus::SUCCESS;
      }
      if (!s_->window.tick(s_->node->now().seconds(), steady(), s_->healthy() && !s_->latched))
      {
        s_->latched = true;
        s_->deferred.clear();
        s_->publish("FAULT_OR_INTERRUPTED");
        return BT::NodeStatus::FAILURE;
      }
      return BT::NodeStatus::RUNNING;
    }
    void onHalted() override
    {
      if (s_->window.phase() == nvwa::MainTaskPhase::Running)
      {
        s_->window.interrupt();
        s_->latched = true;
        s_->publish("INTERRUPTED");
      }
    }

  private:
    std::shared_ptr<Shared> s_;
  };
}
class MainShadow final : public rclcpp::Node
{
public:
  MainShadow() : Node("br_main_mission_shadow")
  {
    s_ = std::make_shared<Shared>();
    s_->node = this;
    s_->enabled = declare_parameter<bool>("enable_shadow", false);
    s_->auto_plan = declare_parameter<bool>("automatic_material_plan", false);
    s_->pub = create_publisher<Status>("/br/diagnostics/main_task_status", 10);
    s_->scheduling = create_publisher<std_msgs::msg::String>("/br/diagnostics/mission_scheduling", 10);
    batch_ = create_subscription<Batch>("/br/diagnostics/mission_candidates", 10, [this](Batch::ConstSharedPtr m)
                                        {
      if(!s_->enabled||s_->latched||m->header.frame_id!="map"||
         !fresh(m->header,now().seconds())||stamp(m->header)<=s_->last_batch_stamp||m->candidates.size()>64)return;
      s_->last_batch_stamp=stamp(m->header);
      if(s_->window.phase()==nvwa::MainTaskPhase::Running){s_->observeRunningBatch(*m);return;}
      if(s_->window.phase()!=nvwa::MainTaskPhase::Idle)return;
      if(!s_->window.acceptsBatchStamp(stamp(m->header))){s_->reportScheduling("REJECT_PRE_BOUNDARY_BATCH");return;}
      s_->batch=*m; });
    world_ = create_subscription<World>("/br/world/eight_towers", 10, [this](World::ConstSharedPtr m)
                                        {
      if(m->header.frame_id=="map"&&fresh(m->header,now().seconds())&&m->world_revision&&
         (!s_->world||(m->world_revision>=s_->world->world_revision&&stamp(m->header)>stamp(s_->world->header))))s_->world=*m; });
    health_ = create_subscription<Health>("/br/localization/health", 10, [this](Health::ConstSharedPtr m)
                                          { s_->health = *m; });
    feedback_ = create_subscription<Feedback>("/br/diagnostics/main_task_feedback", 10, [this](Feedback::ConstSharedPtr m)
                                              {
      if(!s_->enabled||s_->latched||!s_->healthy()||!fresh(m->header,now().seconds())||
         m->header.frame_id!="map"||m->first_evidence_header.frame_id!="map"||
         m->first_evidence_header.stamp.sec<0||m->first_evidence_header.stamp.nanosec>=1000000000u)return;
      s_->window.feedback({m->sequence,m->world_revision,m->identity,m->task,m->target_id,stamp(m->header),
        stamp(m->first_evidence_header),m->healthy,m->completed,m->hardware_confirmed,m->vision_confirmed,
        m->actuator_stopped,m->empty_tool_confirmed,
        m->action_completion_header.frame_id=="map"&&m->action_completion_header.stamp.sec>=0&&m->action_completion_header.stamp.nanosec<1000000000u?stamp(m->action_completion_header):0.},now().seconds(),steady()); });
    interrupt_ = create_subscription<nvwa_interfaces::msg::MissionDirective>("/br/mission/directives", 10,
                                                                             [this](nvwa_interfaces::msg::MissionDirective::ConstSharedPtr m)
                                                                             {
                                                                               if (m->operation == "CANCEL_CURRENT_NAV" && fresh(m->header, now().seconds()))
                                                                                 stop();
                                                                             });
    fault_ = create_subscription<std_msgs::msg::String>("/br/mission/fault", 10, [this](std_msgs::msg::String::ConstSharedPtr)
                                                        { stop(); });
    factory_.registerBuilder<SelectTask>("SelectMissionTask", [s = s_](const auto &n, const auto &c)
                                         { return std::make_unique<SelectTask>(n, c, s); });
    factory_.registerBuilder<RunTask>("AwaitTaskAdapter", [s = s_](const auto &n, const auto &c)
                                      { return std::make_unique<RunTask>(n, c, s); });
    tree_ = std::make_unique<BT::Tree>(factory_.createTreeFromFile(ament_index_cpp::get_package_share_directory("nvwa_br_repair_bt") + "/trees/main_mission_shadow.xml"));
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]
                               {
      if(!s_->enabled||s_->latched)return;
      try{auto result=tree_->tickRoot();if(result!=BT::NodeStatus::RUNNING)tree_->haltTree();}
      catch(const std::exception& e){RCLCPP_ERROR(get_logger(),"Main BT: %s",e.what());stop();} });
  }

private:
  void stop()
  {
    if (!s_->enabled || s_->latched)
      return;
    s_->latched = true;
    s_->batch.reset();
    s_->deferred.clear();
    s_->window.interrupt();
    if (tree_)
      tree_->haltTree();
    s_->publish("INTERRUPTED_STOP_UNCONFIRMED");
  }
  std::shared_ptr<Shared> s_;
  BT::BehaviorTreeFactory factory_;
  std::unique_ptr<BT::Tree> tree_;
  rclcpp::Subscription<World>::SharedPtr world_;
  rclcpp::Subscription<Batch>::SharedPtr batch_;
  rclcpp::Subscription<Health>::SharedPtr health_;
  rclcpp::Subscription<Feedback>::SharedPtr feedback_;
  rclcpp::Subscription<nvwa_interfaces::msg::MissionDirective>::SharedPtr interrupt_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr fault_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(std::make_shared<MainShadow>());
  }
  catch (const std::exception &e)
  {
    RCLCPP_FATAL(rclcpp::get_logger("br_main_mission_shadow"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
