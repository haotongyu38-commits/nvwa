#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <nvwa_common/material_checkpoint.hpp>
#include <nvwa_interfaces/msg/material_recovery_stop.hpp>
#include <nvwa_interfaces/msg/material_recovery_advice.hpp>
#include <nvwa_interfaces/msg/tower_layer_evidence_array.hpp>
#include <nvwa_interfaces/msg/mission_planning_snapshot.hpp>
#include <nvwa_interfaces/msg/eight_tower_world.hpp>
#include <nvwa_interfaces/msg/localization_health.hpp>
#include <chrono>
#include <memory>
using Stop = nvwa_interfaces::msg::MaterialRecoveryStop;
using Advice = nvwa_interfaces::msg::MaterialRecoveryAdvice;
using Prefix = nvwa_interfaces::msg::TowerLayerEvidenceArray;
using Snapshot = nvwa_interfaces::msg::MissionPlanningSnapshot;
using World = nvwa_interfaces::msg::EightTowerWorld;
using Health = nvwa_interfaces::msg::LocalizationHealth;
class Recovery final : public rclcpp::Node
{
  template <class T>
  struct Recent
  {
    typename T::ConstSharedPtr value;
    double last = 0;
    std::chrono::steady_clock::time_point receipt{};
    void set(typename T::ConstSharedPtr m, double t)
    {
      value = m;
      last = t;
      receipt = std::chrono::steady_clock::now();
    }
    void reset() { value.reset(); }
  };

public:
  Recovery() : Node("br_material_recovery_advisor")
  {
    enabled_ = declare_parameter<bool>("enable_shadow", false);
    output_ = create_publisher<Advice>("/br/diagnostics/material_recovery_advice", 10);
    checkpoint_ = create_subscription<std_msgs::msg::String>("/br/diagnostics/material_checkpoint", 10, [this](std_msgs::msg::String::ConstSharedPtr m)
                                                             {
      if(!enabled_)return;
      auto c=nvwa::decodeMaterialCheckpoint(m->data);
      if(!c||c->stamp<=last_checkpoint_||!nvwa::planningFresh(c->stamp,now().seconds()))return;
      last_checkpoint_=c->stamp;active_.reset();stop_.reset();prefix_.reset();inventory_.reset();
      if((c->phase=="FAULT_STOP_UNCONFIRMED"||c->phase=="FAULT")&&c->plan.task=="BUILD_TOWER")
        active_=std::move(*c);
      publish(); });
    stop_sub_ = create_subscription<Stop>("/br/diagnostics/material_recovery_stop", 10, [this](Stop::ConstSharedPtr m)
                                          {
      if(!active_||!matches(*m)||!accept(stop_,m,.5))return;
      // A new stop receipt invalidates any prefix/inventory measured before it.
      // A negative receipt must revoke advice; do not silently discard it.
      if(!m->actuator_stopped||!m->possession_known||m->holding||!m->controller_healthy)prefix_.reset(); });
    prefix_sub_ = create_subscription<Prefix>("/br/diagnostics/recovery_prefix", 10, [this](Prefix::ConstSharedPtr m)
                                              {
      if(!active_||m->site_id!=active_->plan.target_id||m->evidence_origin!="recovery_prefix_diagnostic")return;
      accept(prefix_,m,.5); });
    snapshot_sub_ = create_subscription<Snapshot>("/br/diagnostics/planning_snapshot", 10, [this](Snapshot::ConstSharedPtr m)
                                                  {
      if(!active_)return;
      if(m->inventory.size()>256){
        const double t=stamp(m->header);
        if(m->header.frame_id=="map"&&t>inventory_.last&&nvwa::planningFresh(t,now().seconds())){
          inventory_.last=t;inventory_.reset();
        }
        return;
      }
      accept(inventory_,m,.5); });
    world_sub_ = create_subscription<World>("/br/world/eight_towers", 10, [this](World::ConstSharedPtr m)
                                            {
      if(world_.value&&m->world_revision<world_.value->world_revision)return;
      accept(world_,m,.5); });
    health_sub_ = create_subscription<Health>("/br/localization/health", 10, [this](Health::ConstSharedPtr m)
                                              { accept(health_, m, .25); });
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]
                               {if(enabled_&&active_)publish(); });
  }

private:
  static double stamp(const std_msgs::msg::Header &h)
  {
    if (h.stamp.sec < 0 || h.stamp.nanosec >= 1000000000u)
      return -1;
    return double(h.stamp.sec) + h.stamp.nanosec * 1e-9;
  }
  template <class T>
  bool accept(Recent<T> &r, std::shared_ptr<const T> m, double ttl)
  {
    const double t = stamp(m->header);
    if (m->header.frame_id != "map" || t <= r.last || !nvwa::planningFresh(t, now().seconds(), ttl))
      return false;
    r.set(m, t);
    return true;
  }
  template <class T>
  bool current(const Recent<T> &r, double t, double ttl) const
  {
    return r.value && nvwa::planningFresh(r.last, t, ttl) &&
           std::chrono::duration<double>(std::chrono::steady_clock::now() - r.receipt).count() <= ttl;
  }
  bool matches(const Stop &m) const
  {
    return active_ && m.interrupted_sequence == active_->plan.sequence && m.operation_id == active_->plan.operation_id &&
           m.target_id == active_->plan.target_id && stamp(m.header) > active_->stamp;
  }
  void publish()
  {
    Advice m;
    m.header.stamp = now();
    m.header.frame_id = "map";
    m.diagnostic_only = true;
    m.execution_authorized = false;
    m.reason = "NO_INTERRUPTED_BUILD";
    if (active_)
    {
      const auto &c = *active_;
      m.interrupted_sequence = c.plan.sequence;
      m.operation_id = c.plan.operation_id;
      m.target_id = c.plan.target_id;
      m.rule_id = c.plan.rule_id;
      m.target_up_color = c.plan.top;
      m.verified_prefix.assign(c.plan.objects.begin(), c.plan.objects.begin() + c.verified_placement_stamps.size());
      const auto t = now().seconds();
      m.reason = "WAIT_FRESH_STOP_EMPTY_TOOL_AND_LOCALIZATION";
      if (current(stop_, t, .5) && matches(*stop_.value) && stop_.value->actuator_stopped &&
          stop_.value->controller_healthy && stop_.value->possession_known && !stop_.value->holding &&
          current(health_, t, .25) && health_.value->odom_valid && health_.value->global_pose_valid &&
          std::isfinite(health_.value->position_std_m) && health_.value->position_std_m >= 0 && health_.value->position_std_m <= .05 &&
          std::isfinite(health_.value->yaw_std_rad) && health_.value->yaw_std_rad >= 0 && health_.value->yaw_std_rad <= .0872664626)
      {
        m.reason = "WAIT_FRESH_WORLD_AND_POST_STOP_PREFIX";
        const size_t i = size_t(c.plan.target_id - 1);
        if (current(world_, t, .5) && world_.value->world_revision >= c.plan.world_revision &&
            !world_.value->reference_exists[i] && current(prefix_, t, .5))
        {
          const auto &p = *prefix_.value;
          const double first = stamp(p.first_evidence_header);
          if (p.first_evidence_header.frame_id == "map" && first > stop_.last && first <= prefix_.last &&
              p.task_exterior_verified && p.task_clearance_verified && p.known_site && p.camera_to_map_tf_verified &&
              p.site_id == p.tower_id && p.measured_layers_bottom_to_top.size() >= 1 && p.measured_layers_bottom_to_top.size() <= 3 &&
              !p.source_camera_frame.empty())
          {
            nvwa::RecoveryFacts f;
            f.interrupted_sequence = c.plan.sequence;
            f.operation_id = c.plan.operation_id;
            f.target_id = c.plan.target_id;
            f.world_revision = world_.value->world_revision;
            f.stop_stamp = stop_.last;
            f.observation_stamp = prefix_.last;
            f.first_observation_stamp = first;
            f.stopped = f.empty_tool = f.independent_prefix_verified = true;
            f.observed_top = p.semantic_up_color;
            for (const auto &l : p.measured_layers_bottom_to_top)
            {
              f.observed_prefix.push_back(l.class_name);
              if (!l.task_exterior_observed)
                f.independent_prefix_verified = false;
            }
            if (current(inventory_, t, .5) && inventory_.last > stop_.last && inventory_.value->approved_inputs &&
                inventory_.value->world_revision == f.world_revision)
            {
              for (const auto &x : inventory_.value->inventory)
                f.available.push_back({x.item_id, x.object, stamp(x.header), x.available,
                                       x.verified && x.header.frame_id == "map" && stamp(x.header) <= inventory_.last});
            }
            const auto result = nvwa::assessMaterialRecovery(c, f, t);
            m.world_revision = f.world_revision;
            m.reason = result.reason;
            m.observed_prefix = f.observed_prefix;
            m.remaining_objects = result.remaining_objects;
            m.remaining_source_ids = result.remaining_source_ids;
            m.valid = result.reason == "REPLAN_REMAINING_SUFFIX_ONLY" || result.reason == "VERIFY_AND_COMMIT_REFERENCE_ONLY";
          }
        }
      }
    }
    output_->publish(m);
  }
  bool enabled_ = false;
  double last_checkpoint_ = 0;
  std::optional<nvwa::MaterialCheckpoint> active_;
  Recent<Stop> stop_;
  Recent<Prefix> prefix_;
  Recent<Snapshot> inventory_;
  Recent<World> world_;
  Recent<Health> health_;
  rclcpp::Publisher<Advice>::SharedPtr output_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr checkpoint_;
  rclcpp::Subscription<Stop>::SharedPtr stop_sub_;
  rclcpp::Subscription<Prefix>::SharedPtr prefix_sub_;
  rclcpp::Subscription<Snapshot>::SharedPtr snapshot_sub_;
  rclcpp::Subscription<World>::SharedPtr world_sub_;
  rclcpp::Subscription<Health>::SharedPtr health_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Recovery>());
  rclcpp::shutdown();
}
