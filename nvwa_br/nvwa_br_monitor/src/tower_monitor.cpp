#include <rclcpp/rclcpp.hpp>
#include <nvwa_interfaces/msg/tower_state.hpp>
#include <nvwa_interfaces/msg/tower_event.hpp>
#include <nvwa_common/tower.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <cmath>
#include <memory>
#include <string>
#include <unordered_map>
using std::placeholders::_1;
namespace
{
  using TowerState = nvwa_interfaces::msg::TowerState;
  double stampSeconds(const builtin_interfaces::msg::Time &s)
  {
    return static_cast<double>(s.sec) + static_cast<double>(s.nanosec) * 1e-9;
  }
  bool validPose(const TowerState &state)
  {
    const auto &p = state.observed_pose.pose.position;
    const auto &q = state.observed_pose.pose.orientation;
    const double sum = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
           std::isfinite(sum) && std::abs(sum - 1.0) < 0.1;
  }
  nvwa::TowerObservation asObservation(const TowerState &state)
  {
    const auto &p = state.observed_pose.pose.position;
    return {state.tower_id, stampSeconds(state.header.stamp),
            state.layers_bottom_to_top, state.top_orientation, state.confidence,
            std::array<double, 3>{p.x, p.y, 0.0}};
  }
  geometry_msgs::msg::TransformStamped makeTF(const TowerState &state,
                                              const std::string &child)
  {
    geometry_msgs::msg::TransformStamped out;
    out.header = state.header;
    out.child_frame_id = child;
    const auto &p = state.observed_pose.pose;
    out.transform.translation.x = p.position.x;
    out.transform.translation.y = p.position.y;
    out.transform.translation.z = p.position.z;
    out.transform.rotation = p.orientation;
    return out;
  }
}
class TowerMonitor : public rclcpp::Node
{
public:
  TowerMonitor() : Node("tower_monitor"),
                   registry_(declare_parameter<int>("confirmations", 3),
                             declare_parameter<double>("min_confidence", 0.8), .05, .5)
  {
    dynamic_tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    static_tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
    event_pub_ = create_publisher<nvwa_interfaces::msg::TowerEvent>("/br/tower/events", 10);
    finished_ = create_subscription<TowerState>("/br/tower/finished_reference", 10,
                                                [this](TowerState::ConstSharedPtr message)
                                                { onFinished(*message); });
    observed_ = create_subscription<TowerState>("/br/tower/observed", 10,
                                                [this](TowerState::ConstSharedPtr message)
                                                { onObserved(*message); });
  }

private:
  bool valid(const TowerState &state) const
  {
    return state.verified && state.header.frame_id == "map" &&
           state.tower_id >= 1 && state.tower_id <= 8 && state.site_id == state.tower_id &&
           std::isfinite(state.confidence) && state.confidence >= min_confidence() && state.confidence <= 1 &&
           !state.layers_bottom_to_top.empty() && state.layers_bottom_to_top.size() <= 3 && state.layers_bottom_to_top.back() == "top200" &&
           (state.top_orientation == "RED_UP" || state.top_orientation == "BLUE_UP" || state.top_orientation == "MIXED") &&
           stampSeconds(state.header.stamp) > 0.0 && validPose(state);
  }
  void onFinished(const TowerState &s)
  {
    if (!valid(s) || !s.state_version || s.top_orientation == "MIXED")
    {
      RCLCPP_WARN(get_logger(), "Reject unverified or non-map finished reference");
      return;
    }
    auto it = completed_versions_.find(s.tower_id);
    if (it != completed_versions_.end() && s.state_version <= it->second)
    {
      RCLCPP_WARN(get_logger(), "Reject duplicate/reordered completed snapshot");
      return;
    }
    completed_versions_[s.tower_id] = s.state_version;
    registry_.completeVerified(asObservation(s));
    auto child = "tower_" + std::to_string(s.tower_id) + "_reference_v" +
                 std::to_string(s.state_version);
    static_tf_->sendTransform(makeTF(s, child));
  }
  void onObserved(const TowerState &s)
  {
    if (!valid(s))
      return;
    const double age = now().seconds() - stampSeconds(s.header.stamp);
    if (age < 0 || age > .5)
      return;
    auto observed = asObservation(s);
    const auto result = registry_.observe(observed);
    if (s.confidence >= min_confidence())
    {
      auto child = "tower_" + std::to_string(s.tower_id) + "_observed";
      dynamic_tf_->sendTransform(makeTF(s, child));
    }
    if (!result)
      return;
    nvwa_interfaces::msg::TowerEvent event;
    event.header = s.header;
    event.tower_id = result->tower_id;
    event.event_type = result->kind;
    event.prior_version = result->version - 1;
    event.current_version = result->version;
    event.reference_version = completed_versions_.at(event.tower_id);
    event.event_id = std::to_string(event.tower_id) + ":" + std::to_string(event.reference_version) + ":" + std::to_string(event.current_version) + ":" + event.event_type;
    event.confidence = s.confidence;
    event.reason = "confirmed semantic change, not a command to move";
    event_pub_->publish(event);
    RCLCPP_WARN(get_logger(), "Confirmed tower event %s", event.event_id.c_str());
  }
  double min_confidence() const { return get_parameter("min_confidence").as_double(); }
  nvwa::TowerRegistry registry_;
  std::unordered_map<int, uint64_t> completed_versions_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> dynamic_tf_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
  rclcpp::Publisher<nvwa_interfaces::msg::TowerEvent>::SharedPtr event_pub_;
  rclcpp::Subscription<TowerState>::SharedPtr finished_, observed_;
};
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TowerMonitor>());
  rclcpp::shutdown();
  return 0;
}
