#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <yaml-cpp/yaml.h>
#include <cmath>
#include <fstream>
#include <memory>
#include <set>
#include <vector>
// Fixed field site frames are immutable. Never guess official field dimensions.
class SiteFrames final : public rclcpp::Node
{
public:
  SiteFrames() : Node("tower_site_frames")
  {
    const std::string file = declare_parameter<std::string>("field_yaml", "");
    if (file.empty())
    {
      RCLCPP_WARN(get_logger(), "No official field YAML; no tower site frames published");
      return;
    }
    YAML::Node root;
    try
    {
      root = YAML::LoadFile(file);
    }
    catch (const YAML::Exception &e)
    {
      RCLCPP_ERROR(get_logger(), "Cannot parse field YAML: %s", e.what());
      return;
    }
    const auto sites = root["tower_sites"];
    if (!sites || !sites.IsSequence() || sites.size() != 8)
    {
      RCLCPP_ERROR(get_logger(), "Refuse incomplete site prior; need exactly 8 entries");
      return;
    }
    std::vector<geometry_msgs::msg::TransformStamped> tf;
    std::set<int> ids;
    try
    {
      for (const auto &site : sites)
      {
        const int id = site["id"].as<int>();
        const auto xyz = site["xyz_m"];
        if (id < 1 || id > 8 || !ids.insert(id).second || !xyz || xyz.size() != 3)
          throw std::runtime_error("invalid site geometry or duplicate id");
        const double x = xyz[0].as<double>(), y = xyz[1].as<double>(), z = xyz[2].as<double>();
        const double yaw = site["yaw_rad"] ? site["yaw_rad"].as<double>() : 0.0;
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(yaw))
          throw std::runtime_error("nonfinite site pose");
        geometry_msgs::msg::TransformStamped item;
        item.header.stamp = now();
        item.header.frame_id = "map";
        item.child_frame_id = "tower_site_" + std::to_string(id);
        item.transform.translation.x = x;
        item.transform.translation.y = y;
        item.transform.translation.z = z;
        item.transform.rotation.z = std::sin(yaw / 2);
        item.transform.rotation.w = std::cos(yaw / 2);
        tf.push_back(item);
      }
    }
    catch (const std::exception &e)
    {
      RCLCPP_ERROR(get_logger(), "Invalid prior: %s", e.what());
      return;
    }
    broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
    broadcaster_->sendTransform(tf);
    RCLCPP_INFO(get_logger(), "Published %zu official fixed site TFs", tf.size());
  }

private:
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;
};
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SiteFrames>());
  rclcpp::shutdown();
}
