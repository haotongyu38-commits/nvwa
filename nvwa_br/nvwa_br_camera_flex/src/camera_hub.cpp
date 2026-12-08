#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/string.hpp>
#include <yaml-cpp/yaml.h>
#include <nvwa_common/acquisition_cache.hpp>
#include <nvwa_common/depth_wait_budget.hpp>
#include <nvwa_common/fair_camera_scheduler.hpp>
#include <nvwa_common/frame_age_gate.hpp>
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;
namespace
{
  struct Spec
  {
    std::string id, frame, image, info, depth;
    int priority = 100;
    bool enabled = true;
  };
  int64_t ns(const builtin_interfaces::msg::Time &x)
  {
    return int64_t(x.sec) * 1000000000LL + int64_t(x.nanosec);
  }
  std::vector<Spec> load(const std::string &path)
  {
    if (path.empty())
      throw std::invalid_argument("cameras_yaml must be set");
    const auto doc = YAML::LoadFile(path), cameras = doc["cameras"];
    if (!cameras || !cameras.IsSequence() || cameras.size() == 0)
      throw std::invalid_argument("cameras must contain at least one camera");
    std::vector<Spec> v;
    std::set<std::string> used, frames, topics;
    for (const auto &c : cameras)
    {
      Spec s;
      s.id = c["id"].as<std::string>();
      s.frame = c["optical_frame"].as<std::string>();
      s.image = c["rgb_topic"].as<std::string>();
      s.info = c["camera_info_topic"].as<std::string>();
      s.priority = c["priority"] ? c["priority"].as<int>() : 100;
      s.enabled = c["enabled"] ? c["enabled"].as<bool>() : true;
      const std::string kind = c["kind"].as<std::string>();
      if (kind == "rgbd")
        s.depth = c["aligned_depth_topic"].as<std::string>();
      else if (kind != "usb_rgb")
        throw std::invalid_argument("unknown camera kind");
      if (s.id.empty() || s.frame.empty() || s.image.empty() || s.info.empty() ||
          !used.insert(s.id).second || !frames.insert(s.frame).second ||
          !topics.insert(s.image).second || !topics.insert(s.info).second ||
          (!s.depth.empty() && !topics.insert(s.depth).second))
        throw std::invalid_argument("invalid duplicate/empty camera");
      v.push_back(std::move(s));
    }
    std::stable_sort(v.begin(), v.end(), [](const Spec &a, const Spec &b)
                     { return a.priority < b.priority; });
    return v;
  }
  struct Stream
  {
    Image::ConstSharedPtr image;
    nvwa::AcquisitionCache<Image::ConstSharedPtr> depths{8};
    nvwa::DepthWaitBudget wait;
    int64_t last_published = 0;
    Info::ConstSharedPtr info;
    rclcpp::Subscription<Image>::SharedPtr image_sub, depth_sub;
    rclcpp::Subscription<Info>::SharedPtr info_sub;
  };
}
class CameraHub : public rclcpp::Node
{
public:
  CameraHub() : Node("br_flexible_camera_hub"),
                cameras_(load(declare_parameter<std::string>("cameras_yaml", "")))
  {
    preferred_id_ = declare_parameter<std::string>("preferred_camera_id", "");
    if (!preferred_id_.empty() && std::none_of(cameras_.begin(), cameras_.end(), [this](const Spec &s)
                                               { return s.id == preferred_id_ && s.enabled; }))
      throw std::invalid_argument("Unknown/disabled preferred_camera_id");
    img_out_ = create_publisher<Image>("/br/camera/color/image_raw", rclcpp::SensorDataQoS());
    info_out_ = create_publisher<Info>("/br/camera/color/camera_info", rclcpp::SensorDataQoS());
    depth_out_ = create_publisher<Image>("/br/camera/aligned_depth", rclcpp::SensorDataQoS());
    status_ = create_publisher<std_msgs::msg::String>("/br/camera/status", 10);
    for (const auto &c : cameras_)
    {
      auto &a = streams_[c.id];
      a.image_sub = create_subscription<Image>(c.image, rclcpp::SensorDataQoS().keep_last(1),
                                               [this, id = c.id, frame = c.frame](Image::ConstSharedPtr m)
                                               {
                                                 auto &s = streams_.at(id);
                                                 if (m->header.frame_id != frame || m->header.stamp.sec < 0 || m->header.stamp.nanosec >= 1000000000u || ns(m->header.stamp) <= 0)
                                                   return;
                                                 if (!s.image || ns(m->header.stamp) > ns(s.image->header.stamp))
                                                   s.image = std::move(m);
                                               });
      a.info_sub = create_subscription<Info>(c.info, rclcpp::SensorDataQoS(),
                                             [this, id = c.id, frame = c.frame](Info::ConstSharedPtr m)
                                             {
                                               auto &s = streams_.at(id);
                                               if (m->header.frame_id != frame || m->header.stamp.sec < 0 || m->header.stamp.nanosec >= 1000000000u || ns(m->header.stamp) <= 0)
                                                 return;
                                               if (!s.info || ns(m->header.stamp) >= ns(s.info->header.stamp))
                                                 s.info = std::move(m);
                                             });
      if (!c.depth.empty())
        a.depth_sub = create_subscription<Image>(c.depth, rclcpp::SensorDataQoS(),
                                                 [this, id = c.id, frame = c.frame](Image::ConstSharedPtr m)
                                                 {
                                                   if (m->header.frame_id != frame || m->header.stamp.sec < 0 || m->header.stamp.nanosec >= 1000000000u)
                                                     return;
                                                   const auto stamp = ns(m->header.stamp);
                                                   if (nvwa::classifyFrameAge(stamp, now().nanoseconds(), 170000000LL) != nvwa::FrameAgeState::Fresh)
                                                   {
                                                     std_msgs::msg::String rejected;
                                                     rejected.data = id + ":DEPTH_TIMESTAMP_STALE_OR_FUTURE";
                                                     status_->publish(rejected);
                                                     return;
                                                   }
                                                   streams_.at(id).depths.insert(frame, stamp, std::move(m));
                                                 });
    }
    timer_ = create_wall_timer(std::chrono::milliseconds(15), [this]
                               { tick(); });
  }

private:
  bool valid(const Spec &c, const Stream &s, int64_t now_ns) const
  {
    if (!c.enabled || (!preferred_id_.empty() && c.id != preferred_id_) || !s.image || !s.info)
      return false;
    const auto im = ns(s.image->header.stamp), inf = ns(s.info->header.stamp);
    if (im <= 0 || im > now_ns || now_ns - im > 150000000LL)
      return false;
    if (s.image->header.frame_id != c.frame || s.info->header.frame_id != c.frame)
      return false;
    if (inf <= 0 || inf > now_ns || std::llabs(im - inf) > 500000000LL)
      return false;
    if (!s.image->width || !s.image->height || s.info->header.stamp.nanosec >= 1000000000u || s.image->header.stamp.nanosec >= 1000000000u ||
        !std::all_of(s.info->k.begin(), s.info->k.end(), [](double x)
                     { return std::isfinite(x); }) ||
        !std::all_of(s.info->d.begin(), s.info->d.end(), [](double x)
                     { return std::isfinite(x); }))
      return false;
    return s.info->width == s.image->width && s.info->height == s.image->height &&
           std::isfinite(s.info->k[0]) && std::isfinite(s.info->k[4]) &&
           s.info->k[0] > 0 && s.info->k[4] > 0;
  }
  Image::ConstSharedPtr matchingDepth(const Spec &c, Stream &s, int64_t now_ns) const
  {
    if (c.depth.empty() || !s.image)
      return {};
    auto *d = s.depths.nearest(c.frame, ns(s.image->header.stamp), 20000000LL);
    if (!d || d->stamp_ns > now_ns || now_ns - d->stamp_ns > 170000000LL ||
        d->value->width != s.image->width || d->value->height != s.image->height)
      return {};
    return d->value;
  }
  void tick()
  {
    const int64_t current = now().nanoseconds();
    const int64_t steady = std::chrono::duration_cast<std::chrono::nanoseconds>(
                               std::chrono::steady_clock::now().time_since_epoch())
                               .count();
    std_msgs::msg::String message;
    const bool published = scheduler_.dispatch(cameras_.size(), [&](std::size_t index)
                                               {
      const auto& c=cameras_[index];
      auto& s=streams_.at(c.id);
      if(!valid(c,s,current)){s.wait.reset();return false;}
      const auto stamp=ns(s.image->header.stamp);
      if(stamp<=s.last_published)return false;
      const auto depth=matchingDepth(c,s,current);
      if(!s.wait.ready(!c.depth.empty(),bool(depth),steady)){
        message.data=c.id+":WAITING_FOR_DEPTH";status_->publish(message);
        // Another camera may have a complete fresh acquisition.
        return false;
      }
      s.last_published=stamp;s.wait.reset();
      info_out_->publish(*s.info);
      if(depth)depth_out_->publish(*depth);
      img_out_->publish(*s.image);
      message.data=c.id+(depth?":RGBD":":RGB_ONLY");status_->publish(message);return true; });
    if (published)
      return;
    if (message.data.empty())
    {
      message.data = "NO_NEW_CALIBRATED_FRESH_CAMERA";
      status_->publish(message);
    }
  }
  std::vector<Spec> cameras_;
  nvwa::FairCameraScheduler scheduler_;
  std::map<std::string, Stream> streams_;
  std::string preferred_id_;
  rclcpp::Publisher<Image>::SharedPtr img_out_, depth_out_;
  rclcpp::Publisher<Info>::SharedPtr info_out_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(std::make_shared<CameraHub>());
  }
  catch (const std::exception &e)
  {
    RCLCPP_FATAL(rclcpp::get_logger("br_camera_hub"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
