#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/string.hpp>
#include <yaml-cpp/yaml.h>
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

using Image=sensor_msgs::msg::Image;
using Info=sensor_msgs::msg::CameraInfo;
namespace {
struct Spec {
  std::string id, frame, image, info, depth;
  int priority=100;
  bool enabled=true;
};
int64_t ns(const builtin_interfaces::msg::Time& x){
  return int64_t(x.sec)*1000000000LL+int64_t(x.nanosec);
}
std::vector<Spec> load(const std::string& path){
  if(path.empty())throw std::invalid_argument("cameras_yaml must be set");
  const auto doc=YAML::LoadFile(path), cameras=doc["cameras"];
  if(!cameras||!cameras.IsSequence()||cameras.size()==0)
    throw std::invalid_argument("cameras must contain at least one camera");
  std::vector<Spec> v;std::set<std::string> used;
  for(const auto& c:cameras){
    Spec s;
    s.id=c["id"].as<std::string>();
    s.frame=c["optical_frame"].as<std::string>();
    s.image=c["rgb_topic"].as<std::string>();
    s.info=c["camera_info_topic"].as<std::string>();
    s.priority=c["priority"]?c["priority"].as<int>():100;
    s.enabled=c["enabled"]?c["enabled"].as<bool>():true;
    const std::string kind=c["kind"].as<std::string>();
    if(kind=="rgbd")s.depth=c["aligned_depth_topic"].as<std::string>();
    else if(kind!="usb_rgb")throw std::invalid_argument("unknown camera kind");
    if(s.id.empty()||s.frame.empty()||s.image.empty()||s.info.empty()||
       !used.insert(s.id).second)throw std::invalid_argument("invalid duplicate/empty camera");
    v.push_back(std::move(s));
  }
  std::stable_sort(v.begin(),v.end(),[](const Spec& a,const Spec& b){
    return a.priority<b.priority;
  });
  return v;
}
struct Stream {
  Image::ConstSharedPtr image,depth;
  Info::ConstSharedPtr info;
  rclcpp::Subscription<Image>::SharedPtr image_sub,depth_sub;
  rclcpp::Subscription<Info>::SharedPtr info_sub;
};
}
class CameraHub : public rclcpp::Node {
public:
  CameraHub():Node("br_flexible_camera_hub"),
    cameras_(load(declare_parameter<std::string>("cameras_yaml",""))){
    img_out_=create_publisher<Image>("/br/camera/color/image_raw",rclcpp::SensorDataQoS());
    info_out_=create_publisher<Info>("/br/camera/color/camera_info",rclcpp::SensorDataQoS());
    depth_out_=create_publisher<Image>("/br/camera/aligned_depth",rclcpp::SensorDataQoS());
    status_=create_publisher<std_msgs::msg::String>("/br/camera/status",10);
    for(const auto& c:cameras_){
      auto& a=streams_[c.id];
      a.image_sub=create_subscription<Image>(c.image,rclcpp::SensorDataQoS(),
        [this,id=c.id](Image::ConstSharedPtr m){streams_.at(id).image=std::move(m);});
      a.info_sub=create_subscription<Info>(c.info,rclcpp::SensorDataQoS(),
        [this,id=c.id](Info::ConstSharedPtr m){streams_.at(id).info=std::move(m);});
      if(!c.depth.empty())
        a.depth_sub=create_subscription<Image>(c.depth,rclcpp::SensorDataQoS(),
          [this,id=c.id](Image::ConstSharedPtr m){streams_.at(id).depth=std::move(m);});
    }
    timer_=create_wall_timer(std::chrono::milliseconds(15),[this]{tick();});
  }
private:
  bool valid(const Spec& c,const Stream& s,int64_t now_ns)const {
    if(!c.enabled||!s.image||!s.info)return false;
    const auto im=ns(s.image->header.stamp),inf=ns(s.info->header.stamp);
    if(im<=0||im>now_ns||now_ns-im>150000000LL)return false;
    if(s.image->header.frame_id!=c.frame||s.info->header.frame_id!=c.frame)return false;
    if(inf<=0||std::llabs(im-inf)>500000000LL)return false;
    return s.info->width==s.image->width&&s.info->height==s.image->height&&
       std::isfinite(s.info->k[0])&&std::isfinite(s.info->k[4])&&
       s.info->k[0]>0&&s.info->k[4]>0;
  }
  bool matchingDepth(const Spec& c,const Stream& s)const {
    if(c.depth.empty()||!s.depth||!s.image)return false;
    return s.depth->header.frame_id==c.frame &&
      s.depth->width==s.image->width && s.depth->height==s.image->height &&
      ns(s.depth->header.stamp)>0 &&
      std::llabs(ns(s.depth->header.stamp)-ns(s.image->header.stamp))<=30000000LL;
  }
  void tick() {
    const int64_t current=now().nanoseconds();
    const Spec* picked=nullptr;
    for(const auto& c:cameras_){
      const auto& s=streams_.at(c.id);
      if(valid(c,s,current)){picked=&c;break;}
    }
    std_msgs::msg::String message;
    if(!picked){
      message.data="NO_CALIBRATED_FRESH_CAMERA";
      status_->publish(message);return;
    }
    const auto& s=streams_.at(picked->id);
    message.data=picked->id+(matchingDepth(*picked,s)?":RGBD":":RGB_ONLY");
    status_->publish(message);
    const auto stamp=ns(s.image->header.stamp);
    if(last_id_==picked->id && last_stamp_==stamp)return;
    last_id_=picked->id;last_stamp_=stamp;
    // Never change frame IDs. Never use depth from another camera.
    img_out_->publish(*s.image);
    info_out_->publish(*s.info);
    if(matchingDepth(*picked,s))depth_out_->publish(*s.depth);
    // With no matching depth the downstream timestamp/frame gate must reject
    // any previously published stale depth, and fall back to monocular PnP.
  }
  std::vector<Spec> cameras_;
  std::map<std::string,Stream> streams_;
  std::string last_id_;
  int64_t last_stamp_=0;
  rclcpp::Publisher<Image>::SharedPtr img_out_,depth_out_;
  rclcpp::Publisher<Info>::SharedPtr info_out_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char**argv){
  rclcpp::init(argc,argv);
  try{rclcpp::spin(std::make_shared<CameraHub>());}
  catch(const std::exception& e){
    RCLCPP_FATAL(rclcpp::get_logger("br_camera_hub"),"%s",e.what());
    rclcpp::shutdown();return 1;
  }
  rclcpp::shutdown();return 0;
}
