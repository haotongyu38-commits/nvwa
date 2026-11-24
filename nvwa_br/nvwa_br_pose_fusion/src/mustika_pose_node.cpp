#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <nvwa_interfaces/msg/mustika_detection.hpp>
#include <nvwa_interfaces/msg/mustika_pose.hpp>
#include <nvwa_common/mustika_fit.hpp>
#include <nvwa_common/acquisition_cache.hpp>
#include <cstring>
#include <memory>
#include <chrono>
using Image=sensor_msgs::msg::Image;
using Info=sensor_msgs::msg::CameraInfo;
using Detection=nvwa_interfaces::msg::MustikaDetection;
using Pose=nvwa_interfaces::msg::MustikaPose;
class MustikaNode final:public rclcpp::Node{
public:
  MustikaNode():Node("br_mustika_pose"){
    radius_=declare_parameter<double>("measured_radius_m",0.);
    scale_=declare_parameter<double>("depth_scale_16uc1_m",.001);
    age_=declare_parameter<double>("max_depth_skew_s",.020);
    if(!std::isfinite(radius_)||radius_<.03||radius_>.25||!std::isfinite(scale_)||scale_<=0||
       !std::isfinite(age_)||age_<0||age_>.020)throw std::invalid_argument("Measured radius and valid depth configuration required");
    pub_=create_publisher<Pose>("/br/vision/mustika_pose",1);
    info_=create_subscription<Info>(declare_parameter<std::string>("camera_info_topic","/br/camera/color/camera_info"),rclcpp::SensorDataQoS(),[this](Info::ConstSharedPtr m){
      if(camera_&&(camera_->header.frame_id!=m->header.frame_id||camera_->width!=m->width||camera_->height!=m->height||camera_->k!=m->k||camera_->d!=m->d))cache_.clear();
      camera_=m;
    });
    depth_=create_subscription<Image>(declare_parameter<std::string>("aligned_depth_topic","/br/camera/aligned_depth"),rclcpp::SensorDataQoS(),[this](Image::ConstSharedPtr m){
      if(m->header.stamp.sec<0||m->header.stamp.nanosec>=1000000000u)return;
      cache_.insert(m->header.frame_id,ns(m->header.stamp),m);
    });
    detections_=create_subscription<Detection>("/br/vision/mustika_detection",rclcpp::QoS(1).best_effort(),[this](Detection::ConstSharedPtr m){process(*m);});
    timer_=create_wall_timer(std::chrono::milliseconds(25),[this]{
      if(active_&&(std::chrono::duration<double>(std::chrono::steady_clock::now()-receipt_).count()>.2||
         now().nanoseconds()-last_ns_>200000000LL||now().nanoseconds()<last_ns_)){
        Pose out;out.header=last_header_;out.radius_m=radius_;out.reason="OBSERVATION_TIMEOUT";active_=false;pub_->publish(out);
      }
    });
  }
private:
  static int64_t ns(const builtin_interfaces::msg::Time& s){return int64_t(s.sec)*1000000000LL+s.nanosec;}
  std::optional<nvwa::DepthFrame> decode(const Image& m){
    const size_t bytes=m.encoding=="32FC1"?4:m.encoding=="16UC1"?2:0;
    if(!bytes||m.is_bigendian||!m.width||!m.height||m.width>4096||m.height>4096||
       m.step<size_t(m.width)*bytes||m.data.size()<size_t(m.step)*m.height)return std::nullopt;
    nvwa::DepthFrame d;d.width=m.width;d.height=m.height;d.meters.resize(d.width*d.height);
    for(size_t y=0;y<d.height;++y)for(size_t x=0;x<d.width;++x){
      const auto* p=m.data.data()+y*m.step+x*bytes;float value=0;
      if(bytes==4)std::memcpy(&value,p,4);else{uint16_t u;std::memcpy(&u,p,2);value=u*scale_;}
      d.meters[y*d.width+x]=value;
    }
    return d;
  }
  void process(const Detection& m){
    if(m.header.frame_id.empty()||m.header.stamp.sec<0||m.header.stamp.nanosec>=1000000000u)return;
    const auto stamp=ns(m.header.stamp),lag=now().nanoseconds()-stamp;
    if(stamp<=0||lag<0||lag>200000000LL||(m.header.frame_id==last_header_.frame_id&&stamp<=last_ns_))return;
    last_ns_=stamp;last_header_=m.header;active_=false;
    Pose out;out.header=m.header;out.radius_m=radius_;out.confidence=m.confidence;
    auto reject=[&](const std::string& reason){out.reason=reason;pub_->publish(out);};
    if(!m.valid||!std::isfinite(m.confidence)||m.confidence<.8||m.confidence>1){reject("NO_VALID_DETECTION");return;}
    if(!camera_||camera_->header.frame_id!=m.header.frame_id||camera_->width!=m.image_width||camera_->height!=m.image_height||
       std::any_of(camera_->d.begin(),camera_->d.end(),[](double d){return !std::isfinite(d)||std::abs(d)>1e-9;})){
      reject("MATCHED_RECTIFIED_CAMERA_REQUIRED");return;
    }
    const auto* e=cache_.nearest(m.header.frame_id,stamp,int64_t(std::llround(age_*1e9)));
    if(!e||e->value->width!=m.image_width||e->value->height!=m.image_height){reject("NO_MATCHED_DEPTH");return;}
    const auto d=decode(*e->value);if(!d){reject("INVALID_DEPTH");return;}
    const nvwa::CameraIntrinsics K{camera_->k[0],camera_->k[4],camera_->k[2],camera_->k[5]};
    const auto r=nvwa::localizeMustika(*d,K,m.x1,m.y1,m.x2,m.y2,radius_);
    out.depth_skew_ms=(e->stamp_ns-stamp)*1e-6;out.surface_coverage=r.coverage;out.occlusion_ratio=r.occlusion;
    out.expected_samples=r.samples;out.matched_samples=r.matched;out.reason=r.reason;
    if(r.valid){
      out.center_camera.x=r.center.x();out.center_camera.y=r.center.y();out.center_camera.z=r.center.z();
      out.surface_rmse_m=r.rmse_m;out.information_condition=r.condition;out.valid=true;
      active_=true;receipt_=std::chrono::steady_clock::now();
    }
    pub_->publish(out);
  }
  double radius_,scale_,age_;bool active_=false;int64_t last_ns_=0;std_msgs::msg::Header last_header_;
  std::chrono::steady_clock::time_point receipt_{};
  nvwa::AcquisitionCache<Image::ConstSharedPtr> cache_{16};Info::ConstSharedPtr camera_;
  rclcpp::Publisher<Pose>::SharedPtr pub_;rclcpp::Subscription<Info>::SharedPtr info_;
  rclcpp::Subscription<Image>::SharedPtr depth_;rclcpp::Subscription<Detection>::SharedPtr detections_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char** argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<MustikaNode>());}catch(const std::exception& e){RCLCPP_FATAL(rclcpp::get_logger("br_mustika_pose"),"%s",e.what());rclcpp::shutdown();return 1;}rclcpp::shutdown();return 0;}
