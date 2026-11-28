#include "b54_aux_worker.hpp"
#include "b54_raw_preview_producer.hpp"
#include <nvwa_common/acquisition_cache.hpp>
#include <mutex>
#include <map>
#include <cstdlib>
#include <cmath>
#include <stdexcept>
#include <memory>
using namespace b54aux;
// No BoxPipeline, no depth subscription, no Isaac requirement.
// External RGB driver owns the device; this process has one raw subscription.
class RgbAux final:public rclcpp::Node{
 std::mutex mutex_;
 nvwa::AcquisitionCache<Info::ConstSharedPtr> infos_{12};
 std::unique_ptr<b54::RawPreviewProducer> preview_;
 std::unique_ptr<Worker> worker_;
 rclcpp::Subscription<Info>::SharedPtr info_;
 rclcpp::Subscription<Image>::SharedPtr rgb_;
 int64_t last_=0;
 std::string frame_;
 static std::string env(const char* k,const char* d){auto v=std::getenv(k);return v&&*v?v:d;}
public:
 RgbAux():Node("br_b54_rgb_aux"){
  auto path=env("B54_RAW_PREVIEW_SHM","");
  if(path.empty())throw std::runtime_error("RGB auxiliary shared-memory session missing");
  auto cfg=Config::env();cfg.standalone=true;
  if(cfg.stone_engine.empty()&&cfg.logo_engine.empty())throw std::runtime_error("No enabled RGB auxiliary model");
  preview_=std::make_unique<b54::RawPreviewProducer>(path);
  auto pub=create_publisher<Diag>("/br/diagnostics/b54_aux_preview",rclcpp::SensorDataQoS().keep_last(2));
  worker_=std::make_unique<Worker>(cfg,pub,[this](Image::ConstSharedPtr m){
    AuxInput a;a.rgb=m;std::lock_guard<std::mutex> lock(mutex_);
    // Never substitute intrinsics from another camera or resolution.
    // Most camera drivers stamp CameraInfo with the corresponding image.
    auto* k=infos_.nearest(m->header.frame_id,stamp(m->header),40000000LL);
    if(k)a.info=k->value;
    return a;
  },[this]{return now().nanoseconds();});
  info_=create_subscription<Info>(env("B54_RGB_INFO_TOPIC","/br/rgb_only/camera_info"),
   rclcpp::SensorDataQoS().keep_last(4),[this](Info::ConstSharedPtr m){
    if(!m||m->header.frame_id.empty()||m->header.stamp.nanosec>=1000000000u||stamp(m->header)<=0)return;
    auto t=stamp(m->header);auto f=m->header.frame_id;
    std::lock_guard<std::mutex> lock(mutex_);infos_.insert(std::move(f),t,std::move(m));
   });
  rgb_=create_subscription<Image>(env("B54_RGB_IMAGE_TOPIC","/br/rgb_only/image_raw"),
   rclcpp::SensorDataQoS().keep_last(1),[this](Image::ConstSharedPtr m){
    if(!m||m->header.frame_id.empty()||m->header.stamp.nanosec>=1000000000u||!m->width||!m->height||
       m->width>4096||m->height>4096||(m->encoding!="rgb8"&&m->encoding!="bgr8")||
       m->step<size_t(m->width)*3||m->data.size()<size_t(m->step)*m->height)return;
    auto t=stamp(m->header),age=now().nanoseconds()-t;
    if(t<=0||age<0||age>250000000LL||(frame_==m->header.frame_id&&t<=last_))return;
    frame_=m->header.frame_id;last_=t;
    preview_->submit(m);worker_->submit(std::move(m));
   });
  preview_->start();worker_->start();
  RCLCPP_INFO(get_logger(),"RGB-only Stone/Logo ready; no depth or box model required");
 }
 ~RgbAux() override{if(worker_)worker_->shutdown();if(preview_)preview_->shutdown();}
};
int main(int argc,char** argv){
 rclcpp::init(argc,argv);cv::setNumThreads(2);
 try{rclcpp::spin(std::make_shared<RgbAux>());}
 catch(const std::exception& e){RCLCPP_FATAL(rclcpp::get_logger("br_b54_rgb_aux"),"%s",e.what());rclcpp::shutdown();return 1;}
 rclcpp::shutdown();return 0;
}
