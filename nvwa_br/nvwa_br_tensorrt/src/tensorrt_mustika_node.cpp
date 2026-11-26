#include "trt_runtime.hpp"
#include <nvwa_common/frame_age_gate.hpp>
#include <map>
#include <nvwa_common/yolo_logo_decode.hpp>
#include <nvwa_interfaces/msg/mustika_detection.hpp>
using Image=sensor_msgs::msg::Image;
using Detection=nvwa_interfaces::msg::MustikaDetection;
class MustikaDetector final:public rclcpp::Node{
public:
  MustikaDetector():Node("br_tensorrt_mustika"){
    const auto path=declare_parameter<std::string>("engine_path","");
    const auto topic=declare_parameter<std::string>("image_topic","/br/camera/color/image_raw");
    const auto age=declare_parameter<double>("max_inference_age_s",.15);
    if(!std::isfinite(age)||age<=0||age>1.)throw std::invalid_argument("Invalid inference age");
    age_ns_=int64_t(std::llround(age*1e9));
    frame_=declare_parameter<std::string>("optical_frame","");
    const auto output=declare_parameter<std::string>("output_topic","/br/vision/mustika_detection");
    if(output.rfind("/br/vision/",0)!=0)throw std::invalid_argument("Local vision output required");
    confidence_=declare_parameter<double>("confidence",.8);
    iou_=declare_parameter<double>("nms_iou",.5);
    if(path.empty()||!std::isfinite(confidence_)||confidence_<=0||confidence_>1||
       !std::isfinite(iou_)||iou_<=0||iou_>=1)throw std::invalid_argument("Invalid Mustika engine configuration");
    engine_=std::make_unique<nvwa_trt::Engine>(path,5);
    check_only_=declare_parameter<bool>("check_model_only",false);
    if(check_only_){nvwa_trt::selfCheck(*engine_,declare_parameter<int>("model_check_runs",20));return;}
    pub_=create_publisher<Detection>(output,1);
    sub_=create_subscription<Image>(topic,rclcpp::SensorDataQoS().keep_last(1),[this](Image::ConstSharedPtr m){
      Detection out;out.header=m->header;out.image_width=m->width;out.image_height=m->height;
      const auto stamp=int64_t(m->header.stamp.sec)*1000000000LL+m->header.stamp.nanosec;
      const auto fresh=[&]{return nvwa::classifyFrameAge(stamp,now().nanoseconds(),age_ns_)==nvwa::FrameAgeState::Fresh;};
      if(m->header.frame_id.empty()||(!frame_.empty()&&m->header.frame_id!=frame_)||
         m->header.stamp.nanosec>=1000000000u||!fresh()){
        out.valid=false;out.reason="INVALID_OR_EXPIRED_ACQUISITION";pub_->publish(out);return;
      }
      if(!last_.count(m->header.frame_id)&&last_.size()>=16){
        out.valid=false;out.reason="CAMERA_CAPACITY";pub_->publish(out);return;
      }
      auto& last=last_[m->header.frame_id];
      if(stamp<=last){
        out.valid=false;out.reason="REPLAY_OR_REORDERED_FRAME";pub_->publish(out);return;
      }
      last=stamp;
      try{
        const auto in=nvwa_trt::preprocess(*m,engine_->width,engine_->height);
        auto raw=engine_->infer(in.chw);
        const auto d=nvwa::decodeLogo({raw.data(),engine_->anchors,5,engine_->channels_first},
          in.info,m->width,m->height,confidence_,iou_);
        if(!fresh()){
          out.valid=false;out.reason="RESULT_EXPIRED";pub_->publish(out);return;
        }
        out.valid=d.valid;out.reason=d.valid?"BBOX_CANDIDATE":d.reason=="AMBIGUOUS_LOGO"?"AMBIGUOUS_MUSTIKA":d.reason=="CLIPPED_LOGO"?"CLIPPED_MUSTIKA":"NO_MUSTIKA";out.confidence=d.box.score;
        out.x1=d.box.x1;out.y1=d.box.y1;out.x2=d.box.x2;out.y2=d.box.y2;
      }catch(const std::exception& e){
        out.valid=false;out.reason="INFERENCE_ERROR";
        RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),2000,"%s",e.what());
      }
      pub_->publish(out);
    });
  }
public:
  bool checkOnly()const{return check_only_;}
private:
  bool check_only_=false;
  int64_t age_ns_=150000000;
  std::string frame_;
  std::map<std::string,int64_t> last_;
  double confidence_,iou_;
  std::unique_ptr<nvwa_trt::Engine> engine_;
  rclcpp::Publisher<Detection>::SharedPtr pub_;
  rclcpp::Subscription<Image>::SharedPtr sub_;
};
int main(int argc,char** argv){rclcpp::init(argc,argv);try{auto n=std::make_shared<MustikaDetector>();if(!n->checkOnly())rclcpp::spin(n);}catch(const std::exception& e){RCLCPP_FATAL(rclcpp::get_logger("br_tensorrt_mustika"),"%s",e.what());rclcpp::shutdown();return 1;}rclcpp::shutdown();return 0;}
