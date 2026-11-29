#include "trt_runtime.hpp"
#include <nvwa_common/frame_age_gate.hpp>
#include <map>
#include <mutex>
#include <chrono>
#include <set>
#include <nvwa_common/latest_camera_inference_worker.hpp>
#include <nvwa_common/yolo_logo_decode.hpp>
#include <nvwa_interfaces/msg/mustika_detection.hpp>
using Image=sensor_msgs::msg::Image;
using Detection=nvwa_interfaces::msg::MustikaDetection;
class MustikaDetector final:public rclcpp::Node{
public:
  MustikaDetector():Node("br_tensorrt_mustika"){
    const auto path=declare_parameter<std::string>("engine_path","");
    const auto topic=declare_parameter<std::string>("image_topic","/br/camera/color/image_raw");
    const auto topics=declare_parameter<std::vector<std::string>>("image_topics",std::vector<std::string>{});
    const auto frames=declare_parameter<std::vector<std::string>>("optical_frames",std::vector<std::string>{});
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
    engine_=std::make_unique<nvwa_trt::Engine>(path,5,false,"mustika");
    check_only_=declare_parameter<bool>("check_model_only",false);
    if(check_only_){nvwa_trt::selfCheck(*engine_,declare_parameter<int>("model_check_runs",20));return;}
    std::vector<std::string> input_topics=topics,input_frames=frames;
    if(input_topics.empty()){
      if(topic.rfind("/br/",0)!=0||frame_.empty())
        throw std::invalid_argument("Legacy single-camera input requires explicit BR topic/frame");
      input_topics.push_back(topic);input_frames.push_back(frame_);
    }
    if(input_topics.size()!=input_frames.size()||input_topics.size()>16||
       std::set<std::string>(input_topics.begin(),input_topics.end()).size()!=input_topics.size()||
       std::set<std::string>(input_frames.begin(),input_frames.end()).size()!=input_frames.size())
      throw std::invalid_argument("Camera topic/frame mapping must be unique and one-to-one");
    for(size_t i=0;i<input_topics.size();++i)
      if(input_topics[i].rfind("/br/",0)!=0||input_frames[i].empty())
        throw std::invalid_argument("Only explicit local BR camera topics and frames are accepted");
    pub_=create_publisher<Detection>(output,1);
    worker_=std::make_unique<nvwa::LatestCameraInferenceWorker<Image::ConstSharedPtr>>(
      [this](const auto& item){process(item.camera_id,item.stamp_ns,*item.payload);});
    const auto qos=rclcpp::SensorDataQoS().keep_last(1);
    for(size_t i=0;i<input_topics.size();++i)
      subscribers_.push_back(create_subscription<Image>(input_topics[i],qos,
        [this,expected=input_frames[i]](Image::ConstSharedPtr m){
          if(!m||m->header.frame_id!=expected){++invalid_inputs_;return;}
          const auto stamp=int64_t(m->header.stamp.sec)*1000000000LL+m->header.stamp.nanosec;
          if(nvwa::classifyFrameAge(stamp,now().nanoseconds(),age_ns_)!=nvwa::FrameAgeState::Fresh){
            ++invalid_inputs_;return;
          }
          if(!worker_->push(expected,stamp,std::move(m)))++queue_rejections_;
        }));
    timer_=create_wall_timer(std::chrono::milliseconds(20),[this]{
      std::vector<std::pair<std::string,std_msgs::msg::Header>> expired;
      {std::lock_guard<std::mutex> lock(state_mutex_);
       for(const auto& item:last_)if(live_[item.first]&&!fresh(item.second)){
         live_[item.first]=false;expired.emplace_back(item.first,headers_[item.first]);}}
      for(const auto& item:expired)publishInvalid(item.first,item.second,"EXPIRED");
    });
  }
private:
  bool fresh(int64_t stamp)const{
    const auto n=now().nanoseconds();
    return stamp>0&&n>=stamp&&n-stamp<age_ns_;
  }
  void publishInvalid(const std::string& camera,const std_msgs::msg::Header& h,const std::string& reason){
    Detection out;out.header=h;if(out.header.frame_id.empty())out.header.frame_id=camera;
    out.image_width=0;out.image_height=0;out.valid=false;out.reason=reason;
    pub_->publish(out);
  }
  void process(const std::string& camera,int64_t queued_stamp,const Image& m){
    Detection out;out.header=m.header;out.image_width=m.width;out.image_height=m.height;
    const auto stamp=int64_t(m.header.stamp.sec)*1000000000LL+m.header.stamp.nanosec;
    if(m.header.frame_id!=camera||stamp!=queued_stamp||m.header.stamp.nanosec>=1000000000u||
       nvwa::classifyFrameAge(stamp,now().nanoseconds(),age_ns_)!=nvwa::FrameAgeState::Fresh){
      publishInvalid(camera,m.header,"INVALID_OR_EXPIRED_ACQUISITION");return;
    }
    {std::lock_guard<std::mutex> lock(state_mutex_);
     if(stamp<=last_[camera])return;
     last_[camera]=stamp;headers_[camera]=m.header;}
    try{
      const auto in=nvwa_trt::preprocess(m,engine_->width,engine_->height);
      const auto remaining_ns=age_ns_-(now().nanoseconds()-stamp);
      if(remaining_ns<=0){out.valid=false;out.reason="EXPIRED_BEFORE_GPU_ADMISSION";pub_->publish(out);return;}
      auto raw=engine_->infer(in.chw,remaining_ns/1000000LL);
      const auto d=nvwa::decodeLogo({raw.data(),engine_->anchors,5,engine_->channels_first},
        in.info,m.width,m.height,confidence_,iou_);
      if(nvwa::classifyFrameAge(stamp,now().nanoseconds(),age_ns_)!=nvwa::FrameAgeState::Fresh){
        out.valid=false;out.reason="RESULT_EXPIRED";
      }else{
        out.valid=d.valid;out.reason=d.valid?"BBOX_CANDIDATE":d.reason=="AMBIGUOUS_LOGO"?"AMBIGUOUS_MUSTIKA":d.reason=="CLIPPED_LOGO"?"CLIPPED_MUSTIKA":"NO_MUSTIKA";out.confidence=d.box.score;
        out.x1=d.box.x1;out.y1=d.box.y1;out.x2=d.box.x2;out.y2=d.box.y2;
      }
    }catch(const nvwa::GpuAdmissionTimeout& e){
      out.valid=false;out.reason="GPU_ADMISSION_TIMEOUT";
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"%s",e.what());
    }catch(const std::exception& e){
      out.valid=false;out.reason="INFERENCE_ERROR";
      RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),2000,"%s",e.what());
    }
    {std::lock_guard<std::mutex> lock(state_mutex_);live_[camera]=out.valid;}
    pub_->publish(out);
  }
public:
  bool checkOnly()const{return check_only_;}
private:
  bool check_only_=false;
  int64_t age_ns_=150000000;
  std::string frame_;
  std::mutex state_mutex_;
  std::map<std::string,int64_t> last_;
  std::map<std::string,bool> live_;
  std::map<std::string,std_msgs::msg::Header> headers_;
  uint64_t invalid_inputs_=0,queue_rejections_=0;
  double confidence_,iou_;
  std::unique_ptr<nvwa_trt::Engine> engine_;
  rclcpp::Publisher<Detection>::SharedPtr pub_;
  std::vector<rclcpp::Subscription<Image>::SharedPtr> subscribers_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<nvwa::LatestCameraInferenceWorker<Image::ConstSharedPtr>> worker_;
};
int main(int argc,char** argv){rclcpp::init(argc,argv);try{auto n=std::make_shared<MustikaDetector>();if(!n->checkOnly())rclcpp::spin(n);}catch(const std::exception& e){RCLCPP_FATAL(rclcpp::get_logger("br_tensorrt_mustika"),"%s",e.what());rclcpp::shutdown();return 1;}rclcpp::shutdown();return 0;}
