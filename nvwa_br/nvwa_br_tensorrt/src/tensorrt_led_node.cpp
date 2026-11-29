#include "trt_runtime.hpp"
#include <nvwa_common/yolo_led_decode.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <set>
#include <chrono>
#include <map>
#include <mutex>
#include <nvwa_common/frame_age_gate.hpp>
#include <nvwa_common/latest_camera_inference_worker.hpp>

using Image=sensor_msgs::msg::Image;
using Array=diagnostic_msgs::msg::DiagnosticArray;
using Status=diagnostic_msgs::msg::DiagnosticStatus;
class LedDetector final:public rclcpp::Node{
public:
  LedDetector():Node("br_tensorrt_led"){
    const auto path=declare_parameter<std::string>("engine_path","");
    const auto topic=declare_parameter<std::string>("image_topic","");
    const auto topics=declare_parameter<std::vector<std::string>>("image_topics",std::vector<std::string>{});
    const auto frames=declare_parameter<std::vector<std::string>>("optical_frames",std::vector<std::string>{});
    const auto output=declare_parameter<std::string>("output_topic","/br/diagnostics/led_candidates");
    names_=declare_parameter<std::vector<std::string>>("class_names",std::vector<std::string>{});
    frame_=declare_parameter<std::string>("optical_frame","");
    confidence_=declare_parameter<double>("confidence",.75);
    margin_=declare_parameter<double>("color_margin",.15);
    nms_=declare_parameter<double>("nms_iou",.5);
    const double ttl=declare_parameter<double>("ttl_s",.3);
    const std::set<std::string> unique(names_.begin(),names_.end());
    if(path.empty()||names_.size()<2||names_.size()>16||unique.size()!=names_.size()||
       unique.count("")||!(confidence_>0&&confidence_<=1)||!(margin_>0&&margin_<=1)||
       !(nms_>0&&nms_<1)||!(ttl>0&&ttl<=1))
      throw std::invalid_argument("Invalid LED model/class manifest or thresholds");
    ttl_=int64_t(ttl*1e9);
    engine_=std::make_unique<nvwa_trt::Engine>(path,4+names_.size(),true,"led");
    check_=declare_parameter<bool>("check_model_only",false);
    if(check_){nvwa_trt::selfCheck(*engine_,declare_parameter<int>("model_check_runs",20));return;}
    const bool original_camera=topic=="/image_raw"||topic=="/image_rect"||topic=="/image_resized";
    if(output.rfind("/br/diagnostics/",0)!=0)
      throw std::invalid_argument("Explicit local BR diagnostic output required");
    std::vector<std::string> input_topics=topics,input_frames=frames;
    if(input_topics.empty()){
      if((topic.rfind("/br/",0)!=0&&!original_camera)||frame_.empty())
        throw std::invalid_argument("Legacy single-camera input requires explicit topic/frame");
      input_topics.push_back(topic);input_frames.push_back(frame_);
    }
    if(input_topics.size()!=input_frames.size()||input_topics.size()>16||
       std::set<std::string>(input_topics.begin(),input_topics.end()).size()!=input_topics.size()||
       std::set<std::string>(input_frames.begin(),input_frames.end()).size()!=input_frames.size())
      throw std::invalid_argument("LED camera topic/frame mapping must be unique and one-to-one");
    for(size_t i=0;i<input_topics.size();++i)
      if((input_topics[i].rfind("/br/",0)!=0&&input_topics[i]!="/image_raw"&&input_topics[i]!="/image_rect"&&input_topics[i]!="/image_resized")||input_frames[i].empty())
        throw std::invalid_argument("LED accepts only explicit BR camera topics and frames");
    pub_=create_publisher<Array>(output,1);
    worker_=std::make_unique<nvwa::LatestCameraInferenceWorker<Image::ConstSharedPtr>>(
      [this](const auto& item){process(item.camera_id,item.stamp_ns,*item.payload);});
    const auto qos=rclcpp::SensorDataQoS().keep_last(1);
    for(size_t i=0;i<input_topics.size();++i)
      subscribers_.push_back(create_subscription<Image>(input_topics[i],qos,
        [this,expected=input_frames[i]](Image::ConstSharedPtr m){
          if(!m||m->header.frame_id!=expected){++invalid_inputs_;return;}
          const auto stamp=int64_t(m->header.stamp.sec)*1000000000LL+m->header.stamp.nanosec;
          if(nvwa::classifyFrameAge(stamp,now().nanoseconds(),ttl_)!=nvwa::FrameAgeState::Fresh){
            ++invalid_inputs_;return;
          }
          if(!worker_->push(expected,stamp,std::move(m)))++queue_rejections_;
        }));
    timer_=create_wall_timer(std::chrono::milliseconds(20),[this]{
      std::vector<std::pair<std::string,std_msgs::msg::Header>> expired;
      {std::lock_guard<std::mutex> lock(state_mutex_);
       for(const auto& item:last_)if(live_[item.first]&&!fresh(item.second)){
         live_[item.first]=false;expired.emplace_back(item.first,headers_[item.first]);}}
      for(const auto& item:expired)publish(item.first,item.second,0,0,{},"EXPIRED");
    });
  }
  bool checkOnly()const{return check_;}
private:
  bool fresh(int64_t stamp)const{
    const auto n=now().nanoseconds();
    return stamp>0&&n>=stamp&&n-stamp<ttl_;
  }
  void publish(const std::string& camera,const std_msgs::msg::Header& header,uint32_t width,uint32_t height,const std::vector<nvwa::LedBox>& boxes,
      const std::string& reason){
    Array out;out.header=header;
    auto add=[](Status& s,const std::string& key,const std::string& value){
      diagnostic_msgs::msg::KeyValue kv;kv.key=key;kv.value=value;s.values.push_back(kv);
    };
    Status summary;summary.name="led/frame";summary.hardware_id=camera;
    summary.level=boxes.empty()?Status::WARN:Status::OK;summary.message=reason;
    add(summary,"diagnostic_only","true");add(summary,"count",std::to_string(boxes.size()));
    add(summary,"image_width",std::to_string(width));
    add(summary,"image_height",std::to_string(height));
    out.status.push_back(summary);
    for(std::size_t i=0;i<boxes.size();++i){
      const auto& b=boxes[i];Status s;s.name="led/candidate/"+std::to_string(i);
      s.hardware_id=camera;s.level=Status::OK;s.message="COLOR_CANDIDATE";
      add(s,"color",names_.at(std::size_t(b.color)));add(s,"confidence",std::to_string(b.score));
      add(s,"x1",std::to_string(b.x1));add(s,"y1",std::to_string(b.y1));
      add(s,"x2",std::to_string(b.x2));add(s,"y2",std::to_string(b.y2));
      out.status.push_back(std::move(s));
    }
    {std::lock_guard<std::mutex> lock(state_mutex_);live_[camera]=!boxes.empty();}
    pub_->publish(out);
  }
  void process(const std::string& camera,int64_t queued_stamp,const Image& m){
    const int64_t stamp=int64_t(m.header.stamp.sec)*1000000000LL+m.header.stamp.nanosec;
    if(m.header.frame_id!=camera||stamp!=queued_stamp||!fresh(stamp)){
      publish(camera,m.header,m.width,m.height,{},"WRONG_FRAME_OR_STAMP");return;
    }
    {std::lock_guard<std::mutex> lock(state_mutex_);
     if(stamp<=last_[camera])return;last_[camera]=stamp;headers_[camera]=m.header;}
    try{
      const auto in=nvwa_trt::preprocess(m,engine_->width,engine_->height);
      const auto remaining_ns=ttl_-(now().nanoseconds()-stamp);
      if(remaining_ns<=0){publish(camera,m.header,m.width,m.height,{},"EXPIRED_BEFORE_GPU_ADMISSION");return;}
      const auto raw=engine_->infer(in.chw,remaining_ns/1000000LL);
      const auto d=nvwa::decodeLed(raw,engine_->anchors,names_.size(),engine_->channels_first,
        in.info.scale,in.info.pad_x,in.info.pad_y,m.width,m.height,confidence_,margin_,nms_);
      if(!fresh(stamp)){publish(camera,m.header,m.width,m.height,{},"RESULT_EXPIRED");return;}
      publish(camera,m.header,m.width,m.height,d.valid?d.boxes:std::vector<nvwa::LedBox>{},d.reason);
    }catch(const nvwa::GpuAdmissionTimeout& e){
      publish(camera,m.header,m.width,m.height,{},"GPU_ADMISSION_TIMEOUT");
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"%s",e.what());
    }catch(const std::exception& e){
      publish(camera,m.header,m.width,m.height,{},"INFERENCE_ERROR");
      RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),2000,"%s",e.what());
    }
  }
  bool check_=false;
  int64_t ttl_=0;
  std::mutex state_mutex_;
  std::map<std::string,int64_t> last_;
  std::map<std::string,bool> live_;
  std::map<std::string,std_msgs::msg::Header> headers_;
  uint64_t invalid_inputs_=0,queue_rejections_=0;
  double confidence_,margin_,nms_;
  std::string frame_;
  std::vector<std::string> names_;
  std::unique_ptr<nvwa_trt::Engine> engine_;
  rclcpp::Publisher<Array>::SharedPtr pub_;
  std::vector<rclcpp::Subscription<Image>::SharedPtr> subscribers_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<nvwa::LatestCameraInferenceWorker<Image::ConstSharedPtr>> worker_;
};
int main(int argc,char** argv){
  rclcpp::init(argc,argv);
  try{auto n=std::make_shared<LedDetector>();if(!n->checkOnly())rclcpp::spin(n);}
  catch(const std::exception& e){
    RCLCPP_FATAL(rclcpp::get_logger("br_tensorrt_led"),"%s",e.what());
    rclcpp::shutdown();return 1;
  }
  rclcpp::shutdown();return 0;
}
