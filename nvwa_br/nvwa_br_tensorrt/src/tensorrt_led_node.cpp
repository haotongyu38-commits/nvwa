#include "trt_runtime.hpp"
#include <nvwa_common/yolo_led_decode.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <set>
#include <chrono>

using Image=sensor_msgs::msg::Image;
using Array=diagnostic_msgs::msg::DiagnosticArray;
using Status=diagnostic_msgs::msg::DiagnosticStatus;
class LedDetector final:public rclcpp::Node{
public:
  LedDetector():Node("br_tensorrt_led"){
    const auto path=declare_parameter<std::string>("engine_path","");
    const auto topic=declare_parameter<std::string>("image_topic","");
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
    engine_=std::make_unique<nvwa_trt::Engine>(path,4+names_.size(),true);
    check_=declare_parameter<bool>("check_model_only",false);
    if(check_){nvwa_trt::selfCheck(*engine_,declare_parameter<int>("model_check_runs",20));return;}
    const bool original_camera=topic=="/image_raw"||topic=="/image_rect"||topic=="/image_resized";
    if((topic.rfind("/br/",0)!=0&&!original_camera)||output.rfind("/br/diagnostics/",0)!=0||frame_.empty())
      throw std::invalid_argument("Explicit local BR image, frame and diagnostic output required");
    pub_=create_publisher<Array>(output,1);
    sub_=create_subscription<Image>(topic,rclcpp::SensorDataQoS().keep_last(1),
      [this](Image::ConstSharedPtr m){process(*m);});
    timer_=create_wall_timer(std::chrono::milliseconds(20),[this]{
      if(live_&&!fresh(last_))publish(last_header_,{},"EXPIRED");
    });
  }
  bool checkOnly()const{return check_;}
private:
  bool fresh(int64_t stamp)const{
    const auto n=now().nanoseconds();
    return stamp>0&&n>=stamp&&n-stamp<ttl_;
  }
  void publish(const std_msgs::msg::Header& header,const std::vector<nvwa::LedBox>& boxes,
      const std::string& reason){
    Array out;out.header=header;
    auto add=[](Status& s,const std::string& key,const std::string& value){
      diagnostic_msgs::msg::KeyValue kv;kv.key=key;kv.value=value;s.values.push_back(kv);
    };
    Status summary;summary.name="led/frame";summary.hardware_id=frame_;
    summary.level=boxes.empty()?Status::WARN:Status::OK;summary.message=reason;
    add(summary,"diagnostic_only","true");add(summary,"count",std::to_string(boxes.size()));
    add(summary,"image_width",std::to_string(width_));
    add(summary,"image_height",std::to_string(height_));
    out.status.push_back(summary);
    for(std::size_t i=0;i<boxes.size();++i){
      const auto& b=boxes[i];Status s;s.name="led/candidate/"+std::to_string(i);
      s.hardware_id=frame_;s.level=Status::OK;s.message="COLOR_CANDIDATE";
      add(s,"color",names_.at(std::size_t(b.color)));add(s,"confidence",std::to_string(b.score));
      add(s,"x1",std::to_string(b.x1));add(s,"y1",std::to_string(b.y1));
      add(s,"x2",std::to_string(b.x2));add(s,"y2",std::to_string(b.y2));
      out.status.push_back(std::move(s));
    }
    live_=!boxes.empty();pub_->publish(out);
  }
  void process(const Image& m){
    const int64_t stamp=int64_t(m.header.stamp.sec)*1000000000LL+m.header.stamp.nanosec;
    width_=m.width;height_=m.height;
    if(m.header.frame_id!=frame_||stamp<=last_||!fresh(stamp)){
      publish(m.header,{},"WRONG_FRAME_OR_STAMP");return;
    }
    last_=stamp;last_header_=m.header;
    try{
      const auto in=nvwa_trt::preprocess(m,engine_->width,engine_->height);
      const auto raw=engine_->infer(in.chw);
      const auto d=nvwa::decodeLed(raw,engine_->anchors,names_.size(),engine_->channels_first,
        in.info.scale,in.info.pad_x,in.info.pad_y,m.width,m.height,confidence_,margin_,nms_);
      if(!fresh(stamp)){publish(m.header,{},"RESULT_EXPIRED");return;}
      publish(m.header,d.valid?d.boxes:std::vector<nvwa::LedBox>{},d.reason);
    }catch(const std::exception& e){
      publish(m.header,{},"INFERENCE_ERROR");
      RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),2000,"%s",e.what());
    }
  }
  bool check_=false,live_=false;
  int64_t ttl_=0,last_=0;
  uint32_t width_=0,height_=0;
  double confidence_,margin_,nms_;
  std::string frame_;
  std::vector<std::string> names_;
  std_msgs::msg::Header last_header_;
  std::unique_ptr<nvwa_trt::Engine> engine_;
  rclcpp::Publisher<Array>::SharedPtr pub_;
  rclcpp::Subscription<Image>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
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
