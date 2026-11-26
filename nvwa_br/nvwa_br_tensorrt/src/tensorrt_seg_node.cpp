#include "trt_seg_runtime.hpp"
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <set>

using Image=sensor_msgs::msg::Image;
using Array=diagnostic_msgs::msg::DiagnosticArray;
using Status=diagnostic_msgs::msg::DiagnosticStatus;
// Opt-in diagnostic node, one configured camera. No authoritative pose output.
// Each result is a complete batch on one topic (mask bytes are run-length encoded).
class SegNode final:public rclcpp::Node{
public:
  SegNode():Node("br_tensorrt_seg"){
    const auto path=declare_parameter<std::string>("engine_path","");
    const auto input=declare_parameter<std::string>("input_tensor","");
    const auto detection=declare_parameter<std::string>("detection_tensor","");
    const auto prototype=declare_parameter<std::string>("prototype_tensor","");
    names_=declare_parameter<std::vector<std::string>>("class_names",std::vector<std::string>{});
    const int masks=declare_parameter<int>("mask_coefficients",0);
    grid_=declare_parameter<std::string>("pixel_grid","");
    frame_=declare_parameter<std::string>("optical_frame","");
    const auto topic=declare_parameter<std::string>("image_topic","");
    const auto output=declare_parameter<std::string>("output_topic","/br/diagnostics/seg_frame");
    conf_=declare_parameter<double>("confidence",.5);
    iou_=declare_parameter<double>("nms_iou",.5);
    const double age=declare_parameter<double>("max_age_s",.3);
    const std::set<std::string> distinct(names_.begin(),names_.end());
    if(names_.empty()||names_.size()>128||distinct.size()!=names_.size()||distinct.count("")||
       masks<1||masks>64||!(conf_>0&&conf_<=1)||!(iou_>0&&iou_<1)||!(age>0&&age<=1))
      throw std::invalid_argument("Invalid Seg model manifest");
    age_=int64_t(age*1e9);
    engine_=std::make_unique<nvwa_trt::SegEngine>(path,input,detection,prototype,names_.size(),size_t(masks));
    check_=declare_parameter<bool>("check_model_only",false);
    if(check_){
      const int runs=declare_parameter<int>("model_check_runs",20);
      if(runs<1||runs>200)throw std::invalid_argument("Invalid check run count");
      std::vector<float> chw(size_t(3)*engine_->width*engine_->height,114.f/255.f);
      for(int i=0;i<runs;++i){
        auto o=engine_->infer(chw);
        auto finite=[](const auto& v){return std::all_of(v.begin(),v.end(),[](float f){return std::isfinite(f);});};
        if(!finite(o.detections)||!finite(o.prototypes))throw std::runtime_error("Nonfinite Seg output");
      }
      RCLCPP_INFO(get_logger(),"SEG_BINDING_SMOKE_PASS: both raw outputs finite; no accuracy claim");
      return;
    }
    if(topic.rfind("/br/",0)!=0||output.rfind("/br/diagnostics/",0)!=0||frame_.empty()||grid_.empty())
      throw std::invalid_argument("Explicit local BR camera and verified grid required");
    pub_=create_publisher<Array>(output,1);
    sub_=create_subscription<Image>(topic,rclcpp::SensorDataQoS().keep_last(1),
      [this](Image::ConstSharedPtr msg){process(*msg);});
    timer_=create_wall_timer(std::chrono::milliseconds(20),[this]{
      if(live_&&!fresh(last_))publish(header_,0,0,{"EXPIRED",{}});
    });
  }
  bool checkOnly()const{return check_;}
private:
  bool fresh(int64_t s)const{const auto n=now().nanoseconds();return s>0&&n>=s&&n-s<age_;}
  static void add(Status& s,const std::string& k,const std::string& v){
    diagnostic_msgs::msg::KeyValue item;item.key=k;item.value=v;s.values.push_back(std::move(item));
  }
  // Encode foreground runs as start:length, in row-major original-grid order.
  // Bound serialized size and reject entire batch on excess; no partial masks.
  static std::string encode(const std::vector<uint8_t>& m){
    std::string out;
    for(size_t i=0;i<m.size();){
      if(!m[i]){++i;continue;}
      const size_t start=i;
      while(i<m.size()&&m[i])++i;
      if(!out.empty())out+=',';
      out+=std::to_string(start)+":"+std::to_string(i-start);
      if(out.size()>262144)throw std::runtime_error("Mask serialization budget exceeded");
    }
    return out;
  }
  void publish(const std_msgs::msg::Header& h,int w,int height,const nvwa::SegFrame& result){
    Array out;out.header=h;
    Status summary;summary.name="seg/frame";summary.hardware_id=frame_;
    summary.level=result.instances.empty()?Status::WARN:Status::OK;summary.message=result.reason;
    add(summary,"diagnostic_only","true");add(summary,"pixel_grid",grid_);
    add(summary,"width",std::to_string(w));add(summary,"height",std::to_string(height));
    add(summary,"count",std::to_string(result.instances.size()));
    out.status.push_back(summary);
    size_t bytes=0;
    for(size_t i=0;i<result.instances.size();++i){
      const auto& inst=result.instances[i];const auto& b=inst.box;
      Status s;s.name="seg/instance/"+std::to_string(i);s.hardware_id=frame_;s.level=Status::OK;
      s.message="MASK_CANDIDATE";
      add(s,"class_id",std::to_string(b.class_id));add(s,"class_name",names_.at(size_t(b.class_id)));
      add(s,"confidence",std::to_string(b.score));add(s,"x1",std::to_string(b.x1));add(s,"y1",std::to_string(b.y1));
      add(s,"x2",std::to_string(b.x2));add(s,"y2",std::to_string(b.y2));
      auto rle=encode(inst.mask);bytes+=rle.size();
      if(bytes>1048576)throw std::runtime_error("Frame serialization budget exceeded");
      add(s,"mask_runs",rle);out.status.push_back(std::move(s));
    }
    live_=!result.instances.empty();pub_->publish(out);
  }
  void process(const Image& m){
    const int64_t s=int64_t(m.header.stamp.sec)*1000000000LL+m.header.stamp.nanosec;
    if(m.header.frame_id!=frame_||s<=last_||!fresh(s)){
      publish(m.header,0,0,{"WRONG_FRAME_OR_STAMP",{}});return;
    }
    last_=s;header_=m.header;
    try{
      const auto in=nvwa_trt::preprocess(m,engine_->width,engine_->height);
      const auto raw=engine_->infer(in.chw);
      auto result=engine_->decode(raw,in.info,m.width,m.height,conf_,iou_);
      if(!fresh(s)){publish(m.header,0,0,{"RESULT_EXPIRED",{}});return;}
      publish(m.header,m.width,m.height,result);
    }catch(const std::exception& e){
      publish(m.header,0,0,{"SEG_INFERENCE_OR_DECODE_ERROR",{}});
      RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),2000,"%s",e.what());
    }
  }
  std::vector<std::string> names_;
  std::string frame_,grid_;
  bool live_=false,check_=false;
  int64_t last_=0,age_=0;
  double conf_,iou_;
  std_msgs::msg::Header header_;
  std::unique_ptr<nvwa_trt::SegEngine> engine_;
  rclcpp::Publisher<Array>::SharedPtr pub_;
  rclcpp::Subscription<Image>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char** argv){
  rclcpp::init(argc,argv);
  try{auto n=std::make_shared<SegNode>();if(!n->checkOnly())rclcpp::spin(n);}
  catch(const std::exception& e){
    RCLCPP_FATAL(rclcpp::get_logger("br_tensorrt_seg"),"%s",e.what());
    rclcpp::shutdown();return 1;
  }
  rclcpp::shutdown();return 0;
}
