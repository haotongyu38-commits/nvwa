#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <nvwa_common/model_mode_router.hpp>
#include <array>
#include <chrono>
#include <cstdint>
#include <cmath>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using Image=sensor_msgs::msg::Image;
using Diag=diagnostic_msgs::msg::DiagnosticArray;
using Status=diagnostic_msgs::msg::DiagnosticStatus;
// Local perception-only image dispatch. Single-threaded executor owns policy.
// No mission or TR subscriptions, control output, or new camera drivers.
class VisionRouter final:public rclcpp::Node {
public:
  VisionRouter():Node("br_vision_mode_router"){
    topics_={declare_parameter<std::string>("head_image_topic",""),
             declare_parameter<std::string>("wrist_image_topic","")};
    frames_={declare_parameter<std::string>("head_optical_frame",""),
             declare_parameter<std::string>("wrist_optical_frame","")};
    mode_=declare_parameter<std::string>("mode","IDLE");
    const double rate=declare_parameter<double>("max_fps_per_camera",15.);
    const double age=declare_parameter<double>("max_input_age_s",.15);
    if(topics_[0]==topics_[1]||frames_[0]==frames_[1]||
       !std::isfinite(rate)||rate<1||rate>60||
       !std::isfinite(age)||age<=0||age>1.||!validMode(mode_))
      throw std::invalid_argument("Invalid explicit camera/mode/rate configuration");
    for(size_t i=0;i<2;++i)
      if(topics_[i].rfind("/br/",0)!=0||topics_[i].rfind("/br/vision_input/",0)==0||frames_[i].empty())
        throw std::invalid_argument("Use distinct local camera sources; never route feedback");
    policy_=std::make_unique<nvwa::ModelModeRouter>(
      int64_t(std::llround(1e9/rate)),int64_t(std::llround(age*1e9)));
    policy_->setMode(nvwa::parseVisionMode(mode_),now().nanoseconds());
    const auto qos=rclcpp::SensorDataQoS().keep_last(1);
    for(size_t i=0;i<2;++i){
      for(size_t j=0;j<5;++j)
        pubs_[i][j]=create_publisher<Image>(std::string("/br/vision_input/")+roles_[i]+"/"+models_[j],qos);
      subs_[i]=create_subscription<Image>(topics_[i],qos,
        [this,i](Image::ConstSharedPtr msg){receive(i,*msg);});
    }
    health_=create_publisher<Diag>("/br/diagnostics/vision_mode_router",10);
    timer_=create_wall_timer(std::chrono::seconds(1),[this]{report();});
    param_cb_=add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& ps){
      rcl_interfaces::msg::SetParametersResult result;result.successful=false;
      if(ps.size()!=1||ps.front().get_name()!="mode"||
         ps.front().get_type()!=rclcpp::ParameterType::PARAMETER_STRING||
         !validMode(ps.front().as_string())){
        result.reason="Only one valid local mode parameter may change; restart for camera/rate changes";
        return result;
      }
      const auto next=ps.front().as_string();
      if(!policy_->setMode(nvwa::parseVisionMode(next),now().nanoseconds())){
        result.reason="Invalid or reversed clock; restart router";return result;
      }
      mode_=next;
      result.successful=true;return result;
    });
  }
private:
  static bool validMode(const std::string& s){return s=="IDLE"||nvwa::parseVisionMode(s)!=nvwa::VisionMode::Idle;}
  void receive(size_t i,const Image& m){
    ++received_[i];
    last_receive_steady_ns_[i]=steadyNs();
    if(m.header.frame_id!=frames_[i]||m.header.stamp.sec<0||
       m.header.stamp.nanosec>=1000000000u){
      ++drops_[i]["WRONG_FRAME_OR_STAMP"];return;
    }
    const auto stamp=int64_t(m.header.stamp.sec)*1000000000LL+m.header.stamp.nanosec;
    auto d=policy_->route(nvwa::parseVisionMode(mode_),static_cast<nvwa::CameraRole>(i),stamp,now().nanoseconds());
    if(!d.models){++drops_[i][d.reason];return;}
    // Same original header and pixels are dispatched to every selected model.
    // DDS delivery and actual inference pairing still require consumer checks.
    for(size_t j=0;j<5;++j)if(d.models&(1u<<j)){
      pubs_[i][j]->publish(m);++forwarded_[i][j];
    }
  }
  static int64_t steadyNs(){return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
  static void add(Status& s,const std::string& key,const std::string& value){
    diagnostic_msgs::msg::KeyValue kv;kv.key=key;kv.value=value;s.values.push_back(std::move(kv));
  }
  void report(){
    Diag out;out.header.stamp=now();
    for(size_t i=0;i<2;++i){
      Status s;s.name=std::string("vision_mode_router/")+roles_[i];s.hardware_id=frames_[i];
      const auto mask=nvwa::modelsFor(nvwa::parseVisionMode(mode_),static_cast<nvwa::CameraRole>(i));
      const auto age=last_receive_steady_ns_[i]?steadyNs()-last_receive_steady_ns_[i]:int64_t(-1);
      const bool active=age>=0&&age<=500000000LL;
      s.level=active?Status::OK:Status::WARN;
      s.message=active?"ROUTING_POLICY_ACTIVE":"NO_RECENT_CAMERA_INPUT";
      add(s,"mode",mode_);add(s,"diagnostic_only","true");
      add(s,"input_age_ms",age<0?"unknown":std::to_string(double(age)*1e-6));
      add(s,"input_total",std::to_string(received_[i]));
      for(size_t j=0;j<5;++j){
        add(s,std::string(models_[j])+"_selected",(mask&(1u<<j))?"true":"false");
        add(s,std::string(models_[j])+"_forwarded_total",std::to_string(forwarded_[i][j]));
      }
      for(const auto& item:drops_[i])add(s,item.first,std::to_string(item.second));
      out.status.push_back(std::move(s));
    }
    health_->publish(out);
  }
  const std::array<const char*,2> roles_{{"head","wrist"}};
  const std::array<const char*,5> models_{{"pose","seg","led","logo","mustika"}};
  std::array<std::string,2> topics_,frames_;
  std::string mode_;
  std::unique_ptr<nvwa::ModelModeRouter> policy_;
  std::array<uint64_t,2> received_{};
  std::array<int64_t,2> last_receive_steady_ns_{};
  std::array<std::array<uint64_t,5>,2> forwarded_{};
  std::array<std::map<std::string,uint64_t>,2> drops_;
  std::array<rclcpp::Subscription<Image>::SharedPtr,2> subs_;
  std::array<std::array<rclcpp::Publisher<Image>::SharedPtr,5>,2> pubs_;
  rclcpp::Publisher<Diag>::SharedPtr health_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};
int main(int argc,char** argv){
  rclcpp::init(argc,argv);
  try{rclcpp::spin(std::make_shared<VisionRouter>());}
  catch(const std::exception& e){
    RCLCPP_FATAL(rclcpp::get_logger("br_vision_mode_router"),"%s",e.what());
    rclcpp::shutdown();return 1;
  }
  rclcpp::shutdown();return 0;
}
