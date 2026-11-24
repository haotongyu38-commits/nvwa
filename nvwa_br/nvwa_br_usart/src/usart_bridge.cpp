#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nvwa_interfaces/msg/cuboid_pose.hpp>
#include <nvwa_interfaces/msg/tower_state.hpp>
#include <nvwa_interfaces/msg/navigation_target.hpp>
#include <nvwa_interfaces/msg/localization_health.hpp>
#include <nvwa_interfaces/msg/controller_command.hpp>
#include <nvwa_interfaces/msg/controller_feedback.hpp>
#include <nvwa_interfaces/msg/mission_directive.hpp>
#include <nvwa_common/serial_protocol.hpp>
#include <nvwa_common/controller_command_window.hpp>
#include <termios.h>
#include <fcntl.h>
#include <unistd.h>
#include <cerrno>
#include <cstring>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using namespace std::chrono_literals;
using Telemetry=nvwa::serial::Telemetry;
using Feedback=nvwa::serial::Feedback;
using ControllerCommand=nvwa_interfaces::msg::ControllerCommand;
using ControllerFeedback=nvwa_interfaces::msg::ControllerFeedback;

float finiteFloat(double d){
  return std::isfinite(d) && std::abs(d)<1.e7 ? static_cast<float>(d) : 0.f;
}
float yawOf(const geometry_msgs::msg::Quaternion& q){
  const double sq=2.0*(q.w*q.z+q.x*q.y);
  const double cq=1.0-2.0*(q.y*q.y+q.z*q.z);
  return finiteFloat(std::atan2(sq,cq));
}
nvwa::serial::Pose3 toPose(const geometry_msgs::msg::Pose& p){
  return {finiteFloat(p.position.x),finiteFloat(p.position.y),
          finiteFloat(p.position.z),yawOf(p.orientation)};
}
uint8_t topCode(const std::string& v){
  if(v=="RED_LEFT")return 1;
  if(v=="RED_RIGHT")return 2;
  if(v=="RED_TOP")return 3;
  if(v=="RED_BOTTOM")return 4;
  return 0;
}
uint8_t operationCode(const std::string& v){
  if(v=="STOP_HOLD")return 1;
  if(v=="REPAIR_TOWER")return 2;
  return 0;
}
speed_t speedFor(int baud){
  switch(baud){
    case 115200:return B115200;
    case 460800:return B460800;
#ifdef B921600
    case 921600:return B921600;
#endif
#ifdef B1000000
    case 1000000:return B1000000;
#endif
#ifdef B1500000
    case 1500000:return B1500000;
#endif
#ifdef B2000000
    case 2000000:return B2000000;
#endif
    default:throw std::invalid_argument("unsupported UART baud");
  }
}
class SerialPort {
public:
  SerialPort(const std::string& device,int baud):device_(device),baud_(baud){}
  ~SerialPort(){closePort();}
  bool connected() const{return fd_>=0;}
  void closePort(){if(fd_>=0)::close(fd_);fd_=-1;}
  bool connect(){
    if(fd_>=0)return true;
    if(device_.empty())return false;
    int fd=::open(device_.c_str(),O_RDWR|O_NOCTTY|O_NONBLOCK|O_CLOEXEC);
    if(fd<0)return false; // reconnect later
    struct termios config{};
    if(::tcgetattr(fd,&config)<0){::close(fd);return false;}
    ::cfmakeraw(&config);
    config.c_cflag|=CLOCAL|CREAD;
    config.c_cflag &= ~CSTOPB;
    config.c_cflag &= ~PARENB;
    config.c_cflag &= ~CSIZE;
    config.c_cflag |= CS8;
    config.c_cc[VMIN]=0;
    config.c_cc[VTIME]=0;
    const auto speed=speedFor(baud_);
    if(::cfsetispeed(&config,speed)<0 || ::cfsetospeed(&config,speed)<0 ||
       ::tcsetattr(fd,TCSANOW,&config)<0){::close(fd);return false;}
    fd_=fd;
    return true;
  }
  // No tcdrain and no busy loop on EAGAIN. Partial writes resumed next tick.
  ssize_t writeSome(const uint8_t* data,size_t n){
    if(fd_<0)return -1;
    const auto ret=::write(fd_,data,n);
    if(ret<0 && (errno==EAGAIN||errno==EWOULDBLOCK||errno==EINTR))return 0;
    if(ret<0)closePort();
    return ret;
  }
  ssize_t readSome(uint8_t* data,size_t n){
    if(fd_<0)return -1;
    const auto ret=::read(fd_,data,n);
    if(ret<0 && (errno==EAGAIN||errno==EWOULDBLOCK||errno==EINTR))return 0;
    if(ret<0)closePort();
    return ret;
  }
private:
  std::string device_;
  int baud_;
  int fd_=-1;
};
} // namespace

class BRUsartBridge final : public rclcpp::Node {
public:
  BRUsartBridge():Node("br_usart_bridge") {
    enabled_=declare_parameter<bool>("enable_serial",false);
    device_=declare_parameter<std::string>("device","");
    baud_=declare_parameter<int>("baud",2000000);
    allow_velocity_=declare_parameter<bool>("allow_velocity_data",false);
    period_ms_=declare_parameter<int>("send_period_ms",5);
    if(period_ms_!=5)throw std::invalid_argument("required MEIC UART period is 5 ms");
    port_=std::make_unique<SerialPort>(device_,baud_);
    feedback_pub_=create_publisher<ControllerFeedback>("/br/controller/feedback",10);
    odom_sub_=create_subscription<nav_msgs::msg::Odometry>(
      "/odom",rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg){
        telemetry_.odom=toPose(msg->pose.pose);
        telemetry_.valid|=nvwa::serial::ODOM;
        last_odom_=steadyNow();
      });
    cmd_sub_=create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel",10,[this](geometry_msgs::msg::Twist::ConstSharedPtr msg){
        if(!allow_velocity_||command_window_.velocityInhibited())return;
        telemetry_.vx=finiteFloat(msg->linear.x);
        telemetry_.vy=finiteFloat(msg->linear.y);
        telemetry_.wz=finiteFloat(msg->angular.z);
        telemetry_.valid|=nvwa::serial::CMD_VEL;
        last_cmd_=steadyNow();
      });
    cuboid_sub_=create_subscription<nvwa_interfaces::msg::CuboidPose>(
      "/br/vision/cuboid_poses",10,
      [this](nvwa_interfaces::msg::CuboidPose::ConstSharedPtr msg){
        if(!msg->pose_valid)return;
        telemetry_.cuboid=toPose(msg->pose.pose);
        telemetry_.cuboid_class=msg->class_id;
        telemetry_.cuboid_quality=msg->quality=="GEOMETRIC_FUSION"?2:1;
        telemetry_.detection_index=static_cast<uint16_t>(
            std::min<uint32_t>(msg->detection_index,65535));
        telemetry_.cuboid_confidence=finiteFloat(msg->detection_confidence);
        telemetry_.valid|=nvwa::serial::CUBOID;
        last_cuboid_=steadyNow();
      });
    logo_sub_=create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/br/vision/meic_logo_pose",10,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg){
        telemetry_.logo=toPose(msg->pose.pose);
        telemetry_.valid|=nvwa::serial::LOGO;
        last_logo_=steadyNow();
      });
    localization_sub_=create_subscription<nvwa_interfaces::msg::LocalizationHealth>(
      "/br/localization/health",10,
      [this](nvwa_interfaces::msg::LocalizationHealth::ConstSharedPtr msg){
        telemetry_.localization_state=msg->state;
        telemetry_.position_std_m=finiteFloat(msg->position_std_m);
        telemetry_.yaw_std_rad=finiteFloat(msg->yaw_std_rad);
        if(msg->odom_valid && msg->global_pose_valid)
          telemetry_.valid|=nvwa::serial::LOCALIZATION;
        else telemetry_.valid&=~uint32_t(nvwa::serial::LOCALIZATION);
        last_localization_=steadyNow();
      });
    towers_sub_=create_subscription<nvwa_interfaces::msg::TowerState>(
      "/br/tower/observed",10,
      [this](nvwa_interfaces::msg::TowerState::ConstSharedPtr msg){
        if(msg->tower_id<1||msg->tower_id>8||!msg->verified)return;
        auto& t=telemetry_.towers[size_t(msg->tower_id-1)];
        t.site_id=static_cast<uint8_t>(msg->tower_id);
        t.observation_valid=1;
        t.layer_count=static_cast<uint8_t>(
          std::min<size_t>(msg->layers_bottom_to_top.size(),255));
        t.top_direction=topCode(msg->top_orientation);
        t.version=static_cast<uint32_t>(msg->state_version);
        t.confidence=finiteFloat(msg->confidence);
        t.pose=toPose(msg->observed_pose.pose);
        last_tower_[size_t(msg->tower_id-1)]=steadyNow();
      });
    target_sub_=create_subscription<nvwa_interfaces::msg::NavigationTarget>(
      "/br/mission/navigation_target",10,
      [this](nvwa_interfaces::msg::NavigationTarget::ConstSharedPtr msg){
        telemetry_.target=toPose(msg->target_pose.pose);
        telemetry_.target_id=static_cast<uint32_t>(msg->target_id);
        telemetry_.valid|=nvwa::serial::TARGET;
        last_target_=steadyNow();
      });
    directive_sub_=create_subscription<nvwa_interfaces::msg::MissionDirective>(
      "/br/mission/directives",10,
      [this](nvwa_interfaces::msg::MissionDirective::ConstSharedPtr msg){
        // This is advisory state, never executes a ROS Action in the UART thread.
        if(msg->operation=="CANCEL_CURRENT_NAV")telemetry_.mission_state=2;
        else if(msg->operation=="REPAIR_TOWER")telemetry_.mission_state=3;
        else if(msg->operation=="RESUME_REPLAN")telemetry_.mission_state=1;
        telemetry_.valid|=nvwa::serial::MISSION;
      });
    controller_sub_=create_subscription<ControllerCommand>(
      "/br/controller/command",10,
      [this](ControllerCommand::ConstSharedPtr msg){
        if(!enabled_||msg->header.stamp.sec<0||msg->header.stamp.nanosec>=1000000000u||
           msg->operation_id.empty()||!msg->sequence||msg->sequence>UINT32_MAX)return;
        if(msg->sequence<=command_window_.lastSequence())return; // duplicate/replay
        const double acquired=double(msg->header.stamp.sec)+msg->header.stamp.nanosec*1e-9;
        if(!command_window_.begin(msg->sequence,msg->operation,msg->tower_id,acquired,now().seconds(),steadySeconds(),port_->connected())){
          rejectCommand(*msg,"COMMAND_NOT_ADMITTED");return;
        }
        pending_command_=*msg;
        telemetry_.valid&=~uint32_t(nvwa::serial::CMD_VEL);
        telemetry_.vx=telemetry_.vy=telemetry_.wz=0;
        telemetry_.controller_command_sequence=static_cast<uint32_t>(msg->sequence);
        telemetry_.controller_operation=operationCode(msg->operation);
        telemetry_.controller_tower_id=static_cast<uint8_t>(msg->tower_id);
        telemetry_.valid|=nvwa::serial::CONTROLLER_COMMAND;
      });
    timer_=create_wall_timer(std::chrono::milliseconds(period_ms_),[this]{onTick();});
    RCLCPP_WARN(get_logger(),"MEIC USART ready: 5 ms / 200 Hz, no checksum, enabled=%s",
                enabled_?"true":"false");
  }
private:
  using Clock=std::chrono::steady_clock;
  static Clock::time_point steadyNow(){return Clock::now();}
  static double steadySeconds(){return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();}
  void rejectCommand(const ControllerCommand& c,const std::string& why){
    ControllerFeedback f;f.header.stamp=now();f.sequence=c.sequence;f.operation=c.operation;f.tower_id=c.tower_id;f.controller_healthy=false;f.fault=why;feedback_pub_->publish(f);
  }
  void clearPending(){telemetry_.valid&=~uint32_t(nvwa::serial::CONTROLLER_COMMAND);telemetry_.controller_operation=0;pending_command_.reset();}
  void failLink(const std::string& why){
    if(pending_command_)rejectCommand(*pending_command_,why);
    command_window_.fail();clearPending();telemetry_.valid&=~uint32_t(nvwa::serial::CMD_VEL);
    telemetry_.vx=telemetry_.vy=telemetry_.wz=0;outbound_.clear();offset_=0;parser_=nvwa::serial::FeedbackDeframer{};
    port_->closePort();
  }
  static bool stale(Clock::time_point t,std::chrono::milliseconds limit){
    return t==Clock::time_point{} || Clock::now()-t>limit;
  }
  void refreshValid() {
    if(stale(last_odom_,500ms))telemetry_.valid&=~uint32_t(nvwa::serial::ODOM);
    if(command_window_.velocityInhibited()||stale(last_cmd_,150ms)){
      telemetry_.valid&=~uint32_t(nvwa::serial::CMD_VEL);
      telemetry_.vx=telemetry_.vy=telemetry_.wz=0;
    }
    if(stale(last_cuboid_,250ms))telemetry_.valid&=~uint32_t(nvwa::serial::CUBOID);
    if(stale(last_logo_,250ms))telemetry_.valid&=~uint32_t(nvwa::serial::LOGO);
    if(stale(last_localization_,500ms))
      telemetry_.valid&=~uint32_t(nvwa::serial::LOCALIZATION);
    if(stale(last_target_,2000ms))telemetry_.valid&=~uint32_t(nvwa::serial::TARGET);
    bool any=false;
    for(size_t i=0;i<8;++i){
      if(stale(last_tower_[i],1500ms))telemetry_.towers[i].observation_valid=0;
      any|=telemetry_.towers[i].observation_valid!=0;
    }
    if(any)telemetry_.valid|=nvwa::serial::TOWERS;
    else telemetry_.valid&=~uint32_t(nvwa::serial::TOWERS);
  }
  void onTick() {
    if(!enabled_ || device_.empty())return; // no hardware access by default
    if(pending_command_&&!command_window_.tick(steadySeconds(),port_->connected())){failLink("CONTROLLER_TIMEOUT_OR_LINK_LOSS");return;}
    if(!port_->connected()) {
      if(Clock::now()-last_reconnect_<1s)return;
      last_reconnect_=Clock::now();
      if(!port_->connect()) {
        RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,
          "Cannot open MEIC serial device %s",device_.c_str());
        return;
      }
      outbound_.clear();offset_=0;parser_=nvwa::serial::FeedbackDeframer{};
    }
    pollRx();
    if(!port_->connected()){failLink("UART_READ_DISCONNECTED");return;}
    if(offset_==outbound_.size()) {
      refreshValid();
      telemetry_.sequence++;
      telemetry_.stamp_ms=static_cast<uint32_t>(
          std::chrono::duration_cast<std::chrono::milliseconds>(
             Clock::now().time_since_epoch()).count());
      outbound_=nvwa::serial::encode(telemetry_);
      offset_=0;
    }
    // At most one nonblocking write per tick; never spin on EAGAIN.
    const ssize_t written=port_->writeSome(outbound_.data()+offset_,
                                           outbound_.size()-offset_);
    if(written>0)offset_+=size_t(written);
    if(!port_->connected())failLink("UART_WRITE_DISCONNECTED");
  }
  void pollRx(){
    std::array<uint8_t,512> bytes{};
    for(int i=0;i<4;++i) {
      const ssize_t size=port_->readSome(bytes.data(),bytes.size());
      if(size<=0)break;
      parser_.append(bytes.data(),size_t(size));
    }
    Feedback f;
    while(parser_.next(f)){
      if(!pending_command_||f.sequence!=pending_command_->sequence ||
         f.operation!=operationCode(pending_command_->operation))continue;
      ControllerFeedback msg;
      msg.header.stamp=now();
      msg.sequence=f.sequence;msg.operation=pending_command_->operation;
      msg.tower_id=pending_command_->tower_id;
      msg.command_received=f.command_received!=0;
      msg.actuator_stopped=f.actuator_stopped!=0;
      msg.controller_healthy=f.controller_healthy!=0;
      msg.operation_completed=f.operation_completed!=0;
      msg.physical_result_verified=f.physical_result_verified!=0;
      if(f.fault_code!=0)msg.fault="STM32_FAULT_"+std::to_string(f.fault_code);
      feedback_pub_->publish(msg);
      if(command_window_.terminal(msg.controller_healthy&&msg.fault.empty(),msg.command_received,
         msg.actuator_stopped,msg.operation_completed,msg.physical_result_verified)){
        clearPending();
        // Drop any partially queued old command frame on fault; reconnect only
        // for telemetry. Firmware session/reset/hold release is not defined in V1.
        if(command_window_.latched()){failLink("CONTROLLER_FAULT");return;}
      }
    }
  }
  bool enabled_=false,allow_velocity_=false;
  int baud_=2000000,period_ms_=5;
  std::string device_;
  std::unique_ptr<SerialPort> port_;
  Telemetry telemetry_;
  nvwa::serial::FeedbackDeframer parser_;
  std::vector<uint8_t> outbound_;
  size_t offset_=0;
  std::optional<ControllerCommand> pending_command_;
  nvwa::ControllerCommandWindow command_window_;
  Clock::time_point last_reconnect_{};
  Clock::time_point last_odom_{},last_cmd_{},last_cuboid_{},last_logo_{};
  Clock::time_point last_localization_{},last_target_{};
  std::array<Clock::time_point,8> last_tower_{};
  rclcpp::Publisher<ControllerFeedback>::SharedPtr feedback_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<nvwa_interfaces::msg::CuboidPose>::SharedPtr cuboid_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr logo_sub_;
  rclcpp::Subscription<nvwa_interfaces::msg::LocalizationHealth>::SharedPtr localization_sub_;
  rclcpp::Subscription<nvwa_interfaces::msg::TowerState>::SharedPtr towers_sub_;
  rclcpp::Subscription<nvwa_interfaces::msg::NavigationTarget>::SharedPtr target_sub_;
  rclcpp::Subscription<nvwa_interfaces::msg::MissionDirective>::SharedPtr directive_sub_;
  rclcpp::Subscription<ControllerCommand>::SharedPtr controller_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char** argv){
  rclcpp::init(argc,argv);
  try{rclcpp::spin(std::make_shared<BRUsartBridge>());}
  catch(const std::exception& ex){
    RCLCPP_FATAL(rclcpp::get_logger("br_usart_bridge"),"%s",ex.what());
    rclcpp::shutdown();return 1;
  }
  rclcpp::shutdown();
  return 0;
}
