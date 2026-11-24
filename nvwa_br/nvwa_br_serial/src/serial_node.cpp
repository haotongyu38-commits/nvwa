#include <rclcpp/rclcpp.hpp>
#include <nvwa_common/serial_protocol.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nvwa_interfaces/msg/cuboid_pose.hpp>
#include <nvwa_interfaces/msg/tower_state.hpp>
#include <nvwa_interfaces/msg/localization_health.hpp>
#include <nvwa_interfaces/msg/navigation_target.hpp>
#include <nvwa_interfaces/msg/mission_directive.hpp>
#include <nvwa_interfaces/msg/controller_command.hpp>
#include <nvwa_interfaces/msg/controller_feedback.hpp>
#include <chrono>
#include <cmath>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <memory>
#include <string>
#include <termios.h>
#include <unistd.h>
#include <vector>
namespace wire=nvwa::serial;
using namespace std::chrono_literals;
namespace {
float yawFrom(double x,double y,double z,double w) {
  return static_cast<float>(std::atan2(2*(w*z+x*y),1-2*(y*y+z*z)));
}
wire::Pose3 fromPose(const geometry_msgs::msg::Pose& p) {
  return {float(p.position.x),float(p.position.y),float(p.position.z),
          yawFrom(p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w)};
}
std::string operationName(uint8_t id) {
  switch(id){case 1:return "STOP_HOLD";case 2:return "REPAIR_TOWER";
  default:return "UNKNOWN";}
}
uint8_t operationId(const std::string& name) {
  if(name=="STOP_HOLD")return 1;
  if(name=="REPAIR_TOWER")return 2;
  return 0;
}
uint8_t topId(const std::string& name) {
  if(name=="RED_LEFT")return 1;
  if(name=="RED_RIGHT")return 2;
  if(name=="RED_TOP")return 3;
  if(name=="RED_BOTTOM")return 4;
  return 0;
}
}
class MeicSerial final:public rclcpp::Node {
public:
  MeicSerial():Node("br_meic_serial") {
    enabled_=declare_parameter<bool>("enable_serial",false);
    send_velocity_=declare_parameter<bool>("send_velocity",false);
    device_=declare_parameter<std::string>("serial_device","/dev/ttyUSB0");
    baud_=declare_parameter<int>("baud_rate",921600);
    period_=declare_parameter<int>("tx_period_ms",5);
    if(period_!=5)throw std::runtime_error("MEIC serial protocol is fixed to 5 ms");
    if(baud_<921600)throw std::runtime_error("Full 8-tower 200Hz telemetry needs >=921600 baud");
    feedback_pub_=create_publisher<nvwa_interfaces::msg::ControllerFeedback>("/br/controller/feedback",10);
    odom_sub_=create_subscription<nav_msgs::msg::Odometry>("/br/odom",10,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m){
        telemetry_.odom=fromPose(m->pose.pose);telemetry_.valid|=wire::ODOM;
        odom_at_=now();
      });
    vel_sub_=create_subscription<geometry_msgs::msg::Twist>("/br/controller/cmd_vel_requested",10,
      [this](geometry_msgs::msg::Twist::ConstSharedPtr m){
        telemetry_.vx=float(m->linear.x);telemetry_.vy=float(m->linear.y);
        telemetry_.wz=float(m->angular.z);vel_at_=now();
      });
    cuboid_sub_=create_subscription<nvwa_interfaces::msg::CuboidPose>("/br/vision/cuboid_poses",10,
      [this](nvwa_interfaces::msg::CuboidPose::ConstSharedPtr m){
        if(!m->pose_valid)return;
        telemetry_.cuboid=fromPose(m->pose.pose);
        telemetry_.cuboid_class=m->class_id;
        telemetry_.cuboid_confidence=m->detection_confidence;
        telemetry_.cuboid_quality=m->quality=="GEOMETRIC_FUSION"?2:1;
        telemetry_.detection_index=static_cast<uint16_t>(m->detection_index&0xffffu);
        telemetry_.valid|=wire::CUBOID;cuboid_at_=now();
      });
    logo_sub_=create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/br/vision/meic_logo_pose",10,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m){
        telemetry_.logo=fromPose(m->pose.pose);telemetry_.valid|=wire::LOGO;logo_at_=now();
      });
    local_sub_=create_subscription<nvwa_interfaces::msg::LocalizationHealth>(
      "/br/localization/health",10,
      [this](nvwa_interfaces::msg::LocalizationHealth::ConstSharedPtr m){
        telemetry_.localization_state=m->state;
        telemetry_.position_std_m=m->position_std_m;
        telemetry_.yaw_std_rad=m->yaw_std_rad;
        telemetry_.valid|=wire::LOCALIZATION;local_at_=now();
      });
    target_sub_=create_subscription<nvwa_interfaces::msg::NavigationTarget>(
      "/br/mission/navigation_target",10,
      [this](nvwa_interfaces::msg::NavigationTarget::ConstSharedPtr m){
        telemetry_.target=fromPose(m->target_pose.pose);
        telemetry_.target_id=uint32_t(m->target_id);
        telemetry_.valid|=wire::TARGET;target_at_=now();
      });
    directive_sub_=create_subscription<nvwa_interfaces::msg::MissionDirective>(
      "/br/mission/directives",10,
      [this](nvwa_interfaces::msg::MissionDirective::ConstSharedPtr m){
        telemetry_.mission_state=m->operation=="REPAIR_TOWER"?3:
          m->operation=="CANCEL_CURRENT_NAV"?2:1;
        telemetry_.valid|=wire::MISSION;mission_at_=now();
      });
    command_sub_=create_subscription<nvwa_interfaces::msg::ControllerCommand>(
      "/br/controller/command",10,
      [this](nvwa_interfaces::msg::ControllerCommand::ConstSharedPtr m){
        if(m->sequence>UINT32_MAX)return;
        const auto op=operationId(m->operation);
        if(op==0)return;
        telemetry_.controller_operation=op;
        telemetry_.controller_command_sequence=static_cast<uint32_t>(m->sequence);
        telemetry_.controller_tower_id=uint8_t(m->tower_id);
        pending_command_=true;
        // Hold command repeated until matching feedback or bridge timeout.
      });
    tower_sub_=create_subscription<nvwa_interfaces::msg::TowerState>(
      "/br/tower/observed",10,
      [this](nvwa_interfaces::msg::TowerState::ConstSharedPtr m){
        if(m->tower_id<1||m->tower_id>8)return;
        auto& t=telemetry_.towers[size_t(m->tower_id-1)];
        t.site_id=uint8_t(m->tower_id);
        t.observation_valid=m->verified?2:1;
        t.layer_count=uint8_t(std::min<size_t>(255,m->layers_bottom_to_top.size()));
        t.top_direction=topId(m->top_orientation);
        t.version=uint32_t(m->state_version);
        t.confidence=m->confidence;
        t.pose=fromPose(m->observed_pose.pose);
        telemetry_.valid|=wire::TOWERS;
        tower_at_[size_t(m->tower_id-1)]=now();
      });
    timer_=create_wall_timer(std::chrono::milliseconds(period_),[this](){tick();});
    RCLCPP_WARN(get_logger(),"MEIC serial 200 Hz, header [M,E,I,C], CRC disabled, UART=%s, enabled=%d",
                device_.c_str(),int(enabled_));
  }
  ~MeicSerial() override {closePort();}
private:
  void closePort() {
    if(fd_>=0){::close(fd_);fd_=-1;}
    pending_bytes_.clear();write_offset_=0;
    parser_=wire::FeedbackDeframer{};
  }
  bool openPort(){
    if(fd_>=0)return true;
    if(!enabled_)return false;
    const auto steady=std::chrono::steady_clock::now();
    if(steady<retry_at_)return false;
    retry_at_=steady+1s;
    const int fd=::open(device_.c_str(),O_RDWR|O_NOCTTY|O_NONBLOCK|O_CLOEXEC);
    if(fd<0){
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,
        "UART open failed: %s",std::strerror(errno));return false;
    }
    termios opts{};
    if(tcgetattr(fd,&opts)<0){::close(fd);return false;}
    cfmakeraw(&opts);
    speed_t speed=baud_>=1000000?B1000000:B921600;
    if(cfsetispeed(&opts,speed)!=0 || cfsetospeed(&opts,speed)!=0 ||
       tcsetattr(fd,TCSANOW,&opts)!=0){::close(fd);return false;}
    fd_=fd;RCLCPP_INFO(get_logger(),"UART open %s, %d baud",device_.c_str(),baud_);
    return true;
  }
  void drainInput() {
    uint8_t data[512];
    for(int rounds=0;rounds<8;++rounds){
      const auto n=::read(fd_,data,sizeof(data));
      if(n>0){parser_.append(data,size_t(n));continue;}
      if(n<0&&(errno==EAGAIN||errno==EWOULDBLOCK||errno==EINTR))break;
      if(n==0)break;
      closePort();return;
    }
    wire::Feedback result;
    while(parser_.next(result)){
      nvwa_interfaces::msg::ControllerFeedback out;
      out.header.stamp=now();
      out.sequence=result.sequence;
      out.operation=operationName(result.operation);
      out.command_received=result.command_received!=0;
      out.actuator_stopped=result.actuator_stopped!=0;
      out.controller_healthy=result.controller_healthy!=0;
      out.operation_completed=result.operation_completed!=0;
      out.physical_result_verified=result.physical_result_verified!=0;
      out.fault=result.fault_code?("FAULT_"+std::to_string(result.fault_code)):"";
      out.tower_id=telemetry_.controller_tower_id;
      feedback_pub_->publish(out);
      if(pending_command_ && result.sequence==telemetry_.controller_command_sequence &&
         result.operation==telemetry_.controller_operation &&
         result.command_received)pending_command_=false;
    }
  }
  void writePending() {
    if(fd_<0 || pending_bytes_.empty())return;
    // Never spin-wait on EAGAIN and never tcdrain() in the 5 ms callback.
    for(int i=0;i<4 && write_offset_<pending_bytes_.size();++i){
      auto n=::write(fd_,pending_bytes_.data()+write_offset_,
                     pending_bytes_.size()-write_offset_);
      if(n>0){write_offset_+=size_t(n);continue;}
      if(n<0&&errno==EINTR)continue;
      if(n<0&&(errno==EAGAIN||errno==EWOULDBLOCK))break;
      closePort();return;
    }
    if(write_offset_>=pending_bytes_.size()){
      pending_bytes_.clear();write_offset_=0;
    }
  }
  void freshness(){
    auto recent=[this](const rclcpp::Time& t,double timeout){
      return t.nanoseconds()!=0 && (now()-t).seconds()>=0 &&
        (now()-t).seconds()<timeout;
    };
    // Degraded perception means INVALID data, not a zero-valued valid result.
    if(!recent(odom_at_,.2))telemetry_.valid &= ~wire::ODOM;
    if(!recent(cuboid_at_,.2))telemetry_.valid &= ~wire::CUBOID;
    if(!recent(logo_at_,.2))telemetry_.valid &= ~wire::LOGO;
    if(!recent(local_at_,.5))telemetry_.valid &= ~wire::LOCALIZATION;
    if(!recent(target_at_,10))telemetry_.valid &= ~wire::TARGET;
    if(!recent(mission_at_,2))telemetry_.valid &= ~wire::MISSION;
    bool any_tower=false;
    for(size_t i=0;i<8;++i){
      if(!recent(tower_at_[i],1.0)){
        telemetry_.towers[i].observation_valid=0;
      }else any_tower=true;
    }
    if(!any_tower)telemetry_.valid &= ~wire::TOWERS;
    if(send_velocity_ && recent(vel_at_,.1))telemetry_.valid|=wire::CMD_VEL;
    else {
      telemetry_.valid &= ~wire::CMD_VEL;
      telemetry_.vx=telemetry_.vy=telemetry_.wz=0;
    }
    if(!pending_command_)telemetry_.controller_operation=0;
  }
  void tick(){
    freshness();
    if(!openPort())return;
    drainInput();
    if(fd_<0)return;
    writePending();
    if(!pending_bytes_.empty()){
      ++skipped_frames_;
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,
        "UART backlog, dropped %zu telemetry cycles",skipped_frames_);
      return; // never append stale whole frames to an unbounded output queue
    }
    telemetry_.sequence=++seq_;
    const auto elapsed=std::chrono::steady_clock::now()-start_;
    telemetry_.stamp_ms=uint32_t(std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count());
    pending_bytes_=wire::encode(telemetry_);
    write_offset_=0;
    writePending();
  }
  bool enabled_=false,send_velocity_=false,pending_command_=false;
  int fd_=-1,baud_=921600,period_=5;
  std::string device_;
  uint32_t seq_=0;
  size_t write_offset_=0,skipped_frames_=0;
  std::vector<uint8_t> pending_bytes_;
  wire::FeedbackDeframer parser_;
  wire::Telemetry telemetry_;
  const std::chrono::steady_clock::time_point start_=std::chrono::steady_clock::now();
  std::chrono::steady_clock::time_point retry_at_{};
  rclcpp::Time odom_at_{0,0,RCL_ROS_TIME},vel_at_{0,0,RCL_ROS_TIME},
    cuboid_at_{0,0,RCL_ROS_TIME},logo_at_{0,0,RCL_ROS_TIME},
    local_at_{0,0,RCL_ROS_TIME},target_at_{0,0,RCL_ROS_TIME},
    mission_at_{0,0,RCL_ROS_TIME};
  std::array<rclcpp::Time,8> tower_at_{};
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<nvwa_interfaces::msg::ControllerFeedback>::SharedPtr feedback_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr vel_sub_;
  rclcpp::Subscription<nvwa_interfaces::msg::CuboidPose>::SharedPtr cuboid_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr logo_sub_;
  rclcpp::Subscription<nvwa_interfaces::msg::LocalizationHealth>::SharedPtr local_sub_;
  rclcpp::Subscription<nvwa_interfaces::msg::NavigationTarget>::SharedPtr target_sub_;
  rclcpp::Subscription<nvwa_interfaces::msg::MissionDirective>::SharedPtr directive_sub_;
  rclcpp::Subscription<nvwa_interfaces::msg::ControllerCommand>::SharedPtr command_sub_;
  rclcpp::Subscription<nvwa_interfaces::msg::TowerState>::SharedPtr tower_sub_;
};
int main(int argc,char** argv){
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<MeicSerial>());
  rclcpp::shutdown();
}
