#include <rclcpp/rclcpp.hpp>
#include <nvwa_interfaces/msg/mission_directive.hpp>
#include <nvwa_interfaces/msg/mission_ack.hpp>
#include <nvwa_interfaces/msg/controller_command.hpp>
#include <nvwa_interfaces/msg/controller_feedback.hpp>
#include <chrono>
#include <memory>
#include <optional>
#include <string>
using Directive=nvwa_interfaces::msg::MissionDirective;
using Ack=nvwa_interfaces::msg::MissionAck;
using Command=nvwa_interfaces::msg::ControllerCommand;
using Feedback=nvwa_interfaces::msg::ControllerFeedback;
class HoldBridge final:public rclcpp::Node {
public:
  HoldBridge():Node("br_hold_bridge") {
    enabled_=declare_parameter<bool>("enable_controller_bridge",false);
    timeout_=declare_parameter<double>("feedback_timeout_s",3.0);
    ack_pub_=create_publisher<Ack>("/br/mission/ack",10);
    cmd_pub_=create_publisher<Command>("/br/controller/command",10);
    directive_sub_=create_subscription<Directive>("/br/mission/directives",10,
      [this](Directive::ConstSharedPtr m){onDirective(*m);});
    feedback_sub_=create_subscription<Feedback>("/br/controller/feedback",10,
      [this](Feedback::ConstSharedPtr m){onFeedback(*m);});
    timer_=create_wall_timer(std::chrono::milliseconds(100),[this](){timeoutCheck();});
    RCLCPP_WARN(get_logger(),"HoldBridge enabled=%s; no lower-level firmware driver supplied",
                enabled_?"true":"false");
  }
private:
  void ack(uint64_t seq,bool ok,const std::string& reason){
    Ack m;m.header.stamp=now();m.sequence=seq;
    m.operation="CONFIRM_SAFE_HOLD";m.success=ok;m.reason=reason;
    ack_pub_->publish(m);
  }
  void onDirective(const Directive& d) {
    if(d.operation!="CONFIRM_SAFE_HOLD")return;
    if(!enabled_){ack(d.sequence,false,"CONTROLLER_BRIDGE_DISABLED");return;}
    if(pending_){ack(d.sequence,false,"HOLD_ALREADY_PENDING");return;}
    pending_=Pending{d.sequence,now()};
    Command c;c.header.stamp=now();c.sequence=d.sequence;
    c.operation="STOP_HOLD";c.operation_id=d.source_event_id;
    c.tower_id=d.tower_id;
    cmd_pub_->publish(c); // only a command request; firmware must acknowledge
  }
  void onFeedback(const Feedback& f) {
    if(!pending_ || f.sequence!=pending_->sequence || f.operation!="STOP_HOLD")return;
    if(!f.fault.empty() || !f.controller_healthy){
      const auto seq=pending_->sequence;pending_.reset();
      ack(seq,false,"CONTROLLER_FAULT:"+f.fault);return;
    }
    // Never infer a stopped chassis from merely receiving a STOP command.
    if(!f.command_received || !f.actuator_stopped)return;
    const auto seq=pending_->sequence;pending_.reset();
    ack(seq,true,"HARDWARE_CONFIRMED_HOLD");
  }
  void timeoutCheck() {
    if(pending_ && (now()-pending_->since).seconds()>timeout_) {
      const auto seq=pending_->sequence;pending_.reset();
      ack(seq,false,"HOLD_FEEDBACK_TIMEOUT");
    }
  }
  struct Pending {uint64_t sequence;rclcpp::Time since;};
  bool enabled_=false;double timeout_=3;
  std::optional<Pending> pending_;
  rclcpp::Publisher<Ack>::SharedPtr ack_pub_;
  rclcpp::Publisher<Command>::SharedPtr cmd_pub_;
  rclcpp::Subscription<Directive>::SharedPtr directive_sub_;
  rclcpp::Subscription<Feedback>::SharedPtr feedback_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char**argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<HoldBridge>());
  rclcpp::shutdown();
}
