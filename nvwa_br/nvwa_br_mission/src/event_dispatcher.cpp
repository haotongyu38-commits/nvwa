#include <rclcpp/rclcpp.hpp>
#include <nvwa_interfaces/msg/tower_event.hpp>
#include <nvwa_interfaces/msg/mission_directive.hpp>
#include <nvwa_interfaces/msg/mission_ack.hpp>
#include <nvwa_interfaces/msg/mission_checkpoint.hpp>
#include <nvwa_common/interrupt.hpp>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <memory>
#include <string>
using TowerEvent=nvwa_interfaces::msg::TowerEvent;
using Directive=nvwa_interfaces::msg::MissionDirective;
using Ack=nvwa_interfaces::msg::MissionAck;
using Checkpoint=nvwa_interfaces::msg::MissionCheckpoint;
class EventDispatcher final:public rclcpp::Node {
public:
  EventDispatcher():Node("br_event_dispatcher") {
    directive_pub_=create_publisher<Directive>("/br/mission/directives",10);
    fault_pub_=create_publisher<std_msgs::msg::String>("/br/mission/fault",10);
    ack_timeout_s_=declare_parameter<double>("ack_timeout_s",10.0);
    repair_ack_timeout_s_=declare_parameter<double>("repair_ack_timeout_s",30.0);
    if(!std::isfinite(ack_timeout_s_)||ack_timeout_s_<=0||!std::isfinite(repair_ack_timeout_s_)||repair_ack_timeout_s_<=0)
      throw std::invalid_argument("Invalid ACK timeout");
    watchdog_=create_wall_timer(std::chrono::milliseconds(250),[this](){checkAckTimeout();});
    event_sub_=create_subscription<TowerEvent>("/br/tower/events",10,
      [this](TowerEvent::ConstSharedPtr m){onEvent(*m);});
    ack_sub_=create_subscription<Ack>("/br/mission/ack",10,
      [this](Ack::ConstSharedPtr m){onAck(*m);});
    checkpoint_sub_=create_subscription<Checkpoint>("/br/mission/current_checkpoint",10,
      [this](Checkpoint::ConstSharedPtr m){onCheckpoint(*m);});
    RCLCPP_INFO(get_logger(),"BR mission dispatcher: no motor or Nav2 direct commands");
  }
private:
  void send(const std::string& operation,int tower_id,const std::string& task,
            uint64_t version) {
    Directive d;
    d.header.stamp=now();
    d.sequence=++sequence_;
    d.operation=operation;
    d.source_event_id=active_event_id_;
    d.tower_id=tower_id;
    d.task_name=task;
    d.world_version=version;
    waiting_=operation;
    sent_at_=now();sent_steady_=std::chrono::steady_clock::now();
    directive_pub_->publish(d);
  }
  void fault(const std::string& reason) {
    if(fault_latched_)return;
    fault_latched_=true;
    std_msgs::msg::String msg;msg.data=reason;fault_pub_->publish(msg);
    RCLCPP_ERROR(get_logger(),"Mission halted: %s",reason.c_str());
  }
  void checkAckTimeout() {
    if(!fault_latched_ && !waiting_.empty() &&
       (now()<sent_at_||std::chrono::duration<double>(std::chrono::steady_clock::now()-sent_steady_).count()>=(waiting_=="REPAIR_TOWER"?repair_ack_timeout_s_:ack_timeout_s_)))
      fault("ACK_TIMEOUT:"+waiting_);
  }
  void onCheckpoint(const Checkpoint& m) {
    if(fault_latched_)return;
    if(mission_.phase()!=nvwa::MissionPhase::IDLE) {
      RCLCPP_WARN(get_logger(),"Refusing checkpoint overwrite while task/repair active");
      return;
    }
    if(m.task_name.empty()||m.target_id<0)return;
    mission_.start({m.task_name,m.target_id,m.world_version});
  }
  void onEvent(const TowerEvent& m) {
    if(fault_latched_)return;
    if(m.event_id.empty()||m.tower_id<1||m.tower_id>8||!m.reference_version||
       (m.event_type!="TOP_FLIPPED"&&m.event_type!="STRUCTURE_CHANGED"&&m.event_type!="TOWER_MOVED"))return;
    const double age=(now()-rclcpp::Time(m.header.stamp,get_clock()->get_clock_type())).seconds();
    if(m.header.frame_id!="map"||age<0||age>.5||!std::isfinite(m.confidence)||m.confidence<.8||m.confidence>1)return;
    if(!mission_.pushEvent({m.event_id,m.tower_id}))return;
    if(mission_.phase()==nvwa::MissionPhase::CANCEL_PENDING &&
       waiting_.empty()) {
      active_event_id_=m.event_id;
      active_repair_tower_=m.tower_id;
      // An external Nav2/BT owner must cancel current goal and send sequenced ACK.
      send("CANCEL_CURRENT_NAV",m.tower_id,"",m.current_version);
    }
  }
  void onAck(const Ack& m) {
    if(fault_latched_)return;
    // Ignore a stale or spoofed-by-bug ACK from a prior directive.
    if(waiting_.empty()||m.sequence!=sequence_||m.operation!=waiting_||m.header.stamp.sec<0||m.header.stamp.nanosec>=1000000000u)return;
    const auto ts=rclcpp::Time(m.header.stamp,get_clock()->get_clock_type());
    const double age=(now()-ts).seconds();if(ts<=sent_at_||age<0||age>.5)return;
    if(!m.success) {
      RCLCPP_ERROR(get_logger(),"Mission adapter rejected %s: %s",
                  m.operation.c_str(),m.reason.c_str());
      fault("DIRECTIVE_NACK:"+m.operation+":"+m.reason);
      waiting_.clear();
      return; // fail closed: never start repair or release hold
    }
    if(waiting_=="CANCEL_CURRENT_NAV") {
      waiting_.clear();
      send("CONFIRM_SAFE_HOLD",active_repair_tower_,"",0);
    } else if(waiting_=="CONFIRM_SAFE_HOLD") {
      waiting_.clear();
      // Both Nav2 cancellation AND chassis hold separately acknowledged.
      mission_.cancellationAndStopAcknowledged();
      active_event_id_=mission_.activeEvent()->id;active_repair_tower_=mission_.activeEvent()->tower_id;
      send("REPAIR_TOWER",mission_.active()->target_id,"repair_tower",0);
    } else if(waiting_=="REPAIR_TOWER") {
      waiting_.clear();
      mission_.repairVerified(m.world_version);
      if(mission_.phase()==nvwa::MissionPhase::REPAIR) {
        active_event_id_=mission_.activeEvent()->id;active_repair_tower_=mission_.activeEvent()->tower_id;
        send("REPAIR_TOWER",mission_.active()->target_id,"repair_tower",m.world_version);
      }else if(mission_.phase()==nvwa::MissionPhase::RUNNING && mission_.active()) {
        // Replan from CURRENT robot pose, never restore stale Nav2 path or cmd_vel.
        send("RESUME_REPLAN",mission_.active()->target_id,
             mission_.active()->task,mission_.active()->world_version);
      }
    } else if(waiting_=="RESUME_REPLAN") {
      waiting_.clear();
      // An opponent may change another tower while the old goal is being re-planned.
      if(mission_.phase()==nvwa::MissionPhase::CANCEL_PENDING)
        send("CANCEL_CURRENT_NAV",-1,"",0);
    }
  }
  nvwa::InterruptManager mission_;
  uint64_t sequence_=0;
  int active_repair_tower_=-1;
  bool fault_latched_=false;
  double ack_timeout_s_=10.0,repair_ack_timeout_s_=30.0;
  rclcpp::Time sent_at_{0,0,RCL_ROS_TIME};
  std::chrono::steady_clock::time_point sent_steady_{};
  rclcpp::TimerBase::SharedPtr watchdog_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr fault_pub_;
  std::string waiting_,active_event_id_;
  rclcpp::Publisher<Directive>::SharedPtr directive_pub_;
  rclcpp::Subscription<TowerEvent>::SharedPtr event_sub_;
  rclcpp::Subscription<Ack>::SharedPtr ack_sub_;
  rclcpp::Subscription<Checkpoint>::SharedPtr checkpoint_sub_;
};
int main(int argc,char**argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<EventDispatcher>());
  rclcpp::shutdown();
}
