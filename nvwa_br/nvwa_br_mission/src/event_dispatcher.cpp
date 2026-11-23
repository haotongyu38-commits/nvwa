#include <rclcpp/rclcpp.hpp>
#include <nvwa_interfaces/msg/tower_event.hpp>
#include <nvwa_interfaces/msg/mission_directive.hpp>
#include <nvwa_interfaces/msg/mission_ack.hpp>
#include <nvwa_interfaces/msg/mission_checkpoint.hpp>
#include <nvwa_common/interrupt.hpp>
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
    directive_pub_->publish(d);
  }
  void onCheckpoint(const Checkpoint& m) {
    if(mission_.phase()!=nvwa::MissionPhase::IDLE) {
      RCLCPP_WARN(get_logger(),"Refusing checkpoint overwrite while task/repair active");
      return;
    }
    if(m.task_name.empty()||m.target_id<0)return;
    mission_.start({m.task_name,m.target_id,m.world_version});
  }
  void onEvent(const TowerEvent& m) {
    if(m.event_id.empty() || m.tower_id<1||m.tower_id>8)return;
    if(!mission_.pushEvent({m.event_id,m.tower_id}))return;
    if(mission_.phase()==nvwa::MissionPhase::CANCEL_PENDING &&
       waiting_.empty()) {
      active_event_id_=m.event_id;
      // An external Nav2/BT owner must cancel current goal and send sequenced ACK.
      send("CANCEL_CURRENT_NAV",m.tower_id,"",m.current_version);
    }
  }
  void onAck(const Ack& m) {
    // Ignore a stale or spoofed-by-bug ACK from a prior directive.
    if(waiting_.empty() || m.sequence!=sequence_ || m.operation!=waiting_)return;
    if(!m.success) {
      RCLCPP_ERROR(get_logger(),"Mission adapter rejected %s: %s",
                  m.operation.c_str(),m.reason.c_str());
      waiting_.clear();
      return; // fail closed: never start repair or release hold
    }
    if(waiting_=="CANCEL_CURRENT_NAV") {
      waiting_.clear();
      send("CONFIRM_SAFE_HOLD",mission_.active()?mission_.active()->target_id:-1,"",0);
    } else if(waiting_=="CONFIRM_SAFE_HOLD") {
      waiting_.clear();
      // Both Nav2 cancellation AND chassis hold separately acknowledged.
      mission_.cancellationAndStopAcknowledged();
      send("REPAIR_TOWER",mission_.active()->target_id,"repair_tower",0);
    } else if(waiting_=="REPAIR_TOWER") {
      waiting_.clear();
      mission_.repairVerified(m.world_version);
      if(mission_.phase()==nvwa::MissionPhase::REPAIR) {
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
