#include <rclcpp/rclcpp.hpp>
#include <nvwa_common/mustika_sequence.hpp>
#include <nvwa_interfaces/msg/mustika_task.hpp>
#include <nvwa_interfaces/msg/mustika_stage_feedback.hpp>
#include <nvwa_interfaces/msg/mustika_placement_evidence.hpp>
#include <nvwa_interfaces/msg/mustika_stage_status.hpp>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <memory>
using Task=nvwa_interfaces::msg::MustikaTask;
using Feedback=nvwa_interfaces::msg::MustikaStageFeedback;
using Evidence=nvwa_interfaces::msg::MustikaPlacementEvidence;
using Status=nvwa_interfaces::msg::MustikaStageStatus;
class MustikaShadow final:public rclcpp::Node{
public:
  MustikaShadow():Node("br_mustika_shadow"){
    enabled_=declare_parameter<bool>("enable_shadow",false);
    stage_timeout_=declare_parameter<double>("stage_timeout_s",5.);
    overall_timeout_=declare_parameter<double>("overall_timeout_s",45.);
    if(!std::isfinite(stage_timeout_)||stage_timeout_<=0||!std::isfinite(overall_timeout_)||
       overall_timeout_<stage_timeout_)throw std::invalid_argument("Invalid timeouts");
    status_=create_publisher<Status>("/br/diagnostics/mustika_stage",10);
    task_=create_subscription<Task>("/br/diagnostics/mustika_task",10,[this](Task::ConstSharedPtr m){
      if(!enabled_||fault_latched_||m->header.frame_id!="map"||!fresh(m->header)||!m->measured_destination)return;
      nvwa::MustikaTask t{m->mission_sequence,m->operation_id,m->destination_id,
        {m->destination_min.x,m->destination_min.y,m->destination_min.z},
        {m->destination_max.x,m->destination_max.y,m->destination_max.z},m->radius_m};
      if(sequence_.start(t,now().seconds(),steady(),stage_timeout_,overall_timeout_))publish();
    });
    feedback_=create_subscription<Feedback>("/br/diagnostics/mustika_stage_feedback",10,[this](Feedback::ConstSharedPtr m){
      if(!enabled_||!fresh(m->header))return;
      const auto phase=sequence_.phase();
      sequence_.feedback({m->mission_sequence,m->operation_id,m->stage_sequence,m->stage,stamp(m->header),
        m->healthy,m->completed,m->confirmed,m->actuator_stopped,m->possession_known,m->holding},
        now().seconds(),steady());
      if(phase!=sequence_.phase())publish();
    });
    evidence_=create_subscription<Evidence>("/br/diagnostics/mustika_placement_evidence",10,[this](Evidence::ConstSharedPtr m){
      if(!enabled_||!fresh(m->header)||m->header.frame_id!="map"||m->first_evidence_header.frame_id!="map")return;
      const auto phase=sequence_.phase();
      sequence_.observe({m->mission_sequence,m->operation_id,m->destination_id,stamp(m->header),
        stamp(m->first_evidence_header),m->confidence,m->radius_m,{m->center_map.x,m->center_map.y,m->center_map.z},m->independently_verified},
        now().seconds(),steady());
      if(phase!=sequence_.phase())publish();
    });
    fault_=create_subscription<std_msgs::msg::String>("/br/mission/fault",10,[this](std_msgs::msg::String::ConstSharedPtr){
      fault_latched_=true;sequence_.cancel();publish();
    });
    timer_=create_wall_timer(std::chrono::milliseconds(50),[this]{
      auto old=sequence_.phase();sequence_.tick(now().seconds(),steady());
      if(old!=sequence_.phase())publish();
    });
  }
private:
  static double steady(){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
  static double stamp(const std_msgs::msg::Header& h){return double(h.stamp.sec)+h.stamp.nanosec*1e-9;}
  bool fresh(const std_msgs::msg::Header& h){
    const double age=now().seconds()-stamp(h);
    return h.stamp.sec>=0&&h.stamp.nanosec<1000000000u&&stamp(h)>0&&age>=0&&age<=.5;
  }
  void publish(){
    Status m;m.header.stamp=now();m.header.frame_id="map";m.mission_sequence=sequence_.task().sequence;
    m.operation_id=sequence_.task().operation_id;m.destination_id=sequence_.task().destination_id;
    m.stage_sequence=sequence_.stageSequence();m.stage=nvwa::mustikaStageName(sequence_.phase());
    m.diagnostic_only=true;m.execution_authorized=false;m.possession_known=sequence_.possessionKnown();
    m.holding=sequence_.holding();m.reason=sequence_.reason();status_->publish(m);
    if(sequence_.phase()==nvwa::MustikaStage::Done)sequence_.consume();
  }
  bool enabled_=false,fault_latched_=false;double stage_timeout_,overall_timeout_;
  nvwa::MustikaSequence sequence_;
  rclcpp::Publisher<Status>::SharedPtr status_;
  rclcpp::Subscription<Task>::SharedPtr task_;
  rclcpp::Subscription<Feedback>::SharedPtr feedback_;
  rclcpp::Subscription<Evidence>::SharedPtr evidence_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr fault_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char** argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<MustikaShadow>());rclcpp::shutdown();}
