#include <rclcpp/rclcpp.hpp>
#include <nvwa_interfaces/msg/tower_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <nvwa_common/tower_journal.hpp>
#include <cmath>
#include <memory>
#include <string>
using State=nvwa_interfaces::msg::TowerState;
class TowerJournalNode final:public rclcpp::Node {
public:
  TowerJournalNode():Node("br_tower_journal"),
    journal_(declare_parameter<std::string>(
      "journal_path","/tmp/nvwa_tower_journal.txt")){
    const bool loaded=journal_.load();
    RCLCPP_WARN(get_logger(),
      "Recovered %zu tower audit records, parsed=%d. NEVER restore live verified status",
      journal_.entries().size(),loaded?1:0);
    status_=create_publisher<std_msgs::msg::String>("/br/tower/journal_status",10);
    ref_=create_subscription<State>("/br/tower/finished_reference",10,
      [this](State::ConstSharedPtr s){onReference(*s);});
    timer_=create_wall_timer(std::chrono::seconds(2),[this]{
      std_msgs::msg::String msg;
      msg.data="historical_towers="+std::to_string(journal_.entries().size())+
        ";restart_requires_new_observation=true";
      status_->publish(msg);
    });
  }
private:
  void onReference(const State& s){
    const auto& p=s.observed_pose.pose.position;
    const auto& q=s.observed_pose.pose.orientation;
    const double qnorm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
    if(!s.verified||s.header.frame_id!="map"||s.tower_id!=s.site_id||
       !std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)||
       !std::isfinite(qnorm)||std::abs(qnorm-1.)>.1)return;
    nvwa::JournalTower r;
    r.site=s.site_id;r.version=s.state_version;
    r.stamp=double(s.header.stamp.sec)+double(s.header.stamp.nanosec)*1.e-9;
    r.confidence=s.confidence;r.top=s.top_orientation;
    r.layers=s.layers_bottom_to_top;
    try{
      if(journal_.record(r))
        RCLCPP_INFO(get_logger(),"Recorded tower %d version %llu as audit snapshot",
          r.site,static_cast<unsigned long long>(r.version));
    }catch(const std::exception& e){
      RCLCPP_ERROR(get_logger(),"Tower journal could not write: %s",e.what());
    }
  }
  nvwa::TowerJournal journal_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Subscription<State>::SharedPtr ref_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char**argv){
  rclcpp::init(argc,argv);
  try{rclcpp::spin(std::make_shared<TowerJournalNode>());}
  catch(const std::exception& e){
    RCLCPP_FATAL(rclcpp::get_logger("br_tower_journal"),"%s",e.what());
    rclcpp::shutdown();return 1;
  }
  rclcpp::shutdown();return 0;
}
