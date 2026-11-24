#include <rclcpp/rclcpp.hpp>
#include <nvwa_interfaces/msg/tower_state.hpp>
#include <nvwa_interfaces/msg/tower_event.hpp>
#include <nvwa_interfaces/msg/eight_tower_world.hpp>
#include <nvwa_common/eight_tower_history.hpp>
#include <array>
#include <chrono>
#include <stdexcept>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
using Tower=nvwa_interfaces::msg::TowerState;
using Event=nvwa_interfaces::msg::TowerEvent;
using World=nvwa_interfaces::msg::EightTowerWorld;
namespace {
double secs(const builtin_interfaces::msg::Time& t){
  return double(t.sec)+double(t.nanosec)*1e-9;
}
nvwa::TowerFact fact(const Tower& s){
  return {s.tower_id,s.site_id,s.state_version,secs(s.header.stamp),
          s.confidence,s.top_orientation,s.layers_bottom_to_top,s.verified};
}
}
class EightWorldNode final:public rclcpp::Node{
public:
  EightWorldNode():Node("br_world_state"){
    ttl_=declare_parameter<double>("observation_ttl_s",1.5);
    int ms=declare_parameter<int>("publish_interval_ms",200);
    if(ttl_<=0||ms<40)throw std::invalid_argument("bad world ttl/period");
    pub_=create_publisher<World>("/br/world/eight_towers",10);
    observed_=create_subscription<Tower>("/br/tower/observed",10,
      [this](Tower::ConstSharedPtr t){
        if(history_.observe(fact(*t))&&t->tower_id>=1&&t->tower_id<=8)
          current_[size_t(t->tower_id-1)]=*t;
      });
    finished_=create_subscription<Tower>("/br/tower/finished_reference",10,
      [this](Tower::ConstSharedPtr t){
        if(history_.setReference(fact(*t))&&t->tower_id>=1&&t->tower_id<=8)
          reference_[size_t(t->tower_id-1)]=*t;
      });
    events_=create_subscription<Event>("/br/tower/events",10,
      [this](Event::ConstSharedPtr e){history_.event(e->tower_id);});
    tick_=create_wall_timer(std::chrono::milliseconds(ms),[this]{publish();});
  }
private:
  void publish(){
    World out;out.header.stamp=now();out.header.frame_id="map";
    out.world_revision=history_.revision();
    for(int id=1;id<=8;++id){
      const auto i=size_t(id-1);
      out.observed[i]=current_[i];
      out.finished_reference[i]=reference_[i];
      out.observed_fresh[i]=history_.observedFresh(id,secs(out.header.stamp),ttl_);
      out.reference_exists[i]=history_.referenceExists(id);
      out.unresolved_change[i]=history_.unresolved(id);
      if(!out.observed_fresh[i])out.observed[i].verified=false;
      if(!out.reference_exists[i])out.finished_reference[i].verified=false;
    }
    pub_->publish(out);
  }
  double ttl_=1.5;
  nvwa::EightTowerHistory history_;
  std::array<Tower,8> current_{},reference_{};
  rclcpp::Publisher<World>::SharedPtr pub_;
  rclcpp::Subscription<Tower>::SharedPtr observed_,finished_;
  rclcpp::Subscription<Event>::SharedPtr events_;
  rclcpp::TimerBase::SharedPtr tick_;
};
int main(int argc,char**argv){
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<EightWorldNode>());
  rclcpp::shutdown();
}
