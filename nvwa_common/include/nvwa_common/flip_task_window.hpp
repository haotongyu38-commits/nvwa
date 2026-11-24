#pragma once
#include <cstdint>
#include <cmath>
#include <optional>
#include <string>
namespace nvwa {
struct RepairIdentity {
  uint64_t sequence=0,reference_version=0;
  int tower_id=0;
  std::string operation_id,target_color;
};
class FlipTaskWindow {
public:
  bool start(const RepairIdentity& id,double now,double timeout){
    if(active_||id.sequence<=last_sequence_||id.tower_id<1||id.tower_id>8||
       id.reference_version==0||id.operation_id.empty()||
       (id.target_color!="RED_UP"&&id.target_color!="BLUE_UP")||
       !std::isfinite(now)||!std::isfinite(timeout)||timeout<=0||
       !std::isfinite(now+timeout))return false;
    active_=id;last_sequence_=id.sequence;start_=now;deadline_=now+timeout;return true;
  }
  bool finish(uint64_t sequence){
    if(!active_||active_->sequence!=sequence)return false;
    active_.reset();return true;
  }
  void cancel(){active_.reset();}
  void expire(double now){
    if(active_&&(!std::isfinite(now)||now<start_||now>=deadline_))cancel();
  }
  const std::optional<RepairIdentity>& active()const{return active_;}
private:
  std::optional<RepairIdentity> active_;
  uint64_t last_sequence_=0;
  double start_=0,deadline_=0;
};
}
