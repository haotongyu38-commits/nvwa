#pragma once
#include <cmath>
#include <cstdint>
#include <string>
namespace nvwa {
// Process-local single-flight ownership. V1 does not echo operation ID or
// session nonce, so restart-safe replay protection requires firmware support.
class ControllerCommandWindow {
public:
  bool begin(uint64_t seq,const std::string& op,int tower,double acquired,double ros,double steady,bool connected){
    if(latched_||pending_||!connected||!seq||seq>UINT32_MAX||seq<=last_sequence_||
       (op!="STOP_HOLD"&&op!="REPAIR_TOWER")||tower<0||tower>8||
       (op=="REPAIR_TOWER"&&(tower==0||!hold_confirmed_||tower!=held_tower_))||!fresh(acquired,ros)||!std::isfinite(steady))return false;
    if(op=="STOP_HOLD"){hold_confirmed_=false;held_tower_=0;}
    last_sequence_=seq;pending_=true;operation_=op;tower_=tower;
    started_=steady;deadline_=steady+(op=="STOP_HOLD"?3.:12.);
    velocity_inhibited_=true;
    return true;
  }
  bool matches(uint64_t seq,const std::string& op,int tower)const{
    return pending_&&seq==last_sequence_&&op==operation_&&tower==tower_;
  }
  bool tick(double steady,bool connected){
    if(!pending_)return false;
    if(!connected||!std::isfinite(steady)||steady<started_||steady>=deadline_){fail();return false;}
    return true;
  }
  bool terminal(bool healthy,bool received,bool stopped,bool completed,bool physical){
    if(!pending_)return false;
    if(!healthy){fail();return true;}
    if(!received||!stopped||(operation_=="REPAIR_TOWER"&&(!completed||!physical)))return false;
    if(operation_=="STOP_HOLD"){hold_confirmed_=true;held_tower_=tower_;}
    else{hold_confirmed_=false;held_tower_=0;}
    pending_=false;return true;
  }
  void fail(){hold_confirmed_=false;held_tower_=0;pending_=false;latched_=true;velocity_inhibited_=true;}
  bool pending()const{return pending_;}
  bool latched()const{return latched_;}
  bool velocityInhibited()const{return velocity_inhibited_;}
  uint64_t lastSequence()const{return last_sequence_;}
private:
  static bool fresh(double t,double now){return std::isfinite(t)&&std::isfinite(now)&&t>0&&t<=now&&now-t<=.5;}
  bool hold_confirmed_=false;int held_tower_=0;
  uint64_t last_sequence_=0;int tower_=0;std::string operation_;
  double started_=0,deadline_=0;bool pending_=false,latched_=false,velocity_inhibited_=false;
};
}
