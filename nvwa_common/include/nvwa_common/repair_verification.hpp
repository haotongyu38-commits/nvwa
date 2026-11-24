#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace nvwa {
struct RepairSnapshot {
  int tower_id=0;
  std::vector<std::string> layers;
  std::string top="UNKNOWN"; // RED_UP or BLUE_UP, not image-left/right
  uint64_t world_version=0;
  double confidence=0;
  double timestamp=0;
  bool trusted=false;
};
enum class RepairPhase {IDLE, WAIT_CONTROLLER, WAIT_VISUAL, COMPLETE, FAILED};
class RepairVerification {
public:
  explicit RepairVerification(unsigned min_frames=3,double min_conf=.80,
                              double max_gap_s=.6)
  :min_frames_(min_frames),min_conf_(min_conf),max_gap_s_(max_gap_s){
    if(min_frames_<2||!std::isfinite(min_conf_)||min_conf_<=0||min_conf_>1||
       !std::isfinite(max_gap_s_)||max_gap_s_<=0)
      throw std::invalid_argument("repair verification parameters");
  }
  bool begin(const RepairSnapshot& baseline,uint32_t sequence) {
    if(phase_!=RepairPhase::IDLE && phase_!=RepairPhase::COMPLETE &&
       phase_!=RepairPhase::FAILED)return false;
    if(!baseline.trusted||baseline.tower_id<1||baseline.tower_id>8||
       baseline.layers.empty()||
       (baseline.top!="RED_UP"&&baseline.top!="BLUE_UP")||
       !std::isfinite(baseline.timestamp)||baseline.timestamp<=0||
       !std::isfinite(baseline.confidence)||baseline.confidence<min_conf_ ||
       sequence==0)return false;
    expected_=baseline;sequence_=sequence;phase_=RepairPhase::WAIT_CONTROLLER;
    matches_=0;last_stamp_=0;verified_version_=0;why_.clear();return true;
  }
  bool onFeedback(uint32_t sequence,bool accepted,bool healthy,
                  bool completed,bool physical_confirmation,double stamp) {
    if(phase_!=RepairPhase::WAIT_CONTROLLER||sequence!=sequence_||
       !std::isfinite(stamp)||stamp<=expected_.timestamp)return false;
    if(!healthy){fail("CONTROLLER_UNHEALTHY");return false;}
    if(!accepted)return false;
    // MCU must confirm both completed and physical operation feedback.
    if(!completed||!physical_confirmation)return false;
    controller_stamp_=stamp;phase_=RepairPhase::WAIT_VISUAL;
    return true;
  }
  bool observe(const RepairSnapshot& s){
    if(phase_!=RepairPhase::WAIT_VISUAL||s.tower_id!=expected_.tower_id||
       !s.trusted||!std::isfinite(s.timestamp)||s.timestamp<=controller_stamp_||
       s.timestamp<=last_stamp_||!std::isfinite(s.confidence)||
       s.confidence<min_conf_)return false;
    if(s.layers!=expected_.layers||s.top!=expected_.top){
      matches_=0;last_stamp_=s.timestamp;why_="POST_REPAIR_STATE_MISMATCH";
      return false;
    }
    if(last_stamp_>0 && s.timestamp-last_stamp_>max_gap_s_)matches_=0;
    last_stamp_=s.timestamp;
    if(++matches_<min_frames_)return false;
    // Observed TowerState.state_version may be zero; do not invent a version.
    verified_version_=s.world_version;
    phase_=RepairPhase::COMPLETE;
    return true;
  }
  void fail(std::string why) {
    if(phase_!=RepairPhase::IDLE && phase_!=RepairPhase::COMPLETE){
      phase_=RepairPhase::FAILED;why_=std::move(why);
    }
  }
  RepairPhase phase()const{return phase_;}
  const std::string& reason()const{return why_;}
  uint64_t verifiedVersion()const{return verified_version_;}
  uint32_t sequence()const{return sequence_;}
  int towerId()const{return expected_.tower_id;}
private:
  unsigned min_frames_,matches_=0;
  double min_conf_,max_gap_s_;
  double controller_stamp_=0,last_stamp_=0;
  uint32_t sequence_=0;
  uint64_t verified_version_=0;
  RepairSnapshot expected_;
  RepairPhase phase_=RepairPhase::IDLE;
  std::string why_;
};
} // namespace nvwa
