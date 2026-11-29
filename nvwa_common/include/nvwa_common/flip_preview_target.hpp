#pragma once
#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

namespace nvwa {
// Local preview identity only. Never a competition site ID or execution grant.
struct FlipPreviewCandidate {
  uint64_t track=0;
  std::string action;
  std::string frame;
};
struct FlipPreviewResult {
  uint64_t track=0;
  std::string state="UNBOUND",action="UNKNOWN";
  int count=0;
};
class FlipPreviewTarget {
  uint64_t locked_=0;
  int64_t requested_=0,rearm_=0,last_=0,start_=0,missing_since_=0;
  std::string action_,frame_;
  int count_=0;
  void clearDecision(){last_=start_=0;count_=0;action_.clear();frame_.clear();}
public:
  // On TF/calibration/acquisition resets keep the identity locked, but
  // invalidate the decision. Never implicitly adopt another physical top.
  void invalidate(){clearDecision();}
  FlipPreviewResult update(const std::vector<FlipPreviewCandidate>& candidates,
      int64_t stamp,int64_t requested,int64_t rearm){
    if(requested!=requested_||rearm!=rearm_){
      locked_=0;missing_since_=0;clearDecision();requested_=requested;rearm_=rearm;
    }
    if(requested<0){locked_=0;missing_since_=0;clearDecision();return {0,"DISABLED","UNKNOWN",0};}
    if(requested>0)locked_=static_cast<uint64_t>(requested);
    // Automatic preview is not a persistent task binding. Expire a lost
    // automatic ID after 250 ms; explicit operator IDs never auto-switch.
    if(!requested&&locked_){
      const auto n=std::count_if(candidates.begin(),candidates.end(),[&](const auto& c){return c.track==locked_;});
      if(n==0){
        if(!missing_since_||stamp<missing_since_)missing_since_=stamp;
        if(stamp>0&&stamp-missing_since_>=250000000LL){locked_=0;missing_since_=0;clearDecision();}
      }else missing_since_=0;
    }
    if(!locked_){
      if(candidates.size()>1)return {0,"MULTIPLE","UNKNOWN",0};
      if(candidates.empty()||!candidates.front().track)return {};
      const auto& c=candidates.front();
      if(!valid(c.action)||c.frame.empty())return {0,"WAIT_PLAN","UNKNOWN",0};
      locked_=c.track;missing_since_=0;
    }
    const auto n=std::count_if(candidates.begin(),candidates.end(),[&](const auto& c){return c.track==locked_;});
    if(n!=1){clearDecision();return {locked_,n?"AMBIGUOUS":"LOST","UNKNOWN",0};}
    const auto& c=*std::find_if(candidates.begin(),candidates.end(),[&](const auto& q){return q.track==locked_;});
    if(stamp<=0||!valid(c.action)||c.frame.empty()){
      clearDecision();return {locked_,"WAIT_PLAN","UNKNOWN",0};
    }
    if(stamp<=last_||stamp-last_>120000000LL||c.action!=action_||c.frame!=frame_){
      clearDecision();start_=stamp;
    }
    last_=stamp;action_=c.action;frame_=c.frame;count_=std::min(3,count_+1);
    const bool ready=count_>=3&&stamp-start_>=60000000LL;
    return {locked_,ready?"READY":"CONFIRMING",ready?action_:"UNKNOWN",count_};
  }
  static bool valid(const std::string& a){return a=="KEEP"||a=="QUARTER_TURN"||a=="HALF_TURN";}
};
}
