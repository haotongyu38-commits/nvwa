#pragma once
#include <algorithm>
#include <array>
#include <cmath>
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
// Single visible physical top: a spatially continuous color observation,
// not an object identity. Independent of short-lived material track IDs.
// Never used for axis selection, global flip_ready or execution.
struct UniqueTopColorSample {
  uint64_t track=0;
  int direction=-1;
  std::array<double,4> box{};
};
struct UniqueTopColorResult {
  uint64_t track=0;
  int direction=-1,count=0;
  bool ready=false;
};
class UniqueTopColorPreview {
  UniqueTopColorSample prior_;
  int64_t last_=0,start_=0;
  int count_=0;
  static double iou(const std::array<double,4>& a,const std::array<double,4>& b){
    const double aa=(a[2]-a[0])*(a[3]-a[1]),bb=(b[2]-b[0])*(b[3]-b[1]);
    const double ab=std::max(0.,std::min(a[2],b[2])-std::max(a[0],b[0]))*
      std::max(0.,std::min(a[3],b[3])-std::max(a[1],b[1]));
    return aa+bb>ab?ab/(aa+bb-ab):0.;
  }
public:
  void reset(){prior_={};last_=start_=0;count_=0;}
  UniqueTopColorResult update(const std::vector<UniqueTopColorSample>& samples,int64_t stamp){
    if(samples.size()!=1||stamp<=0){reset();return {};}
    const auto& s=samples.front();
    if(!s.track||s.direction<0||s.direction>2||
       !std::all_of(s.box.begin(),s.box.end(),[](double v){return std::isfinite(v);})||
       s.box[2]<=s.box[0]||s.box[3]<=s.box[1]){reset();return {};}
    if(!last_||stamp<=last_||stamp-last_>120000000LL||
       s.direction!=prior_.direction||iou(s.box,prior_.box)<.50){
      reset();start_=stamp;
    }
    prior_=s;last_=stamp;count_=std::min(3,count_+1);
    return {s.track,s.direction,count_,count_>=3&&stamp-start_>=60000000LL};
  }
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
