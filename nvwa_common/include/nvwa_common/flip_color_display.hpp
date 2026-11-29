#pragma once
#include <nvwa_common/flip_preview_target.hpp>
#include <deque>
namespace nvwa {
// Read-only color advisory, not an identity, pose, axis, or execution grant.
struct FlipColorDisplay {
  std::string state="UNKNOWN";
  int direction=-1, count=0;
  uint64_t track=0;
  int64_t age_ns=-1;
};
class FlipColorDisplayFilter {
  struct Vote {int64_t stamp; int dir;};
  std::deque<Vote> votes_;
  UniqueTopColorSample anchor_{};
  int64_t last_=0,confirmed_=0;
  int direction_=-1;
  static constexpr int64_t hold_=250000000LL, window_=200000000LL;
  static bool usable(const UniqueTopColorSample& s){
    return s.track&&s.direction>=0&&s.direction<=2&&
      std::all_of(s.box.begin(),s.box.end(),[](double v){return std::isfinite(v);})&&
      s.box[2]>s.box[0]&&s.box[3]>s.box[1];
  }
  static double overlap(const UniqueTopColorSample& a,const UniqueTopColorSample& b){
    const auto& x=a.box;const auto& y=b.box;
    const double ab=std::max(0.,std::min(x[2],y[2])-std::max(x[0],y[0]))*
      std::max(0.,std::min(x[3],y[3])-std::max(x[1],y[1]));
    return ab/((x[2]-x[0])*(x[3]-x[1])+(y[2]-y[0])*(y[3]-y[1])-ab);
  }
public:
  bool hasConfirmed(int64_t stamp)const{return direction_>=0&&confirmed_>0&&stamp>=confirmed_&&stamp-confirmed_<=hold_;}
  void reset(){votes_.clear();anchor_={};last_=confirmed_=0;direction_=-1;}
  FlipColorDisplay update(const std::vector<UniqueTopColorSample>& samples,int64_t stamp){
    if(stamp<=0){reset();return {};}
    if(last_&&(stamp<=last_||stamp-last_>hold_))reset();
    if(confirmed_&&stamp-confirmed_>hold_)reset();
    last_=stamp;
    while(!votes_.empty()&&stamp-votes_.front().stamp>window_)votes_.pop_front();
    const bool single=samples.size()==1&&usable(samples.front());
    if(single){
      const auto& s=samples.front();
      if(anchor_.track&&overlap(anchor_,s)<.50){
        // Different region: no historical conclusion for the new object.
        reset();last_=stamp;
      }
      anchor_=s;
      votes_.push_back({stamp,s.direction});
    }else votes_.push_back({stamp,-1});
    while(votes_.size()>5)votes_.pop_front();
    if(single){
      const auto& s=samples.front();
      int count=0;int64_t first=stamp;
      for(const auto& v:votes_)if(v.dir==s.direction&&
          (direction_<0||direction_==s.direction||v.stamp>confirmed_)){++count;first=std::min(first,v.stamp);}
      const bool initial=direction_<0&&count>=3&&stamp-first>=60000000LL;
      const bool change=direction_>=0&&direction_!=s.direction&&count>=4&&stamp-first>=90000000LL;
      if(initial||change||direction_==s.direction){
        direction_=s.direction;confirmed_=stamp;
        return {"CURRENT",direction_,count,s.track,0};
      }
      if(direction_<0)return {"CONFIRMING",-1,count,s.track,-1};
      return {"HOLD_CONFLICT",direction_,count,0,stamp-confirmed_};
    }
    if(direction_>=0)return {samples.size()>1?"HOLD_AMBIGUOUS":"HOLD_MISSING",direction_,0,0,stamp-confirmed_};
    return {};
  }
};
}
