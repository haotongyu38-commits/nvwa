#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numeric>
#include <string>
#include <vector>

namespace nvwa {
// Scheduling hints only, not object identities or measurement evidence.
// Retain waiting debt across adjacent acquisitions only if image overlap
// is mutually unique. No old mask, pose, or geometry is ever reused here.
class GeometryFairOrder {
public:
  using Box=std::array<double,4>;
private:
  struct Entry {Box box;unsigned debt=0;};
  std::vector<Entry> previous_,current_;
  int64_t last_=0;
  std::string frame_;
  static double overlap(const Box& a,const Box& b){
    for(double v:a)if(!std::isfinite(v))return 0.;
    for(double v:b)if(!std::isfinite(v))return 0.;
    const double aa=(a[2]-a[0])*(a[3]-a[1]),bb=(b[2]-b[0])*(b[3]-b[1]);
    if(a[2]<=a[0]||a[3]<=a[1]||b[2]<=b[0]||b[3]<=b[1])return 0.;
    const double common=std::max(0.,std::min(a[2],b[2])-std::max(a[0],b[0]))*
      std::max(0.,std::min(a[3],b[3])-std::max(a[1],b[1]));
    return aa+bb>common?common/(aa+bb-common):0.;
  }
public:
  void reset(){previous_.clear();current_.clear();last_=0;frame_.clear();}
  // Input is already in the original physical-priority order. Stable
  // sorting changes that order only when a candidate was budget-deferred.
  std::vector<size_t> order(const std::vector<Box>& boxes,int64_t stamp,const std::string& frame){
    if(frame.empty()||frame!=frame_||stamp<=last_||last_<=0||stamp-last_>250000000LL||boxes.size()>64)reset();
    last_=stamp;frame_=frame;
    std::vector<size_t> result(boxes.size());std::iota(result.begin(),result.end(),size_t(0));
    if(boxes.size()>64)return result;
    current_.clear();
    for(const auto& b:boxes)current_.push_back({b,0});
    std::vector<int> forward(boxes.size(),-1),reverse(previous_.size(),-1);
    std::vector<unsigned> fc(boxes.size(),0),rc(previous_.size(),0);
    for(size_t i=0;i<boxes.size();++i)for(size_t j=0;j<previous_.size();++j)
      if(overlap(boxes[i],previous_[j].box)>=.50){
        forward[i]=int(j);reverse[j]=int(i);++fc[i];++rc[j];
      }
    for(size_t i=0;i<boxes.size();++i)if(fc[i]==1){
      const size_t j=size_t(forward[i]);
      if(rc[j]==1&&reverse[j]==int(i))current_[i].debt=previous_[j].debt;
    }
    std::stable_sort(result.begin(),result.end(),[&](size_t a,size_t b){return current_[a].debt>current_[b].debt;});
    return result;
  }
  unsigned maxDebt()const{
    unsigned v=0;for(const auto& e:current_)v=std::max(v,e.debt);return v;
  }
  // Only an actual budget skip incurs debt. A failed fit had its service
  // opportunity, and invalid/merged candidates do not get promoted.
  void finish(const std::vector<bool>& deferred){
    if(deferred.size()!=current_.size()){reset();return;}
    for(size_t i=0;i<current_.size();++i)
      current_[i].debt=deferred[i]?std::min(32u,current_[i].debt+1):0;
    previous_=std::move(current_);current_.clear();
  }
};
}
