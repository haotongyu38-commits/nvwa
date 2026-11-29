#pragma once
#include <nvwa_common/flip_preview_target.hpp>
namespace nvwa {
// Local search association only. No persistent task identity, no execution.
struct TopDisplayObservation {
  UniqueTopColorSample color;
  double depth=0.,edge=0.;
};
struct TopDisplayMatch {
  std::vector<UniqueTopColorSample> samples;
  std::string reason="MISSING";
  bool reset=false;
};
class TopDisplayAssociation {
  TopDisplayObservation anchor_{};
  int64_t last_=0;
  static bool valid(const TopDisplayObservation& x){
    const auto& b=x.color.box;
    return x.color.track&&std::isfinite(x.depth)&&x.depth>0.&&
      std::all_of(b.begin(),b.end(),[](double v){return std::isfinite(v);})&&b[2]>b[0]&&b[3]>b[1];
  }
  static bool compatible(const TopDisplayObservation& a,const TopDisplayObservation& b){
    if(!valid(a)||!valid(b)||std::abs(a.depth-b.depth)>.12)return false;
    if(a.edge>0.&&b.edge>0.&&std::abs(a.edge-b.edge)>.045)return false;
    const auto& x=a.color.box;const auto& y=b.color.box;
    const double ab=std::max(0.,std::min(x[2],y[2])-std::max(x[0],y[0]))*
      std::max(0.,std::min(x[3],y[3])-std::max(x[1],y[1]));
    return ab/((x[2]-x[0])*(x[3]-x[1])+(y[2]-y[0])*(y[3]-y[1])-ab)>=.50;
  }
public:
  void reset(){anchor_={};last_=0;}
  TopDisplayMatch update(const std::vector<TopDisplayObservation>& in,int64_t stamp,bool confirmed){
    TopDisplayMatch out;
    if(stamp<=0){reset();out.reset=true;return out;}
    if(last_&&(stamp<=last_||stamp-last_>250000000LL)){
      reset();out.reset=true;confirmed=false;
    }
    if(!confirmed&&in.size()>1){
      // No arbitrary first-target selection before confirmation.
      for(const auto& o:in)out.samples.push_back(o.color);
      out.reason="INITIAL_MULTIPLE";return out;
    }
    if(in.empty())return out;
    size_t n=0,index=0;
    if(last_)for(size_t i=0;i<in.size();++i)if(compatible(anchor_,in[i])){++n;index=i;}
    if(in.size()>1&&n!=1){
      for(const auto& o:in)out.samples.push_back(o.color);
      out.reason="AMBIGUOUS";return out;
    }
    if(in.size()==1&&last_&&n!=1){
      // A genuinely different local region/depth cannot inherit votes.
      if(confirmed){out.reason="OTHER_REGION";return out;}
      if(valid(in.front())){reset();out.reset=true;}
    }
    const auto& o=in[in.size()==1?0:index];
    if(!valid(o)){out.reason="INVALID_DEPTH";return out;}
    out.samples.push_back(o.color);
    out.reason=in.size()>1?"MATCHED_AMONG_MULTIPLE":n==1?"CONTINUOUS":"NEW_REGION";
    // Unknown color is not allowed to extend the anchor's lifetime.
    if(o.color.direction>=0&&o.color.direction<=2){anchor_=o;last_=stamp;}
    return out;
  }
};
}
