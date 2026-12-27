// Consume the frame stream emitted by scripts/b132_association_replay.py.
// Compare reset policies on identical two-layer detections, with no held
// cards in the metrics. No camera, model inference, geometry or GT involved.
#include <nvwa_common/b132_observed_preview.hpp>
#include <nvwa_common/b132_card_stability.hpp>
#include <iostream>
#include <stdexcept>

using namespace nvwa;
using namespace nvwa::b132;
namespace {
struct Replay {
  ObservationTracker tracker;
  CardDisplayStability cards;
  int frames=0,paired=0,current=0,breaks=0,misses=0,changes=0,short_changes=0;
  bool previous=false;
  int64_t last_stamp=0;
  uint64_t last_id=0;
  void step(const std::vector<PairObservation>& observations,int64_t stamp,int event,bool candidate,const PairMotion& motion){
    if(event==3&&candidate){tracker.clearGeometryIds();cards.clearGeometry();}
    if(event==1||event==2){
      if(candidate&&event==1)tracker.resetReference(stamp);
      else tracker.reset();
      cards.reset();
    }
    std::vector<TowerDisplaySample> samples;
    const auto fresh=observedTowerPreview({},samples,observations,tracker,stamp,{},0,0,{},{},{},motion);
    const auto shown=cards.update(fresh,stamp);
    int count=0;uint64_t id=0;
    for(const auto& t:shown)if(t.value.current&&!t.held){
      if(t.value.metric_full_observed||t.value.action!="NO_ACT")
        throw std::runtime_error("unmeasured pair promoted");
      ++count;id=t.value.id;
    }
    if(size_t(count)>observations.size())throw std::runtime_error("output without input");
    // Changing the order of two simultaneous cards is not an ID switch.
    if(count>1||observations.size()>1)last_id=0;
    else if(count==1){
      if(last_id&&id!=last_id){
        ++changes;
        if(stamp>last_stamp&&stamp-last_stamp<=150000000LL)++short_changes;
      }
      last_id=id;last_stamp=stamp;
    }
    ++frames;paired+=!observations.empty();current+=count>0;
    misses+=!observations.empty()&&!count;breaks+=previous&&!count;previous=count>0;
  }
  void print(const char* label)const{
    std::cout<<label<<" frames="<<frames<<" with_pairs="<<paired<<" current="<<current
             <<" missed="<<misses<<" losses="<<breaks<<" changes="<<changes
             <<" short_changes="<<short_changes<<"\n";
  }
};
}
int main(){
  int64_t stamp;int event,n;
  Replay hard,guarded;
  while(std::cin>>stamp){
    if(!(std::cin>>event>>n)||event<0||event>3||n<0||n>32)return 2;
    PairMotion motion;motion.to=stamp;
    if(!(std::cin>>motion.from))return 2;
    if(motion.from)for(auto& a:motion.affine)if(!(std::cin>>a))return 2;
    std::vector<PairObservation> observations(n);
    for(auto& p:observations){
      if(!(std::cin>>p.code>>p.score>>p.depth>>p.contact_supported)||p.code.size()!=2)return 2;
      for(int k=0;k<2;++k){
        auto& layer=p.layer[k];layer.color=p.code[k]=='B';
        if(!(std::cin>>layer.source>>layer.depth))return 2;
        layer.score=p.score;
        for(auto& x:layer.box)if(!(std::cin>>x))return 2;
      }
      p.box=joined(p.layer[0].box,p.layer[1].box);
    }
    hard.step(observations,stamp,event,false,{});
    guarded.step(observations,stamp,event,true,motion);
  }
  if(!hard.frames||!std::cin.eof())return 2;
  hard.print("hard_reset");guarded.print("guarded");
}
