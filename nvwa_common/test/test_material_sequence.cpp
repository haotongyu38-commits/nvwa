#include <nvwa_common/material_sequence.hpp>
#include <cassert>
int main(){
  using namespace nvwa;
  MaterialPlan p{1,7,"build-1","BUILD_TOWER","op-1","rule","RED_UP",2,{"block350_red","top200"}};
  MaterialSequence s;assert(s.start(p,10,100,5,60));
  double t=10,clock=100;
  auto step=[&](bool holding,bool bound=true){
    t+=.1;clock+=.1;
    MaterialFeedback f{1,"op-1",materialStageName(s.phase()),s.object(),s.stageSequence(),t,t,true,true,true,true,true,holding,bound};
    return s.feedback(f,t,clock);
  };
  assert(!step(false,false));assert(step(false));assert(step(false));assert(step(true));
  assert(step(true));assert(step(true));assert(step(false));
  auto verify=[&]{
    MaterialEvidence e{1,"op-1",s.object(),s.stageSequence(),2,t,t,true,true};
    const auto release=s.releaseStamp();
    t+=.1;clock+=.1;e.stamp=t;e.first_stamp=release;
    assert(!s.observe(e,t,clock));
    for(int i=0;i<3;++i){t+=.1;clock+=.1;e.stamp=e.first_stamp=t;assert(s.observe(e,t,clock)==(i==2));}
  };
  verify();assert(s.index()==1&&s.phase()==MaterialStage::Acquire&&s.verifiedPlacementStamps().size()==1);
  assert(step(false));assert(step(false));assert(step(true));assert(step(true));assert(step(true));assert(step(false));
  verify();assert(s.phase()==MaterialStage::Done&&s.firstEvidence()>s.releaseStamp()&&s.verifiedPlacementStamps().size()==2);
  assert(s.consume()&&!s.start(p,t,clock,5,60));
  p.sequence=2;p.task="TRANSFER";p.objects={"block350_red"};
  assert(s.start(p,t,clock,5,60));s.cancel();assert(s.phase()==MaterialStage::Fault&&s.failedFrom()==MaterialStage::Acquire&&s.verifiedPlacementStamps().empty());
  MaterialSequence loss;assert(loss.start(p,20,200,5,60));
  auto feed=[&](double x,bool holding){
    return loss.feedback({2,"op-1",materialStageName(loss.phase()),loss.object(),loss.stageSequence(),x,x,true,true,true,true,true,holding,true},x,180+x);
  };
  assert(feed(20.1,false));assert(feed(20.2,false));assert(feed(20.3,true));assert(!feed(20.4,false));
  assert(loss.phase()==MaterialStage::Fault);
}
