#include <nvwa_common/mustika_sequence.hpp>
#include <cassert>
int main(){
  using namespace nvwa;
  MustikaTask t{1,"ball-1","measured-destination",{0,0,0},{1,1,1},.105};
  MustikaSequence s;assert(s.start(t,10,100,5,40));
  double r=10,clock=100;
  auto step=[&](bool holding){
    r+=.1;clock+=.1;
    MustikaFeedback f{1,"ball-1",s.stageSequence(),mustikaStageName(s.phase()),r,true,true,true,true,true,holding};
    return s.feedback(f,r,clock);
  };
  MustikaFeedback bad{1,"other",1,"APPROACH",10.01,true,true,true,true,true,false};
  assert(!s.feedback(bad,10.01,100.01));
  assert(step(false));assert(step(false));assert(step(true));assert(step(true));
  assert(step(true));assert(step(true));assert(step(false));
  assert(s.phase()==MustikaStage::Verify);
  MustikaPlacement o{1,"ball-1","measured-destination",r+.1,r-.01,.99,.105,{.5,.5,.5},true};
  r+=.1;clock+=.1;assert(!s.observe(o,r,clock));
  o.first_stamp=r;o.center[0]=.02;
  for(int i=0;i<3;++i){r+=.1;clock+=.1;o.stamp=r;assert(!s.observe(o,r,clock));}
  o.center[0]=.5;
  for(int i=0;i<3;++i){r+=.1;clock+=.1;o.stamp=r;assert(s.observe(o,r,clock)==(i==2));}
  assert(s.phase()==MustikaStage::Done&&s.firstEvidence()>s.releaseStamp()&&s.possessionKnown()&&!s.holding());
  assert(s.consume());assert(!s.start(t,r,clock,5,40));
  t.sequence=2;assert(s.start(t,r,clock,5,40));s.cancel();assert(s.phase()==MustikaStage::Fault&&!s.possessionKnown());
  MustikaSequence loss;assert(loss.start(t,20,200,5,40));
  auto feed=[&](double time,bool holding){
    MustikaFeedback f{2,"ball-1",loss.stageSequence(),mustikaStageName(loss.phase()),time,true,true,true,true,true,holding};
    return loss.feedback(f,time,180+time);
  };
  assert(feed(20.1,false));assert(feed(20.2,false));assert(feed(20.3,true));
  assert(!feed(20.4,false)&&loss.phase()==MustikaStage::Fault);
  MustikaSequence timeout;assert(timeout.start(t,20,200,5,40));assert(!timeout.tick(20.1,205));
  assert(timeout.phase()==MustikaStage::Fault);
}
