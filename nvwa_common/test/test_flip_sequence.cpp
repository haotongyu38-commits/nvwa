#include <nvwa_common/flip_sequence.hpp>
#include <cassert>
int main(){
  using namespace nvwa;
  RepairIdentity id{1,2,3,"test","RED_UP"};
  FlipSequence s;
  assert(s.start(id,1.57079632679,10,5));
  assert(!s.start(id,1.,10,5));
  FlipStageFeedback f{id,1,FlipPhase::Lift,true,true,true};
  assert(!s.feedback(f,10.1));
  for(auto p:{FlipPhase::Align,FlipPhase::Grasp,FlipPhase::Lift,FlipPhase::Rotate,FlipPhase::Place,FlipPhase::Release}){
    f.phase=p;f.stage_sequence=s.stageSequence();
    f.confirmed=false;assert(!s.feedback(f,10.2));
    f.confirmed=true;assert(s.feedback(f,10.3));
    assert(!s.feedback(f,10.4));
  }
  assert(s.phase()==FlipPhase::Verify);
  assert(!s.observe(id,10.2,10.4,true,true));
  assert(!s.observe(id,10.4,10.5,true,true));
  assert(!s.observe(id,10.4,10.5,true,true));
  assert(!s.observe(id,10.5,10.6,true,true));
  assert(s.observe(id,10.6,10.7,true,true));
  assert(s.phase()==FlipPhase::Done);
  FlipSequence no_flip;assert(no_flip.start(id,0,10,5));assert(no_flip.phase()==FlipPhase::Verify);
  no_flip.tick(15);assert(no_flip.phase()==FlipPhase::Fault);
  FlipSequence fault;assert(fault.start(id,1,10,5));
  f={id,1,FlipPhase::Align,false,false,false};assert(!fault.feedback(f,11));assert(fault.phase()==FlipPhase::Fault);
  FlipSequence cancelled;assert(cancelled.start(id,1,10,5));cancelled.cancel();assert(cancelled.phase()==FlipPhase::Fault);
}
