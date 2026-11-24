#include <nvwa_common/main_task_window.hpp>
#include <cassert>
int main(){
  using namespace nvwa;
  MissionCandidate a{"BUILD_TOWER","build-1",1,10,.9,2,3,true,true,true,true};
  MissionCandidate b{"COLLECT_MUSTIKA","ball-1",0,12,.5,2,10,true,true,true,true};
  MainTaskWindow w;
  assert(!w.select({a,a},1,10,100,30,2,true,true));
  assert(!w.select({a,b},1,10,100,30,2,false,true));
  assert(w.select({a,b},1,10,100,30,2,true,true));
  assert(w.active()->candidate.identity=="build-1");
  assert(!w.select({b},2,10,100,30,2,true,true));
  MainTaskFeedback f{w.sequence(),1,"build-1","BUILD_TOWER",1,10.1,10.05,true,true,true,true,true,true,10.02};
  f.sequence=9;assert(!w.feedback(f,10.1,100.1));f.sequence=1;
  DeferredRepairWindow deferred;
  MissionCandidate repair{"REPAIR_TOWER","repair-1",2,20,.9,1,3,true,true,true,true};
  const auto rank=rankMission({repair},30,2,true,true);
  assert(deferred.observe(rank,2,10.05,w));
  assert(deferred.intent()&&*deferred.intent()=="repair-1");
  assert(w.phase()==MainTaskPhase::Running&&w.active()->candidate.identity=="build-1");
  assert(!deferred.observe(std::nullopt,2,10.04,w)&&deferred.intent());
  assert(!deferred.requiresFreshPlan(w));
  assert(w.feedback(f,10.1,100.1));
  assert(deferred.requiresFreshPlan(w));
  assert(!w.acceptsBatchStamp(10.05)&&!w.acceptsBatchStamp(10.1)&&w.acceptsBatchStamp(10.11));
  assert(!deferred.observe(rank,2,10.12,w));
  assert(w.consume());deferred.clear();assert(!deferred.intent());
  assert(!w.acceptsBatchStamp(10.05)&&w.acceptsBatchStamp(11));
  assert(!w.select({a},1,11,101,30,2,true,true));
  assert(w.select({a,b},2,11,101,30,2,true,true));
  assert(w.active()->candidate.identity=="ball-1");w.interrupt();
  assert(w.phase()==MainTaskPhase::Interrupted);
  assert(!deferred.observe(rank,3,11.1,w));
  assert(!w.select({b},3,12,102,30,2,true,true));
  MainTaskWindow lost;assert(lost.select({a},1,10,100,30,2,true,true));
  assert(!lost.tick(10.1,100.1,false)&&lost.phase()==MainTaskPhase::Fault);
  MainTaskWindow bad;assert(bad.select({a},1,10,100,30,2,true,true));
  f.first_evidence_stamp=10.01;assert(!bad.feedback(f,10.1,100.1));
  assert(bad.phase()==MainTaskPhase::Fault);
}
