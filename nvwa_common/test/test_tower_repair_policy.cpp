#include <nvwa_common/tower.hpp>
#include <nvwa_common/interrupt.hpp>
#include <nvwa_common/tower_repair_policy.hpp>
#include <cassert>
int main(){
  using namespace nvwa;
  TowerRegistry r(3,.8,.05,.5);
  TowerObservation a{1,10,{"red","top"},"RED_UP",.99};
  r.completeVerified(a);
  auto b=a;b.top_orientation="BLUE_UP";b.stamp=10.1;assert(!r.observe(b));
  b.top_orientation="MIXED";b.stamp=10.2;assert(!r.observe(b));
  b.top_orientation="BLUE_UP";b.stamp=10.3;assert(!r.observe(b));
  b.stamp=11;assert(!r.observe(b));b.stamp=11.1;assert(!r.observe(b));
  b.stamp=11.2;assert(r.observe(b)->kind=="TOP_FLIPPED");
  TowerFact ref{1,1,7,10,.99,"RED_UP",{"block350_red","top200"},true};
  TowerFact obs=ref;obs.stamp_s=11.2;obs.top="MIXED";obs.version=0;
  EightTowerHistory history;assert(history.setReference(ref));assert(history.observe(obs));
  assert(repairSuggestion(ref,obs,true,true)=="FLIP_90_CANDIDATE");
  assert(repairSuggestion(ref,obs,false,true)=="OBSERVE_AGAIN");
  obs.top="BLUE_UP";assert(repairSuggestion(ref,obs,true,true)=="FLIP_180_CANDIDATE");
  obs.layers={"top200"};assert(repairSuggestion(ref,obs,true,true)=="INSPECT_STRUCTURE");
  obs.layers=ref.layers;obs.top=ref.top;
  assert(repairSuggestion(ref,obs,true,true)=="INSPECT_GEOMETRY_OR_CONFIRM_RECOVERY");
  assert(repairSuggestion(ref,obs,true,false)=="NONE");
  assert(history.change(1,7,2,false));assert(history.unresolved(1));
  assert(!history.change(1,6,3,true));assert(!history.change(1,7,1,true));
  assert(history.change(1,7,3,true));assert(!history.unresolved(1));
  InterruptManager m;m.start({"build",6,1});assert(m.pushEvent({"a",2}));
  assert(m.pushEvent({"b",3}));m.cancellationAndStopAcknowledged();
  assert(m.activeEvent()->id=="a");m.repairVerified(2);
  assert(m.activeEvent()->id=="b");m.repairVerified(3);assert(!m.activeEvent());
}
