#include <nvwa_common/repair_event_gate.hpp>
#include <cassert>
int main(){
  using namespace nvwa;
  RepairEventIdentity e{2,7,4,"2:7:4:TOP_FLIPPED"};
  TowerFact r{2,2,7,10,.99,"RED_UP",{"block350_red","top200"},true};
  auto o=r;o.stamp_s=11;o.top="MIXED";o.version=0;
  assert(currentRepairEvent(e,r,o,4,true,11.1));
  assert(!currentRepairEvent(e,r,o,5,true,11.1));
  assert(!currentRepairEvent(e,r,o,4,false,11.1));
  assert(!currentRepairEvent(e,r,o,4,true,13));
  assert(!currentRepairEvent(e,r,o,4,true,10.9));
  auto changed=r;changed.version=8;assert(!currentRepairEvent(e,changed,o,4,true,11.1));
  o.top="RED_UP";assert(!currentRepairEvent(e,r,o,4,true,11.1));
  o.top="BLUE_UP";assert(currentRepairEvent(e,r,o,4,true,11.1));
  o.layers={"top200"};assert(!currentRepairEvent(e,r,o,4,true,11.1));
  e.id="2:7:4:STRUCTURE_CHANGED";assert(!validRepairEvent(e));
}
