#include <nvwa_common/repair_opportunity.hpp>
#include <cassert>
int main(){
  using namespace nvwa;
  TowerFact ref{2,2,7,10,.99,"RED_UP",{"block350_red","top200"},true};
  auto obs=ref;obs.stamp_s=11;obs.top="MIXED";obs.version=0;
  RepairOpportunity o{ref,obs,4,true,true};
  MissionCandidate estimate{"REPAIR_TOWER","repair:2:7:4:FLIP_90_CANDIDATE",2,10,.9,2,3,true,true,true,true};
  assert(bindRepairOpportunity(o,estimate));
  o.event_version=5;assert(!bindRepairOpportunity(o,estimate));
  o.event_version=4;o.fresh=false;assert(!bindRepairOpportunity(o,estimate));
  o.fresh=true;o.unresolved=false;assert(!bindRepairOpportunity(o,estimate));
  o.unresolved=true;o.observed.top="BLUE_UP";assert(!bindRepairOpportunity(o,estimate));
  estimate.identity="repair:2:7:4:FLIP_180_CANDIDATE";assert(bindRepairOpportunity(o,estimate));
  estimate.reachable=false;assert(!bindRepairOpportunity(o,estimate));
  estimate.reachable=true;o.observed.layers={"top200"};assert(!bindRepairOpportunity(o,estimate));
}
