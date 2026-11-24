#include <nvwa_common/eight_tower_history.hpp>
#include <cassert>
#include <iostream>
int main(){
  nvwa::EightTowerHistory model;
  assert(model.revision()==1&&!model.referenceExists(1)&&!model.observedFresh(1,10));
  nvwa::TowerFact f{3,3,1,10.0,.99,"RED_UP",
    {"block350_blue","block350_red","top200"},true};
  assert(model.setReference(f));
  assert(!model.setReference(f)); // duplicate baseline
  assert(model.observe(f));
  assert(!model.observe(f)); // timestamp regression
  assert(model.observedFresh(3,10.5));
  assert(!model.observedFresh(3,12.0));
  model.event(3);assert(model.unresolved(3));
  f.version=2;f.stamp_s=12.2;
  assert(model.setReference(f));
  assert(!model.unresolved(3));
  f.tower_id=9;assert(!model.observe(f));
  std::cout<<"Eight tower freshness, version and event gates passed\n";
}
