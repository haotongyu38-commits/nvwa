#include <nvwa_common/tower_evidence.hpp>
#include <cassert>
#include <iostream>
int main(){
  using namespace nvwa;
  std::vector<LayerEvidence> v{
    {"block350_blue",0,0,0.175,0.175,.96,1.2,true,true},
    {"block350_red",.02,.03,0.525,0.175,.95,1.1,true,true},
    {"top200",.025,.04,0.800,0.100,.94,1.2,true,true}
  };
  const std::vector<std::string> expected{"block350_blue","block350_red","top200"};
  assert(checkTowerEvidence(v,expected).valid);
  v[1].z=1.25;assert(!checkTowerEvidence(v,expected).valid);v[1].z=.525;
  v[2].fully_observed=false;assert(!checkTowerEvidence(v,expected).valid);
  v[2].fully_observed=true;v[2].x=.5;assert(!checkTowerEvidence(v,expected).valid);
  v[2].x=.025;v[2].depth_verified=false;assert(!checkTowerEvidence(v,expected).valid);
  assert(!checkTowerEvidence(v,{"block350_blue"}).valid);
  std::cout<<"Tower evidence conservative gates passed\n";
}
