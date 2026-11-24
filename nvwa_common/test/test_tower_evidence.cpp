#include <nvwa_common/tower_evidence.hpp>
#include <cassert>
#include <iostream>
#include <limits>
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
  v[2].depth_verified=true;
  const auto nan=std::numeric_limits<double>::quiet_NaN();
  v[2].half_extent_m=nan;assert(!checkTowerEvidence(v,expected).valid);
  v[2].half_extent_m=.1;
  assert(!checkTowerEvidence(v,expected,nan).valid);
  assert(!checkTowerEvidence(v,expected,.065,nan).valid);
  assert(!checkTowerEvidence(v,expected,-.1).valid);
  assert(!checkTowerEvidence(v,expected,.21).valid);
  assert(checkTowerEvidence(v,expected,.19).valid);
  assert(!checkTowerEvidence({v[0]},{"block350_blue"}).valid);
  auto duplicate=v;duplicate[1].type="top200";
  assert(!checkTowerEvidence(duplicate,{"block350_blue","top200","top200"}).valid);
  std::cout<<"Tower evidence conservative gates passed\n";
}
