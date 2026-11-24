#include <nvwa_common/repair_verification.hpp>
#include <cassert>
#include <iostream>
int main(){
  nvwa::RepairVerification g;
  nvwa::RepairSnapshot expected{3,{"block350_blue","block350_red","top200"},
    "RED_UP",2,.99,10,true};
  assert(g.begin(expected,42));
  assert(!g.onFeedback(41,true,true,true,true,11));
  assert(!g.onFeedback(42,true,true,true,false,11));
  assert(g.phase()==nvwa::RepairPhase::WAIT_CONTROLLER);
  assert(g.onFeedback(42,true,true,true,true,11));
  auto observed=expected;observed.timestamp=10.5;
  assert(!g.observe(observed)); // stale before controller completion
  observed.timestamp=11.1;observed.top="BLUE_UP";
  assert(!g.observe(observed));
  observed.top="RED_UP";observed.timestamp=11.2;
  assert(!g.observe(observed));
  observed.timestamp=11.3;assert(!g.observe(observed));
  observed.timestamp=11.4;assert(g.observe(observed));
  assert(g.phase()==nvwa::RepairPhase::COMPLETE);
  assert(g.verifiedVersion()==2);
  assert(g.begin(expected,43));
  assert(!g.onFeedback(43,true,false,true,true,12));
  assert(g.phase()==nvwa::RepairPhase::FAILED);
  std::cout<<"Repair controller and visual evidence state tests passed\n";
}
