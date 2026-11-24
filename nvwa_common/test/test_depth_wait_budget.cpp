#include <nvwa_common/depth_wait_budget.hpp>
#include <cassert>
int main(){
  nvwa::DepthWaitBudget w;
  assert(!w.ready(true,false,1000000000));
  assert(!w.ready(true,false,1033000000)); // another RGB frame at 30Hz
  assert(w.ready(true,false,1040000000));
  w.reset();
  assert(!w.ready(true,false,1050000000));
  assert(w.ready(true,true,1051000000));
  assert(!w.ready(true,false,1052000000));
  assert(w.ready(false,false,1053000000));
  assert(!w.ready(true,false,1054000000));
  assert(!w.ready(true,false,1000000000)); // steady-clock rollback
}
