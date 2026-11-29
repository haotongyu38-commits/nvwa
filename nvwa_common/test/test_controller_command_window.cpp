#include <nvwa_common/controller_command_window.hpp>
#include <cassert>
int main(){
  nvwa::ControllerCommandWindow w;
  assert(!w.begin(0,"STOP_HOLD",1,10,10,100,true));
  assert(!w.begin(1,"REPAIR_TOWER",0,10,10,100,true));
  assert(!w.begin(1,"REPAIR_TOWER",1,10,10,100,true));
  assert(!w.begin(1,"STOP_HOLD",1,9,10,100,true));
  assert(!w.begin(1,"STOP_HOLD",1,10,10,100,false));
  assert(w.begin(1,"STOP_HOLD",1,10,10,100,true)&&w.velocityInhibited());
  assert(!w.begin(2,"REPAIR_TOWER",1,10,10,100,true));
  assert(!w.matches(1,"STOP_HOLD",2));
  assert(!w.terminal(true,true,false,true,true));
  assert(w.terminal(true,true,true,false,false));
  assert(!w.begin(1,"STOP_HOLD",1,11,11,101,true));
  assert(!w.begin(2,"REPAIR_TOWER",2,11,11,101,true));
  assert(w.begin(2,"REPAIR_TOWER",1,11,11,101,true));
  assert(!w.terminal(true,true,false,true,true));
  assert(!w.terminal(true,true,true,true,false));
  assert(w.terminal(true,true,true,true,true)&&w.velocityInhibited());
  assert(!w.begin(3,"REPAIR_TOWER",1,12,12,102,true));
  assert(w.begin(3,"STOP_HOLD",1,12,12,102,true));
  assert(!w.tick(102.1,false)&&w.latched());
  assert(!w.begin(4,"STOP_HOLD",1,12.2,12.2,102.2,true));
  nvwa::ControllerCommandWindow timeout;
  assert(timeout.begin(1,"STOP_HOLD",0,10,10,100,true));
  assert(!timeout.tick(103,true)&&timeout.latched());
}
