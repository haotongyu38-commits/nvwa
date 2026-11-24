#include <nvwa_common/flip_task_window.hpp>
#include <cassert>
int main(){
  nvwa::FlipTaskWindow w;
  nvwa::RepairIdentity id{1,2,3,"event","RED_UP"};
  assert(w.start(id,10,40));
  w.expire(20);assert(w.active());
  assert(!w.start({2,2,4,"other","BLUE_UP"},20,40));
  assert(!w.finish(2));assert(w.finish(1));
  assert(!w.start(id,20,40));
  id.sequence=2;assert(w.start(id,20,40));
  w.expire(60);assert(!w.active());
  id.sequence=3;assert(w.start(id,61,40));
  w.expire(60);assert(!w.active());
  id.sequence=4;assert(w.start(id,62,40));w.cancel();assert(!w.active());
}
