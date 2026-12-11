#include <nvwa_common/b129_tracker.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
static TrackObservation observation(int cls,double edge,double x,bool cube){
  TrackObservation o;o.class_id=cls;o.has_cube=cube;o.edge=edge;
  o.center=Eigen::Vector3d(x,0.,2.);o.x1=100;o.y1=100;o.x2=200;o.y2=200;
  o.cube.center=o.center;o.cube.edge=edge;o.cube.axes=Eigen::Matrix3d::Identity();
  return o;
}
int main(){
  TrackState s;TowerTracker t;
  const auto top=t.observe(100,observation(2,.20,0.,true));
  // Same box intentionally; an old top must never supply a blue base.
  assert(!t.coast(200,observation(1,0.,0.,false),s,true));
  assert(t.coast(200,observation(2,0.,0.,false),s,true)&&s.id==top.id);
  assert(!t.coast(200,observation(2,0.,0.,false),s,true));
  assert(t.coast(300,observation(2,0.,0.,false),s,true));
  t.reset();
  const auto base=t.observe(100,observation(1,.35,0.,true));
  assert(!t.coast(200,observation(2,0.,0.,false),s,true));
  assert(!t.coast(200,observation(0,0.,0.,false),s,true));
  assert(t.coast(200,observation(1,0.,0.,false),s,true)&&s.id==base.id);
  // Old behavior remains available for the explicit A/B control.
  t.reset();t.observe(100,observation(2,.20,0.,true));
  assert(t.coast(200,observation(1,0.,0.,false),s,false));
  std::cout<<"PASS strict coast association and single-use reservation\n";
}
