#include <nvwa_common/track_reference.hpp>
#include <nvwa_common/weighted_preview_fusion.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
int main(){
  constexpr int64_t t=1000000000LL,dt=40000000LL;
  TrackReference ref;
  TrackReferencePose p;p.valid=true;
  auto state=ref.update(t,"camera","odom",p);
  assert(state.world&&state.changed&&state.epoch==1);
  p.translation={.12,0,0};
  state=ref.update(t+dt,"camera","odom",p);
  assert(state.world&&!state.changed);
  const auto world=p.apply({-.12,0,1});
  assert(std::abs(world[0])<1e-12&&world[2]==1);
  p.rotation={0,-1,0,1,0,0,0,0,1};
  auto q=p.apply({1,0,0});assert(q[0]==.12&&q[1]==1);
  // A large rotation in one frame is a discontinuity, not trusted continuity.
  state=ref.update(t+2*dt,"camera","odom",p);
  assert(state.changed&&state.reason=="TF_JUMP");
  p.valid=false;
  state=ref.update(t+3*dt,"camera","odom",p);
  assert(!state.world&&state.changed&&state.reason=="TF_LOST");
  p.valid=true;
  state=ref.update(t+4*dt,"camera","odom",p);
  assert(state.world&&state.changed&&state.reason=="TF_RECOVERED");
  p.rotation={-1,0,0,0,1,0,0,0,1};assert(!p.usable());
  p.rotation={1,0,0,0,1,0,0,0,1};p.translation={5,0,0};
  state=ref.update(t+5*dt,"camera","odom",p);assert(state.changed&&state.reason=="TF_JUMP");
  state=ref.update(t+5*dt,"camera","odom",p);assert(state.changed&&state.reason=="NON_MONOTONIC_STAMP");
  state=ref.update(t+10*dt,"camera","odom",p);assert(state.changed&&state.reason=="ACQUISITION_GAP");
  WeightedMaterialTracker tr;
  FusionObservation a;
  a.box={0,0,100,100};a.depth=1.;a.center={0,0,1};
  a.has_center=true;a.edge=.35;a.observed_color=0;a.veto_top=true;
  a.cls=weightedMaterial(0,.9,0,.9,1.,0.,0,false,true);
  const auto id=tr.update({a},t,true)[0].track;
  // The same stationary world target moves completely outside its old RGB box.
  a.box={200,0,300,100};a.depth=.75;
  assert(tr.update({a},t+dt,true)[0].track==id);
  a.box={400,0,500,100};a.depth=.5;
  assert(tr.update({a},t+2*dt,true)[0].id==0);
  assert(tr.recoveryBoxes(t+2*dt).empty());
  tr.update({},t+3*dt,true);
  auto s=tr.update({a},t+4*dt,true)[0];
  assert(s.track==id&&s.count==1&&s.id==-1);
  auto b=a;b.observed_color=1;b.cls=weightedMaterial(1,.9,1,.9,1.,0.,1,false,true);
  assert(tr.update({b},t+5*dt,true)[0].track!=id);
  auto before=tr.update({b},t+6*dt,true)[0].track;
  b.has_center=false;
  assert(tr.update({b},t+7*dt,true)[0].track!=before);
  auto local=tr.update({a},t+8*dt,false)[0];
  assert(local.track!=id&&local.count==1);
  WeightedMaterialTracker ambiguous;
  const auto original=ambiguous.update({a},t,true)[0].track;
  const auto pair=ambiguous.update({a,a},t+dt,true);
  assert(pair[0].track!=original&&pair[1].track!=original&&pair[0].track!=pair[1].track);
  std::cout<<"PASS acquisition reference and compensated track association\n";
}
