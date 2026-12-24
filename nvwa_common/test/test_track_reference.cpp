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
  // Optical-local 3D centers and raw boxes both move beyond the legacy gate.
  FusionObservation motion_seed;
  motion_seed.box={100,100,150,150};motion_seed.depth=2.70;
  motion_seed.center={0.,0.,2.70};motion_seed.has_center=true;
  motion_seed.edge=.35;motion_seed.observed_color=0;motion_seed.veto_top=true;
  motion_seed.cls=weightedMaterial(0,.9,0,.9,1.,0.,0,false,true);
  WeightedMaterialTracker local_plain,local_flow;
  const auto plain_id=local_plain.update({motion_seed},t+10*dt,false)[0].track;
  const auto flow_id=local_flow.update({motion_seed},t+10*dt,false)[0].track;
  auto moved=motion_seed;
  moved.box={130,104,180,154};moved.depth=2.74;moved.center={.10,.02,2.74};
  const auto plain_next=local_plain.update({moved},t+11*dt,false)[0];
  assert(plain_next.track!=plain_id);
  TrackBoxPrediction prediction;prediction.track=flow_id;prediction.box=moved.box;
  prediction.quality=.90;prediction.inliers=14;prediction.rms=.6;
  const auto flow_next=local_flow.update({moved},t+11*dt,false,{prediction})[0];
  assert(flow_next.track==flow_id&&flow_next.motion_compensated&&flow_next.count==2);
  const auto hints=local_flow.associationHints(t+12*dt);
  assert(hints.size()==1&&hints[0].track==flow_id);
  assert(local_flow.associationHints(t+12*dt+200000000LL).empty());
  // During a short visual-odometry hold, optical-frame motion moves the
  // measured center outside the 85 mm world gate. Only source-3 LK may bridge it.
  WeightedMaterialTracker held_plain,held_flow;
  const auto held_plain_id=held_plain.update({motion_seed},t+12*dt,true)[0].track;
  const auto held_flow_id=held_flow.update({motion_seed},t+12*dt,true)[0].track;
  auto held_moved=motion_seed;held_moved.box={130,104,180,154};
  held_moved.depth=2.74;held_moved.center={.10,.02,2.74};
  const auto held_without=held_plain.update({held_moved},t+13*dt,true)[0];
  assert(held_without.track!=held_plain_id);
  TrackBoxPrediction held_prediction;held_prediction.track=held_flow_id;
  held_prediction.box=held_moved.box;held_prediction.quality=.90;
  held_prediction.inliers=14;held_prediction.rms=.6;held_prediction.source=3;
  const auto held_with=held_flow.update({held_moved},t+13*dt,true,{held_prediction})[0];
  assert(held_with.track==held_flow_id&&held_with.motion_compensated&&
    held_with.motion_source==3&&held_with.count==2);
  WeightedMaterialTracker ambiguous;
  const auto original=ambiguous.update({a},t,true)[0].track;
  const auto pair=ambiguous.update({a,a},t+dt,true);
  assert(pair[0].track!=original&&pair[1].track!=original&&pair[0].track!=pair[1].track);
  std::cout<<"PASS acquisition reference and compensated track association\n";
}
