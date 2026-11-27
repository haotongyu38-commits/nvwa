#include <nvwa_common/preview_class_stability.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;

static PoseBox box(float x){
  PoseBox b;b.x1=x;b.y1=10;b.x2=x+100;b.y2=110;return b;
}
int main(){
  PreviewClassStabilizer gate;
  auto r=gate.update({box(10)},{2},1000000000LL);
  assert(r.size()==1&&r[0]==-1); // one paired frame is not stable
  r=gate.update({box(12)},{2},1033000000LL);
  assert(r[0]==2);
  r=gate.update({box(14)},{1},1066000000LL);
  assert(r[0]==2); // one conflicting frame does not flicker the class
  r=gate.update({box(16)},{1},1099000000LL);
  assert(r[0]==1); // two of the latest three observations switch consensus
  r=gate.update({box(18)},{-1},1132000000LL);
  assert(r[0]==1); // one missing/disagreeing pair is tolerated

  r=gate.update({box(18)},{0},1500000000LL);
  assert(r[0]==-1); // expired track starts a fresh consensus
  r=gate.update({box(20)},{0},1533000000LL);
  assert(r[0]==0);

  // Two equally plausible old tracks must not be merged into one identity.
  gate.reset();
  r=gate.update({box(0),box(60)},{0,1},2000000000LL);
  assert(r[0]==-1&&r[1]==-1);
  r=gate.update({box(30)},{0},2033000000LL);
  assert(r.size()==1&&r[0]==-1);

  // A backwards timestamp resets history instead of replaying stale votes.
  r=gate.update({box(30)},{0},1900000000LL);
  assert(r[0]==-1);
  std::cout<<"PASS preview class stability fixtures\n";
}
