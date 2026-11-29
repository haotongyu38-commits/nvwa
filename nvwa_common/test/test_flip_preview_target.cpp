#include <nvwa_common/flip_preview_target.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
int main(){
  FlipPreviewTarget s;
  const FlipPreviewCandidate a{11,"KEEP","base_link"},b{22,"HALF_TURN","base_link"};
  int64_t t=1000000000LL;
  constexpr int64_t dt=33000000LL;
  auto step=[&](std::vector<FlipPreviewCandidate> c,int64_t id=0,int64_t rearm=0){
    t+=dt;return s.update(c,t,id,rearm);
  };
  assert(step({a,b}).state=="MULTIPLE");
  assert(step({a}).state=="CONFIRMING");
  assert(step({b,a}).track==11);
  auto r=step({b,a});assert(r.state=="READY"&&r.action=="KEEP"&&r.track==11);
  r=step({a,b});assert(r.state=="READY"&&r.track==11);
  r=step({b});assert(r.state=="LOST"&&r.track==11&&r.action=="UNKNOWN");
  for(int i=0;i<5;++i){r=step({b});assert(r.track==11&&r.action=="UNKNOWN");}
  r=step({a,b});assert(r.state=="CONFIRMING");
  auto changed=a;changed.action="QUARTER_TURN";
  r=step({changed,b});assert(r.state=="CONFIRMING"&&r.action=="UNKNOWN");
  r=step({a,b});assert(r.state=="CONFIRMING"&&r.action=="UNKNOWN");
  step({a,b});assert(step({a,b}).action=="KEEP");
  r=step({a,a,b});assert(r.state=="AMBIGUOUS"&&r.action=="UNKNOWN");
  assert(step({b,a},22).track==22);
  step({a,b},22);r=step({b,a},22);assert(r.action=="HALF_TURN");
  s.invalidate();assert(step({a,b},22).action=="UNKNOWN");
  r=step({a,b},0,1);assert(r.state=="MULTIPLE"&&r.track==0);
  auto unknown=a;unknown.action="UNKNOWN";
  assert(step({unknown},0,1).state=="WAIT_PLAN");
  step({a},0,1);step({a},0,1);assert(step({a},0,1).action=="KEEP");
  auto optical=a;optical.frame="camera_optical";
  assert(step({optical},0,1).action=="UNKNOWN");
  assert(step({a},-1,1).state=="DISABLED");
  std::cout<<"PASS sticky flip target, ambiguity, loss, conflict, rearm and frame changes\n";
}
