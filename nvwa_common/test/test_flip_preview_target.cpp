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
  // Auto-lock expires, but an explicit operator selection never does.
  FlipPreviewTarget automatic;
  automatic.update({a},t,0,0);
  automatic.update({b},t+dt,0,0);
  r=automatic.update({b},t+dt+250000000LL,0,0);
  assert(r.track==22&&r.state=="CONFIRMING"&&r.action=="UNKNOWN");
  r=automatic.update({b},t+dt+283000000LL,0,0);
  r=automatic.update({b},t+dt+316000000LL,0,0);
  assert(r.action=="HALF_TURN");
  automatic.update({a},t+500000000LL,22,0);
  r=automatic.update({a},t+1000000000LL,22,0);
  assert(r.track==22&&r.state=="LOST"&&r.action=="UNKNOWN");
  FlipPreviewTarget multiple;
  multiple.update({a},t,0,0);
  multiple.update({b},t+dt,0,0);
  r=multiple.update({b,FlipPreviewCandidate{33,"KEEP","base_link"}},t+dt+250000000LL,0,0);
  assert(r.track==0&&r.state=="MULTIPLE");
  // Color-only advice is about the unique visible top, not a durable ID.
  UniqueTopColorPreview v;
  UniqueTopColorSample x{82,0,{10.,10.,100.,100.}};
  auto u=v.update({x},t);assert(!u.ready&&u.count==1);
  x.track=321;u=v.update({x},t+dt);assert(!u.ready&&u.count==2);
  x.track=400;u=v.update({x},t+2*dt);assert(u.ready&&u.direction==0&&u.track==400);
  x.direction=2;u=v.update({x},t+3*dt);assert(!u.ready&&u.count==1);
  auto y=x;y.track=123;
  u=v.update({x,y},t+4*dt);assert(!u.ready&&u.track==0);
  u=v.update({x},t+5*dt);assert(!u.ready&&u.count==1);
  x.box={200.,200.,300.,300.};
  u=v.update({x},t+6*dt);assert(!u.ready&&u.count==1);
  u=v.update({x},t+20*dt);assert(!u.ready&&u.count==1);
  v.reset();assert(!v.update({},t+21*dt).ready);
  std::cout<<"PASS auto lock expiry, explicit binding and unique visible color consensus\\n";
  std::cout<<"PASS sticky flip target, ambiguity, loss, conflict, rearm and frame changes\n";
}
