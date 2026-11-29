#include <nvwa_common/flip_color_display.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
int main(){
  FlipColorDisplayFilter f;
  UniqueTopColorSample a{11,0,{0.,0.,100.,100.}}, b{22,2,{0.,0.,100.,100.}};
  constexpr int64_t t=1000000000LL,dt=33000000LL;
  int64_t stamp=t;
  auto step=[&](std::vector<UniqueTopColorSample> x){stamp+=dt;return f.update(x,stamp);};
  assert(step({a}).state=="CONFIRMING");
  assert(step({}).state=="UNKNOWN");
  a.track=12;assert(step({a}).state=="CONFIRMING");
  a.track=13;auto r=step({a});assert(r.state=="CURRENT"&&r.direction==0&&r.track==13);
  r=step({});assert(r.state=="HOLD_MISSING"&&r.direction==0&&r.track==0&&r.age_ns==dt);
  r=step({a,b});assert(r.state=="HOLD_AMBIGUOUS"&&r.age_ns==2*dt&&r.track==0);
  r=step({b});assert(r.state=="HOLD_CONFLICT"&&r.direction==0&&r.age_ns==3*dt);
  a.track=14;r=step({a});assert(r.state=="CURRENT"&&r.direction==0&&r.age_ns==0);
  for(int i=0;i<3;++i){r=step({b});assert(r.state=="HOLD_CONFLICT"&&r.direction==0);}
  r=step({b});assert(r.state=="CURRENT"&&r.direction==2&&r.age_ns==0);
  auto invalid=b;invalid.direction=-1;
  r=step({invalid});assert(r.state=="HOLD_MISSING");
  for(int i=0;i<6;++i){r=step({});assert(r.state=="HOLD_MISSING");}
  r=step({});assert(r.state=="UNKNOWN"&&r.direction==-1);
  step({a});step({a});assert(step({a}).state=="CURRENT");
  auto other=a;other.box={200.,200.,300.,300.};
  r=step({other});assert(r.state=="CONFIRMING"&&r.direction==-1);
  f.reset();assert(step({a}).state=="CONFIRMING");
  assert(f.update({a},stamp).state=="CONFIRMING");
  assert(f.update({a},0).state=="UNKNOWN");
  std::cout<<"PASS temporal display: gaps, false candidates, conflicts, expiry and spatial reset\n";
}
