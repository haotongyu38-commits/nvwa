#include <nvwa_common/top_display_association.hpp>
#include <nvwa_common/flip_color_display.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
int main(){
  TopDisplayAssociation a;
  FlipColorDisplayFilter f;
  TopDisplayObservation x{{11,0,{0.,0.,100.,100.}},1.,.20};
  TopDisplayObservation y{{22,2,{200.,0.,300.,100.}},1.,.20};
  int64_t t=1000000000LL;
  auto step=[&](std::vector<TopDisplayObservation> s){
    t+=33000000LL;
    auto m=a.update(s,t,f.hasConfirmed(t));
    if(m.reset)f.reset();
    return f.update(m.samples,t);
  };
  assert(step({x,y}).state=="UNKNOWN");
  assert(step({x}).state=="CONFIRMING");
  assert(step({x}).state=="CONFIRMING");
  assert(step({x}).state=="CURRENT");
  x.color.track=33;
  auto r=step({y,x});assert(r.state=="CURRENT"&&r.track==33&&r.direction==0);
  auto duplicate=x;duplicate.color.track=44;
  assert(step({x,duplicate}).state=="HOLD_AMBIGUOUS");
  r=step({y});assert(r.state=="HOLD_MISSING"&&r.track==0&&r.direction==0);
  auto different_depth=x;different_depth.depth=1.3;different_depth.color.direction=2;
  r=step({x,different_depth});assert(r.state=="CURRENT"&&r.track==33);
  auto different_edge=x;different_edge.edge=.35;different_edge.color.direction=2;
  r=step({different_edge,x});assert(r.state=="CURRENT"&&r.direction==0);
  auto unknown=x;unknown.color.direction=-1;
  assert(step({y,unknown}).state=="HOLD_MISSING");
  r=step({x,y});assert(r.state=="CURRENT");
  x.color.direction=2;
  for(int i=0;i<3;++i)assert(step({x,y}).state=="HOLD_CONFLICT");
  assert(step({y,x}).direction==2);
  for(int i=0;i<7;++i)assert(step({y}).state=="HOLD_MISSING");
  r=step({y});assert(r.state=="CONFIRMING"&&r.direction==-1);
  assert(step({y}).state=="CONFIRMING");
  assert(step({y}).state=="CURRENT");
  a.reset();f.reset();
  assert(step({x,y}).state=="UNKNOWN");
  std::cout<<"PASS spatial top association, transient false candidates, expiry and true direction change\n";
}
