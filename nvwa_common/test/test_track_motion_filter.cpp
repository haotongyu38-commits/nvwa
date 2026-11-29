#include <nvwa_common/track_motion_filter.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
int main(){
  TrackMotionFilter f;
  constexpr int64_t t=1000000000LL,dt=33333333LL;
  TrackMotionSample s{1,true,{0.,0.,1.},.9};
  double raw=0.,filtered=0.;
  for(int i=0;i<60;++i){
    s.center[0]=.02*(i%2?1:-1);
    const auto a=f.update({s},t+i*dt)[0];
    assert(a.valid&&a.initialized==(i==0));
    assert(a.position_variance[0]>=0.);
    if(i>=10){raw+=s.center[0]*s.center[0];filtered+=a.center[0]*a.center[0];}
  }
  assert(filtered<raw*.5);
  const auto high=f.update({s},t+60*dt)[0];
  s.coverage=.2;const auto low=f.update({s},t+61*dt)[0];
  assert(low.measurement_sigma>high.measurement_sigma);
  assert(f.update({},t+62*dt).empty());
  auto a=f.update({s},t+63*dt)[0];assert(a.initialized&&a.velocity[0]==0.);
  s.center[0]+=.2;
  a=f.update({s},t+64*dt)[0];assert(a.initialized&&a.center[0]==s.center[0]);
  auto pair=f.update({s,s},t+65*dt);assert(!pair[0].valid&&!pair[1].valid);
  s.valid=false;assert(!f.update({s},t+66*dt)[0].valid);
  s.valid=true;
  assert(f.update({s},t+67*dt)[0].initialized);
  assert(f.update({s},t+67*dt)[0].initialized);
  assert(f.update({s},t+80*dt)[0].initialized);
  f.reset();assert(f.update({s},t+81*dt)[0].initialized);
  std::cout<<"PASS observed-only motion filter, jitter, coverage and reset gates\n";
}
