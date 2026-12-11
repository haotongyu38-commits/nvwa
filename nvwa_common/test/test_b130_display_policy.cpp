#include <nvwa_common/b130_display_policy.hpp>
#include <cassert>
#include <iostream>
#include <limits>
using namespace nvwa::b130_display;
int main(){
  assert(!coastCompatible(1,2,.20)); assert(!coastCompatible(0,2,.20));
  assert(!coastCompatible(2,1,.35)); assert(!coastCompatible(1,0,.35));
  assert(coastCompatible(1,1,.35)); assert(coastCompatible(0,0,.35));
  assert(coastCompatible(2,2,.20)); assert(!coastCompatible(-1,1,.35));
  assert(!coastCompatible(1,1,std::numeric_limits<double>::quiet_NaN()));
  assert(topContact(.275,0.,0.,.1)); assert(topContact(.291,.04,.05,.13));
  assert(!topContact(.19,0.,0.,.1)); assert(!topContact(.25,0.,0.,.15));
  assert(!topContact(.29,.25,0.,.1)); assert(!topContact(-.28,0.,0.,.1));
  assert(!topContact(.5,0.,0.,.1));
  // Same-size neighbouring layers are not the same object.
  assert(baseContact(.343,.003,.006,.175));
  assert(baseContact(-.337,.035,.045,.175));
  assert(baseContact(.35,0.,0.,.175));
  assert(!baseContact(.015,.003,.004,.175)); // actual duplicate
  assert(!baseContact(.25,0.,0.,.175)); // substantial overlap
  assert(!baseContact(.32,0.,0.,.20)); // tilted corner penetration
  assert(!baseContact(.343,.20,0.,.175)); // incompatible footprint
  assert(!baseContact(.343,0.,0.,.10)); // not a 350mm layer
  assert(!baseContact(.45,0.,0.,.175));
  assert(!baseContact(std::numeric_limits<double>::quiet_NaN(),0.,0.,.175));
  std::cout<<"PASS 26 association/contact assertions\n";
}
