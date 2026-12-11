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
  std::cout<<"PASS 16 association/contact assertions\n";
}
