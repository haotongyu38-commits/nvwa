#include <nvwa_common/acquisition_cache.hpp>
#include <cassert>
#include <iostream>
int main(){
  nvwa::AcquisitionCache<int> c(3);
  constexpr long long t=1000000000LL, ms=1000000LL;
  assert(c.insert("camera",t-8*ms,1));
  assert(c.insert("camera",t+8*ms,2));
  assert(c.insert("other",t,3));
  assert(c.nearest("camera",t,12*ms)->value==1);
  assert(!c.nearest("camera",t,0));
  assert(!c.nearest("camera",t,7*ms));
  assert(!c.nearest("unknown",t,12*ms));
  assert(c.insert("camera",t,4));
  assert(c.nearest("camera",t,12*ms)->value==4);
  assert(!c.insert("camera",t,5));
  c.clear();assert(!c.nearest("camera",t,12*ms));
  std::cout<<"PASS bounded RGB-D cache"<<std::endl;
}
