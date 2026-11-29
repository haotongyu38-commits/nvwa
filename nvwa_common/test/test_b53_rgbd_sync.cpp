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
  nvwa::AcquisitionCache<int> depth(8),info(8);
  depth.insert("camera",t-7*ms,11);
  depth.insert("camera",t+10*ms,12);
  info.insert("camera",t+7*ms,21);
  info.insert("other",t,99);
  auto p=nvwa::matchAcquisition(depth,info,"camera",t,12*ms);
  assert(p.coherent&&p.depth->value==12&&p.info->value==21);
  int pinned=p.depth->value;
  depth.clear();
  assert(pinned==12);
  depth.insert("camera",t-7*ms,11);
  p=nvwa::matchAcquisition(depth,info,"camera",t,12*ms);
  assert(!p.coherent&&p.depth&&p.info);
  assert(!nvwa::matchAcquisition(depth,info,"other",t,12*ms).coherent);
  assert(!nvwa::matchAcquisition(depth,info,"camera",t,0).coherent);
  depth.insert("camera",t,13);info.insert("camera",t,22);
  p=nvwa::matchAcquisition(depth,info,"camera",t,12*ms);
  assert(p.coherent&&p.depth->value==13&&p.info->value==22);
  std::cout<<"PASS bounded RGB-D cache and coherent triplet"<<std::endl;
}
