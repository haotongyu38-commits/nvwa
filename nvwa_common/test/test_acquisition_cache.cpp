#include <nvwa_common/acquisition_cache.hpp>
#include <cassert>
int main(){
  nvwa::AcquisitionCache<int> c(3);
  assert(c.insert("front",100,1));
  assert(c.insert("front",120,2));
  assert(c.insert("wrist",110,3));
  assert(!c.insert("front",100,9));
  assert(c.nearest("front",110,10)->value==1);
  assert(c.nearest("front",119,10)->value==2);
  assert(c.nearest("wrist",110,0)->value==3);
  assert(!c.nearest("front",110,9));
  assert(!c.nearest("unknown",110,100));
  assert(!c.nearest("front",0,100));
  assert(c.insert("front",140,4));
  assert(c.size()==3&&!c.nearest("front",100,0));
  c.eraseFrame("front");assert(c.size()==1&&c.nearest("wrist",110,0));
  c.clear();assert(!c.nearest("front",140,100));
}
