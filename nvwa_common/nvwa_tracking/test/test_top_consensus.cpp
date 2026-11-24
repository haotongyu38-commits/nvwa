#include <nvwa_tracking/top_consensus.hpp>
#include <cassert>
#include <iostream>
int main(){
  nvwa::tracking::TopOrientationConsensus c(3,1.0,.7);
  assert(!c.observe(2,"RED_LEFT",1.0,.9));
  assert(!c.observe(2,"RED_LEFT",1.1,.91));
  auto stable=c.observe(2,"RED_LEFT",1.2,.94);
  assert(stable && stable->site_id==2 && stable->orientation=="RED_LEFT");
  assert(!c.observe(2,"RED_RIGHT",1.3,.94)); // switch must be confirmed
  assert(!c.stable(2,1.3));                   // no stale previous orientation
  assert(!c.observe(2,"RED_RIGHT",1.4,.94));
  stable=c.observe(2,"RED_RIGHT",1.5,.94);
  assert(stable && stable->orientation=="RED_RIGHT");
  assert(!c.stable(2,3.0)); // expires
  assert(!c.observe(2,"RED_RIGHT",1.2,.99)); // out of order
  assert(!c.observe(9,"RED_RIGHT",3.1,.99)); // unknown site
  std::cout<<"Top color direction stability and TTL tests passed\n";
}
