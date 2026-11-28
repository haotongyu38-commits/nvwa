#include <nvwa_common/rgbd_recovery_regions.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
int main(){
  constexpr int w=24,h=20;
  std::vector<RecoveryCell> g(w*h);
  auto fill=[&](int x0,int y0,int x1,int y1,float z){
    for(int y=y0;y<y1;++y)for(int x=x0;x<x1;++x)g[y*w+x]={z,true};
  };
  fill(2,2,8,8,1.f);fill(8,2,14,8,1.015f);
  auto r=rgbdRecoveryRegions(g,w,h);
  assert(r.size()==1&&r[0].cells.size()==72); // coplanar adjacent colors
  fill(8,2,14,8,1.20f);
  r=rgbdRecoveryRegions(g,w,h);assert(r.size()==2); // depth step
  fill(8,2,14,8,0.f);
  assert(rgbdRecoveryRegions(g,w,h).size()==1); // holes are excluded
  g.assign(w*h,{});fill(1,1,3,3,1.f);
  assert(rgbdRecoveryRegions(g,w,h).empty());
  g.assign(w*h,{1.f,true});
  assert(rgbdRecoveryRegions(g,w,h).empty()); // wall-sized foreground
  assert(rgbdRecoveryRegions(g,w+1,h).empty());
  std::cout<<"PASS RGB-D recovery region fixtures\n";
}
