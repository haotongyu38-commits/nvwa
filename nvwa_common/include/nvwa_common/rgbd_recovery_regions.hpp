#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace nvwa {
// Coarse organized RGB-D foreground. Red/blue are allowed to connect:
// a color transition is NOT a physical seam. Missing depth is never bridged.
struct RecoveryCell {float depth=0.f;bool colored=false;};
struct RecoveryRegion {std::vector<int> cells;int x0=0,y0=0,x1=0,y1=0;};
inline std::vector<RecoveryRegion> rgbdRecoveryRegions(
    const std::vector<RecoveryCell>& grid,int w,int h,float jump=.035f){
  std::vector<RecoveryRegion> result;
  if(w<=0||h<=0||w>256||h>256||grid.size()!=size_t(w)*h||
     !std::isfinite(jump)||jump<=0.f)return result;
  std::vector<uint8_t> visited(grid.size(),0);
  auto valid=[&](int i){return grid[i].colored&&std::isfinite(grid[i].depth)&&
    grid[i].depth>=.15f&&grid[i].depth<=4.f;};
  for(int i=0;i<w*h;++i){
    if(visited[i]||!valid(i))continue;
    RecoveryRegion r;r.x0=r.x1=i%w;r.y0=r.y1=i/w;
    r.cells.push_back(i);visited[i]=1;
    for(size_t j=0;j<r.cells.size();++j){
      const int q=r.cells[j],x=q%w,y=q/w;
      r.x0=std::min(r.x0,x);r.x1=std::max(r.x1,x);
      r.y0=std::min(r.y0,y);r.y1=std::max(r.y1,y);
      const int ns[4]={x>0?q-1:-1,x+1<w?q+1:-1,y>0?q-w:-1,y+1<h?q+w:-1};
      for(int k:ns)if(k>=0&&!visited[k]&&valid(k)&&
          std::abs(grid[k].depth-grid[q].depth)<=jump){
        visited[k]=1;r.cells.push_back(k);
      }
    }
    const int width=r.x1-r.x0+1,height=r.y1-r.y0+1;
    if(r.cells.size()>=20&&width>=4&&height>=4&&
       r.cells.size()>=.5*width*height&&r.cells.size()<=grid.size()*.65)
      result.push_back(std::move(r));
  }
  std::stable_sort(result.begin(),result.end(),[](const auto& a,const auto& b){
    return a.cells.size()>b.cells.size();
  });
  if(result.size()>24)result.resize(24);
  return result;
}
}
