#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

namespace nvwa {
// Read-only plane-coordinate audit. Grid is normalized by OBSERVED raw
// extrema, not CAD. A zero cell means no sampled inlier, not free space.
constexpr int face_grid_n=16;
constexpr double face_grid_edge_band_m=.006;
struct FaceGridEdge {
  std::array<unsigned,face_grid_n> bins{};
  unsigned count=0;
  double lo=std::numeric_limits<double>::infinity(),hi=-std::numeric_limits<double>::infinity();
  void add(double t,double span){
    ++count;lo=std::min(lo,t);hi=std::max(hi,t);
    ++bins[std::clamp(int(t/span*face_grid_n),0,face_grid_n-1)];
  }
  double observedSpan() const {return count>=2?hi-lo:-1.;}
  double coverage() const {
    return double(std::count_if(bins.begin(),bins.end(),[](unsigned n){return n>0;}))/face_grid_n;
  }
  double longestRun() const {
    int best=0,run=0;for(auto n:bins){run=n?run+1:0;best=std::max(best,run);}
    return double(best)/face_grid_n;
  }
};
struct FaceGridAudit {
  double width,height;
  std::array<unsigned,face_grid_n*face_grid_n> cells{};
  std::array<double,face_grid_n*face_grid_n> residual_sq{};
  std::array<FaceGridEdge,4> edges{};
  unsigned accepted=0,outside=0,invalid=0;
  bool valid() const {return std::isfinite(width)&&std::isfinite(height)&&width>0.&&height>0.;}
  void add(double x,double y,double residual){
    if(!valid()||!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(residual)){++invalid;return;}
    // Allow floating-point roundoff at the exact raw bounding limits.
    constexpr double eps=1e-8;
    if(x<-eps||y<-eps||x>width+eps||y>height+eps){++outside;return;}
    x=std::clamp(x,0.,width);y=std::clamp(y,0.,height);
    const int col=std::clamp(int(x/width*face_grid_n),0,face_grid_n-1);
    const int row=std::clamp(int(y/height*face_grid_n),0,face_grid_n-1);
    const auto i=row*face_grid_n+col;
    ++cells[i];residual_sq[i]+=residual*residual;++accepted;
    if(y<=face_grid_edge_band_m)edges[0].add(x,width);
    if(width-x<=face_grid_edge_band_m)edges[1].add(y,height);
    if(height-y<=face_grid_edge_band_m)edges[2].add(x,width);
    if(x<=face_grid_edge_band_m)edges[3].add(y,height);
  }
};
} // namespace nvwa
