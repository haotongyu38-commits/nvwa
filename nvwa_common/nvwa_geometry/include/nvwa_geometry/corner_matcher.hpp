#pragma once
#include <nvwa_geometry/pose_fusion.hpp>
#include <Eigen/Dense>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>
namespace nvwa::geometry {
// Each observed corner is a MEASURED 3D camera coordinate (never model-derived).
// Model vertices have stable R8 indices P0..P7. Confidence-aware cost combines
// the candidate PnP pose distance and YOLO semantic 2D keypoint distance.
// DP enforces one-to-one assignment instead of a greedy nearest neighbour.
struct CornerAssociation {
  int observed_index=-1;
  int model_index=-1;
  double cost=INFINITY;
};
struct CornerMatchResult {
  std::vector<CornerAssociation> pairs;
  double total_cost=INFINITY;
  bool valid=false;
};
inline CornerMatchResult associateCorners(
    const std::vector<Eigen::Vector3d>& measured_camera,
    const std::array<Eigen::Vector3d,8>& cad_vertices,
    const std::array<Eigen::Vector2d,8>& yolo_pixels,
    const std::array<double,8>& yolo_confidence,
    const CameraIntrinsics& K,
    const Eigen::Isometry3d& initial,
    double max_3d_distance_m=0.08,double max_pixel_distance=50.0) {
  CornerMatchResult output;
  const int N=static_cast<int>(measured_camera.size());
  if(N<1||N>8||!K.valid()||max_3d_distance_m<=0||max_pixel_distance<=0)
    return output;
  double costs[8][8];
  for(int i=0;i<N;++i){
    const auto& p=measured_camera[i];
    for(int j=0;j<8;++j){
      costs[i][j]=INFINITY;
      if(!p.allFinite() || p.z()<=0 ||
         !yolo_pixels[j].allFinite()||yolo_confidence[j]<0.1)continue;
      const Eigen::Vector3d predicted=initial*cad_vertices[j];
      const double d=(predicted-p).norm();
      const Eigen::Vector2d pixel(K.fx*p.x()/p.z()+K.cx,
                                  K.fy*p.y()/p.z()+K.cy);
      const double e=(pixel-yolo_pixels[j]).norm();
      if(d>max_3d_distance_m || e>max_pixel_distance)continue;
      costs[i][j]=(d/max_3d_distance_m)*(d/max_3d_distance_m)
        + (e/max_pixel_distance)*(e/max_pixel_distance);
    }
  }
  constexpr int masks=1<<8;
  const double inf=INFINITY;
  std::array<double,masks> prev,next;
  prev.fill(inf);prev[0]=0;
  std::vector<std::array<int,masks>> parents(N+1);
  for(auto& row:parents)row.fill(-1);
  for(int i=0;i<N;++i){
    next.fill(inf);
    for(int mask=0;mask<masks;++mask){
      if(!std::isfinite(prev[mask]))continue;
      for(int j=0;j<8;++j){
        if(mask&(1<<j) || !std::isfinite(costs[i][j]))continue;
        const int new_mask=mask|(1<<j);
        const double candidate=prev[mask]+costs[i][j];
        if(candidate<next[new_mask]){
          next[new_mask]=candidate;
          parents[i+1][new_mask]=j;
        }
      }
    }
    prev=next;
  }
  int best_mask=-1;
  for(int mask=0;mask<masks;++mask){
    if(__builtin_popcount(static_cast<unsigned>(mask))!=N)continue;
    if(best_mask<0 || prev[mask]<prev[best_mask])best_mask=mask;
  }
  if(best_mask<0 || !std::isfinite(prev[best_mask]))return output;
  output.total_cost=prev[best_mask];
  output.pairs.resize(N);
  for(int i=N;i>0;--i){
    const int model_index=parents[i][best_mask];
    if(model_index<0)return CornerMatchResult{};
    output.pairs[i-1]=CornerAssociation{i-1,model_index,costs[i-1][model_index]};
    best_mask^=(1<<model_index);
  }
  output.valid=true;
  return output;
}
} // namespace nvwa::geometry::geometry
