#include <nvwa_common/top_color_evidence.hpp>
#include <nvwa_common/tower_view_coverage.hpp>
#include <cassert>
int main(){
  using namespace nvwa;
  const Eigen::Matrix3d I=Eigen::Matrix3d::Identity();
  std::array<std::string,6> colors;colors.fill("UNKNOWN");
  std::array<float,6> conf{};std::array<int32_t,6> dirs;dirs.fill(-1);
  colors[3]="MIXED";conf[3]=.99;dirs[3]=4;
  auto a=inferTopColorEvidence(I,1u<<3,colors,conf,dirs,{4});
  assert(a.valid&&a.color=="RED_UP"&&a.source=="INFERRED_FROM_VISIBLE_FACE");
  dirs[3]=5;a=inferTopColorEvidence(I,1u<<3,colors,conf,dirs,{5});
  assert(a.valid&&a.color=="BLUE_UP");
  dirs[3]=0;a=inferTopColorEvidence(I,1u<<3,colors,conf,dirs,{0});
  assert(a.valid&&a.color=="MIXED");
  assert(!inferTopColorEvidence(I,0,colors,conf,dirs,{0}).valid);
  assert(!inferTopColorEvidence(I,1u<<3,colors,conf,dirs,{4}).valid);
  dirs[3]=4;colors[4]="BLUE";conf[4]=.99;
  assert(!inferTopColorEvidence(I,24,colors,conf,dirs,{4}).valid);
  colors[4]="RED";a=inferTopColorEvidence(I,24,colors,conf,dirs,{4});
  assert(a.valid&&a.source=="DIRECT_TOP_FACE");
  TowerView v;v.stamp=1;v.camera=Eigen::Vector3d(1,0,.5);
  v.layers.push_back({2,Eigen::Vector3d(0,0,.1),I,8});
  v.semantic_up="MIXED";v.semantic_source="INFERRED_FROM_VISIBLE_FACE";v.red_axis_map=Eigen::Vector3d::UnitX();
  TowerViewAccumulator acc;
  auto coverage=acc.add(v);assert(coverage.valid&&coverage.frames==1);
  v.stamp=1.1;v.red_axis_map=Eigen::Vector3d::UnitY();
  coverage=acc.add(v);assert(coverage.valid&&coverage.frames==1);
  v.stamp=1.2;coverage=acc.add(v);assert(coverage.frames==2);
  v.stamp=1.3;v.red_axis_map.reset();v.semantic_up=v.semantic_source="UNKNOWN";
  coverage=acc.add(v);assert(coverage.valid&&coverage.frames==1&&!coverage.red_axis_map&&coverage.semantic_up=="UNKNOWN");
  v.stamp=1.4;v.red_axis_map=Eigen::Vector3d::UnitY();v.semantic_up="MIXED";
  assert(!acc.add(v).valid);
}
