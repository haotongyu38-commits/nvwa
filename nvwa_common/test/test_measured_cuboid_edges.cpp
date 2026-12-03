#include <nvwa_common/measured_cuboid_edges.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
static std::vector<Eigen::Vector3d> fixture(double edge){
  std::vector<Eigen::Vector3d> p;
  // Two perpendicular visible faces meet along y. Exclude exact seam.
  for(int i=1;i<=17;++i)for(int j=1;j<=17;++j){
    const double a=edge*i/18,b=edge*j/18;
    p.emplace_back(a,b,.8);
    p.emplace_back(0,b,.8+a);
  }
  return p;
}
int main(){
  auto large=measureVisibleEdges(fixture(.35));
  auto small=measureVisibleEdges(fixture(.20));
  assert(!large.edges.empty()&&large.exceeds_top);
  assert(!small.edges.empty()&&!small.exceeds_top);
  assert(large.corners.empty()&&large.orthogonal_triples==0);
  // Small fixture samples each face within the 25 mm cross-face gate.
  assert(!small.edge_corners.empty());
  auto triple=fixture(.35);
  for(int i=1;i<=17;++i)for(int j=1;j<=17;++j)
    triple.emplace_back(.35*i/18,0,.8+.35*j/18);
  const auto three=measureVisibleEdges(triple);
  assert(three.orthogonal_triples==1&&!three.corners.empty());
  assert((three.corners[0]-Eigen::Vector3d(0,0,.8)).norm()<.01);
  auto one=fixture(.35);std::vector<Eigen::Vector3d> face;
  for(size_t i=0;i<one.size();i+=2)face.push_back(one[i]);
  const auto single=measureVisibleEdges(face);
  assert(single.edges.empty()&&single.corners.empty()&&!single.exceeds_top);
  assert(single.outlines.size()==1);
  assert(std::count(single.outlines[0].side_supported.begin(),single.outlines[0].side_supported.end(),true)==4);
  assert(std::count(single.outlines[0].corner_supported.begin(),single.outlines[0].corner_supported.end(),true)==4);
  const auto &o=single.outlines[0];
  // Audit must report observed inlier extent, not the 350 mm CAD prior.
  // The fixture deliberately excludes the actual boundary at both ends.
  const double width=(o.corners[1]-o.corners[0]).norm();
  const double height=(o.corners[3]-o.corners[0]).norm();
  assert(o.untrimmed_width_m+1e-9>=width);
  assert(o.untrimmed_height_m+1e-9>=height);
  assert(o.untrimmed_width_m>0.&&o.untrimmed_height_m>0.);
  assert(o.untrimmed_width_m<.35&&o.untrimmed_height_m<.35);
  assert((o.corners[1]-o.corners[0]).norm()>.28);
  assert((o.corners[1]-o.corners[0]).norm()<.36);
  assert(measureVisibleEdges({}).outlines.empty());
  assert(!measureVisibleEdges({}).exceeds_top);
  std::cout<<"PASS independent visible-edge support fixtures\n";
}
