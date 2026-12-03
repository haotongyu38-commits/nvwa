#include <nvwa_common/measured_cuboid_edges.hpp>
#include <nvwa_common/edge_border_audit.hpp>
#include <nvwa_common/face_grid_audit.hpp>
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
  // Deliberately nonuniform sampling: a sparse genuine boundary is
  // outside the 1% quantile, but has distributed tangential support.
  std::vector<Eigen::Vector2d> xy;
  for(int i=0;i<30;++i)for(int j=0;j<30;++j)
    xy.emplace_back(.01+.33*i/29.,.35*j/29.);
  for(int j=0;j<5;++j)xy.emplace_back(0.,.035+.07*j);
  xy.emplace_back(-.04,.17); // isolated coplanar flying point
  std::vector<double> xs;for(const auto& p:xy)xs.push_back(p.x());
  std::sort(xs.begin(),xs.end());
  bool recovered=false;
  const auto lo=recoverSupportedOutlineTail(xy,xs,xs.size()/100,0,false,0.,.35,recovered);
  assert(recovered&&std::abs(lo)<1e-9);
  // Remove the distributed evidence: the outlier must stay excluded.
  xy.resize(900);xy.emplace_back(-.04,.17);
  xs.clear();for(const auto& p:xy)xs.push_back(p.x());
  std::sort(xs.begin(),xs.end());
  const auto safe=recoverSupportedOutlineTail(xy,xs,xs.size()/100,0,false,0.,.35,recovered);
  assert(!recovered&&std::abs(safe-.01)<1e-9);
  // Symmetric high-side check; no CAD nominal prior in the estimator.
  for(auto& p:xy)p.x()=-p.x();
  xs.clear();for(const auto& p:xy)xs.push_back(p.x());
  std::sort(xs.begin(),xs.end());
  const auto hi=recoverSupportedOutlineTail(xy,xs,xs.size()/100,0,true,0.,.35,recovered);
  assert(!recovered&&std::abs(hi+.01)<1e-9);
  assert(measureVisibleEdges({}).outlines.empty());
  assert(!measureVisibleEdges({}).exceeds_top);
  // Read-only boundary-profile audit: genuine continuation, invalid depth,
  // off-plane exterior, censored search and unknown outside.
  std::array<EdgeAuditPixel,edge_audit_samples> profile{};
  for(auto& p:profile)p={true,false,true,false};
  for(int i=0;i<=6;++i)profile[i]={true,true,true,true};
  auto a=auditEdgeProfile(profile);
  assert(a.resolved&&a.supported&&a.mask_extension==0&&a.hole_run==0);
  profile[7].on_plane=true;profile[8].on_plane=true;
  a=auditEdgeProfile(profile);assert(a.mask_extension==2&&a.hole_run==0);
  profile[6].valid=false;profile[6].on_plane=false;
  profile[5].valid=false;profile[5].on_plane=false;
  a=auditEdgeProfile(profile);assert(!a.supported&&a.hole_run==2&&a.mask_extension==-1);
  profile[5].valid=true;profile[5].on_plane=false;
  a=auditEdgeProfile(profile);assert(a.hole_run==-1);
  profile[5]={true,true,true,true};profile[6]={true,true,true,true};
  for(int i=7;i<edge_audit_samples;++i)profile[i].on_plane=true;
  a=auditEdgeProfile(profile);assert(a.censored&&a.mask_extension==-1);
  profile[7]={true,false,false,false};
  a=auditEdgeProfile(profile);assert(a.mask_extension==-1);
  FaceGridAudit rect{.35,.35};
  for(int y=0;y<16;++y)for(int x=0;x<16;++x)
    rect.add(.35*x/15.,.35*y/15.,.001);
  assert(rect.accepted==256&&rect.outside==0);
  for(auto c:rect.cells)assert(c==1);
  for(const auto& e:rect.edges){
    assert(std::abs(e.observedSpan()-.35)<1e-9);
    assert(e.coverage()==1.&&e.longestRun()==1.);
  }
  FaceGridAudit lshape{.35,.35};
  for(int y=0;y<16;++y)for(int x=0;x<16;++x)
    if(x<8||y>=8)lshape.add(.35*x/15.,.35*y/15.,.002);
  assert(lshape.accepted==192&&lshape.cells[15]==0);
  assert(lshape.edges[0].observedSpan()<.18&&lshape.edges[2].observedSpan()>.34);
  assert(lshape.edges[0].coverage()==.5);
  lshape.add(.5,.1,0.);assert(lshape.outside==1);
  FaceGridAudit sparse{.2,.2};sparse.add(0.,0.,0.);sparse.add(.2,0.,0.);
  assert(sparse.edges[0].observedSpan()>.19&&sparse.edges[0].longestRun()==1./16.);
  assert(sparse.edges[2].observedSpan()<0.);
  std::cout<<"PASS independent visible-edge support fixtures\n";
}
