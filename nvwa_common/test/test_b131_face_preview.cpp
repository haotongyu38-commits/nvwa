#include <nvwa_common/b131_face_preview.hpp>
#include <cassert>
using namespace nvwa;
int main(){
  using V=Eigen::Vector3d;
  std::array<V,4> q{{{0,0,2},{.35,0,2},{.35,.35,2},{0,.35,2}}};
  b131::FacePreview filter;
  filter.begin(1);filter.update(1,11,q);
  auto r=q;
  std::reverse(r.begin(),r.end());
  std::rotate(r.begin(),r.begin()+1,r.end());
  for(auto& p:r)p.x()=p.x()*1.06+.01;
  filter.begin(33333334);
  auto s=filter.update(1,11,r);
  assert((s[0]-r[0]).norm()>.005);
  assert((s[0]+s[2]-r[0]-r[2]).norm()<1e-9);
  assert(std::abs((s[1]-s[0]).dot(s[3]-s[0]))<1e-9);
  assert(filter.update(1,11,r)==r); // one-to-one
  filter.begin(66666667);
  assert(filter.update(1,12,q)==q);
  filter.begin(99999999);
  assert(filter.update(0,12,r)==r);
  filter.begin(133333333);filter.begin(166666666);
  assert(filter.update(0,12,q)==q);
  filter.begin(300000000);assert(filter.update(0,12,r)==r);

  MeasuredCuboid m;
  FaceOutline a;a.corners=q;a.corner_supported.fill(true);a.side_supported.fill(true);
  auto b=a;b.plane_index=1;
  for(auto& p:b.corners){p.z()+=p.y();p.y()=0;}
  MeasuredEdge e{{.02,0,2},{.32,0,2},0,1};
  m.outlines={a,b};
  auto estimate=b131::boundaryLength(m,e);
  assert(estimate&&std::abs(*estimate-.35)<1e-9);
  assert(std::abs(e.length()-.30)<1e-9);
  m.outlines[1].corner_supported[0]=false;assert(!b131::boundaryLength(m,e));
  m.outlines[1]=b;m.outlines[1].corners[1].x()-=.025;
  assert(!b131::boundaryLength(m,e));
  m.outlines[1]=b;e.b.x()=.20;assert(!b131::boundaryLength(m,e));
}
