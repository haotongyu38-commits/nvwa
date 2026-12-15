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
  assert((s[0]+s[2]-r[0]-r[2]).norm()<.024);
  assert(std::abs((s[1]-s[0]).dot(s[3]-s[0]))<1e-9);
  assert(filter.update(1,11,r)==r); // one-to-one
  // A stationary face with noisy depth centers should move less, while a
  // large current camera movement remains bounded relative to the observation.
  b131::FacePreview still;
  double raw_motion=0.,filtered_motion=0.;
  V last_raw=V::Zero(),last_filtered=V::Zero();
  for(int n=0;n<30;++n){
    auto measured=q;
    const double jitter=n%2?.004:-.004;
    for(auto& p:measured)p.x()+=jitter;
    still.begin(1+n*33333333LL);
    const auto shown=still.update(1,20,measured);
    const V raw_center=(measured[0]+measured[2])*.5;
    const V shown_center=(shown[0]+shown[2])*.5;
    if(n){raw_motion+=(raw_center-last_raw).norm();filtered_motion+=(shown_center-last_filtered).norm();}
    last_raw=raw_center;last_filtered=shown_center;
  }
  assert(filtered_motion<.65*raw_motion);
  auto moved=q;for(auto& p:moved)p.x()+=.08;
  still.begin(1+30*33333333LL);
  const auto shown=still.update(1,20,moved);
  assert(((shown[0]+shown[2]-moved[0]-moved[2])*.5).norm()<.0121);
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
