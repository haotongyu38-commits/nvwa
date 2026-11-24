#include <nvwa_common/depth_surface.hpp>
#include <cassert>
#include <limits>
int main(){
  using namespace nvwa;
  CameraIntrinsics K{100,100,50,50};
  DepthFrame d;d.width=100;d.height=100;d.meters.assign(10000,1.f);
  Eigen::Isometry3d p=Eigen::Isometry3d::Identity();p.translation().z()=1;
  auto r=checkDepthSurface(d,K,p,.35,.02,2);
  assert(r.evaluated&&r.supported&&r.coverage>.99);
  d.meters.assign(10000,.8f);
  r=checkDepthSurface(d,K,p,.35,.02,2);
  assert(r.evaluated&&!r.supported&&r.occlusion>.99);
  d.meters.assign(10000,1.5f);
  r=checkDepthSurface(d,K,p,.35,.02,2);
  assert(!r.supported&&r.behind==r.expected);
  d.meters.assign(10000,std::numeric_limits<float>::quiet_NaN());
  r=checkDepthSurface(d,K,p,.35,.02,2);
  assert(!r.supported&&r.missing==r.expected);
  p.translation().x()=1;
  assert(!checkDepthSurface(d,K,p,.35).evaluated);
}
