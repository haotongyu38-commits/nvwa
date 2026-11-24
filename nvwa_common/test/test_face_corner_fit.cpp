#include <nvwa_common/face_corner_fit.hpp>
#include <cassert>
int main(){
  using namespace nvwa;
  CameraIntrinsics K{450,450,320,240};
  DepthFrame depth;depth.width=640;depth.height=480;depth.meters.resize(640*480);
  Eigen::Isometry3d p=Eigen::Isometry3d::Identity();
  Eigen::Vector3d z=Eigen::Vector3d(1,1,1).normalized(),x=Eigen::Vector3d(1,-1,0).normalized();
  p.linear().row(0)=x.transpose();p.linear().row(1)=z.cross(x).transpose();p.linear().row(2)=z.transpose();
  p.translation()=Eigen::Vector3d(0,0,1);
  const Eigen::Vector3d origin=-p.linear().transpose()*p.translation();
  auto render=[&](int missing){
    for(size_t y=0;y<depth.height;++y)for(size_t x=0;x<depth.width;++x){
      Eigen::Vector3d ray((double(x)-K.cx)/K.fx,(double(y)-K.cy)/K.fy,1);
      auto h=predictedCuboidHit(origin,p.linear().transpose()*ray,.35);
      depth.meters[y*depth.width+x]=h&&h->face!=missing?float(h->depth):3.f;
    }
  };
  render(-1);auto fit=fitVisibleCuboidCorners(depth,K,p,.35);
  assert(fit.planes[1]&&fit.planes[3]&&fit.planes[5]);
  assert(fit.corners[0]&&(*fit.corners[0]-p*cuboidCorners(.35)[0]).norm()<.001);
  for(int i=1;i<8;++i)assert(!fit.corners[i]);
  render(5);fit=fitVisibleCuboidCorners(depth,K,p,.35);
  assert(!fit.planes[5]&&!fit.corners[0]);
  depth.meters.assign(depth.meters.size(),.4f);
  fit=fitVisibleCuboidCorners(depth,K,p,.35);
  for(const auto& c:fit.corners)assert(!c);
}
