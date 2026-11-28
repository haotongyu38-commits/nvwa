#include <nvwa_common/masked_geometry.hpp>
#include <cassert>
#include <iostream>
int main(){
  using namespace nvwa;
  CameraIntrinsics K{450,450,320,240};
  DepthFrame depth;depth.width=640;depth.height=480;depth.meters.resize(640*480);
  Eigen::Isometry3d p=Eigen::Isometry3d::Identity();
  Eigen::Vector3d z=Eigen::Vector3d(1,1,1).normalized(),x=Eigen::Vector3d(1,-1,0).normalized();
  p.linear().row(0)=x.transpose();p.linear().row(1)=z.cross(x).transpose();p.linear().row(2)=z.transpose();
  p.translation()=Eigen::Vector3d(0,0,1);
  const Eigen::Vector3d origin=-p.linear().transpose()*p.translation();
  PixelAcquisition f{"wrist",100,640,480,"rect"};
  std::vector<uint8_t> mask(depth.meters.size(),0);
  for(size_t y=0;y<depth.height;++y)for(size_t x=0;x<depth.width;++x){
    Eigen::Vector3d ray((double(x)-K.cx)/K.fx,(double(y)-K.cy)/K.fy,1);
    auto hit=predictedCuboidHit(origin,p.linear().transpose()*ray,.35);
    depth.meters[y*depth.width+x]=hit?float(hit->depth):3.f;
    mask[y*depth.width+x]=hit?1:0;
  }
  auto result=recheckMaskedGeometry(f,f,mask,depth,K,p,.35);
  assert(result.reason=="MASKED_CORNER_CANDIDATE");
  assert(result.fitted.corners[0]&&(*result.fitted.corners[0]-p*cuboidCorners(.35)[0]).norm()<.001);
  for(int i=1;i<8;++i)assert(!result.fitted.corners[i]);
  auto other=f;other.stamp_ns++;
  assert(recheckMaskedGeometry(f,other,mask,depth,K,p,.35).reason=="INVALID_INPUT");
  auto empty=mask;std::fill(empty.begin(),empty.end(),0);
  assert(recheckMaskedGeometry(f,f,empty,depth,K,p,.35).reason=="INSUFFICIENT_MASK_DEPTH");
  // Remove an entire visible face from the mask, leave real raw depth intact.
  auto partial=mask;
  for(size_t y=0;y<depth.height;++y)for(size_t x=0;x<depth.width;++x){
    Eigen::Vector3d ray((double(x)-K.cx)/K.fx,(double(y)-K.cy)/K.fy,1);
    auto hit=predictedCuboidHit(origin,p.linear().transpose()*ray,.35);
    if(hit&&hit->face==5)partial[y*depth.width+x]=0;
  }
  result=recheckMaskedGeometry(f,f,partial,depth,K,p,.35);
  assert(result.reason=="NO_OBSERVED_THREE_PLANE_CORNER"&&result.raw_surface.supported);
  // Hide all foreground occlusions by excluding them from segmentation.
  // Independent raw depth must still contradict the proposed CAD surface.
  auto blocked=depth;auto hidden=mask;
  for(size_t i=0;i<mask.size();++i)if(mask[i]&&i%depth.width<320){blocked.meters[i]=.4f;hidden[i]=0;}
  result=recheckMaskedGeometry(f,f,hidden,blocked,K,p,.35);
  assert(result.reason=="RAW_SURFACE_UNSUPPORTED");
  std::cout<<"PASS masked geometry, missing plane, mismatched stamp and unmasked occlusion\n";
}
