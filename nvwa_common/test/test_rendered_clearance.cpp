#include <nvwa_common/task_clearance.hpp>
#include <nvwa_common/depth_surface.hpp>
#include <nvwa_common/placement_prefix.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
struct Box{Eigen::Vector3d lo,hi;};
// Independent world-coordinate slab renderer, not the evidence algorithm's
// predictedCuboidHit. A far plane at optical Z=3 supplies background returns.
double intersect(const Box& b,const Eigen::Vector3d& o,const Eigen::Vector3d& ray){
  double near=0,far=3;
  for(int k=0;k<3;++k){
    if(std::abs(ray[k])<1e-12){
      if(o[k]<b.lo[k]||o[k]>b.hi[k])return 3;
    }else{
      double a=(b.lo[k]-o[k])/ray[k],z=(b.hi[k]-o[k])/ray[k];
      if(a>z)std::swap(a,z);
      near=std::max(near,a);far=std::min(far,z);
      if(near>far)return 3;
    }
  }
  return near>0?near:3;
}
Eigen::Isometry3d camera(double angle,double height=.175){
  const Eigen::Vector3d origin(1.2*std::cos(angle),1.2*std::sin(angle),height);
  const Eigen::Vector3d forward(-std::cos(angle),-std::sin(angle),0);
  const Eigen::Vector3d right=forward.cross(Eigen::Vector3d::UnitZ());
  const Eigen::Vector3d down=forward.cross(right);
  Eigen::Isometry3d t=Eigen::Isometry3d::Identity();
  t.linear().row(0)=right.transpose();t.linear().row(1)=down.transpose();t.linear().row(2)=forward.transpose();
  t.translation()=-t.linear()*origin;return t;
}
DepthFrame render(const std::vector<Box>& boxes,const Eigen::Isometry3d& t,const CameraIntrinsics& k){
  DepthFrame d;d.width=320;d.height=240;d.meters.resize(d.width*d.height);
  const Eigen::Isometry3d inv=t.inverse();
  const Eigen::Vector3d origin=inv.translation();
  for(size_t y=0;y<d.height;++y)for(size_t x=0;x<d.width;++x){
    const Eigen::Vector3d ray=inv.linear()*Eigen::Vector3d((double(x)-k.cx)/k.fx,(double(y)-k.cy)/k.fy,1);
    double z=3;
    for(const auto& b:boxes)z=std::min(z,intersect(b,origin,ray));
    d.meters[y*d.width+x]=float(z);
  }
  return d;
}
int main(){
  const CameraIntrinsics k{300,300,159.5,119.5};
  const Box tower{{-.175,-.175,0},{.175,.175,.35}},obstacle{{.22,-.05,.10},{.29,.05,.22}};
  ClearanceRegion region;region.min={-.30,-.30,0};region.max={.30,.30,.45};
  TaskLayerEvidence layer;layer.type="block350_red";layer.confidence=.99;layer.reprojection_px=1;
  ClearanceAccumulator window(.5);
  size_t free_first=0,total=0;
  for(int i=0;i<4;++i){
    const auto t=camera(i*3.141592653589793/4);
    const auto d=render({tower},t,k);
    const auto s=checkDepthSurface(d,k,t*layer.pose,.35);
    assert(s.supported);
    layer.depth_faces=0;
    for(int j=0;j<6;++j)if(s.faces[j].supported)layer.depth_faces|=uint8_t(1u<<j);
    assert(checkPlacementPrefix({layer},{"block350_red"},Eigen::Vector3d::Zero(),.03,
      Eigen::Vector3d::UnitZ(),"UNKNOWN","UNKNOWN",""));
    auto w=checkTaskClearance(region,{layer},d,k,t);
    assert(w.evaluated&&!w.all_samples_free&&w.unknown>0);
    if(i==0){free_first=w.free;total=w.sampled;}
    const auto combined=window.add(w,{layer},Eigen::Vector3d::UnitZ(),10+i*.08);
    if(i==0)assert(!combined.all_samples_free);
    if(i==3)assert(combined.all_samples_free&&combined.free==total);
  }
  std::cout<<"Rendered single view "<<free_first<<"/"<<total<<"; four views "<<total<<"/"<<total<<" free samples\n";
  // Insert a real rendered extra block after the positive union, before expiry.
  const auto t=camera(0);
  auto d=render({tower,obstacle},t,k);
  auto w=checkTaskClearance(region,{layer},d,k,t);
  assert(std::count(w.cells.begin(),w.cells.end(),uint8_t(3))>0);
  auto merged=window.add(w,{layer},Eigen::Vector3d::UnitZ(),10.32);
  assert(!merged.all_samples_free);
  // A later unobstructed view cannot erase the observed conflict within the window.
  d=render({tower},t,k);w=checkTaskClearance(region,{layer},d,k,t);
  merged=window.add(w,{layer},Eigen::Vector3d::UnitZ(),10.40);
  assert(!merged.all_samples_free);
  // No-return data is unknown, not evidence of empty space.
  d.meters.assign(d.meters.size(),0);
  w=checkTaskClearance(region,{layer},d,k,t);
  assert(w.evaluated&&w.free==0&&!w.all_samples_free);
  assert(!checkDepthSurface(d,k,t*layer.pose,.35).supported);
  std::cout<<"PASS rendered obstruction revocation and missing depth\n";
  // Real robot constraint: approximately one base high, level optical axis.
  // 135 degrees is an illustrative complementary fixture, NOT a mount instruction.
  const double pi=3.141592653589793;
  const Box top{{-.1,-.1,.35},{.1,.1,.55}},
    second{{-.175,-.175,.35},{.175,.175,.70}},high_top{{-.1,-.1,.70},{.1,.1,.90}};
  TaskLayerEvidence cap;cap.type="top200";cap.pose.translation().z()=.35;
  cap.confidence=.99;cap.reprojection_px=1;
  auto two_view=[&](const std::vector<Box>& boxes,const std::vector<TaskLayerEvidence>& layers,
                    double height,double azimuth,bool expect_clear){
    ClearanceRegion scope;scope.min={-.30,-.30,0};scope.max={.30,.30,height};
    ClearanceAccumulator pair(.5);ClearanceWitness result;
    for(int i=0;i<4;++i){
      const auto c=camera(i%2?azimuth:0.,.35);
      const auto d=render(boxes,c,k);
      const auto witness=checkTaskClearance(scope,layers,d,k,c);
      assert(witness.evaluated);
      result=pair.add(witness,layers,Eigen::Vector3d::UnitZ(),20+i*.08);
      if(i==0)assert(!result.all_samples_free);
    }
    assert(result.all_samples_free==expect_clear);
    if(!expect_clear)assert(result.unknown>0);
    std::cout<<"Level 0.35m pair angle "<<azimuth<<" region height "<<height
             <<" unknown "<<result.unknown<<"/"<<result.sampled<<"\n";
  };
  two_view({tower},{layer},.60,pi/4,false);
  two_view({tower},{layer},.60,3*pi/4,true);
  two_view({tower,top},{layer,cap},.60,pi/4,false);
  two_view({tower,top},{layer,cap},.60,3*pi/4,true);
  TaskLayerEvidence upper=layer;upper.pose.translation().z()=.35;
  cap.pose.translation().z()=.70;
  // Upper layers outside a level camera's vertical FOV remain unknown.
  two_view({tower,second,high_top},{layer,upper,cap},.95,3*pi/4,false);
  std::cout<<"PASS level dual-view bounded visibility and tall-tower fail-closed\n";
}
