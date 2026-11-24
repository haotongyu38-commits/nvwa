#include <nvwa_common/tower_view_coverage.hpp>
#include <cassert>
int main(){
  using namespace nvwa;
  Eigen::Matrix3d I=Eigen::Matrix3d::Identity();
  Eigen::Matrix3d yaw=Eigen::AngleAxisd(1.5707963267948966,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  assert(alignFaceMask(I,yaw,1)==4);
  assert(alignFaceMask(I,yaw,1u<<4)==(1u<<4));
  Eigen::Matrix3d bad=Eigen::AngleAxisd(.25,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  assert(!alignFaceMask(I,bad,1));
  TowerView a;a.stamp=10;a.camera=Eigen::Vector3d(1,0,.5);
  a.layers.push_back({0,Eigen::Vector3d(0,0,.175),I,1});
  a.layers.push_back({2,Eigen::Vector3d(0,0,.45),I,1});
  TowerViewAccumulator acc;auto r=acc.add(a);assert(r.valid&&r.views==1);
  auto b=a;b.stamp=10.2;b.camera=Eigen::Vector3d(0,1,.5);
  for(auto& l:b.layers){l.rotation=yaw;l.mask=1;}
  r=acc.add(b);assert(r.valid&&r.views==2&&r.masks[0]==5&&r.masks[1]==5);
  assert(!acc.add(b).valid);
  b.stamp=10.3;r=acc.add(b);assert(r.views==2&&r.frames==3);
  b.stamp=10.4;b.layers[1].center.x()=.03;r=acc.add(b);assert(r.views==1&&r.masks[1]==1);
  b.stamp=11.3;r=acc.add(b);assert(r.frames==1);
  b.stamp=11.4;b.layers[1].mask=17;b.directly_measured_up="RED_UP";r=acc.add(b);assert(r.directly_measured_up=="RED_UP");
  b.stamp=11.5;b.directly_measured_up="BLUE_UP";r=acc.add(b);assert(r.frames==1&&r.directly_measured_up=="BLUE_UP");
  b.stamp=11.6;b.layers[1].mask=1;assert(!acc.add(b).valid);
}
