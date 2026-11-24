#include <nvwa_common/layer_geometry.hpp>
#include <cassert>
#include <cmath>
#include <limits>
#include <iostream>
int main(){
  using namespace nvwa;
  auto lower=Eigen::Isometry3d::Identity();
  auto upper=Eigen::Isometry3d::Identity();
  upper.translation().z()=.35;
  auto g=layerGeometry(lower,.35);
  assert(g && std::abs(g->center.z()-.175)<1e-9);
  auto c=measureLayerContact(lower,.35,upper,.2);
  assert(c && c->within_limits && std::abs(c->overlap_m2-.04)<1e-9);
  assert(std::abs(c->support_ratio-1)<1e-9);
  upper.linear()=Eigen::AngleAxisd(.7853981633974483,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  c=measureLayerContact(lower,.35,upper,.2);
  assert(c && c->within_limits && std::abs(c->support_ratio-1)<1e-9);
  upper.linear().setIdentity();
  upper.translation().x()=.175;
  c=measureLayerContact(lower,.35,upper,.2);
  assert(c && !c->within_limits && std::abs(c->support_ratio-.5)<1e-9);
  assert(std::abs(c->offset_xy.x()-.175)<1e-9);
  upper.translation().x()=.5;
  c=measureLayerContact(lower,.35,upper,.2);
  assert(c && !c->within_limits && c->overlap_m2==0);
  upper.translation()=Eigen::Vector3d(0,0,.40);
  c=measureLayerContact(lower,.35,upper,.2);
  assert(c && !c->within_limits);
  upper.translation().z()=.30;
  c=measureLayerContact(lower,.35,upper,.2);
  assert(c && !c->within_limits);
  upper.translation().z()=.35;
  upper.linear()=Eigen::AngleAxisd(.2,Eigen::Vector3d::UnitX()).toRotationMatrix();
  assert(!measureLayerContact(lower,.35,upper,.2));
  upper.linear().setIdentity();upper.linear()(0,0)=2;
  assert(!layerGeometry(upper,.2));
  assert(!layerGeometry(lower,std::numeric_limits<double>::quiet_NaN()));
  assert(!measureLayerContact(lower,.35,lower,.2,.1,.025,1.1));
  std::cout<<"Layer geometry tests passed\n";
}
