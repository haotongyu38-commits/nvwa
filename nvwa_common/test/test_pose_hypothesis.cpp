#include <nvwa_common/pose_hypothesis.hpp>
#include <cassert>
int main(){
  using namespace nvwa;
  PoseHypothesis a,b;a.pose.translation().z()=1;a.reprojection_px=1;
  b=a;b.pose.linear()=Eigen::AngleAxisd(1.5707963267948966,Eigen::Vector3d::UnitY()).toRotationMatrix();
  const Eigen::Vector3d center=a.pose*Eigen::Vector3d(0,0,.175);
  b.pose.translation()=center-b.pose.linear()*Eigen::Vector3d(0,0,.175);
  assert(equivalentCubeGeometry(a.pose,b.pose,.35));
  assert(choosePoseHypothesis({a,b},.35,3).index);
  b.pose.translation().x()+=.04;
  assert(!equivalentCubeGeometry(a.pose,b.pose,.35));
  assert(!choosePoseHypothesis({a,b},.35,3).index);
  a.surface.evaluated=a.surface.supported=true;a.surface.expected=a.surface.matched=100;
  b.surface.evaluated=true;b.surface.expected=b.surface.missing=100;
  assert(!choosePoseHypothesis({a,b},.35,3).index);
  b.surface.missing=0;b.surface.behind=100;
  assert(choosePoseHypothesis({a,b},.35,3).index==0);
  b.surface.supported=true;
  assert(!choosePoseHypothesis({a,b},.35,3).index);
  b.reprojection_px=4;assert(choosePoseHypothesis({a,b},.35,3).index==0);
  a.pose.translation().z()=-1;assert(!choosePoseHypothesis({a},.35,3).index);
}
