#include "../src/c_joint_pose.hpp"
#include <cassert>
#include <cmath>
using namespace nvwa::c_joint;
int main(){
  auto c=parseCalibration("wrist_color_optical_frame v1 0.1 0 0 0 0 0 1");
  assert(c.valid && !parseCalibration(nullptr).valid);
  assert(!parseCalibration("wrist v1 0 0 0 0 0 0 2").valid);
  PoseBuffer b; auto I=Eigen::Quaterniond::Identity();
  assert(b.push(1000000000LL,{0,0,0},I));
  assert(b.push(1100000000LL,{0.1,0,0},I));
  auto x=b.query(1050000000LL,1120000000LL,c,c.optical_frame);
  assert(x.pose.valid && std::abs(x.pose.translation[0]-.15)<1e-9);
  assert(!b.query(1150000000LL,1160000000LL,c,c.optical_frame).pose.valid);
  assert(!b.query(1050000000LL,1450000000LL,c,c.optical_frame).pose.valid);
  assert(!b.query(1050000000LL,1120000000LL,c,"other").pose.valid);
  auto epoch=b.epoch();
  b.push(1000000000LL,{0,0,0},I);
  assert(b.epoch()>epoch && !b.query(1050000000LL,1120000000LL,c,c.optical_frame).pose.valid);
  b.clear();
  b.push(2000000000LL,{0,0,0},I);
  auto rot=Eigen::Quaterniond(Eigen::AngleAxisd(.2,Eigen::Vector3d::UnitX()));
  b.push(2100000000LL,{0,0,0},rot);
  auto y=b.query(2050000000LL,2120000000LL,c,c.optical_frame);
  assert(y.pose.valid && std::abs(y.pose.rotation[7]-std::sin(.1))<1e-8);
  return 0;
}
