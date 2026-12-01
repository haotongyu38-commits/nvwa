#include <nvwa_common/preview_imu_gravity.hpp>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <sstream>
using namespace nvwa;
int main(){
  PreviewImuGravity f;int64_t t=1000000000LL;
  const GravityVec a{0.,-9.81,0.},zero{0.,0.,0.};
  const auto step=[&](const GravityVec& acc,const GravityVec& gyro,const char* frame="imu"){
    t+=10000000LL;f.update(t,frame,acc,gyro);return f.at(t);
  };
  assert(!f.at(t).valid);
  for(int i=0;i<10;++i)assert(!step(a,zero).valid);
  auto s=step(a,zero);assert(s.valid&&s.static_ok&&s.source=="IMU_MEASURED");
  assert(gravityDot(s.up,{0.,-1.,0.})>1.-1e-9);
  const auto anchor=t;
  assert(!f.at(t-100000000LL).valid);
  assert(!f.at(t+61000000LL).valid);
  // Positive body X rotation rotates world-up coordinates in the opposite direction.
  for(int i=0;i<20;++i)s=step({0.,0.,0.},{1.,0.,0.});
  assert(s.valid&&s.source=="IMU_GYRO_PROPAGATED"&&!s.static_ok);
  assert(s.anchor_stamp==anchor);
  assert(std::abs(s.up[1]+std::cos(.2))<1e-9);
  assert(std::abs(s.up[2]-std::sin(.2))<1e-9);
  for(int i=0;i<11;++i)s=step({0.,0.,0.},{1.,0.,0.});
  assert(!s.valid&&s.source=="STALE");
  // No old low-pass value may masquerade as a new 20-degree gravity anchor.
  const double theta=20.*3.141592653589793/180.;
  const GravityVec tilted{0.,-9.81*std::cos(theta),9.81*std::sin(theta)};
  for(int i=0;i<10;++i)assert(!step(tilted,zero).valid);
  s=step(tilted,zero);assert(s.valid&&s.source=="IMU_MEASURED");
  assert(std::abs(std::acos(-s.up[1])-theta)<1e-9);
  assert(!step(tilted,zero,"new_frame").valid);
  // Reject unavailable and nonfinite samples, old timestamps and gaps.
  f.reset();for(int i=0;i<11;++i)s=step(a,zero);
  assert(s.valid);
  const auto old=t;f.update(t-1,"imu",a,zero);
  assert(!f.at(old).valid);
  for(int i=0;i<12;++i)s=step(a,zero);
  assert(s.valid);
  f.update(t+10000000LL,"imu",a,zero,false);t+=10000000LL;
  assert(!f.at(t).valid&&f.at(t).source=="IMU_INVALID");
  assert(!step({0.,std::numeric_limits<double>::quiet_NaN(),0.},zero).valid);
  f.reset();for(int i=0;i<11;++i)s=step(a,zero);assert(s.valid);
  t+=100000000LL;f.update(t,"imu",a,zero);assert(!f.at(t).valid);
  // Equal-norm alternating acceleration directions do not form a quiet window.
  f.reset();for(int i=0;i<30;++i)assert(!step(i%2?a:tilted,zero).valid);
  // Uncalibrated 8.885 m/s^2 static samples fail the unchanged
  // magnitude gate; a verified scale/bias calibration corrects them.
  f.reset();
  const GravityVec low{0.,-8.8851,0.};
  for(int i=0;i<30;++i)s=step(low,zero);
  assert(!s.valid&&s.static_reason=="ACCEL_MAGNITUDE");
  ImuAccelCalibration c;std::istringstream profile("B56_IMU_ACCEL_V1 imu 0 0 0 1 1.1040956208 1");
  assert(readImuAccelCalibration(profile,c)&&f.setCalibration(c));
  for(int i=0;i<11;++i)s=step(low,zero);
  assert(s.valid&&s.source=="IMU_MEASURED"&&s.static_ok);
  assert(std::abs(s.accel_norm-9.81)<.002&&std::abs(s.raw_accel_norm-8.8851)<1e-9);
  assert(!step(low,zero,"other_imu").valid);
  c.scale[0]=2.;assert(!f.setCalibration(c));
  std::istringstream invalid("B56_IMU_ACCEL_V1 imu 0 0 0 1 1 1 extra");
  assert(!readImuAccelCalibration(invalid,c));
  std::cout<<"PASS IMU gravity warmup / signed gyro / expiry / causal samples / reacquisition\n";
}
