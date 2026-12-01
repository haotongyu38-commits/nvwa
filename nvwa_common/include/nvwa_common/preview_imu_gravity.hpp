#pragma once
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <string>
#include <istream>

namespace nvwa {
// Independent of ROS and camera intrinsics. IMU specific force at rest is UP
// (REP 145). All vectors are in the actual IMU message frame.
using GravityVec=std::array<double,3>;
inline double gravityDot(const GravityVec& a,const GravityVec& b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
inline double gravityNorm(const GravityVec& a){return std::sqrt(gravityDot(a,a));}
inline GravityVec gravityScale(const GravityVec& a,double s){return {a[0]*s,a[1]*s,a[2]*s};}
inline GravityVec gravityAdd(const GravityVec& a,const GravityVec& b){return {a[0]+b[0],a[1]+b[1],a[2]+b[2]};}
inline GravityVec gravityCross(const GravityVec& a,const GravityVec& b){return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
inline GravityVec gravityUnit(const GravityVec& a){return gravityScale(a,1./gravityNorm(a));}
// Explicit, device-local diagonal accelerometer calibration. The factory
// calibration remains the default. Never learn a new gravity magnitude
// from an arbitrary moving image or from the tower itself.
struct ImuAccelCalibration {
  std::string frame;
  GravityVec bias{},scale{1.,1.,1.};
  bool enabled=false;
  bool valid()const{
    if(!enabled)return true;
    if(frame.empty())return false;
    for(int k=0;k<3;++k)if(!std::isfinite(bias[k])||std::abs(bias[k])>2.||
      !std::isfinite(scale[k])||scale[k]<.75||scale[k]>1.30)return false;
    return true;
  }
  GravityVec correct(const GravityVec& raw)const{
    return {(raw[0]-bias[0])*scale[0],(raw[1]-bias[1])*scale[1],(raw[2]-bias[2])*scale[2]};
  }
};
inline bool readImuAccelCalibration(std::istream& in,ImuAccelCalibration& out){
  ImuAccelCalibration c;std::string magic,extra;
  if(!(in>>magic>>c.frame>>c.bias[0]>>c.bias[1]>>c.bias[2]>>c.scale[0]>>c.scale[1]>>c.scale[2])||
     magic!="B56_IMU_ACCEL_V1"||(in>>extra))return false;
  c.enabled=true;if(!c.valid())return false;out=c;return true;
}
struct ImuGravitySample {
  int64_t stamp=0,anchor_stamp=0;
  GravityVec up{};
  std::string frame,source="IMU_WARMUP";
  bool valid=false,static_ok=false;
  double accel_norm=-1.,gyro_norm=-1.,raw_accel_norm=-1.;
  std::string static_reason="NO_SAMPLE";
  int quiet_count=0;
};
class PreviewImuGravity {
  std::deque<ImuGravitySample> history_;
  ImuAccelCalibration calibration_;
  int64_t quiet_start_=0;
  int quiet_count_=0;
  GravityVec quiet_sum_{},quiet_first_{};
  void clearQuiet(){quiet_start_=0;quiet_count_=0;quiet_sum_={};}
public:
  static constexpr int64_t max_sample_age_ns=60000000LL;
  static constexpr int64_t max_anchor_age_ns=300000000LL;
  void reset(){history_.clear();clearQuiet();}
  bool setCalibration(const ImuAccelCalibration& c){if(!c.valid())return false;calibration_=c;reset();return true;}
  void update(int64_t stamp,const std::string& frame,const GravityVec& raw,const GravityVec& w,bool available=true){
    if(stamp<=0||frame.empty())return;
    if(!history_.empty()&&(frame!=history_.back().frame||stamp<history_.back().stamp))reset();
    if(!history_.empty()&&stamp==history_.back().stamp)return;
    ImuGravitySample s;s.stamp=stamp;s.frame=frame;
    const bool calibration_frame_ok=!calibration_.enabled||frame==calibration_.frame;
    const auto a=calibration_.correct(raw);
    s.raw_accel_norm=gravityNorm(raw);s.accel_norm=gravityNorm(a);s.gyro_norm=gravityNorm(w);
    const bool finite=available&&calibration_frame_ok&&std::isfinite(s.accel_norm)&&std::isfinite(s.gyro_norm);
    s.static_reason=!calibration_frame_ok?"CALIBRATION_FRAME_MISMATCH":!finite?"INVALID_SAMPLE":
      std::abs(s.accel_norm-9.81)>=.6?"ACCEL_MAGNITUDE":s.gyro_norm>=.15?"ANGULAR_MOTION":"STATIC_GATE_OK";
    const auto previous=history_.empty()?ImuGravitySample{}:history_.back();
    const int64_t gap=stamp-previous.stamp;
    const bool consecutive=previous.stamp>0&&gap>0&&gap<=40000000LL;
    if(!consecutive)clearQuiet();
    s.static_ok=finite&&std::abs(s.accel_norm-9.81)<.6&&s.gyro_norm<.15;
    // Never reuse an unrotated gravity vector while the camera rotates.
    // Short gyro-only propagation is explicitly tagged; no acceleration
    // correction while moving and no extension of the last static anchor.
    if(finite&&consecutive&&previous.valid&&s.gyro_norm<=3.&&
       previous.anchor_stamp>0&&stamp-previous.anchor_stamp<=max_anchor_age_ns){
      const double dt=gap*1e-9;
      const double angle=s.gyro_norm*dt;
      if(angle>1e-9){
        const auto k=gravityScale(w,-1./s.gyro_norm);
        s.up=gravityUnit(gravityAdd(gravityAdd(gravityScale(previous.up,std::cos(angle)),
          gravityScale(gravityCross(k,previous.up),std::sin(angle))),
          gravityScale(k,gravityDot(k,previous.up)*(1.-std::cos(angle)))));
      }else s.up=previous.up;
      s.anchor_stamp=previous.anchor_stamp;s.valid=true;s.source="IMU_GYRO_PROPAGATED";
    }
    if(s.static_ok){
      const auto u=gravityUnit(a);
      // Acceleration magnitude alone cannot establish stationarity.
      // Require a coherent direction over a real time window too.
      if(!quiet_count_||gravityDot(u,quiet_first_)<.998629535){
        clearQuiet();quiet_start_=stamp;quiet_first_=u;
      }
      if(quiet_count_<1000)++quiet_count_;
      quiet_sum_=gravityAdd(quiet_sum_,u);
      if(quiet_count_>=10&&stamp-quiet_start_>=100000000LL){
        const auto mean=gravityUnit(quiet_sum_);
        // Reinitialize after expiry or a significant orientation change;
        // otherwise filter with 0.5 s time constant in the propagated frame.
        if(s.valid&&gravityDot(s.up,mean)>.998629535){
          const double alpha=1.-std::exp(-gap*1e-9/.5);
          s.up=gravityUnit(gravityAdd(gravityScale(s.up,1.-alpha),gravityScale(mean,alpha)));
        }else s.up=mean;
        s.valid=true;s.anchor_stamp=stamp;s.source="IMU_MEASURED";
        // Keep a bounded recent reference rather than a lifetime average.
        quiet_sum_=gravityScale(mean,10.);quiet_count_=10;quiet_first_=mean;
      }
    }else clearQuiet();
    s.quiet_count=quiet_count_;
    if(!s.valid)s.source=!calibration_frame_ok?"IMU_CALIBRATION_FRAME_MISMATCH":!finite?"IMU_INVALID":s.static_ok?"IMU_WARMUP":"STALE";
    history_.push_back(s);
    while(history_.size()>1024||stamp-history_.front().stamp>2000000000LL)history_.pop_front();
  }
  ImuGravitySample at(int64_t stamp)const{
    for(auto i=history_.rbegin();i!=history_.rend();++i)if(i->stamp<=stamp){
      auto s=*i;
      if(stamp-s.stamp>max_sample_age_ns||
         (s.anchor_stamp>0&&stamp-s.anchor_stamp>max_anchor_age_ns)){
        s.valid=false;s.source="STALE";
      }
      return s;
    }
    ImuGravitySample s;s.source="IMU_NO_CAUSAL_SAMPLE";return s;
  }
};
} // namespace nvwa
