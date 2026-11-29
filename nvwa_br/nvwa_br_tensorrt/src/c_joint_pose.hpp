#pragma once
// C integration only: raw Point-LIO acquisition-time samples, never navigation TF.
#include <Eigen/Geometry>
#include <nvwa_common/track_reference.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <sstream>
#include <string>

namespace nvwa::c_joint {
struct Calibration {
  std::string optical_frame, version;
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
  bool valid = false;
};
inline bool rigid(const Eigen::Vector3d& t, const Eigen::Quaterniond& q) {
  return t.allFinite() && q.coeffs().allFinite() && std::abs(q.norm()-1.) < .01;
}
inline Calibration parseCalibration(const char* value) {
  Calibration c;
  if (!value) return c;
  double x=0,y=0,z=0,w=0;
  std::istringstream s(value);
  std::string extra;
  if (!(s >> c.optical_frame >> c.version >> c.t.x() >> c.t.y() >> c.t.z() >> x >> y >> z >> w)
      || (s >> extra) || c.optical_frame.empty() || c.version.empty() ||
      c.optical_frame=="body" || c.optical_frame=="camera_init") return c;
  c.q=Eigen::Quaterniond(w,x,y,z);
  c.valid=rigid(c.t,c.q);
  if (c.valid) c.q.normalize();
  return c;
}
struct Sample {
  int64_t stamp;
  Eigen::Vector3d t;
  Eigen::Quaterniond q;
};
struct Result {
  nvwa::TrackReferencePose pose;
  std::string reason = "NO_BRACKET";
  double gap_ms = -1.;
};
class PoseBuffer {
  std::deque<Sample> samples_;
  uint64_t epoch_=0;
  static constexpr int64_t max_gap_=180000000LL;
public:
  uint64_t epoch() const { return epoch_; }
  void clear() { if (!samples_.empty()) { samples_.clear(); ++epoch_; } }
  bool push(int64_t stamp, const Eigen::Vector3d& t, const Eigen::Quaterniond& q) {
    if (stamp<=0 || !rigid(t,q)) { clear(); return false; }
    if (!samples_.empty()) {
      if (stamp<=samples_.back().stamp || stamp-samples_.back().stamp>max_gap_) clear();
      else {
        const auto& last=samples_.back();
        const double dt=(stamp-last.stamp)*1e-9;
        if ((t-last.t).norm()>.10+5.*dt || q.normalized().angularDistance(last.q)>.15+6.283185307179586*dt)
          clear();
      }
    }
    samples_.push_back({stamp,t,q.normalized()});
    while(samples_.size()>64) samples_.pop_front();
    return true;
  }
  Result query(int64_t stamp, int64_t now, const Calibration& c, const std::string& frame) const {
    Result out;
    if (!c.valid || frame!=c.optical_frame) {out.reason="EXTRINSIC_UNKNOWN_OR_FRAME_MISMATCH";return out;}
    if (stamp<=0 || now<stamp || now-stamp>300000000LL) {out.reason="CAMERA_TIME_INVALID";return out;}
    if (samples_.size()<2) return out;
    const auto last=samples_.back().stamp;
    if(last>now+50000000LL || now-last>250000000LL) {out.reason="LIO_STALE_OR_FUTURE";return out;}
    auto hi=std::lower_bound(samples_.begin(),samples_.end(),stamp,[](const Sample& a,int64_t t){return a.stamp<t;});
    if(hi==samples_.end()) return out;
    auto lo=hi;
    if(hi->stamp!=stamp) {
      if(hi==samples_.begin()) return out;
      --lo;
    }
    const auto gap=hi->stamp-lo->stamp;
    if(gap<0||gap>max_gap_) return out;
    const double alpha=gap?double(stamp-lo->stamp)/double(gap):0.;
    const Eigen::Vector3d t=(1.-alpha)*lo->t+alpha*hi->t;
    const Eigen::Quaterniond q=lo->q.slerp(alpha,hi->q).normalized();
    const Eigen::Matrix3d R=(q*c.q).normalized().toRotationMatrix();
    const Eigen::Vector3d p=t+q*c.t;
    for(int i=0;i<3;++i){out.pose.translation[i]=p[i];for(int j=0;j<3;++j)out.pose.rotation[3*i+j]=R(i,j);}
    out.pose.valid=true;
    out.gap_ms=gap*1e-6;
    out.reason=out.pose.usable()?"RAW_LIO_BRACKET":"INVALID_RIGID_TRANSFORM";
    if(!out.pose.usable()) out.pose.valid=false;
    return out;
  }
};
}  // namespace nvwa::c_joint
