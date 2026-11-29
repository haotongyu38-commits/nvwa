#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>
#include <utility>
namespace nvwa {
// Diagnostic-only constant-velocity Kalman filter. Independent 2x2
// position/velocity blocks; no invented observations during occlusion.
// Noise parameters are engineering priors, not calibrated covariances.
struct TrackMotionSample {
  uint64_t id=0;
  bool valid=false;
  std::array<double,3> center{};
  double coverage=0.;
};
struct TrackMotionEstimate {
  bool valid=false;
  bool initialized=false;
  std::array<double,3> center{},velocity{},position_variance{};
  double measurement_sigma=0.;
};
class TrackMotionFilter {
  struct Axis {double p=0,v=0,pp=0,pv=0,vv=0;};
  struct Entry {uint64_t id=0;int64_t stamp=0;std::array<Axis,3> a{};};
  std::vector<Entry> previous_;
public:
  void reset(){previous_.clear();}
  std::vector<TrackMotionEstimate> update(const std::vector<TrackMotionSample>& samples,int64_t stamp){
    std::vector<TrackMotionEstimate> out(samples.size());
    if(stamp<=0||samples.size()>32){reset();return out;}
    std::vector<Entry> next;next.reserve(samples.size());
    for(size_t i=0;i<samples.size();++i){
      const auto& s=samples[i];
      if(!s.valid||!s.id||!std::isfinite(s.coverage)||
         !std::all_of(s.center.begin(),s.center.end(),[](double x){return std::isfinite(x);}))continue;
      if(std::count_if(samples.begin(),samples.end(),[&](const auto& x){return x.id==s.id;})!=1)continue;
      const double sigma=.012+.038*(1.-std::clamp(s.coverage,0.,1.));
      const double R=sigma*sigma;
      const auto old=std::find_if(previous_.begin(),previous_.end(),[&](const auto& e){return e.id==s.id;});
      Entry e;e.id=s.id;e.stamp=stamp;
      const bool continuous=old!=previous_.end()&&stamp>old->stamp&&stamp-old->stamp<=120000000LL;
      bool restart=!continuous;
      if(continuous){
        const double dt=(stamp-old->stamp)*1e-9;
        // Acceleration prior of 1.5 m/s^2. Clamp innovation before update:
        // if a target physically jumps, report the new measurement instead
        // of slowly smoothing toward a stale location.
        constexpr double q=2.25;
        const double d2=dt*dt,d3=d2*dt,d4=d2*d2;
        for(int k=0;k<3;++k){
          const auto& a=old->a[k];auto& b=e.a[k];
          const double p=a.p+dt*a.v;
          const double pp=a.pp+2.*dt*a.pv+d2*a.vv+q*d4*.25;
          const double pv=a.pv+dt*a.vv+q*d3*.5;
          const double vv=a.vv+q*d2;
          const double S=pp+R,y=s.center[k]-p;
          if(!std::isfinite(S)||S<=0.||std::abs(y)>std::min(.085,4.*std::sqrt(S))){restart=true;break;}
          const double kp=pp/S,kv=pv/S;
          b.p=p+kp*y;b.v=a.v+kv*y;
          // Joseph covariance form, preserving positive semidefiniteness.
          b.pp=(1.-kp)*(1.-kp)*pp+kp*kp*R;
          b.pv=(1.-kp)*(pv-kv*pp)+kp*kv*R;
          b.vv=vv-2.*kv*pv+kv*kv*pp+kv*kv*R;
          if(!std::isfinite(b.p)||!std::isfinite(b.v)||!std::isfinite(b.pp)||
             !std::isfinite(b.pv)||!std::isfinite(b.vv)||b.pp<0.||b.vv<0.){restart=true;break;}
        }
      }
      if(restart)for(int k=0;k<3;++k)e.a[k]={s.center[k],0.,R,0.,.25};
      auto& v=out[i];v.valid=true;v.initialized=restart;v.measurement_sigma=sigma;
      for(int k=0;k<3;++k){v.center[k]=e.a[k].p;v.velocity[k]=e.a[k].v;v.position_variance[k]=e.a[k].pp;}
      next.push_back(e);
    }
    // A missing/invalid sample loses its filter immediately. Even if a
    // dormant identity is later reacquired, its old velocity is not reused.
    previous_=std::move(next);
    return out;
  }
};
}
