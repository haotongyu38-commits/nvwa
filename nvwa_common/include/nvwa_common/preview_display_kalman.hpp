#pragma once
#include <algorithm>
#include <nvwa_common/preview_assignment.hpp>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>
#include <utility>

namespace nvwa {
// Independent position/velocity Kalman block. All estimates are for drawing,
// never used as new depth observations or to authorize motion.
struct DisplayKalmanAxis {
  double x=0.,v=0.,pp=0.,pv=0.,vv=0.;
  bool valid=false;
  double pending=0.;int outliers=0;
  void reset(){*this={};}
  double update(double z,double dt,double sigma,double accel,double velocity_sigma,double jump){
    if(!std::isfinite(z)){reset();return z;}
    const double R=sigma*sigma;
    const auto init=[&](){x=z;v=0.;pp=R;pv=0.;vv=velocity_sigma*velocity_sigma;valid=true;outliers=0;return x;};
    if(!valid||dt<0.||dt>.12)return init();
    const double p=x+v*dt,d2=dt*dt,d3=d2*dt,d4=d2*d2,q=accel*accel;
    const double a=pp+2.*dt*pv+d2*vv+q*d4*.25,b=pv+dt*vv+q*d3*.5,c=vv+q*d2;
    const double S=a+R,e=z-p;
    if(!std::isfinite(S)||S<=0.)return init();
    // A single large innovation is not evidence of relocation. Freeze the
    // last estimate; accept only three coherent observations of a new level.
    if(std::abs(e)>jump){
      if(outliers&&std::abs(z-pending)<=jump*.45)++outliers;else outliers=1;
      pending=z;
      if(outliers>=3)return init();
      return x;
    }
    outliers=0;
    // Moderate innovations increase process uncertainty for real motion.
    const double extra=std::max(0.,e*e-9.*S)*.35;
    const double A=a+extra,den=A+R,k=A/den,l=b/den;
    x=p+k*e;v+=l*e;
    pp=(1.-k)*(1.-k)*A+k*k*R;
    pv=(1.-k)*(b-l*A)+k*l*R;
    vv=c-2.*l*b+l*l*A+l*l*R;
    if(!std::isfinite(x)||!std::isfinite(v)||!std::isfinite(pp)||!std::isfinite(pv)||!std::isfinite(vv)||pp<0.||vv<0.)return init();
    // Never display a large lag behind a currently observed target.
    x=std::clamp(x,z-jump*.30,z+jump*.30);
    return x;
  }
};
struct DisplayCameraMotion {std::array<double,6> affine{{1.,0.,0.,0.,1.,0.}};bool valid=false;};
struct DisplayKeypoint {double x=0.,y=0.,confidence=0.;bool valid=false;};
struct DisplayBoxSample {
  std::array<double,4> box{};
  std::array<DisplayKeypoint,8> points{};
  int cls=-1; double score=0.;bool valid=false;
};
struct DisplayBoxResult {DisplayBoxSample sample;uint64_t id=0;bool continued=false;};
class PreviewDisplayKalman {
  struct Track {
    uint64_t id=0;DisplayBoxSample raw;int64_t stamp=0,state_stamp=0;
    std::array<DisplayKalmanAxis,4> box;
    std::array<std::array<DisplayKalmanAxis,2>,8> points;
    std::array<int64_t,8> point_stamp{};
  };
  std::vector<Track> last_;
  int64_t stamp_=0;uint64_t next_=0;
  static double iou(const std::array<double,4>& a,const std::array<double,4>& b){
    const double inter=std::max(0.,std::min(a[2],b[2])-std::max(a[0],b[0]))*
      std::max(0.,std::min(a[3],b[3])-std::max(a[1],b[1]));
    const double u=(a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-inter;
    return u>0.?inter/u:0.;
  }
  static bool valid(const DisplayBoxSample& s){
    return s.valid&&std::all_of(s.box.begin(),s.box.end(),[](double x){return std::isfinite(x);})&&
      s.box[2]-s.box[0]>=4.&&s.box[3]-s.box[1]>=4.;
  }
public:
  void reset(){last_.clear();stamp_=0;}
  std::vector<DisplayBoxResult> update(const std::vector<DisplayBoxSample>& samples,int64_t stamp,bool match_class=true,const DisplayCameraMotion& motion={}){
    std::vector<DisplayBoxResult> out(samples.size());
    for(size_t i=0;i<samples.size();++i)out[i].sample=samples[i];
    if(stamp<=0||samples.size()>100){reset();return out;}
    if(stamp<=stamp_||stamp-stamp_>350000000LL)reset();
    const int64_t previous_stamp=stamp_;
    const double frame_dt=previous_stamp>0&&stamp>previous_stamp?std::min(.12,(stamp-previous_stamp)*1e-9):0.;
    const bool motion_applied=motion.valid&&frame_dt>0.;
    stamp_=stamp;
    const auto transform_box=[&](const std::array<double,4>& b){
      double x0=1e9,y0=1e9,x1=-1e9,y1=-1e9;
      for(double x:{b[0],b[2]})for(double y:{b[1],b[3]}){
        const double u=motion.affine[0]*x+motion.affine[1]*y+motion.affine[2];
        const double v=motion.affine[3]*x+motion.affine[4]*y+motion.affine[5];
        x0=std::min(x0,u);y0=std::min(y0,v);x1=std::max(x1,u);y1=std::max(y1,v);
      }
      return std::array<double,4>{{x0,y0,x1,y1}};
    };
    const double camera_scale=motion_applied?std::sqrt(std::abs(motion.affine[0]*motion.affine[4]-motion.affine[1]*motion.affine[3])):1.;
    for(auto& t:last_){
      if(!motion_applied){t.state_stamp=0;continue;}
      if(t.state_stamp<=0||stamp-t.state_stamp>120000000LL){t.state_stamp=0;continue;}
      const double x=t.box[0].x,y=t.box[1].x,vx=t.box[0].v,vy=t.box[1].v;
      t.box[0].x=motion.affine[0]*x+motion.affine[1]*y+motion.affine[2];
      t.box[1].x=motion.affine[3]*x+motion.affine[4]*y+motion.affine[5];
      t.box[0].v=motion.affine[0]*vx+motion.affine[1]*vy;
      t.box[1].v=motion.affine[3]*vx+motion.affine[4]*vy;
      t.box[2].x*=camera_scale;t.box[3].x*=camera_scale;t.box[2].v*=camera_scale;t.box[3].v*=camera_scale;
      t.raw.box=transform_box(t.raw.box);
      for(size_t k=0;k<8;++k){
        const double ox=t.points[k][0].x,oy=t.points[k][1].x,ovx=t.points[k][0].v,ovy=t.points[k][1].v;
        t.points[k][0].x=motion.affine[0]*ox+motion.affine[1]*oy;t.points[k][1].x=motion.affine[3]*ox+motion.affine[4]*oy;
        t.points[k][0].v=motion.affine[0]*ovx+motion.affine[1]*ovy;t.points[k][1].v=motion.affine[3]*ovx+motion.affine[4]*ovy;
      }
      t.box[0].pp+=2.;t.box[1].pp+=2.;t.state_stamp=stamp;
    }
    std::vector<std::vector<double>> cost(samples.size(),std::vector<double>(last_.size(),1e6));
    for(size_t i=0;i<samples.size();++i)if(valid(samples[i]))
      for(size_t j=0;j<last_.size();++j){
        const auto& t=last_[j];const auto& s=samples[i];
        if(stamp-t.stamp>350000000LL)continue;
        if(match_class&&s.cls!=t.raw.cls)continue;
        const double age=std::min(.35,(stamp-t.stamp)*1e-9);
        const double dt=t.state_stamp>0?std::min(.35,(stamp-t.state_stamp)*1e-9):age;
        const double w=s.box[2]-s.box[0],h=s.box[3]-s.box[1];
        const double tw=t.raw.box[2]-t.raw.box[0],th=t.raw.box[3]-t.raw.box[1];
        const std::array<double,4> z{{(s.box[0]+s.box[2])*.5,(s.box[1]+s.box[3])*.5,w,h}};
        double d2=0.;std::array<double,4> pred{};
        for(int k=0;k<4;++k){
          const auto& f=t.box[k];pred[k]=f.x+f.v*dt;
          const double floor=std::max(8.,(k%2?th:tw)*(k<2?.13:.22));
          const double variance=std::max(0.,f.pp+2.*dt*f.pv+dt*dt*f.vv)+floor*floor+2500.*age*age;
          const double e=z[k]-pred[k];d2+=e*e/variance;
        }
        pred[2]=std::max(4.,pred[2]);pred[3]=std::max(4.,pred[3]);
        const std::array<double,4> pb{{pred[0]-pred[2]/2,pred[1]-pred[3]/2,pred[0]+pred[2]/2,pred[1]+pred[3]/2}};
        const double overlap=std::max(iou(s.box,t.raw.box),iou(s.box,pb));
        if(overlap<.15||(d2>13.28&&overlap<.55))continue;
        cost[i][j]=.75*(1.-overlap)+.25*std::min(d2/13.28,1.)+.12*dt/.35;
      }
    // Minimum-cost assignment alone breaks ties arbitrarily. When two old
    // tracks are nearly equally plausible for one observation, do not inherit
    // either display state (especially corner offsets from another cube).
    // This only affects the display filter, not physical CAD or task evidence.
    constexpr double ambiguity_margin=.05;
    for(auto& row:cost){
      double best=1.25,second=1.25;
      for(const double c:row){
        if(c<best){second=best;best=c;}
        else if(c<second)second=c;
      }
      if(second<1.25&&second-best<ambiguity_margin)
        std::fill(row.begin(),row.end(),1e6);
    }
    const auto assigned=previewAssignment(cost);
    std::vector<Track> next;next.reserve(samples.size());
    for(size_t i=0;i<samples.size();++i){
      const auto& s=samples[i];if(!valid(s))continue;
      Track t;const int j=assigned[i];
      const bool cont=j>=0;
      if(cont)t=last_[size_t(j)];else t.id=++next_;
      double dt=cont?(t.state_stamp>0?std::min(.10,(stamp-t.state_stamp)*1e-9):std::min(.13,(stamp-t.stamp)*1e-9)):0.;
      const double w=s.box[2]-s.box[0],h=s.box[3]-s.box[1];
      const double scale=std::max(w,h),jump=std::clamp(scale*.13,12.,60.);
      const double confidence=std::isfinite(s.score)?std::clamp(s.score,0.,1.):0.;
      const double sigma=3.+5.*(1.-confidence);
      // No unconditional reset on a large observation; each axis gates innovations.
      // Camera compensation already advances state_stamp to this frame.
      // A zero prediction interval still continues the last observation.
      auto& o=out[i];o.id=t.id;o.continued=cont&&stamp>t.stamp;
      const std::array<double,4> z{{(s.box[0]+s.box[2])*.5,(s.box[1]+s.box[3])*.5,w,h}};
      std::array<double,4> q{};
      for(size_t k=0;k<4;++k)q[k]=t.box[k].update(z[k],dt,sigma,k<2?100.:45.,65.,jump);
      q[2]=std::max(4.,q[2]);q[3]=std::max(4.,q[3]);
      o.sample.box={q[0]-q[2]*.5,q[1]-q[3]*.5,q[0]+q[2]*.5,q[1]+q[3]*.5};
      for(size_t k=0;k<8;++k){
        const auto& p=s.points[k];auto& a=t.points[k];
        if(!p.valid||!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.confidence)||p.confidence<.35){
          if(stamp-t.point_stamp[k]>300000000LL)a={};continue;
        }
        // Filter the local keypoint offset around the raw box center.
        // This shares fast box motion without averaging different IDs.
        const double noise=4.+10.*(1.-std::clamp(p.confidence,0.,1.));
        const double kpdt=cont&&t.point_stamp[k]>0?std::min(.10,(stamp-t.point_stamp[k])*1e-9):0.;
        t.point_stamp[k]=stamp;
        const double ox=a[0].update(p.x-z[0],kpdt,noise,100.,50.,jump);
        const double oy=a[1].update(p.y-z[1],kpdt,noise,100.,50.,jump);
        auto& v=o.sample.points[k];v.x=q[0]+ox;v.y=q[1]+oy;
        const double d=std::hypot(v.x-p.x,v.y-p.y);
        if(d>jump*.55){const double f=jump*.55/d;v.x=p.x+(v.x-p.x)*f;v.y=p.y+(v.y-p.y)*f;}
      }
      t.raw=s;t.stamp=stamp;t.state_stamp=stamp;next.push_back(std::move(t));
    }
    // Retain missed state for short reacquisition only. No ghost drawing.
    for(auto& t:last_)if(stamp-t.stamp<=300000000LL&&next.size()<100&&
      std::none_of(next.begin(),next.end(),[&](const auto& q){return q.id==t.id;}))
      next.push_back(std::move(t));
    last_=std::move(next);
    return out;
  }
};
} // namespace nvwa
