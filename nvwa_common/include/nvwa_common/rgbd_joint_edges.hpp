#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <vector>
namespace nvwa {
struct JointEdgePoint {double x=0.,y=0.;};
inline JointEdgePoint operator+(JointEdgePoint a,JointEdgePoint b){return {a.x+b.x,a.y+b.y};}
inline JointEdgePoint operator-(JointEdgePoint a,JointEdgePoint b){return {a.x-b.x,a.y-b.y};}
inline JointEdgePoint operator*(JointEdgePoint a,double s){return {a.x*s,a.y*s};}
inline double jointDot(JointEdgePoint a,JointEdgePoint b){return a.x*b.x+a.y*b.y;}
inline double jointCross(JointEdgePoint a,JointEdgePoint b){return a.x*b.y-a.y*b.x;}
inline double jointNorm(JointEdgePoint a){return std::hypot(a.x,a.y);}
inline bool jointFinite(JointEdgePoint a){return std::isfinite(a.x)&&std::isfinite(a.y);}
struct JointEdgeAudit {
  std::array<std::string,4> side{{"NOT_RUN","NOT_RUN","NOT_RUN","NOT_RUN"}};
  int found=0;
  size_t gradient_peaks=0,boundary_peaks=0;
  double rms_px=-1.;
};
struct JointLine {JointEdgePoint p,t;double rms=0.;};
inline bool fitJointLine(const std::vector<JointEdgePoint>& points,JointEdgePoint seed_t,JointLine& line){
  if(points.size()<18)return false;
  int best=0;double best_sum=std::numeric_limits<double>::infinity();JointLine proposal;
  for(size_t i=0;i<points.size();++i)for(size_t j=i+1;j<points.size();++j){
    auto d=points[j]-points[i];const double len=jointNorm(d);if(len<12.)continue;d=d*(1./len);
    if(jointDot(d,seed_t)<0.)d=d*(-1.);
    if(jointDot(d,seed_t)<.96)continue;
    int count=0;double sum=0.;
    for(auto p:points){const double r=jointCross(d,p-points[i]);if(std::abs(r)<=1.25){++count;sum+=r*r;}}
    if(count>best||(count==best&&sum<best_sum)){best=count;best_sum=sum;proposal={points[i],d,0.};}
  }
  if(best<18)return false;
  JointEdgePoint mean{};int n=0;
  for(auto p:points)if(std::abs(jointCross(proposal.t,p-proposal.p))<=1.25){mean=mean+p;++n;}
  mean=mean*(1./n);double xx=0.,xy=0.,yy=0.;
  for(auto p:points)if(std::abs(jointCross(proposal.t,p-proposal.p))<=1.25){auto d=p-mean;xx+=d.x*d.x;xy+=d.x*d.y;yy+=d.y*d.y;}
  const double theta=.5*std::atan2(2.*xy,xx-yy);JointEdgePoint t{std::cos(theta),std::sin(theta)};
  if(jointDot(t,seed_t)<0.)t=t*(-1.);
  if(jointDot(t,seed_t)<.96)return false;
  n=0;double sum=0.;
  for(auto p:points){const double r=jointCross(t,p-mean);if(std::abs(r)<=1.25){++n;sum+=r*r;}}
  if(n<18||std::sqrt(sum/n)>.85)return false;
  line={mean,t,std::sqrt(sum/n)};return true;
}
// Gradient, physical boundary, and rectification are supplied by the caller.
// Search each side independently; four measured lines are mandatory.
template<class Gradient,class Boundary,class Rectify,class Unrectify,class Budget>
inline bool fitJointRgbdQuad(const std::array<JointEdgePoint,4>& seed,int radius,
    Gradient gradient,Boundary boundary,Rectify rectify,Unrectify unrectify,Budget budget,
    std::array<JointEdgePoint,4>& result,JointEdgeAudit& audit){
  radius=std::clamp(radius,12,40);
  JointEdgePoint center{};for(auto p:seed)center=center+p*.25;
  std::array<JointLine,4> lines{};double rms2=0.;
  for(int side=0;side<4;++side){
    if(!budget()){audit.side[side]="TIME_BUDGET";return false;}
    const auto a=seed[side],b=seed[(side+1)%4],delta=b-a;const double len=jointNorm(delta);
    if(!jointFinite(a)||!jointFinite(b)||len<24.){audit.side[side]="RANGE_TOO_SHORT";continue;}
    const auto tangent=delta*(1./len);JointEdgePoint out{-tangent.y,tangent.x};
    if(jointDot(out,center-(a+b)*.5)>0.)out=out*(-1.);
    const auto ra=rectify(a),rb=rectify(b);const double rlen=jointNorm(rb-ra);
    if(!jointFinite(ra)||!jointFinite(rb)||rlen<24.){audit.side[side]="NO_PLANE_INTERSECT";continue;}
    std::vector<JointEdgePoint> hits;int low=0,range=0,ambiguous=0,physical=0,roi=0;
    for(int j=0;j<24;++j){
      if(!budget()){audit.side[side]="TIME_BUDGET";return false;}
      const auto mid=a+delta*(.12+.76*j/23.);
      std::array<double,81> g{};int valid=0;
      for(int k=-radius;k<=radius;++k){g[k+radius]=gradient(mid+out*double(k),out);valid+=g[k+radius]>=0.;}
      if(valid<5){++roi;continue;}
      double strongest=0.;for(int k=0;k<=2*radius;++k)strongest=std::max(strongest,g[k]);
      if(strongest<24.){++low;continue;}
      struct Peak{double value,shift;};std::vector<Peak> peaks;
      // Merge flat peaks; their midpoint avoids a one-pixel left bias.
      for(int k=1;k<2*radius;){
        int end=k;while(end+1<2*radius&&std::abs(g[end+1]-g[k])<1e-7)++end;
        if(g[k]>=24.&&g[k]>g[k-1]&&g[end]>g[end+1]&&g[k-1]>=0.&&g[end+1]>=0.){
          double sub=0.;if(k==end){const double den=g[k-1]-2.*g[k]+g[k+1];if(den<-1e-7)sub=std::clamp(.5*(g[k-1]-g[k+1])/den,-.5,.5);}
          peaks.push_back({g[k],.5*(k+end)-radius+sub});
        }
        k=end+1;
      }
      if(peaks.empty()){++range;continue;}
      std::sort(peaks.begin(),peaks.end(),[](const auto& x,const auto& y){return x.value>y.value;});
      // Geometry is evaluated before the ambiguity test. Same-plane color
      // seams never compete with a verified physical boundary.
      std::vector<Peak> accepted;
      for(size_t k=0;k<std::min<size_t>(peaks.size(),8);++k){
        const auto& p=peaks[k];++audit.gradient_peaks;
        if(boundary(mid+out*p.shift,out)){accepted.push_back(p);++audit.boundary_peaks;}
      }
      if(accepted.empty()){++physical;continue;}
      bool competing=false;
      for(size_t k=1;k<accepted.size();++k)if(std::abs(accepted[k].shift-accepted[0].shift)>2.&&accepted[k].value>.8*accepted[0].value)competing=true;
      if(competing){++ambiguous;continue;}
      const auto p=rectify(mid+out*accepted[0].shift);if(jointFinite(p))hits.push_back(p);else ++physical;
    }
    if(hits.size()<18){
      const int maxfail=std::max({low,range,ambiguous,physical,roi});
      audit.side[side]=maxfail==roi?"OUT_OF_ROI":maxfail==physical?"NO_PHYSICAL_BOUNDARY":maxfail==ambiguous?"TWO_PEAKS":maxfail==low?"LOW_CONTRAST":"RANGE_TOO_SHORT";
      continue;
    }
    if(!fitJointLine(hits,(rb-ra)*(1./rlen),lines[side])){audit.side[side]="LINE_FIT_RMS";continue;}
    audit.side[side]="OK";++audit.found;rms2+=lines[side].rms*lines[side].rms;
  }
  if(audit.found!=4)return false;
  audit.rms_px=std::sqrt(rms2/4.);
  for(int i=0;i<4;++i){
    const auto& prev=lines[(i+3)%4];const auto& cur=lines[i];const double den=jointCross(prev.t,cur.t);
    if(std::abs(den)<.30){audit.side[i]="NO_PLANE_INTERSECT";return false;}
    const auto p=prev.p+prev.t*(jointCross(cur.p-prev.p,cur.t)/den);
    result[i]=unrectify(p);
    if(!jointFinite(result[i])||jointNorm(result[i]-seed[i])>2.*radius+4.){audit.side[i]="OUT_OF_ROI";return false;}
  }
  return true;
}
} // namespace nvwa
