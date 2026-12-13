#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>
namespace nvwa { namespace b130_seam {
constexpr int stations=15, offsets=25;
struct Pixel { double luma=0.; bool valid=false; };
using Profile=std::array<std::array<Pixel,stations>,offsets>;
inline double quantile(std::vector<double> v,double q){
  if(v.empty())return 0.;const auto k=size_t(q*(v.size()-1));
  std::nth_element(v.begin(),v.begin()+k,v.end());return v[k];
}
struct Seam { bool valid=false; int offset=0,hits=0; double strength=0.,control=0.; bool band_step=false; };
// Search only a short band around the proposed interface, but require an
// observed coherent contrast step or dark groove and same-material/depth
// support on both sides. Off-band controls reject textured surfaces.
inline Seam findSeam(const Profile& p){
  Seam best;std::vector<double> controls;
  for(int k=1;k<24;++k)if(k<=4||k>=20)for(int i=0;i<stations;++i)
    if(p[k-1][i].valid&&p[k+1][i].valid)controls.push_back(std::abs(p[k+1][i].luma-p[k-1][i].luma));
  if(controls.size()<30)return best;
  best.control=quantile(controls,.5);
  for(int k=7;k<=17;++k)for(int mode=0;mode<3;++mode){
    std::vector<double> strength;int hits=0;
    for(int i=0;i<stations;++i){
      if(!p[k-3][i].valid||!p[k+3][i].valid)continue;
      const double d=p[k+1][i].luma-p[k-1][i].luma;
      const double v=mode==0?d:mode==1?-d:std::min(p[k-2][i].luma,p[k+2][i].luma)-p[k][i].luma;
      if(!std::isfinite(v))continue;
      strength.push_back(v);hits+=v>=(mode==2?5.:7.);
    }
    const double s=quantile(strength,.5);
    if(hits<9||s<std::max(6.,3.*best.control))continue;
    if(!best.valid||hits>best.hits||(hits==best.hits&&(s>best.strength||(s==best.strength&&std::abs(k-12)<std::abs(best.offset)))))
      best={true,k-12,hits,s,best.control};
  }
  return best;
}
// A distant interface can be spread over several pixels by resampling.
// Require a signed step at separated stations, a sharp central transition,
// and a quiet control band. All seven samples must have valid depth/material.
// This can support a partial face only after the metric extent test.
inline Seam findBandStep(const Profile& p){
  Seam best;
  std::vector<double> controls;
  for(int k=1;k<offsets-1;++k)for(int i=0;i<stations;++i){
    const auto& a=p[k-1][i];const auto& b=p[k+1][i];
    if(a.valid&&b.valid&&std::isfinite(a.luma)&&std::isfinite(b.luma))
      controls.push_back(std::abs(b.luma-a.luma));
  }
  if(controls.size()<120)return best;
  const double noise=quantile(controls,.5);
  for(int k=3;k<offsets-3;++k){
    std::array<int,2> hits{},groups{};
    std::array<std::vector<double>,2> steps;
    for(int i=0;i<stations;++i){
      bool valid=true;
      for(int j=-3;j<=3;++j)if(!p[k+j][i].valid||!std::isfinite(p[k+j][i].luma))valid=false;
      if(!valid)continue;
      const auto at=[&](int j){return p[k+j][i].luma;};
      const double step=.5*(at(3)+at(2)-at(-2)-at(-3));
      for(int dir=0;dir<2;++dir){
        const int sign=dir?-1:1;
        steps[dir].push_back(sign*step);
        if(sign*step<5.)continue;
        const double sharp=std::max({sign*(at(0)-at(-2)),sign*(at(1)-at(-1)),sign*(at(2)-at(0))});
        if(sharp<std::max(4.,2.*noise))continue;
        ++hits[dir];groups[dir]|=1<<(i/5);
      }
    }
    for(int dir=0;dir<2;++dir){
      if(hits[dir]<9||groups[dir]!=7)continue;
      const double strength=quantile(steps[dir],.5);
      if(strength<std::max(6.,3.*noise))continue;
      if(!best.valid||hits[dir]>best.hits||(hits[dir]==best.hits&&strength>best.strength))
        best={true,k-12,hits[dir],strength,noise,true};
    }
  }
  return best;
}
struct Extent { bool valid=false; int points=0; double width=0.,height=0.; };
// These are actual trimmed sample extents, not distances between nominal CAD
// corners. A measured seam is a prerequisite; the caller supplies independent
// points on its two sides. This supports PARTIAL only, never full CAD.
inline Extent extent(const std::vector<std::array<double,2>>& points){
  Extent r;std::vector<double> x,y;
  for(const auto& p:points)if(std::isfinite(p[0])&&std::isfinite(p[1])){x.push_back(p[0]);y.push_back(p[1]);}
  r.points=int(x.size());if(r.points<60)return r;
  r.width=quantile(x,.98)-quantile(x,.02);r.height=quantile(y,.98)-quantile(y,.02);
  r.valid=r.width>=.29&&r.width<=.40&&r.height>=.28&&r.height<=.40;
  return r;
}
}} // namespace
