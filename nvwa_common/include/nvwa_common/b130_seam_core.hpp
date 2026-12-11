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
struct Seam { bool valid=false; int offset=0,hits=0; double strength=0.,control=0.; };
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
