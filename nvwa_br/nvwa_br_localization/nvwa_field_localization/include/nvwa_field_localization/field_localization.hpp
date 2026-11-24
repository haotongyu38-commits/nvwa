#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace nvwa::field {
// A C++17 two-dimensional local-to-map estimator. No Python and no map scan.
// This is a planar localization fallback, NOT a full 6DoF field SLAM estimator.
struct Vec2 {double x=0,y=0;};
struct SE2 {double x=0,y=0,yaw=0;};
struct PointMatch {Vec2 local,map;double sigma_m=.025;bool verified=true;};
// Line: n.x*x+n.y*y+d=0; signs of corresponding normals must match.
struct LineMatch {Vec2 local_normal,map_normal;double local_d=0,map_d=0;
 double sigma_m=.03,sigma_angle_rad=.06;bool verified=true;};
struct SolveResult {SE2 pose;int rank=0;double chi_square=INFINITY;
 std::size_t constraints=0;bool valid=false;std::string reason="UNINITIALIZED";
 std::array<double,9> information{};};
inline double wrap(double a){return std::atan2(std::sin(a),std::cos(a));}
inline Vec2 rotate(SE2 p,Vec2 v){
 double c=std::cos(p.yaw),s=std::sin(p.yaw);
 return {c*v.x-s*v.y,s*v.x+c*v.y};
}
inline Vec2 transform(SE2 p,Vec2 v){
 Vec2 r=rotate(p,v);return {r.x+p.x,r.y+p.y};
}
inline double length(Vec2 v){return std::hypot(v.x,v.y);}
inline int rank3(const double H[3][3],double relative_threshold=1e-7){
 double a[3][3];double diagonal=0;
 for(int i=0;i<3;++i){
  for(int j=0;j<3;++j)a[i][j]=H[i][j];
  diagonal=std::max(diagonal,std::abs(H[i][i]));
 }
 if(diagonal<=0)return 0;
 int rank=0;
 for(int col=0;col<3;++col){
  int best=rank;double magnitude=0;
  for(int row=rank;row<3;++row){
   double v=std::abs(a[row][col]);
   if(v>magnitude){magnitude=v;best=row;}
  }
  if(magnitude<relative_threshold*diagonal)continue;
  for(int j=0;j<3;++j)std::swap(a[rank][j],a[best][j]);
  double pivot=a[rank][col];
  for(int row=rank+1;row<3;++row){
   double scale=a[row][col]/pivot;
   for(int j=col;j<3;++j)a[row][j]-=scale*a[rank][j];
  }
  ++rank;
 }
 return rank;
}
inline std::optional<std::array<double,3>> solve3(const double H[3][3],const double b[3]){
 double a[3][4];
 for(int i=0;i<3;++i){
  for(int j=0;j<3;++j)a[i][j]=H[i][j];
  a[i][3]=b[i];
 }
 for(int i=0;i<3;++i){
  int pivot=i;
  for(int k=i+1;k<3;++k)if(std::abs(a[k][i])>std::abs(a[pivot][i]))pivot=k;
  if(std::abs(a[pivot][i])<1e-12)return std::nullopt;
  for(int j=i;j<4;++j)std::swap(a[pivot][j],a[i][j]);
  double denom=a[i][i];
  for(int j=i;j<4;++j)a[i][j]/=denom;
  for(int k=0;k<3;++k)if(k!=i){
   double q=a[k][i];
   for(int j=i;j<4;++j)a[k][j]-=q*a[i][j];
  }
 }
 return std::array<double,3>{a[0][3],a[1][3],a[2][3]};
}
inline void addResidual(double H[3][3],double gradient[3],double&chi,
 double residual,const std::array<double,3>&J,double sigma){
 if(!(sigma>0)||!std::isfinite(residual))throw std::invalid_argument("invalid observation");
 double u=residual/sigma,weight=(std::abs(u)<=3)?1.0:3.0/std::abs(u);
 chi+=weight*u*u;
 for(int i=0;i<3;++i){
  gradient[i]+=weight*J[i]*u/sigma;
  for(int j=0;j<3;++j)H[i][j]+=weight*J[i]*J[j]/(sigma*sigma);
 }
}
inline SolveResult solveFieldPose(const std::vector<PointMatch>&points,
 const std::vector<LineMatch>&lines,SE2 prior,int max_iterations=20,
 double max_chi_per_constraint=16.0){
 SolveResult out;out.pose=prior;
 if(max_iterations<1){out.reason="BAD_ITERATIONS";return out;}
 for(const auto&m:points)if(m.verified&&!(m.sigma_m>0)){
  out.reason="BAD_POINT_SIGMA";return out;
 }
 for(const auto&m:lines)if(m.verified&&(!(m.sigma_m>0)||!(m.sigma_angle_rad>0))){
  out.reason="BAD_LINE_SIGMA";return out;
 }
 for(int iteration=0;iteration<max_iterations;++iteration){
  double H[3][3]{},g[3]{},chi=0;
  std::size_t constraints=0;
  auto add=[&](double residual,std::array<double,3> J,double sigma){
   addResidual(H,g,chi,residual,J,sigma);++constraints;
  };
  const double c=std::cos(out.pose.yaw),s=std::sin(out.pose.yaw);
  for(const auto&m:points)if(m.verified){
   Vec2 p=transform(out.pose,m.local);
   add(p.x-m.map.x,{1,0,-s*m.local.x-c*m.local.y},m.sigma_m);
   add(p.y-m.map.y,{0,1,c*m.local.x-s*m.local.y},m.sigma_m);
  }
  for(const auto&m:lines)if(m.verified){
   double nl=length(m.local_normal),nm=length(m.map_normal);
   if(nl<1e-8||nm<1e-8){out.reason="DEGENERATE_LINE";return out;}
   Vec2 local{m.local_normal.x/nl,m.local_normal.y/nl};
   Vec2 map{m.map_normal.x/nm,m.map_normal.y/nm};
   Vec2 n=rotate(out.pose,local);
   double angle=wrap(std::atan2(n.y,n.x)-std::atan2(map.y,map.x));
   add(angle,{0,0,1},m.sigma_angle_rad);
   double d_local=m.local_d/nl,d_map=m.map_d/nm;
   double offset=d_local-(n.x*out.pose.x+n.y*out.pose.y)-d_map;
   double dtheta=-(-n.y*out.pose.x+n.x*out.pose.y);
   add(offset,{-n.x,-n.y,dtheta},m.sigma_m);
  }
  out.rank=rank3(H);out.constraints=constraints;out.chi_square=chi;
  if(out.rank<3){out.reason="PARTIALLY_OBSERVABLE";return out;}
  for(int k=0;k<3;++k){
   out.information[3*k]=H[k][0];
   out.information[3*k+1]=H[k][1];
   out.information[3*k+2]=H[k][2];
   H[k][k]+=1e-6;
  }
  double rhs[3]={-g[0],-g[1],-g[2]};
  auto delta=solve3(H,rhs);
  if(!delta){out.reason="SINGULAR";return out;}
  double scale=1.;
  scale=std::min(scale,.20/std::max(std::hypot((*delta)[0],(*delta)[1]),1e-9));
  scale=std::min(scale,.20/std::max(std::abs((*delta)[2]),1e-9));
  out.pose.x+=scale*(*delta)[0];
  out.pose.y+=scale*(*delta)[1];
  out.pose.yaw=wrap(out.pose.yaw+scale*(*delta)[2]);
  if(std::hypot((*delta)[0],(*delta)[1])<1e-6&&std::abs((*delta)[2])<1e-6)break;
 }
 // Re-evaluate final residuals; never report confidence based on stale iteration.
 double error=0;std::size_t count=0;
 for(const auto&m:points)if(m.verified){
  auto p=transform(out.pose,m.local);
  error+=std::pow((p.x-m.map.x)/m.sigma_m,2)+std::pow((p.y-m.map.y)/m.sigma_m,2);
  count+=2;
 }
 for(const auto&m:lines)if(m.verified){
  double nl=length(m.local_normal),nm=length(m.map_normal);
  Vec2 n=rotate(out.pose,{m.local_normal.x/nl,m.local_normal.y/nl});
  double angle=wrap(std::atan2(n.y,n.x)-std::atan2(m.map_normal.y,m.map_normal.x));
  double offset=m.local_d/nl-n.x*out.pose.x-n.y*out.pose.y-m.map_d/nm;
  error+=std::pow(angle/m.sigma_angle_rad,2)+std::pow(offset/m.sigma_m,2);
  count+=2;
 }
 out.chi_square=error;out.constraints=count;
 out.valid=count>=3&&error/std::max<std::size_t>(count,1)<=max_chi_per_constraint;
 out.reason=out.valid?"VALID":"INCONSISTENT_FEATURES";
 return out;
}
} // namespace nvwa::field::field
