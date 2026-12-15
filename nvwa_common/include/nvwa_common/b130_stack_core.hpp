#pragma once
// Fixed-size two-layer current RGB-D fit; deliberately no ROS, Eigen or image
// dependencies. Input axes are orthonormal, columns in optical coordinates.
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>
#include <cstddef>
namespace nvwa { namespace b130_stack {
using V=std::array<double,3>; using Ax=std::array<V,3>;
constexpr double e=.35,h=.175;
inline double dot(V a,V b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
inline V add(V a,V b){return {a[0]+b[0],a[1]+b[1],a[2]+b[2]};}
inline V sub(V a,V b){return {a[0]-b[0],a[1]-b[1],a[2]-b[2]};}
inline V mul(V a,double t){return {a[0]*t,a[1]*t,a[2]*t};}
inline V local(V p,const Ax& a){return {dot(p,a[0]),dot(p,a[1]),dot(p,a[2])};}
inline V optical(V p,const Ax& a){return add(add(mul(a[0],p[0]),mul(a[1],p[1])),mul(a[2],p[2]));}
inline bool finite(V p){return std::all_of(p.begin(),p.end(),[](double a){return std::isfinite(a);});}
inline bool validAxes(const Ax& a){for(int i=0;i<3;++i){if(!finite(a[i])||std::abs(dot(a[i],a[i])-1.)>1e-5)return false;for(int j=0;j<i;++j)if(std::abs(dot(a[i],a[j]))>1e-5)return false;}return true;}
inline double q(std::vector<double> a,double t){if(a.empty())return 0.;size_t k=std::min(a.size()-1,size_t(t*(a.size()-1)));std::nth_element(a.begin(),a.begin()+k,a.end());return a[k];}
inline double first(V r,V c){double lo=0.,hi=INFINITY;for(int k=0;k<3;++k){if(std::abs(r[k])<1e-10){if(std::abs(c[k])>h)return INFINITY;continue;}double a=(c[k]-h)/r[k],b=(c[k]+h)/r[k];lo=std::max(lo,std::min(a,b));hi=std::min(hi,std::max(a,b));if(lo>hi)return INFINITY;}return lo>.15&&lo<=4.?lo:INFINITY;}
inline double shell(V p,V c){V a=sub(p,c);return std::max({std::abs(a[0]),std::abs(a[1]),std::abs(a[2])})-h;}
inline double robust(double x){x=std::abs(x);return x<.012?x*x/.024:std::min(.10,x-.006);}
struct Fit {bool valid=false;Ax axes{};std::array<V,2> c{};double height=0.,cost=INFINITY,contact=0.;const char* reason="NO_FIT";};
inline double contact(const std::array<V,2>& c){return std::max(0.,e-std::abs(c[0][0]-c[1][0]))*std::max(0.,e-std::abs(c[0][1]-c[1][1]))/(e*e);}
template<class Budget> Fit fit(const std::vector<V>& cloud,const Ax& axes,Budget budget){
  Fit f;f.axes=axes;if(cloud.size()<150||cloud.size()>1600||!validAxes(axes)){f.reason="INVALID_INPUT";return f;}
  std::vector<V> p;std::array<std::vector<double>,3> vals;std::vector<double> zz;
  for(V v:cloud){if(!finite(v)||v[2]<=.25||v[2]>4.)continue;zz.push_back(v[2]);}
  if(zz.size()<150)return f;
  const double zmed=q(zz,.5);
  for(V v:cloud){if(!finite(v)||v[2]<=.25||v[2]>4.||std::abs(v[2]-zmed)>.55)continue;V w=local(v,axes);p.push_back(w);for(int k=0;k<3;++k)vals[k].push_back(w[k]);}
  if(p.size()<150)return f;
  const double lo=q(vals[2],.015),hi=q(vals[2],.985);f.height=hi-lo;
  if(f.height<.595||f.height>.805){f.reason="HEIGHT";return f;}
  double base=(lo+hi-2*e)*.5;
  for(int j=0;j<2;++j){
    if(!budget()){f.reason="BUDGET";return f;}
    const double at=base+j*e;std::vector<V> part;std::array<std::vector<double>,2> xy;
    for(V w:p)if(w[2]>at+.018&&w[2]<at+e-.018){part.push_back(w);for(int k=0;k<2;++k)xy[k].push_back(w[k]);}
    if(part.size()<45){f.reason="LAYER_SUPPORT";return f;}
    std::array<std::array<double,3>,2> seeds{};for(int k=0;k<2;++k){double l=q(xy[k],.02),u=q(xy[k],.98);seeds[k]={l+h,u-h,(l+u)*.5};}
    auto ray_cost=[&](V c){double s=0.;for(V w:part){double z=optical(w,axes)[2];double d=first(mul(w,1./z),c);s+=std::isfinite(d)?std::min(.10,std::abs(d-z)):.10;}return s/part.size();};
    double best=INFINITY;V c{};
    for(double a:seeds[0])for(double b:seeds[1]){V cc{a,b,at+h};double s=ray_cost(cc);if(s<best){best=s;c=cc;}}
    // Refine the supported surface from a camera-facing seed. Each step is
    // bounded; never change layer size to fit a merged mask.
    auto cost=[&](V cc){double s=0.;for(V w:part)s+=robust(shell(w,cc));return s/part.size();};
    best=cost(c);
    for(double step:{.025,.0125,.00625,.003125})for(int k=0;k<2;++k){if(!budget()){f.reason="BUDGET";return f;}for(int sign:{-1,1}){V cc=c;cc[k]+=sign*step;double s=cost(cc);if(s<best){best=s;c=cc;}}}
    f.c[j]=c;
  }
  auto cost=[&](const std::array<V,2>& c){double sum=0.;for(V w:p){sum+=robust(std::min(std::abs(shell(w,c[0])),std::abs(shell(w,c[1]))));}return sum/p.size();};
  double best=cost(f.c);
  for(double step:{.0125,.00625,.003125})for(int k=0;k<5;++k){if(!budget()){f.reason="BUDGET";return f;}for(int sign:{-1,1}){auto c=f.c;if(k==4){c[0][2]+=sign*step;c[1][2]+=sign*step;}else c[k/2][k%2]+=sign*step;double s=cost(c);if(s<best){best=s;f.c=c;}}}
  f.cost=best;f.contact=contact(f.c);
  if(f.contact<.55){f.reason="CONTACT";return f;}f.valid=true;f.reason="PROPOSED";return f;
}
struct Ray{V direction;double z;bool mask,material;int x=0,y=0;};
struct Evidence {bool valid=false;double iou=0.,support=0.,free=1.,score=-INFINITY;std::array<int,2> count{};std::array<std::array<int,4>,2> pixel_box{{{{999999,999999,-1,-1}},{{999999,999999,-1,-1}}}};const char* reason="REJECTED";};
inline Evidence validate(const Fit& f,const std::vector<Ray>& rays){
  Evidence a;if(!f.valid||rays.size()<100||rays.size()>5000)return a;
  int inter=0,uni=0,obs=0,good=0,fr=0,vis=0;
  std::array<V,2> mn{{V{INFINITY,INFINITY,INFINITY},V{INFINITY,INFINITY,INFINITY}}},mx{{V{-INFINITY,-INFINITY,-INFINITY},V{-INFINITY,-INFINITY,-INFINITY}}};
  for(auto r:rays){if(!finite(r.direction))continue;V d=local(r.direction,f.axes);double t0=first(d,f.c[0]),t1=first(d,f.c[1]);int j=t0<=t1?0:1;double t=std::min(t0,t1);bool hit=std::isfinite(t);bool zvalid=std::isfinite(r.z)&&r.z>.25&&r.z<=4.;double band=zvalid?std::max(.024,2.5*std::clamp(.0032*r.z*r.z,.006,.024)):.024;bool occ=hit&&zvalid&&r.z<t-band;bool predicted=hit&&!occ;
    inter+=predicted&&r.mask;uni+=predicted||r.mask;obs+=r.mask&&zvalid;
    if(!predicted||!zvalid)continue;
    ++vis;if(r.z>t+band){++fr;continue;}if(!r.mask||!r.material)continue;
    ++good;++a.count[j];auto& b=a.pixel_box[j];b[0]=std::min(b[0],r.x);b[1]=std::min(b[1],r.y);b[2]=std::max(b[2],r.x);b[3]=std::max(b[3],r.y);V w=mul(d,r.z);for(int k=0;k<3;++k){mn[j][k]=std::min(mn[j][k],w[k]);mx[j][k]=std::max(mx[j][k],w[k]);}
  }
  a.iou=double(inter)/std::max(1,uni);a.support=double(good)/std::max(1,obs);a.free=double(fr)/std::max(1,vis);a.score=.55*a.iou+.45*a.support-2*a.free;
  bool spread=true;for(int j=0;j<2;++j){V span=sub(mx[j],mn[j]);std::sort(span.begin(),span.end());spread=spread&&a.count[j]>=25&&span[1]>.0875;}
  a.valid=a.iou>=.72&&a.support>=.68&&a.free<=.12&&spread; a.reason=a.valid?"CURRENT_TWO_LAYER":!spread?"LAYER_SUPPORT":a.iou<.72?"MASK_IOU":a.support<.68?"DEPTH_MATERIAL":"FREE_SPACE";return a;
}
}} // namespace

namespace nvwa { namespace b130_stack {
inline V cross(V a,V b){return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
inline V unit(V a){double n=std::sqrt(dot(a,a));return n>1e-9?mul(a,1./n):V{};}
inline V longAxis(const std::vector<V>& p,V up){V m{};for(auto x:p)m=add(m,x);m=mul(m,1./p.size());double c[3][3]{};for(auto x:p){V t=sub(x,m);for(int i=0;i<3;++i)for(int j=0;j<3;++j)c[i][j]+=t[i]*t[j];}V v=up;for(int it=0;it<15;++it){V w{};for(int i=0;i<3;++i)for(int j=0;j<3;++j)w[i]+=c[i][j]*v[j];v=unit(w);}return dot(v,up)<0.?mul(v,-1.):v;}
// Current plane normals and gravity are independent of FaceOutline. Include
// estimated up when the optical-level assumption differs from the scene.
inline std::vector<Ax> axesCandidates(const std::vector<V>& p,const std::vector<V>& normals,V up){
 std::vector<Ax> out;if(p.size()<150||normals.empty()||!finite(up))return out;up=unit(up);if(dot(up,up)<.99)return out;
 std::vector<V> ups;
 auto offer=[&](V z){z=unit(z);if(dot(z,up)<0.)z=mul(z,-1.);if(dot(z,up)<.90)return;for(V v:ups)if(dot(z,v)>.9998)return;ups.push_back(z);};
 for(size_t i=0;i<std::min<size_t>(normals.size(),3);++i)for(size_t j=i+1;j<std::min<size_t>(normals.size(),3);++j){V a=unit(normals[i]),b=unit(normals[j]);if(std::abs(dot(a,b))<.25)offer(cross(a,b));}
 offer(longAxis(p,up));offer(up);
 for(V z:ups){for(size_t i=0;i<std::min<size_t>(normals.size(),3);++i){V n=unit(normals[i]);V x=sub(n,mul(z,dot(n,z)));if(dot(x,x)<.64)continue;x=unit(x);V y=unit(cross(z,x));if(!validAxes({x,y,z}))continue;out.push_back({x,y,z});break;}}
 const size_t n=out.size();for(double angle:{-3.,3.,-6.,6.})for(size_t i=0;i<n;++i){Ax a=out[i];double r=angle*3.141592653589793/180.;V x=add(mul(a[0],std::cos(r)),mul(a[1],std::sin(r)));V y=cross(a[2],x);out.push_back({x,y,a[2]});}
 return out;
}
struct Solution{Fit fit;Evidence evidence;int tried=0;const char* reason="NO_AXES";};
// A measured consumer can reject an aggregate fit using its own observations.
struct AcceptAnyFit {bool operator()(const Fit&,const Evidence&)const{return true;}};
template<class Budget,class Accept=AcceptAnyFit>
Solution solveStack(const std::vector<V>& p,const std::vector<V>& normals,V up,
    const std::vector<Ray>& rays,Budget budget,int max_trials=8,Accept accept={}){
  Solution best;
  for(const Ax& a:axesCandidates(p,normals,up)){
    if(best.tried>=max_trials||!budget())break;
    ++best.tried;
    auto f=fit(p,a,budget);
    if(!f.valid){best.reason=f.reason;continue;}
    if(!budget())break;
    auto evidence=validate(f,rays);
    if(!budget())break;
    if(!evidence.valid){best.reason=evidence.reason;continue;}
    if(!accept(f,evidence)){best.reason="ADDITIONAL_EVIDENCE";continue;}
    best.fit=f;best.evidence=evidence;best.reason="CURRENT_TWO_LAYER";
    break;
  }
  if(!budget()){best.fit.valid=false;best.evidence.valid=false;best.reason="BUDGET";}
  return best;
}
}} // namespace
