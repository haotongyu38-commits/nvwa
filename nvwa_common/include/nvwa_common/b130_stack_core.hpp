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
struct Fit {
  bool valid=false;
  Ax axes{};
  std::array<V,2> c{};
  double height=0.,cost=INFINITY,contact=0.;
  const char* reason="NO_FIT";
  Ax upper_axes{};
  bool separate=false;
  const Ax& frame(int j)const{return separate&&j==1?upper_axes:axes;}
};
inline double contact(const std::array<V,2>& c){return std::max(0.,e-std::abs(c[0][0]-c[1][0]))*std::max(0.,e-std::abs(c[0][1]-c[1][1]))/(e*e);}
// Labels are optional. A separately segmented pair can constrain the fit to
// its measured layers. The material/merged-mask fit still partitions by height.
template<class Budget> Fit fit(const std::vector<V>& cloud,const Ax& axes,Budget budget,
    const std::vector<unsigned char>& labels={},const Ax* upper=nullptr){
  Fit f;f.axes=axes;
  if(cloud.size()<150||cloud.size()>1600||!validAxes(axes)||
     (!labels.empty()&&labels.size()!=cloud.size())){f.reason="INVALID_INPUT";return f;}
  if(upper){
    if(labels.size()!=cloud.size()||!validAxes(*upper)||dot((*upper)[2],axes[2])<.999999||
       std::any_of(labels.begin(),labels.end(),[](auto k){return k>1;}))return f;
    f.upper_axes=*upper;f.separate=true;
  }
  struct Point {V position;V ray;double depth;unsigned char layer;};
  std::vector<Point> points;
  std::vector<double> zz,heights;
  std::array<std::vector<double>,2> layer_heights;
  for(V v:cloud)if(finite(v)&&v[2]>.25&&v[2]<=4.)zz.push_back(v[2]);
  if(zz.size()<150)return f;
  const double zmed=q(zz,.5);
  for(size_t i=0;i<cloud.size();++i){
    const V v=cloud[i];
    if(!finite(v)||v[2]<=.25||v[2]>4.||std::abs(v[2]-zmed)>.55)continue;
    const V w=local(v,f.frame(labels.empty()?0:labels[i]));
    const unsigned char layer=labels.empty()?2:labels[i];
    points.push_back({w,mul(w,1./v[2]),v[2],layer});
    heights.push_back(w[2]);
    if(layer<2)layer_heights[layer].push_back(w[2]);
  }
  if(points.size()<150)return f;
  const double lo=q(heights,.015),hi=q(heights,.985);f.height=hi-lo;
  if(f.height<.595||f.height>.805){f.reason="HEIGHT";return f;}
  double base=(lo+hi-2*e)*.5;
  if(!labels.empty()){
    if(layer_heights[0].size()<45||layer_heights[1].size()<45){f.reason="LAYER_SUPPORT";return f;}
    // Use both observed layer extents as well as the ends of the stack.
    // This keeps the proposed interface near both masks when viewed obliquely.
    const double lower_top=q(layer_heights[0],.985);
    const double upper_bottom=q(layer_heights[1],.015);
    base=.5*(base+std::clamp(.5*(lower_top+upper_bottom)-e,base-.035,base+.035));
  }
  for(int j=0;j<2;++j){
    if(!budget()){f.reason="BUDGET";return f;}
    const double at=base+j*e;
    std::vector<const Point*> part;
    std::array<std::vector<double>,2> xy;
    for(const auto& p:points){
      const auto& w=p.position;
      if((p.layer<2&&p.layer!=j)||w[2]<=at+.018||w[2]>=at+e-.018)continue;
      part.push_back(&p);
      for(int k=0;k<2;++k)xy[k].push_back(w[k]);
    }
    if(part.size()<45){f.reason="LAYER_SUPPORT";return f;}
    std::array<std::array<double,3>,2> seeds{};
    for(int k=0;k<2;++k){const double l=q(xy[k],.02),u=q(xy[k],.98);seeds[k]={l+h,u-h,(l+u)*.5};}
    const auto ray_cost=[&](V c){
      double s=0.;
      for(const auto* p:part){
        const double d=first(p->ray,c);
        s+=std::isfinite(d)?std::min(.10,std::abs(d-p->depth)):.10;
      }
      return s/part.size();
    };
    double best=INFINITY;V c{};
    for(double a:seeds[0])for(double b:seeds[1]){
      const V cc{a,b,at+h};const double s=ray_cost(cc);
      if(s<best){best=s;c=cc;}
    }
    const auto cost=[&](V cc){
      double s=0.;for(const auto* p:part)s+=robust(shell(p->position,cc));return s/part.size();
    };
    best=cost(c);
    for(double step:{.025,.0125,.00625,.003125})for(int k=0;k<2;++k){
      if(!budget()){f.reason="BUDGET";return f;}
      for(int sign:{-1,1}){V cc=c;cc[k]+=sign*step;const double s=cost(cc);if(s<best){best=s;c=cc;}}
    }
    f.c[j]=c;
  }
  // With two disjoint labels, translating one layer cannot change the
  // other layer's loss. Cache the unaffected term for each x/y trial.
  std::array<std::vector<const Point*>,2> layer_points;
  const bool fully_labelled=!labels.empty()&&std::all_of(points.begin(),points.end(),
    [](const Point& p){return p.layer<2;});
  if(fully_labelled)for(const auto& p:points)layer_points[p.layer].push_back(&p);
  const auto layer_cost=[&](int layer,V center){
    double sum=0.;
    for(const auto* p:layer_points[layer])sum+=robust(shell(p->position,center));
    return sum;
  };
  const auto cost=[&](const std::array<V,2>& c){
    if(fully_labelled)return (layer_cost(0,c[0])+layer_cost(1,c[1]))/points.size();
    double sum=0.;
    for(const auto& p:points){
      if(p.layer<2)sum+=robust(shell(p.position,c[p.layer]));
      else sum+=robust(std::min(std::abs(shell(p.position,c[0])),std::abs(shell(p.position,c[1]))));
    }
    return sum/points.size();
  };
  double best=cost(f.c);
  for(double step:{.0125,.00625,.003125})for(int k=0;k<5;++k){
    if(!budget()){f.reason="BUDGET";return f;}
    const int layer=k/2;
    const double fixed=fully_labelled&&k<4?layer_cost(1-layer,f.c[1-layer]):0.;
    for(int sign:{-1,1}){
      auto c=f.c;
      if(k==4){c[0][2]+=sign*step;c[1][2]+=sign*step;}
      else c[layer][k%2]+=sign*step;
      const double s=fully_labelled&&k<4?(layer_cost(layer,c[layer])+fixed)/points.size():cost(c);
      if(s<best){best=s;f.c=c;}
    }
  }
  f.cost=best;auto aligned=f.c;
  if(upper)aligned[1]=local(optical(f.c[1],*upper),axes);
  f.contact=contact(aligned);
  if(f.contact<.55){f.reason="CONTACT";return f;}
  f.valid=true;f.reason="PROPOSED";return f;
}
struct Ray{V direction;double z;bool mask,material;int x=0,y=0;};
struct Evidence {bool valid=false;double iou=0.,support=0.,free=1.,score=-INFINITY;std::array<int,2> count{};std::array<std::array<int,4>,2> pixel_box{{{{999999,999999,-1,-1}},{{999999,999999,-1,-1}}}};const char* reason="REJECTED";};
// For rays with z=1, an oriented box with all vertices in front of the
// camera can only be hit inside its normalised projection rectangle.
struct RayBounds {
  V low{INFINITY,INFINITY,0.},high{-INFINITY,-INFINITY,0.};
  bool usable=false;

  bool contains(V ray) const {
    return !usable||ray[2]!=1.||
      (ray[0]>=low[0]&&ray[0]<=high[0]&&ray[1]>=low[1]&&ray[1]<=high[1]);
  }
};

inline RayBounds rayBounds(const Ax& axes,V center){
  RayBounds bounds;
  for(double x:{-h,h})for(double y:{-h,h})for(double z:{-h,h}){
    const auto p=optical(add(center,{x,y,z}),axes);
    if(!finite(p)||p[2]<=.15)return {};
    for(int axis=0;axis<2;++axis){
      const double coord=p[axis]/p[2];
      bounds.low[axis]=std::min(bounds.low[axis],coord-1e-10);
      bounds.high[axis]=std::max(bounds.high[axis],coord+1e-10);
    }
  }
  bounds.usable=true;
  return bounds;
}

inline Evidence validate(const Fit& f,const std::vector<Ray>& rays){
  Evidence a;if(!f.valid||rays.size()<100||rays.size()>5000)return a;
  int inter=0,uni=0,obs=0,good=0,fr=0,vis=0;
  std::array<V,2> mn{{V{INFINITY,INFINITY,INFINITY},V{INFINITY,INFINITY,INFINITY}}},mx{{V{-INFINITY,-INFINITY,-INFINITY},V{-INFINITY,-INFINITY,-INFINITY}}};
  const auto lower_bounds=rayBounds(f.axes,f.c[0]);
  const auto upper_bounds=rayBounds(f.frame(1),f.c[1]);
  for(const auto& r:rays){
    if(!finite(r.direction))continue;
    const bool lower_candidate=lower_bounds.contains(r.direction);
    const bool upper_candidate=upper_bounds.contains(r.direction);
    const bool zvalid=std::isfinite(r.z)&&r.z>.25&&r.z<=4.;
    obs+=r.mask&&zvalid;
    if(!lower_candidate&&!upper_candidate){
      uni+=r.mask;
      continue;
    }

    const V d=lower_candidate||!f.separate?local(r.direction,f.axes):V{};
    const V du=f.separate&&upper_candidate?local(r.direction,f.upper_axes):d;
    const double t0=lower_candidate?first(d,f.c[0]):INFINITY;
    const double t1=upper_candidate?first(du,f.c[1]):INFINITY;
    const int j=t0<=t1?0:1;
    const double t=std::min(t0,t1);
    const double band=zvalid?std::max(.024,2.5*std::clamp(.0032*r.z*r.z,.006,.024)):.024;
    const bool hit=std::isfinite(t);
    const bool occ=hit&&zvalid&&r.z<t-band;
    const bool predicted=hit&&!occ;
    inter+=predicted&&r.mask;
    uni+=predicted||r.mask;
    if(!predicted||!zvalid)continue;
    ++vis;
    if(r.z>t+band){++fr;continue;}
    if(!r.mask||!r.material)continue;
    ++good;++a.count[j];
    auto& b=a.pixel_box[j];
    b[0]=std::min(b[0],r.x);b[1]=std::min(b[1],r.y);
    b[2]=std::max(b[2],r.x);b[3]=std::max(b[3],r.y);
    const V w=mul(j?du:d,r.z);
    for(int k=0;k<3;++k){
      mn[j][k]=std::min(mn[j][k],w[k]);mx[j][k]=std::max(mx[j][k],w[k]);
    }
  }
  a.iou=double(inter)/std::max(1,uni);a.support=double(good)/std::max(1,obs);a.free=double(fr)/std::max(1,vis);a.score=.55*a.iou+.45*a.support-2*a.free;
  bool spread=true;for(int j=0;j<2;++j){V span=sub(mx[j],mn[j]);std::sort(span.begin(),span.end());spread=spread&&a.count[j]>=25&&span[1]>.0875;}
  a.valid=a.iou>=.72&&a.support>=.68&&a.free<=.12&&spread; a.reason=a.valid?"CURRENT_TWO_LAYER":!spread?"LAYER_SUPPORT":a.iou<.72?"MASK_IOU":a.support<.68?"DEPTH_MATERIAL":"FREE_SPACE";return a;
}
}} // namespace

namespace nvwa { namespace b130_stack {
inline V cross(V a,V b){return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
inline V unit(V a){double n=std::sqrt(dot(a,a));return n>1e-9?mul(a,1./n):V{};}
// Register the lower layer to its own training rays. The measured middle
// cube supplies the contact plane and orientation, and stays fixed.
template<class Budget>
Fit fitBelowAnchor(const std::vector<V>& lower,const Ax& axes,V upper_center,Budget budget){
  Fit result;
  if(lower.size()<80||lower.size()>1600||!validAxes(axes)||!finite(upper_center)||!budget())return result;
  result.axes=axes;
  result.c[1]=local(upper_center,axes);
  const V predicted=sub(result.c[1],{0.,0.,e});
  struct TrainingRay {V direction;double depth;};
  std::vector<TrainingRay> rays;
  const size_t stride=(lower.size()+319)/320;
  for(size_t i=0;i<lower.size();i+=stride){
    const V p=lower[i];
    if(finite(p)&&p[2]>.25&&p[2]<=4.)rays.push_back({local(mul(p,1./p[2]),axes),p[2]});
  }
  if(rays.size()<60)return result;
  V best_center=predicted;
  double best=INFINITY;
  const auto try_offset=[&](V offset){
    const V center=add(predicted,offset);
    if(std::hypot(offset[0],offset[1])>.085||std::abs(offset[2])>.020||
       contact({center,result.c[1]})<.65)return;
    double sum=0.;
    for(const auto& r:rays){
      const double front=first(r.direction,center);
      sum+=std::isfinite(front)?std::min(.11,std::abs(front-r.depth)):.11;
    }
    const double cost=sum/rays.size()+.025*std::sqrt(dot(offset,offset));
    if(cost<best){best=cost;best_center=center;}
  };
  try_offset({});
  for(double x:{-.036,0.,.036})for(double y:{-.036,0.,.036}){
    if(!budget())return result;
    try_offset({x,y,0.});
  }
  for(double step:{.018,.009,.0045})for(int axis=0;axis<3;++axis){
    if(!budget())return result;
    const V offset=sub(best_center,predicted);
    for(int sign:{-1,1}){
      V candidate=offset;
      candidate[axis]+=sign*step;
      try_offset(candidate);
    }
  }
  if(best>.055||!budget())return result;
  result.c[0]=best_center;
  result.cost=best;
  result.valid=true;
  result.reason="CURRENT_ANCHORED_LOWER";
  return result;
}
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
// Estimate yaw independently from each labelled training surface. Keep the
// common vertical and never use withheld samples to optimise either angle.
template<class Budget>
inline bool layerAxes(const std::vector<V>& points,const std::vector<unsigned char>& labels,
                      V up,Budget budget,std::array<Ax,2>& result,bool refine=false){
  if(points.size()!=labels.size()||points.size()<150||!finite(up))return false;
  up=unit(up);
  const V x=unit(cross({0,0,1},up)),y=cross(up,x);
  if(!validAxes({x,y,up}))return false;
  for(int j=0;j<2;++j){
    std::vector<V> cloud;
    for(size_t i=0;i<points.size();++i)
      if(labels[i]==j&&finite(points[i])&&points[i][2]>.25&&points[i][2]<=4.)cloud.push_back(points[i]);
    if(cloud.size()<45)return false;
    double best=INFINITY;
    int best_degree=0;
    // Coarse-to-fine search uses the same labelled training surface.
    // Snapshot each stage's centre so the refinement window cannot drift.
    for(int stage=0;stage<(refine?2:1);++stage){
      const int begin=stage==0 ? -45 : best_degree-4;
      const int end=stage==0 ? 45 : best_degree+5;
      const int step=stage==0 ? 5 : 1;
      for(int degree=begin;degree<end;degree+=step){
        if(!budget())return false;
        const double a=degree*.017453292519943295;
        const V u=add(mul(x,std::cos(a)),mul(y,std::sin(a)));
        const Ax axes{u,cross(up,u),up};
        std::array<std::vector<double>,2> coords;
        const size_t stride=(cloud.size()+159)/160;
        for(size_t i=0;i<cloud.size();i+=stride)
          for(int k=0;k<2;++k)coords[k].push_back(dot(cloud[i],axes[k]));
        V center{};
        for(int k=0;k<2;++k){
          const double low=q(coords[k],.06),high=q(coords[k],.94);
          center[k]=std::abs(low)<std::abs(high)?low+h:high-h;
        }
        double cost=0.;
        for(size_t i=0;i<coords[0].size();++i){
          const double dx=std::abs(coords[0][i]-center[0]),dy=std::abs(coords[1][i]-center[1]);
          cost+=robust(std::max(dx,dy)-h);
        }
        if(cost<best){best=cost;best_degree=degree;result[j]=axes;}
      }
    }
  }
  return true;
}
struct Solution{Fit fit;Evidence evidence;int tried=0;const char* reason="NO_AXES";};
// A measured consumer can reject an aggregate fit using its own observations.
struct AcceptAnyFit {bool operator()(const Fit&,const Evidence&)const{return true;}};
template<class Budget,class Accept=AcceptAnyFit>
Solution solveStack(const std::vector<V>& p,const std::vector<V>& normals,V up,
    const std::vector<Ray>& rays,Budget budget,int max_trials=8,Accept accept={},
    const std::vector<unsigned char>& labels={},const std::vector<Ax>& observations={},bool separate_yaw=false,
    const Fit* measured_seed=nullptr){
  Solution best;
  if(measured_seed&&measured_seed->valid&&max_trials>0&&budget()){
    ++best.tried;
    const auto evidence=validate(*measured_seed,rays);
    if(evidence.valid&&budget()&&accept(*measured_seed,evidence)&&budget()){
      best.fit=*measured_seed;
      best.evidence=evidence;
      best.reason=measured_seed->reason;
      return best;
    }
  }
  auto candidates=axesCandidates(p,normals,up);
  if(candidates.size()>size_t(std::max(0,max_trials)))candidates.resize(std::max(0,max_trials));
  // Try the first depth orientation first, then at most two current ROI
  // orientations, before spending time on the remaining coarse depth angles.
  // Every candidate uses the same fit and independent acceptance checks.
  std::vector<Ax> pose_candidates;
  for(size_t i=0;max_trials>0&&i<std::min<size_t>(2,observations.size());++i)
    if(validAxes(observations[i]))pose_candidates.push_back(observations[i]);
  candidates.insert(candidates.begin()+std::min<size_t>(1,candidates.size()),
    pose_candidates.begin(),pose_candidates.end());
  std::array<bool,2> independent_attempted{};
  const auto try_independent=[&](bool refine){
    if(independent_attempted[refine])return;
    independent_attempted[refine]=true;
    if(!separate_yaw||best.evidence.valid||max_trials<=0||!budget()||
       labels.size()!=p.size()||p.size()<150||p.size()>1600||normals.empty())return;
    const V estimated=longAxis(p,up);
    for(V vertical:{estimated,up}){
      if(best.evidence.valid||!budget()||dot(vertical,up)<.94)continue;
      std::array<Ax,2> frames;
      if(!layerAxes(p,labels,vertical,budget,frames,refine))return;
      ++best.tried;
      auto f=fit(p,frames[0],budget,labels,&frames[1]);
      if(!f.valid||!budget())continue;
      auto evidence=validate(f,rays);
      if(!evidence.valid||!budget()||!accept(f,evidence))continue;
      best.fit=f;best.evidence=evidence;
      best.reason=refine?"CURRENT_REFINED_YAW":"CURRENT_INDEPENDENT_YAW";
    }
  };
  for(size_t candidate=0;candidate<candidates.size();++candidate){
    // Try independent layer angles after the first shared depth fit.
    // Both still pass the same consumer and native-ray validation.
    if(candidate==1)try_independent(false);
    if(best.evidence.valid||!budget())break;
    const Ax& a=candidates[candidate];
    ++best.tried;
    auto f=fit(p,a,budget,labels);
    if(!f.valid){best.reason=f.reason;continue;}
    if(!budget())break;
    auto evidence=validate(f,rays);
    if(!budget())break;
    if(!evidence.valid){best.reason=evidence.reason;continue;}
    if(!accept(f,evidence)){best.reason="ADDITIONAL_EVIDENCE";continue;}
    best.fit=f;best.evidence=evidence;best.reason="CURRENT_TWO_LAYER";
    break;
  }
  if(!best.evidence.valid)try_independent(false);
  if(!best.evidence.valid)try_independent(true);
  if(!budget()){best.fit.valid=false;best.evidence.valid=false;best.reason="BUDGET";}
  return best;
}
}} // namespace
