#pragma once
#include <Eigen/Geometry>
#include <Eigen/Eigenvalues>
#include <utility>
#include <nvwa_common/physical_preview_rules.hpp>
#include <nvwa_common/range_noise.hpp>
#include <nvwa_common/measured_cuboid_edges.hpp>
#include <nvwa_common/geometry.hpp>
#include <nvwa_common/layer_geometry.hpp>
namespace nvwa {
enum class CadSizeStatus { INDEPENDENT, MEASURED, NOT_MEASURED };
struct LocalCube {
  Eigen::Vector3d center=Eigen::Vector3d::Zero();
  Eigen::Matrix3d axes=Eigen::Matrix3d::Identity();
  double edge=0.,coverage=0.;
  bool inferred=false;
  CadSizeStatus size_status=CadSizeStatus::INDEPENDENT;
  int size_corner_support=-1,size_side_support=-1;
  double size_raw_width_m=0.,size_raw_height_m=0.;
  std::array<Eigen::Vector3d,8> vertices()const {
    auto v=cuboidCorners(edge);
    for(auto& q:v)q=center+axes*(q-Eigen::Vector3d(0,0,edge*.5));
    return v;
  }
};
inline Eigen::Vector3d faceCenter(const FaceOutline& f){
  return (f.corners[0]+f.corners[1]+f.corners[2]+f.corners[3])*.25;
}
inline bool supportedFace(const FaceOutline& f){
  return std::count(f.side_supported.begin(),f.side_supported.end(),true)>=3&&
    std::count(f.corner_supported.begin(),f.corner_supported.end(),true)>=2;
}
// Independent CAD proposal from observed face dimensions. Validate against
// the same depth cloud; never turn a nominal vertex into a measured point.
// Only the depth noise tolerances follow the measured range; the 78 % CAD
// surface coverage, the size acceptance and every support predicate stay as
// they are, so near-range acceptance does not move.
inline std::optional<LocalCube> fitLocalCube(const MeasuredCuboid& m,
    const std::vector<Eigen::Vector3d>& cloud,double edge,bool partial,
    const Eigen::Vector3d& up,double noise_band=-1.,bool silhouette=false){
  std::optional<LocalCube> best;
  if(!(noise_band>0.))noise_band=rangeDepthBand(medianDepth(cloud));
  const double surface_outer=rangeSupportWidth(noise_band,.025);
  const double surface_band=rangeSupportWidth(noise_band,.018);
  // One-sided: a measured face is biased large because the mask takes in part of
  // the block's own side face and its pixel rim, and never biased small. Kept
  // below the 275 mm midpoint between the 200 and 350 mm edges.
  const double size_tol=rangeSizeTolerance(noise_band,.025);
  // A mask quad is a SILHOUETTE, not a front face: it takes in the block's own
  // side face, whose projected width is e*sin(theta) on top of e*cos(theta), so
  // it can exceed the edge by 41% at 45 deg of yaw. Recorded far rejections
  // measure 250-320 mm for a 200 mm block and 428-495 mm for a 350 mm block.
  // The two windows stay disjoint: 200*1.45 = 290 < 350-25 = 325.
  const double size_over=silhouette?
    rangeSizeTolerance(noise_band,0.)+ .55*edge:rangeSizeTolerance(noise_band,.045);
  const auto fits=[&](double v,double e){return v>=e-size_tol&&v<=e+size_over;};
  for(const auto& f:m.outlines){
    if(!supportedFace(f))continue;
    Eigen::Vector3d a=f.corners[1]-f.corners[0],b=f.corners[3]-f.corners[0];
    const double an=a.norm(),bn=b.norm();
    if(an<.045||bn<.045||std::abs(a.normalized().dot(b.normalized()))>.10)continue;
    Eigen::Vector3d x=a.normalized(),y=b.normalized();
    // An SO(3) basis is required by all downstream rigid pose filters.
    // Orthogonalize the second measured tangent before coverage validation.
    y=(y-x*x.dot(y)).normalized();
    Eigen::Vector3d n=x.cross(y).normalized();
    if(!n.allFinite())continue;
    Eigen::Vector3d fc=faceCenter(f);
    if(n.dot(fc)>0)n=-n;
    if(std::abs(n.dot(fc.normalized()))<.22)continue;
    bool inferred=false;
    if(!(fits(an,edge)&&fits(bn,edge))){
      if(!partial||std::abs(n.dot(up))>.30)continue;
      const bool av=std::abs(x.dot(up))>.90,bv=std::abs(y.dot(up))>.90;
      const double height=av?an:bn,width=av?bn:an;
      if(av==bv||!fits(width,edge)||height<.06||height>edge+.02)continue;
      const Eigen::Vector3d vertical=av?x:y;
      const Eigen::Vector3d vup=vertical.dot(up)>0?vertical:Eigen::Vector3d(-vertical);
      double hi=-INFINITY;for(const auto& pt:f.corners)hi=std::max(hi,pt.dot(vup));
      bool anchored=false;
      for(size_t k=0;k<4;++k)if(f.side_supported[k]&&
        std::abs(f.corners[k].dot(vup)-hi)<.025&&
        std::abs(f.corners[(k+1)%4].dot(vup)-hi)<.025)anchored=true;
      if(!anchored)continue;
      fc-=vup*((edge-height)*.5);inferred=true;
    }
    LocalCube q;q.edge=edge;q.inferred=inferred;
    q.size_corner_support=std::count(f.corner_supported.begin(),f.corner_supported.end(),true);
    q.size_side_support=std::count(f.side_supported.begin(),f.side_supported.end(),true);
    q.size_raw_width_m=f.untrimmed_width_m;q.size_raw_height_m=f.untrimmed_height_m;
    q.size_status=!inferred&&q.size_corner_support==4&&q.size_side_support==4?
      CadSizeStatus::MEASURED:CadSizeStatus::NOT_MEASURED;
    q.center=fc-n*(edge*.5);
    q.axes.col(0)=x;q.axes.col(1)=y;q.axes.col(2)=x.cross(y).normalized();
    size_t good=0;
    for(const auto& pt:cloud){
      const Eigen::Vector3d d=(q.axes.transpose()*(pt-q.center)).cwiseAbs();
      if(d.maxCoeff()<=edge*.5+surface_outer&&
         std::abs(d.maxCoeff()-edge*.5)<=surface_band)++good;
    }
    if(cloud.size()<80)continue;
    q.coverage=double(good)/cloud.size();
    if(q.coverage<.78)continue;
    if(best&&(q.center-best->center).norm()>.055)return std::nullopt;
    if(!best||q.coverage>best->coverage)best=q;
  }
  return best;
}
// P0: a nominal-size CAD hypothesis from a partially supported current
// face. Never substitute a nominal dimension for a measured outline.
// Only the main raw-instance fallback calls this function; no other
// fitLocalCube consumer changes its acceptance logic.
inline std::optional<LocalCube> fitSizeUnknownCube(const MeasuredCuboid& m,
    const std::vector<Eigen::Vector3d>& cloud,double edge){
  if(cloud.size()<80||cloud.size()>1600||
     (!nearSize(edge,.35,.000001)&&!nearSize(edge,.20,.000001)))return {};
  // A complete conflicting face cannot be ignored to obtain a hypothesis.
  for(const auto& f:m.outlines){
    const int nc=std::count(f.corner_supported.begin(),f.corner_supported.end(),true);
    const int ns=std::count(f.side_supported.begin(),f.side_supported.end(),true);
    if(nc==4&&ns==4&&
       (!nearSize((f.corners[1]-f.corners[0]).norm(),edge)||
        !nearSize((f.corners[3]-f.corners[0]).norm(),edge)))return {};
  }
  std::optional<LocalCube> best;
  for(const auto& f:m.outlines){
    const int nc=std::count(f.corner_supported.begin(),f.corner_supported.end(),true);
    const int ns=std::count(f.side_supported.begin(),f.side_supported.end(),true);
    // At least one supported corner and its two incident edges are
    // necessary to avoid arbitrary position from an interior depth patch.
    if(nc<1||nc==4||ns<2||f.plane_index>=m.planes.size())continue;
    const auto& plane=m.planes[f.plane_index];
    if(plane.inliers.size()<80||plane.rmse>.006||!plane.normal.allFinite())continue;
    Eigen::Vector3d a=f.corners[1]-f.corners[0],b=f.corners[3]-f.corners[0];
    const double an=a.norm(),bn=b.norm();
    if(!std::isfinite(an)||!std::isfinite(bn)||an<.60*edge||bn<.60*edge||
       an>edge+.035||bn>edge+.035||std::abs(a.normalized().dot(b.normalized()))>.10)continue;
    Eigen::Vector3d x=a.normalized(),y=b.normalized();
    y=(y-x*x.dot(y)).normalized();
    Eigen::Vector3d n=x.cross(y).normalized();
    const Eigen::Vector3d fc=faceCenter(f);
    if(!fc.allFinite()||!n.allFinite()||fc.norm()<.15||
       std::abs(n.dot(plane.normal))<.98)continue;
    if(n.dot(fc)>0)n=-n;
    if(std::abs(n.dot(fc.normalized()))<.22)continue;
    LocalCube q;q.edge=edge;q.inferred=true;
    q.size_status=CadSizeStatus::NOT_MEASURED;
    q.size_corner_support=nc;q.size_side_support=ns;
    q.size_raw_width_m=f.untrimmed_width_m;q.size_raw_height_m=f.untrimmed_height_m;
    q.center=fc-n*(edge*.5);
    q.axes.col(0)=x;q.axes.col(1)=y;q.axes.col(2)=x.cross(y).normalized();
    size_t good=0;
    for(const auto& pt:cloud){
      if(!pt.allFinite())return {};
      const Eigen::Vector3d d=(q.axes.transpose()*(pt-q.center)).cwiseAbs();
      if(d.maxCoeff()<=edge*.5+.025&&std::abs(d.maxCoeff()-edge*.5)<=.018)++good;
    }
    q.coverage=double(good)/cloud.size();
    if(q.coverage<.78)continue;
    if(best&&(q.center-best->center).norm()>.055)return {};
    if(!best||q.coverage>best->coverage)best=q;
  }
  return best;
}
// Local point-to-plane refinement of an already accepted near TOP200 CAD.
// No new object, nominal back-face observation, or size certification is
// generated. Use only spatially spread current points on camera-facing
// face interiors; preserve unconstrained directions via rank truncation.
struct NearTopRefinement {
  LocalCube cube;
  double before_mm=0.,after_mm=0.,shift_mm=0.,angle_deg=0.;
  size_t faces=0,samples=0;
};
inline std::optional<NearTopRefinement> refineNearTopCube(
    const LocalCube& seed,const std::vector<Eigen::Vector3d>& cloud){
  if(seed.inferred||std::abs(seed.edge-.20)>.001||seed.coverage<.78||
     !seed.center.allFinite()||!seed.axes.allFinite()||
     seed.center.z()<.25||seed.center.z()>1.15||
     cloud.size()<80||cloud.size()>1600)return std::nullopt;
  if((seed.axes.transpose()*seed.axes-Eigen::Matrix3d::Identity()).norm()>.001||
     seed.axes.determinant()<.999)return std::nullopt;
  constexpr double h=.10;
  struct Hit{size_t point;int axis,sign;};
  std::array<std::vector<Hit>,6> groups;
  std::array<Eigen::Vector2d,6> lo,hi;
  for(int f=0;f<6;++f){lo[f].setConstant(1.);hi[f].setConstant(-1.);}
  for(size_t i=0;i<cloud.size();++i){
    const auto& p=cloud[i];if(!p.allFinite())return std::nullopt;
    const Eigen::Vector3d v=seed.axes.transpose()*(p-seed.center);
    if(v.cwiseAbs().maxCoeff()>h+.015)continue;
    int best=-1;double dist=.015;Eigen::Vector2d uv;
    for(int k=0;k<3;++k)for(int sign:{-1,1}){
      const int a=(k+1)%3,b=(k+2)%3;
      const Eigen::Vector3d n=sign*seed.axes.col(k),fc=seed.center+h*n;
      if(fc.norm()<.1||n.dot(fc.normalized())>-.25||
         std::abs(v[a])>h-.008||std::abs(v[b])>h-.008)continue;
      const double d=std::abs(sign*v[k]-h);
      if(d<dist){dist=d;best=2*k+(sign>0);uv=Eigen::Vector2d(v[a],v[b]);}
    }
    if(best<0)continue;
    groups[best].push_back({i,best/2,best%2?1:-1});
    lo[best]=lo[best].cwiseMin(uv);hi[best]=hi[best].cwiseMax(uv);
  }
  std::vector<Hit> hits;size_t faces=0;
  for(int f=0;f<6;++f){
    if(groups[f].size()<35||(hi[f]-lo[f]).minCoeff()<.08)continue;
    ++faces;hits.insert(hits.end(),groups[f].begin(),groups[f].end());
  }
  if(!faces||hits.size()<60)return std::nullopt;
  // Fixed correspondences prevent residual reduction by changing face IDs.
  const auto residual=[&](const LocalCube& q,const Hit& hit){
    return hit.sign*q.axes.col(hit.axis).dot(cloud[hit.point]-q.center)-h;
  };
  const auto rms=[&](const LocalCube& q){
    double sum=0.;for(const auto& hit:hits){const double e=residual(q,hit);sum+=e*e;}
    return std::sqrt(sum/hits.size());
  };
  using V6=Eigen::Matrix<double,6,1>;
  using M6=Eigen::Matrix<double,6,6>;
  LocalCube q=seed;
  const double before=rms(seed);
  if(before<.0006)return std::nullopt;
  for(int iter=0;iter<2;++iter){
    M6 H=M6::Zero();V6 g=V6::Zero();
    for(const auto& hit:hits){
      const Eigen::Vector3d n=hit.sign*q.axes.col(hit.axis);
      const Eigen::Vector3d p=cloud[hit.point]-q.center;
      const double e=n.dot(p)-h,w=std::min(1.,.004/std::max(1e-9,std::abs(e)));
      V6 j;j.head<3>()=-n;j.tail<3>()=n.cross(p)/h;
      H.noalias()+=w*j*j.transpose();g.noalias()+=w*j*e;
    }
    Eigen::SelfAdjointEigenSolver<M6> eig(H);
    if(eig.info()!=Eigen::Success||eig.eigenvalues().maxCoeff()<=0.)return std::nullopt;
    V6 step=V6::Zero();size_t rank=0;
    for(int k=0;k<6;++k){
      const double ev=eig.eigenvalues()[k];
      if(ev<.015*eig.eigenvalues().maxCoeff())continue;
      const V6 v=eig.eigenvectors().col(k);
      step-=v*(v.dot(g)/ev);++rank;
    }
    if(rank<3||!step.allFinite())return std::nullopt;
    const Eigen::Vector3d dt=step.head<3>(),rot=step.tail<3>()/h;
    if(dt.norm()>.010||rot.norm()>.05236)return std::nullopt;
    q.center+=dt;
    if(rot.norm()>1e-10)q.axes=Eigen::AngleAxisd(rot.norm(),rot.normalized()).toRotationMatrix()*q.axes;
  }
  const double shift=(q.center-seed.center).norm();
  const double angle=Eigen::AngleAxisd(q.axes*seed.axes.transpose()).angle();
  const double after=rms(q);
  if(!std::isfinite(after)||shift>.012||angle>.05236||
     after>.90*before||before-after<.0002)return std::nullopt;
  // Keep each observed face at least as consistent within measurement noise.
  for(int f=0;f<6;++f){
    if(groups[f].size()<35||(hi[f]-lo[f]).minCoeff()<.08)continue;
    double a=0.,b=0.;
    for(const auto& hit:groups[f]){const double x=residual(seed,hit),y=residual(q,hit);a+=x*x;b+=y*y;}
    if(std::sqrt(b/groups[f].size())>std::sqrt(a/groups[f].size())+.0005)return std::nullopt;
  }
  size_t good=0;
  for(const auto& p:cloud){
    const Eigen::Vector3d d=(q.axes.transpose()*(p-q.center)).cwiseAbs();
    if(d.maxCoeff()<=h+.025&&std::abs(d.maxCoeff()-h)<=.018)++good;
  }
  q.coverage=double(good)/cloud.size();
  if(q.coverage<.78||q.coverage+.01<seed.coverage)return std::nullopt;
  return NearTopRefinement{q,before*1000.,after*1000.,shift*1000.,angle*180./3.141592653589793,faces,hits.size()};
}
// Repository contact metric, in a level-assumed optical coordinate frame.
inline Eigen::Isometry3d localCubeBottomPose(const LocalCube& q,
    const Eigen::Vector3d& gravity_up=Eigen::Vector3d(0,-1,0)){
  Eigen::Matrix3d level;level<<1,0,0,0,0,1,0,-1,0;
  level=(level*opticalGravityLevelRotation(gravity_up)).eval();
  const Eigen::Matrix3d a=level*q.axes;
  int k=0;for(int j=1;j<3;++j)if(std::abs(a(2,j))>std::abs(a(2,k)))k=j;
  Eigen::Vector3d z=a.col(k);if(z.z()<0)z=-z;
  Eigen::Vector3d x=a.col((k+1)%3);
  Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();
  pose.linear().col(0)=x;pose.linear().col(1)=z.cross(x).normalized();pose.linear().col(2)=z;
  pose.translation()=level*q.center-z*q.edge*.5;
  return pose;
}
inline bool physicalLayerContact(const LocalCube& lower,const LocalCube& upper,
    const Eigen::Vector3d& gravity_up=Eigen::Vector3d(0,-1,0)){
  const auto contact=measureLayerContact(localCubeBottomPose(lower,gravity_up),lower.edge,
    localCubeBottomPose(upper,gravity_up),upper.edge,.2618,.045,.65);
  return contact&&contact->within_limits;
}
// B54 preview contact only: preserve shared task/placement contact semantics.
// Choose the upward cube axis through localCubeBottomPose (the raw third
// column may be a side normal), then express upper contact in lower frame.
struct PreviewLayerContact {
  double normal_gap_m=0.,tangential_m=0.,relative_tilt_rad=0.;
  double worst_gap_m=0.,support_ratio=0.,lower_tilt_rad=0.;
  bool within_limits=false;
  const char* reason="INVALID_POSE";
};
inline PreviewLayerContact measurePreviewLayerContact(const LocalCube& lower,const LocalCube& upper,
    const Eigen::Vector3d& gravity_up=Eigen::Vector3d(0,-1,0)){
  PreviewLayerContact c;
  const auto valid=[](const LocalCube& q){
    return q.center.allFinite()&&q.axes.allFinite()&&std::isfinite(q.edge)&&q.edge>0.&&
      (q.axes.transpose()*q.axes).isApprox(Eigen::Matrix3d::Identity(),1e-5)&&
      std::abs(q.axes.determinant()-1.)<=1e-5;
  };
  if(!valid(lower)||!valid(upper))return c;
  const Eigen::Isometry3d lo=localCubeBottomPose(lower,gravity_up),up=localCubeBottomPose(upper,gravity_up);
  const Eigen::Isometry3d rel=lo.inverse()*up;
  c.normal_gap_m=rel.translation().z()-lower.edge;
  c.tangential_m=rel.translation().head<2>().norm();
  c.lower_tilt_rad=std::acos(std::clamp(lo.linear()(2,2),-1.,1.));
  c.relative_tilt_rad=std::acos(std::clamp(rel.linear()(2,2),-1.,1.));
  const double h=upper.edge*.5;
  for(double x:{-h,h})for(double y:{-h,h})
    c.worst_gap_m=std::max(c.worst_gap_m,std::abs((rel*Eigen::Vector3d(x,y,0.)).z()-lower.edge));
  // Retain corner-gap and overlap limits, now in the lower contact plane.
  // No angle-dependent gap allowance and no enlarged offset tolerance.
  const auto m=measureLayerContact(Eigen::Isometry3d::Identity(),lower.edge,
    rel,upper.edge,.3491,.045,.65);
  if(m)c.support_ratio=m->support_ratio;
  if(c.relative_tilt_rad>.3491)c.reason="RELATIVE_TILT";
  else if(std::abs(c.normal_gap_m)>.045)c.reason="NORMAL_GAP";
  else if(c.tangential_m>.085)c.reason="TANGENTIAL";
  else if(c.worst_gap_m>.045)c.reason="CORNER_GAP";
  else if(!m)c.reason="INVALID_FOOTPRINT";
  else if(c.support_ratio<.65)c.reason="SUPPORT_RATIO";
  else if(!m->within_limits)c.reason="CONTACT_LIMIT";
  else {c.within_limits=true;c.reason="OK";}
  return c;
}
} // namespace nvwa
