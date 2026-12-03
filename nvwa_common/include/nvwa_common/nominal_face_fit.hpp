#pragma once
#include <nvwa_common/preview_front_face.hpp>
#include <chrono>
#include <nvwa_common/rgbd_joint_edges.hpp>
#include <nvwa_common/rgbd_boundary_profile.hpp>
namespace nvwa {
// Alternative current-frame pose evidence; dimensions are rule parameters.
// Never use a nominal outline as an observed RGB boundary.
struct NominalFaceFit {
  LocalCube cube;
  double rms_mm=0.,all_rms_mm=0.;
  std::array<double,4> edge_support{};
};
inline std::optional<NominalFaceFit> nominalFaceFromObservedQuad(
    const PlaneFit& plane,const std::vector<Eigen::Vector3d>& cloud,double edge,
    const std::vector<cv::Point2d>& observed,const cv::Mat& K,const cv::Mat& D,
    std::string& why){
  auto fail=[&](const char* s)->std::optional<NominalFaceFit>{why=s;return {};};
  if(observed.size()!=4||cloud.size()<80||cloud.size()>1600||
     (std::abs(edge-.20)>1e-9&&std::abs(edge-.35)>1e-9))return fail("INPUT");
  if(plane.rmse>.006||std::abs(plane.normal.z())<.65)return fail("PLANE");
  std::vector<cv::Point2d> rays;cv::undistortPoints(observed,rays,K,D);
  if(rays.size()!=4)return fail("RAYS");
  std::array<Eigen::Vector3d,4> p;
  Eigen::Vector3d center=Eigen::Vector3d::Zero();
  for(size_t i=0;i<4;++i){
    const Eigen::Vector3d r(rays[i].x,rays[i].y,1.);
    const double den=plane.normal.dot(r);
    if(!r.allFinite()||std::abs(den)<.30)return fail("GRAZING");
    const double z=-plane.offset/den;
    if(!std::isfinite(z)||z<.15||z>4.)return fail("RANGE");
    p[i]=r*z;center+=p[i]*.25;
  }
  // Actual ray/plane edge lengths replace cloud-outline spans in this
  // alternative size gate. Retain the existing nearSize tolerance.
  for(size_t i=0;i<4;++i)
    if(!nearSize((p[(i+1)%4]-p[i]).norm(),edge))return fail("RGBD_SIZE_GATE");
  Eigen::Vector3d x=(p[1]-p[0]+p[2]-p[3])*.5,y=(p[3]-p[0]+p[2]-p[1])*.5;
  if(x.norm()<.045||y.norm()<.045)return fail("DEGENERATE");
  x.normalize();y-=x*x.dot(y);
  if(y.norm()<.045)return fail("DEGENERATE");y.normalize();
  Eigen::Vector3d normal=x.cross(y).normalized();
  if(normal.dot(center)>0.)normal=-normal;
  NominalFaceFit fit;auto& q=fit.cube;
  q.edge=edge;q.center=center-normal*edge*.5;
  q.axes.col(0)=x;q.axes.col(1)=y;q.axes.col(2)=x.cross(y).normalized();
  if(!q.center.allFinite()||!q.axes.allFinite())return fail("POSE");
  const std::array<Eigen::Vector3d,4> corners{{center-(x+y)*edge*.5,
    center+(x-y)*edge*.5,center+(x+y)*edge*.5,center+(-x+y)*edge*.5}};
  std::vector<cv::Point3d> xyz;
  for(const auto& c:corners)xyz.emplace_back(c.x(),c.y(),c.z());
  std::vector<cv::Point2d> projected;cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,projected);
  if(projected.size()!=4)return fail("PROJECTION");
  for(size_t i=0;i<4;++i)
    if(!std::isfinite(projected[i].x)||!std::isfinite(projected[i].y)||
       cv::norm(projected[i]-observed[i])>2.)return fail("RGB_CORNER_REPROJECTION");
  size_t good=0;double sum=0.,all=0.;std::array<bool,16> interior{};
  const double h=edge*.5;
  for(const auto& pt:cloud){
    if(!pt.allFinite())return fail("NONFINITE");
    const Eigen::Vector3d local=q.axes.transpose()*(pt-q.center);
    const Eigen::Vector3d v=local.cwiseAbs()-Eigen::Vector3d::Constant(h);
    // Euclidean distance to the FINITE cube surface, not an infinite plane.
    const double dist=std::abs(v.cwiseMax(0.).norm()+std::min(0.,v.maxCoeff()));
    all+=dist*dist;if(dist<=.006){++good;sum+=dist*dist;}
    const Eigen::Vector3d d=pt-center;const double a=d.dot(x),b=d.dot(y);
    if(std::abs(plane.normal.dot(pt)+plane.offset)<=.006&&std::abs(a)<=h&&std::abs(b)<=h)
      interior[std::clamp(int(4*(a+h)/edge),0,3)*4+std::clamp(int(4*(b+h)/edge),0,3)]=true;
  }
  q.coverage=double(good)/cloud.size();
  fit.rms_mm=good?1000.*std::sqrt(sum/good):INFINITY;
  fit.all_rms_mm=1000.*std::sqrt(all/cloud.size());
  if(q.coverage<.78)return fail("COVERAGE");
  if(fit.rms_mm>4.||fit.all_rms_mm>6.)return fail("SURFACE_RMS");
  if(std::count(interior.begin(),interior.end(),true)<12)return fail("INTERIOR");
  why="POSE_CANDIDATE";return fit;
}
// A measurement is a ray/plane intersection of independently detected
// RGB boundary lines. No known edge dimension is used in these lengths.
struct RgbdFaceMeasurement {
  size_t plane_index=0;
  std::array<Eigen::Vector3d,4> corners{};
  std::array<double,4> lengths_mm{},edge_support{};
  std::vector<cv::Point2d> pixels;
  std::string search_init;
};
// Previous face only orders CURRENT candidate processing; never supplies
// geometry or eligibility. Both center and outward normal are in one frame.
struct RgbdFacePreference {
  Eigen::Vector3d center=Eigen::Vector3d::Zero(),normal=Eigen::Vector3d::Zero();
};
inline RgbdFacePreference rgbdFaceSignature(const std::array<Eigen::Vector3d,4>& corners,
    const PlaneFit& plane){
  RgbdFacePreference f;
  for(const auto& p:corners)f.center+=p*.25;
  f.normal=plane.normal;
  if(f.normal.dot(f.center)>0.)f.normal=-f.normal;
  return f;
}
inline bool sameRgbdFace(const RgbdFacePreference& a,const RgbdFacePreference& b){
  if(!a.center.allFinite()||!b.center.allFinite()||!a.normal.allFinite()||!b.normal.allFinite())return false;
  const Eigen::Vector3d d=a.center-b.center;
  return a.normal.dot(b.normal)>=.94&&d.norm()<=.12&&std::abs(d.dot(b.normal))<=.04;
}
// Compare to current observed corners, respecting all cube symmetries.
inline double rgbdCornerRms(const LocalCube& q,const RgbdFaceMeasurement& obs){
  const auto vertices=q.vertices();double sum=0.;
  for(const auto& p:obs.corners){
    double best=INFINITY;
    for(const auto& v:vertices)best=std::min(best,(v-p).squaredNorm());
    sum+=best;
  }
  return std::sqrt(sum/4.);
}
inline bool rgbdRefinementCompatible(const LocalCube& legacy,const LocalCube& current,
    const RgbdFaceMeasurement& obs){
  if(legacy.inferred||current.inferred||!nearSize(current.edge,legacy.edge,.001)||
     !legacy.center.allFinite()||!current.center.allFinite()||!legacy.axes.allFinite()||
     !current.axes.allFinite()||current.coverage<.78||
     (current.center-legacy.center).norm()>.025)return false;
  const Eigen::Matrix3d alignment=(legacy.axes.transpose()*current.axes).cwiseAbs();
  for(int i=0;i<3;++i)if(alignment.col(i).maxCoeff()<.984807753)return false;
  // Do not replace an accepted pose with one worse on independent current
  // boundary correspondences. 0.5 mm allows numerical/measurement ties.
  return rgbdCornerRms(current,obs)<=rgbdCornerRms(legacy,obs)+.0005;
}
struct NominalFaceAudit {
  size_t candidates=0,tried=0,best_inliers=0;
  double best_score=0.,edge_fit_ms=0.;
  std::string detail,search_init="--";
  JointEdgeAudit joint;
};
inline std::vector<size_t> nominalFaceCandidates(const MeasuredCuboid& m,NominalFaceAudit& audit,
    const RgbdFacePreference* preferred=nullptr){
  std::vector<size_t> out;
  for(size_t i=0;i<m.outlines.size();++i){
    const auto& o=m.outlines[i];
    if(o.plane_index>=m.planes.size())continue;
    const auto& p=m.planes[o.plane_index];
    const double score=p.inliers.size()*std::abs(p.normal.z());
    audit.best_score=std::max(audit.best_score,score);
    audit.best_inliers=std::max(audit.best_inliers,p.inliers.size());
    if(p.inliers.size()<80||p.rmse>.006||!p.normal.allFinite()||
       std::abs(p.normal.z())<.65||o.untrimmed_width_m<.045||o.untrimmed_height_m<.045)continue;
    out.push_back(i);
  }
  std::sort(out.begin(),out.end(),[&](size_t a,size_t b){
    const auto& x=m.planes[m.outlines[a].plane_index];
    const auto& y=m.planes[m.outlines[b].plane_index];
    if(preferred){
      const bool ax=sameRgbdFace(rgbdFaceSignature(m.outlines[a].raw_extent_corners,x),*preferred);
      const bool by=sameRgbdFace(rgbdFaceSignature(m.outlines[b].raw_extent_corners,y),*preferred);
      if(ax!=by)return ax;
    }
    const double xs=x.inliers.size()*std::abs(x.normal.z()),ys=y.inliers.size()*std::abs(y.normal.z());
    return xs==ys?a<b:xs>ys;
  });
  audit.candidates=out.size();
  if(out.empty())audit.detail=m.outlines.empty()?"NO_OUTLINE":"NO_PLANE_WITH_80_INLIERS_RMS_6MM_NORMAL_Z_065";
  return out;
}
// A coplanar layer seam needs a different current raw instance and
// independently depth-certified contact. The CAD is a seam association
// guard, never a source of RGB edge coordinates.
struct RgbdContactNeighbor {
  cv::Mat mask;
  LocalCube cube;
  Eigen::Vector3d contact_normal=Eigen::Vector3d::Zero();
  double contact_offset=0.;
};
struct RgbdBoundaryContext {
  cv::Mat mask;
  std::vector<RgbdContactNeighbor> neighbors;
};
inline double jointRgbGradient(const cv::Mat&,JointEdgePoint,JointEdgePoint);
template<class DepthAt>
inline bool jointRgbdBoundary(const MeasuredCuboid&,size_t,const cv::Mat&,const cv::Mat&,const cv::Mat&,DepthAt,JointEdgePoint,JointEdgePoint,
    const RgbdBoundaryContext* context=nullptr);
template<class DepthAt>
inline std::optional<RgbdFaceMeasurement> measureObservedRgbdFace(
    const MeasuredCuboid& m,size_t plane_index,const std::vector<cv::Point2d>& observed,
    const cv::Mat& rgb,const cv::Mat& K,const cv::Mat& D,DepthAt depth_at,std::string& why,
    const RgbdBoundaryContext* context=nullptr){
  auto fail=[&](const char* s)->std::optional<RgbdFaceMeasurement>{why=s;return {};};
  if(plane_index>=m.planes.size()||observed.size()!=4||rgb.empty()||rgb.type()!=CV_8UC3)return fail("INPUT");
  const auto& plane=m.planes[plane_index];
  if(plane.inliers.size()<80||plane.rmse>.006||std::abs(plane.normal.z())<.65)return fail("PLANE");
  std::vector<cv::Point2d> rays;
  cv::undistortPoints(observed,rays,K,D);
  if(rays.size()!=4)return fail("RAYS");
  RgbdFaceMeasurement result;result.plane_index=plane_index;result.pixels=observed;
  for(size_t i=0;i<4;++i){
    const Eigen::Vector3d ray(rays[i].x,rays[i].y,1.);
    const double den=plane.normal.dot(ray);
    if(!ray.allFinite()||std::abs(den)<.30)return fail("GRAZING");
    const double z=-plane.offset/den;
    if(!std::isfinite(z)||z<.15||z>4.)return fail("RANGE");
    result.corners[i]=ray*z;
  }
  for(size_t i=0;i<4;++i){
    const Eigen::Vector3d a=result.corners[(i+1)%4]-result.corners[i],
      b=result.corners[(i+2)%4]-result.corners[(i+1)%4];
    if(a.norm()<.045||b.norm()<.045||std::abs(a.normalized().dot(b.normalized()))>.10)
      return fail("QUAD_GEOMETRY");
    result.lengths_mm[i]=1000.*a.norm();
  }
  if(std::abs(result.lengths_mm[0]-result.lengths_mm[2])>8.||
     std::abs(result.lengths_mm[1]-result.lengths_mm[3])>8.)return fail("OPPOSITE_EDGE_DISAGREEMENT");
  const auto center=(observed[0]+observed[1]+observed[2]+observed[3])*.25;
  constexpr int N=12;
  for(int side=0;side<4;++side){
    const auto delta=observed[(side+1)%4]-observed[side];const double len=cv::norm(delta);
    if(!std::isfinite(len)||len<24.)return fail("SHORT_EDGE");
    cv::Point2d out(-delta.y/len,delta.x/len);
    if(out.dot(center-(observed[side]+observed[(side+1)%4])*.5)>0.)out=-out;
    int hits=0;
    for(int j=0;j<N;++j){
      const auto p=observed[side]+delta*(.12+.76*(j+.5)/N);
      const JointEdgePoint pp{p.x,p.y},nn{out.x,out.y};
      if(jointRgbGradient(rgb,pp,nn)>=24.&&jointRgbdBoundary(m,plane_index,rgb,K,D,depth_at,pp,nn,context))++hits;
    }
    result.edge_support[side]=double(hits)/N;
  }
  if(*std::min_element(result.edge_support.begin(),result.edge_support.end())<.70)
    return fail("RGB_DEPTH_EDGE_SUPPORT");
  why="MEASURED_RGBD";return result;
}
// Bounded per-outline search, not a dominant-plane gate. The seed's
// nominal extent is never reported as a measurement.
template<class DepthAt,class Budget>
inline std::optional<NominalFaceFit> previewNominalFaceCube(
    const MeasuredCuboid& m,const std::vector<Eigen::Vector3d>& cloud,double edge,
    const cv::Mat& rgb,const cv::Mat& K,const cv::Mat& D,DepthAt depth_at,std::string& why,
    NominalFaceAudit& audit,std::optional<RgbdFaceMeasurement>& measurement,
    Budget budget,const LocalCube* legacy=nullptr,const RgbdFacePreference* preferred=nullptr){
  const auto order=nominalFaceCandidates(m,audit,preferred);
  if(order.empty()){why=audit.detail;return {};}
  std::optional<NominalFaceFit> best;
  for(size_t oi:order){
    if(audit.tried>=2)break;
    if(!budget()){why="TIME_BUDGET";return {};}
    ++audit.tried;
    const auto& o=m.outlines[oi];const auto& plane=m.planes[o.plane_index];
    const auto& raw=o.raw_extent_corners;
    const Eigen::Vector3d a=raw[1]-raw[0],b=raw[3]-raw[0];
    if(!a.allFinite()||!b.allFinite()||a.norm()<.045||b.norm()<.045)continue;
    const Eigen::Vector3d x=a.normalized(),y=b.normalized();
    Eigen::Vector3d fc=(raw[0]+raw[1]+raw[2]+raw[3])*.25;
    // Existing accepted cube is only an initialization, not evidence.
    // Align its nearest face center to the measured plane.
    if(legacy&&std::abs(legacy->edge-edge)<1e-9){
      Eigen::Vector3d closest=fc;double distance=INFINITY;
      for(int axis=0;axis<3;++axis)for(int sign:{-1,1}){
        const Eigen::Vector3d normal=sign*legacy->axes.col(axis);
        if(std::abs(normal.dot(plane.normal))<.96)continue;
        const Eigen::Vector3d q=legacy->center+normal*edge*.5;
        const double d=std::abs(signedDistance(plane,q));
        if(d<distance){distance=d;closest=q-signedDistance(plane,q)*plane.normal;}
      }
      if(distance<.012&&(closest-fc).norm()<.05)fc=closest;
    }
    const std::array<Eigen::Vector3d,4> seed{{fc-(x+y)*edge*.5,fc+(x-y)*edge*.5,
      fc+(x+y)*edge*.5,fc+(-x+y)*edge*.5}};
    std::string reason="RGB_FOUR_EDGES";
    for(int attempt=0;attempt<2;++attempt){
      if(!budget()){why="TIME_BUDGET";return {};}
      // Raw extent first when it is already close to the hypothesis,
      // otherwise search from the nominal/legacy pose initialization.
      const bool raw_first=std::abs(a.norm()-edge)<.025&&std::abs(b.norm()-edge)<.025;
      const bool use_raw=(attempt==0)==raw_first;
      const auto& corners=use_raw?raw:seed;
      std::vector<cv::Point3d> xyz;
      for(const auto& c:corners)if(c.allFinite()&&c.z()>.15)xyz.emplace_back(c.x(),c.y(),c.z());
      if(xyz.size()!=4)continue;
      std::vector<cv::Point2d> uv;cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,uv);
      const auto edge_begin=std::chrono::steady_clock::now();
      const auto observed=previewRefineFrontRgbQuad(rgb,uv,12);
      audit.edge_fit_ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-edge_begin).count();
      if(observed.size()!=4){reason="RGB_FOUR_EDGES";continue;}
      auto obs=measureObservedRgbdFace(m,o.plane_index,observed,rgb,K,D,depth_at,reason);
      if(!obs)continue;
      obs->search_init=use_raw?"CLOUD":legacy?"CAD_POSE":"NOMINAL_SEED";
      auto fit=nominalFaceFromObservedQuad(plane,cloud,edge,observed,K,D,reason);
      if(!fit){
        // Measured boundary remains usable even if fixed-size pose fails.
        if(!measurement)measurement=obs;
        continue;
      }
      fit->edge_support=obs->edge_support;
      if(best&&(fit->cube.center-best->cube.center).norm()>.025){why="AMBIGUOUS_FACE";measurement.reset();return {};}
      if(!best||fit->cube.coverage>best->cube.coverage){best=fit;measurement=obs;}
      break;
    }
    if(!audit.detail.empty())audit.detail+='|';
    audit.detail+="p"+std::to_string(o.plane_index)+":"+reason;
    // Accepted pose from one independently verified face is enough; all
    // current cloud points (including other planes) have been validated.
    if(best){why="ACCEPTED";return best;}
  }
  why=audit.detail.empty()?"NO_VALID_FACE":audit.detail;return {};
}

// Physical boundary support is checked at the RGB gradient peak, not at
// a guessed nominal edge. Multi-distance depth probes bridge edge holes;
// valid same-plane outside pixels are negative evidence.
inline double jointRgbGradient(const cv::Mat& rgb,JointEdgePoint p,JointEdgePoint normal){
  const auto a=p-normal*1.5,b=p+normal*1.5;
  if(!jointFinite(a)||!jointFinite(b)||a.x<0||a.y<0||b.x<0||b.y<0||
     a.x>=rgb.cols-1||b.x>=rgb.cols-1||a.y>=rgb.rows-1||b.y>=rgb.rows-1)return -1.;
  auto sample=[&](JointEdgePoint q){
    const int x=int(std::floor(q.x)),y=int(std::floor(q.y));const double u=q.x-x,v=q.y-y;
    auto at=[&](int i,int j){const auto c=rgb.at<cv::Vec3b>(j,i);return cv::Vec3d(c[0],c[1],c[2]);};
    return (1-v)*((1-u)*at(x,y)+u*at(x+1,y))+v*((1-u)*at(x,y+1)+u*at(x+1,y+1));
  };
  return cv::norm(sample(a)-sample(b));
}
template<class DepthAt>
inline bool jointRgbdBoundary(const MeasuredCuboid& m,size_t pi,const cv::Mat& rgb,
    const cv::Mat& K,const cv::Mat& D,DepthAt depth_at,JointEdgePoint p,JointEdgePoint out,
    const RgbdBoundaryContext* context){
  const auto& plane=m.planes[pi];
  std::vector<cv::Point2d> uv;uv.reserve(7);
  for(double d:{0.,-3.,3.,-5.,5.,-8.,8.}){
    const auto q=p+out*d;
    if(!jointFinite(q)||q.x<1||q.y<1||q.x>=rgb.cols-1||q.y>=rgb.rows-1)return false;
    uv.emplace_back(cvRound(q.x),cvRound(q.y));
  }
  // Preserve subpixel ray at the actual RGB peak for plane intersection.
  uv[0]=cv::Point2d(p.x,p.y);
  std::vector<cv::Point2d> rays;cv::undistortPoints(uv,rays,K,D);
  if(rays.size()!=uv.size())return false;
  const Eigen::Vector3d re(rays[0].x,rays[0].y,1.);
  const double de=plane.normal.dot(re);
  if(!re.allFinite()||std::abs(de)<.30)return false;
  const double ze=-plane.offset/de;
  if(!std::isfinite(ze)||ze<.15||ze>4.)return false;
  const Eigen::Vector3d edge=re*ze;
  auto contains=[](const cv::Mat& mask,const cv::Point2d& q){
    const int x=cvRound(q.x),y=cvRound(q.y);
    return mask.type()==CV_8UC1&&x>=0&&y>=0&&x<mask.cols&&y<mask.rows&&mask.at<uint8_t>(y,x)!=0;
  };
  // Require the real mask transition at the nearest bracket before
  // considering alignment bleed. The raw mask alone is never sufficient.
  const bool bracket=context&&contains(context->mask,uv[1])&&!contains(context->mask,uv[2]);
  std::array<RgbdBoundaryProbe,3> probes{};
  for(size_t i=1;i<uv.size();i+=2){
    auto& q=probes[(i-1)/2];
    q.mask_bracket=bracket&&contains(context->mask,uv[i])&&!contains(context->mask,uv[i+1]);
    const double zi=depth_at(int(uv[i].x),int(uv[i].y)),zo=depth_at(int(uv[i+1].x),int(uv[i+1].y));
    const Eigen::Vector3d ri(rays[i].x,rays[i].y,1.),ro(rays[i+1].x,rays[i+1].y,1.);
    q.inner_plane=std::isfinite(zi)&&zi>=.15&&zi<=4.&&std::abs(signedDistance(plane,ri*zi))<=.006;
    if(!std::isfinite(zo)||zo<.15||zo>4.)continue;
    const double den=plane.normal.dot(ro);
    if(std::abs(den)<.30)continue;
    q.outer_valid=true;
    const Eigen::Vector3d outside=ro*zo;
    const double residual=std::abs(signedDistance(plane,outside));
    q.outer_coplanar=residual<=.002;
    q.physical=zo>=-plane.offset/den+.008&&residual>=.006;
    for(size_t k=0;!q.physical&&k<m.planes.size();++k)if(k!=pi){
      const auto& other=m.planes[k];
      if(other.inliers.size()<40||other.rmse>.006||std::abs(other.normal.dot(plane.normal))>.15)continue;
      if(residual>.002&&std::abs(signedDistance(other,outside))<=.006&&
         std::abs(signedDistance(other,edge))<=.004)q.physical=true;
    }
    if(q.outer_coplanar&&q.mask_bracket&&context)for(const auto& nb:context->neighbors){
      if(!contains(nb.mask,uv[i+1])||contains(nb.mask,uv[i]))continue;
      if(std::abs(nb.contact_normal.dot(edge)+nb.contact_offset)>.006)continue;
      const Eigen::Vector3d local=nb.cube.axes.transpose()*(outside-nb.cube.center);
      const double half=nb.cube.edge*.5;
      const auto v=(local.cwiseAbs()-Eigen::Vector3d::Constant(half)).eval();
      if(std::abs(v.cwiseMax(0.).norm()+std::min(0.,v.maxCoeff()))<=.006){q.contact=true;break;}
    }
  }
  return resolveRgbdBoundary(probes);
}
template<class DepthAt,class Budget>
inline std::optional<RgbdFaceMeasurement> previewJointMetricFace(
    const MeasuredCuboid& m,const cv::Mat& rgb,const cv::Mat& K,const cv::Mat& D,
    const cv::Mat& mask,DepthAt depth_at,Budget budget,NominalFaceAudit& audit,
    const LocalCube* legacy=nullptr,const RgbdFacePreference* preferred=nullptr,
    const RgbdBoundaryContext* context=nullptr){
  const auto order=nominalFaceCandidates(m,audit,preferred);
  if(order.empty())return {};
  const double fx=K.at<double>(0,0),fy=K.at<double>(1,1),cx=K.at<double>(0,2),cy=K.at<double>(1,2);
  const double nan=std::numeric_limits<double>::quiet_NaN();
  if(rgb.type()!=CV_8UC3||!(fx>0.)||!(fy>0.)){audit.detail="CAMERA_INPUT";return {};}
  auto rectify=[&](JointEdgePoint p)->JointEdgePoint{
    std::vector<cv::Point2d> input{{p.x,p.y}},output;
    cv::undistortPoints(input,output,K,D,cv::noArray(),K);
    return output.size()==1?JointEdgePoint{output[0].x,output[0].y}:JointEdgePoint{nan,nan};
  };
  auto unrectify=[&](JointEdgePoint p)->JointEdgePoint{
    std::vector<cv::Point3d> xyz{{(p.x-cx)/fx,(p.y-cy)/fy,1.}};
    std::vector<cv::Point2d> uv;cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,uv);
    return uv.size()==1?JointEdgePoint{uv[0].x,uv[0].y}:JointEdgePoint{nan,nan};
  };
  auto grad=[&](JointEdgePoint p,JointEdgePoint out){return jointRgbGradient(rgb,p,out);};
  auto project=[&](const std::array<Eigen::Vector3d,4>& corners){
    std::vector<cv::Point3d> xyz;
    for(const auto& c:corners)if(c.allFinite()&&c.z()>.15)xyz.emplace_back(c.x(),c.y(),c.z());
    std::vector<cv::Point2d> uv;if(xyz.size()==4)cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,uv);
    return uv;
  };
  for(size_t oi:order){
    if(audit.tried>=2)break;
    if(!budget()){audit.detail="TIME_BUDGET";return {};}
    ++audit.tried;
    const auto& o=m.outlines[oi];const auto& plane=m.planes[o.plane_index];
    const auto& raw=o.raw_extent_corners;
    const Eigen::Vector3d a=raw[1]-raw[0],b=raw[3]-raw[0];
    if(!a.allFinite()||!b.allFinite()||a.norm()<.045||b.norm()<.045)continue;
    const Eigen::Vector3d x=a.normalized(),y=b.normalized();
    const Eigen::Vector3d fc=(raw[0]+raw[1]+raw[2]+raw[3])*.25;
    std::vector<std::pair<std::string,std::vector<cv::Point2d>>> seeds;
    if(legacy){
      double best=INFINITY;Eigen::Vector3d closest=fc;
      for(int k=0;k<3;++k)for(int sign:{-1,1}){
        const Eigen::Vector3d normal=sign*legacy->axes.col(k);
        if(std::abs(normal.dot(plane.normal))<.96)continue;
        const Eigen::Vector3d p=legacy->center+normal*legacy->edge*.5;
        const double d=std::abs(signedDistance(plane,p));
        if(d<best){best=d;closest=p-signedDistance(plane,p)*plane.normal;}
      }
      if(best<.012&&(closest-fc).norm()<.06){
        const double half=legacy->edge*.5;
        const std::array<Eigen::Vector3d,4> c{{closest-(x+y)*half,closest+(x-y)*half,
          closest+(x+y)*half,closest+(-x+y)*half}};
        seeds.push_back({"CAD_POSE",project(c)});
      }
    }
    seeds.push_back({"CLOUD",project(raw)});
    // A raw mask quad supplies only a search seed for a front-facing face.
    // No mask-derived boundary is accepted without current RGB-D support.
    if(!mask.empty()&&std::abs(plane.normal.z())>=.90&&seeds.size()<2)
      seeds.push_back({"MASK_QUAD",{}});
    for(auto& seed:seeds){
      if(!budget()){audit.detail="TIME_BUDGET";return {};}
      if(seed.first=="MASK_QUAD"){
        // Only compute the mask fallback when needed, and only on its
        // padded bounding ROI. A clipped silhouette is not a full face.
        const auto box=cv::boundingRect(mask);
        if(box.area()>0&&box.x>=5&&box.y>=5&&box.br().x<=mask.cols-5&&box.br().y<=mask.rows-5){
          const cv::Rect roi(box.x-5,box.y-5,box.width+10,box.height+10);
          seed.second=previewFrontMaskQuad(mask(roi),1.,1.);
          for(auto& p:seed.second){p.x+=roi.x;p.y+=roi.y;}
        }
      }
      if(seed.second.size()!=4)continue;
      audit.search_init=seed.first;
      std::array<JointEdgePoint,4> initial{},corners{};
      for(size_t i=0;i<4;++i)initial[i]={seed.second[i].x,seed.second[i].y};
      auto boundary=[&](JointEdgePoint p,JointEdgePoint out){
        return jointRgbdBoundary(m,o.plane_index,rgb,K,D,depth_at,p,out,context);
      };
      // Size-dependent pixel search bandwidth, not a size constraint.
      const double short_px=std::min(jointNorm(initial[1]-initial[0]),jointNorm(initial[3]-initial[0]));
      const int radius=std::clamp(int(std::ceil(.16*short_px)),16,40);
      JointEdgeAudit ja;
      const auto begin=std::chrono::steady_clock::now();
      const bool found=fitJointRgbdQuad(initial,radius,grad,boundary,rectify,unrectify,budget,corners,ja);
      audit.edge_fit_ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
      // Preserve the most complete failure, and record the successful seed.
      const size_t gradient_total=audit.joint.gradient_peaks+ja.gradient_peaks,
        boundary_total=audit.joint.boundary_peaks+ja.boundary_peaks;
      if(ja.found>=audit.joint.found)audit.joint=ja;
      audit.joint.gradient_peaks=gradient_total;audit.joint.boundary_peaks=boundary_total;
      if(!found){audit.detail="RGB_JOINT_FOUR_EDGES";continue;}
      std::vector<cv::Point2d> observed;for(auto p:corners)observed.emplace_back(p.x,p.y);
      std::string why;
      auto obs=measureObservedRgbdFace(m,o.plane_index,observed,rgb,K,D,depth_at,why,context);
      if(!obs){audit.detail=why;
        if(why=="RAYS"||why=="GRAZING"||why=="RANGE")for(auto& s:audit.joint.side)s="NO_PLANE_INTERSECT";
        continue;
      }
      obs->search_init=seed.first;audit.detail="MEASURED_RGBD";return obs;
    }
  }
  if(audit.detail.empty())audit.detail="NO_VALID_FACE";
  return {};
}
} // namespace nvwa
