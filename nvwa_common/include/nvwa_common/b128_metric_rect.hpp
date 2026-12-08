#pragma once
#include <nvwa_common/physical_cad.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace nvwa {
// These are candidate-admission windows, not certified dimensions.
// The local range_noise.hpp is not yet on the remote integration base.
// Use the existing range band as a temporary TOP lower-bound rim;
// do not add another depth-noise curve. Keep TOP upper at the explicitly
// requested 265mm rather than .20+.55*.20 (which is actually 310mm).
inline bool b128MetricSizeAllowed(double width,double height,double edge,double band){
  if(!std::isfinite(width)||!std::isfinite(height)||!std::isfinite(band)||band<0.)return false;
  const bool top=std::abs(edge-.20)<.001;
  if(!top&&std::abs(edge-.35)>=.001)return false;
  const double lo=top? .20-.025-std::clamp(band,0.,.024):.35-.025;
  const double hi=top?.265:.35+ .55*.35;
  return width>=lo&&height>=lo&&width<=hi&&height<=hi;
}
inline bool b128MetricPlaneSupport(size_t hits,size_t total){
  return total>0&&hits>=80&&double(hits)/total>=.20;
}
inline const char* b128MetricSkip(bool enabled,bool has_cube,bool raw,
    double outline,double span,bool border_ok,double z){
  if(!enabled)return "DISABLED";
  if(has_cube)return "SKIP_HAS_CUBE";
  if(!raw)return "SKIP_SOURCE";
  if(!std::isfinite(outline)||outline>.40)return "SKIP_OUTLINE";
  if(!std::isfinite(span)||span>.40)return "SKIP_SPAN";
  if(!border_ok)return "SKIP_BORDER";
  // B129 P1: distance is a physical admission limit, not a proxy for
  // whether the perspective quad gate is reliable. All evidence gates
  // below remain unchanged; this path remains inferred/display-only.
  if(!std::isfinite(z)||z<.60||z>4.)return "SKIP_DISTANCE";
  return "ELIGIBLE";
}
// Shared far recovery budget when the experiment is enabled. Preserve
// the original far-mask cap (3), and its behavior when the experiment is off.
inline const char* b128RecoveryBudget(bool enabled,bool metric,size_t far_count,
    size_t metric_count,bool fresh,int64_t elapsed_ns){
  if(!fresh||elapsed_ns>=21000000LL)return "TIME";
  if(enabled&&(far_count+metric_count>=4))return "SHARED_COUNT";
  if(!metric&&far_count>=3)return "FAR_COUNT";
  if(metric&&metric_count>=4)return "METRIC_COUNT";
  return "OK";
}
struct B128MetricRect {
  std::optional<LocalCube> cube;
  std::string reason="NO_SUPPORTED_RECT";
  double z=0., width=0., height=0., plane_fraction=0., mask_iou=0.;
  double mask_coverage=0., cloud_coverage=0.;
  // V4: cloud_coverage is the new selected-plane metric. Preserve the
  // historical all-cloud surface metric separately for cross-version audits.
  double plane_cover=0.,foreign_fraction=0.,surface_coverage=0.;
  double selected_plane_fraction=0.,plane_rms=0.;
  int selected_plane=-1;
  size_t plane_tests=0;
  int sides=0,corners=0,interior=0;
  int ground_side=-1,side_mask=0;
  // W0: diagnostic-only snapshot of the exact candidate tested at CLOUD_COVERAGE.
  // A rejected hypothesis is NOT a usable cube and must never escape as one.
  std::optional<LocalCube> audit_volume;
  double audit_band=0.;
};
// V4: optical +Y down remains a diagnostic, not an acceptance gate.
// V3 contact-edge hypothesis failed (2/66 in the rejected 3-side subset).
// Allow one missing side in any direction; do not assert why it is absent.
// Side order must match the sampling loop: -x,+x,-y,+y.
inline bool b128MetricContactSupport(B128MetricRect& candidate,
    const Eigen::Vector3d& fc,const Eigen::Vector3d& x,const Eigen::Vector3d& y,double half,
    const std::array<std::array<bool,5>,4>& sides,const std::array<int,4>& corners,
    const std::array<bool,16>& interior){
  const std::array<Eigen::Vector3d,4> side_mid{
    fc-half*x,fc+half*x,fc-half*y,fc+half*y};
  int ground=0;double gy=side_mid[0].y();
  for(int k=1;k<4;++k)if(side_mid[k].y()>gy){gy=side_mid[k].y();ground=k;}
  candidate.sides=0;candidate.side_mask=0;
  for(int k=0;k<4;++k){
    if(std::count(sides[k].begin(),sides[k].end(),true)>=4){
      ++candidate.sides;candidate.side_mask|=1<<k;
    }
  }
  candidate.corners=std::count_if(corners.begin(),corners.end(),[](int n){return n>=2;});
  candidate.interior=std::count(interior.begin(),interior.end(),true);
  candidate.ground_side=ground;
  return candidate.sides>=3&&candidate.corners>=3&&candidate.interior>=12;
}
// Unlike the perspective image quad, this fits the rectangle in metric
// coordinates of an actually observed plane. Its hypotheses are tested
// against the full native instance silhouette AND all current cloud points.
// No detector label, hidden-face observation or historical point is used.
// The caller must keep these initial experimental results preview-only.
inline B128MetricRect b128MetricRect(const MeasuredCuboid& measured,
    const std::vector<Eigen::Vector3d>& cloud,const cv::Mat& mask,
    const cv::Mat& K,const cv::Mat& D,bool veto_top,bool surface_audit=false){
  B128MetricRect out;
  // The measured-size veto remains active in the caller and all verified
  // paths. Only this inferred preview may test a competing 200mm hypothesis.
  (void)veto_top;
  if(cloud.size()<80||cloud.size()>1600||mask.empty()||
     mask.type()!=CV_8UC1||mask.cols>4096||mask.rows>4096||K.empty()){
    out.reason="INVALID_INPUT";return out;
  }
  std::vector<double> zs;zs.reserve(cloud.size());
  for(const auto& p:cloud){
    if(!p.allFinite()||p.z()<.15||p.z()>4.){out.reason="INVALID_CLOUD";return out;}
    zs.push_back(p.z());
  }
  std::nth_element(zs.begin(),zs.begin()+zs.size()/2,zs.end());
  out.z=zs[zs.size()/2];
  if(out.z<.60||out.z>4.){out.reason="DISTANCE";return out;}
  const double band=std::clamp(.0032*out.z*out.z,.010,.024);
  const double side_tol=std::clamp(.014+.5*band,.020,.027);
  const auto bounds=cv::boundingRect(mask);
  const int mask_area=cv::countNonZero(mask);
  if(mask_area<400||bounds.area()>250000||
     bounds.x<5||bounds.y<5||bounds.br().x>mask.cols-5||bounds.br().y>mask.rows-5){
    out.reason="MASK_AREA_OR_CLIP";return out;
  }
  std::optional<B128MetricRect> best;
  bool ambiguous=false;
  double max_fraction=0.;
  size_t plane_tests=0;
  int deepest=-1;
  B128MetricRect failure=out;
  auto record=[&](const B128MetricRect& trial,const char* why,int stage){
    // A later unsupported size/plane cannot erase a deeper failure.
    if(stage>deepest||(stage==deepest&&trial.selected_plane_fraction>failure.selected_plane_fraction)){
      failure=trial;failure.reason=why;deepest=stage;
    }
  };
  // At most three existing measured planes. No extra RANSAC loop.
  for(size_t i=0;i<std::min<size_t>(3,measured.planes.size());++i){
    const auto& plane=measured.planes[i];
    B128MetricRect trial;trial.z=out.z;trial.selected_plane=int(i);
    ++plane_tests;
    if(plane.inliers.size()<40){record(trial,"PLANE_SUPPORT",0);continue;}
    if(!plane.normal.allFinite()||std::abs(plane.normal.norm()-1.)>.01||
       !std::isfinite(plane.offset)){record(trial,"PLANE_INVALID",0);continue;}
    if(!std::isfinite(plane.rmse)||plane.rmse>.012){
      trial.plane_rms=plane.rmse;record(trial,"PLANE_RMS",1);continue;
    }
    Eigen::Vector3d n=plane.normal;
    const Eigen::Vector3d origin=-plane.offset*n;
    if(n.dot(origin)>0)n=-n;
    if(std::abs(n.z())<.35){record(trial,"PLANE_GRAZING",0);continue;}
    const Eigen::Vector3d u=n.unitOrthogonal(),v=n.cross(u).normalized();
    std::vector<cv::Point2f> xy;xy.reserve(cloud.size());
    double residual=0.;
    for(const auto& p:cloud){
      const double d=signedDistance(plane,p);
      if(std::abs(d)>band)continue;
      const Eigen::Vector3d q=p-origin;
      xy.emplace_back(float(q.dot(u)),float(q.dot(v)));residual+=d*d;
    }
    trial.selected_plane_fraction=double(xy.size())/cloud.size();
    max_fraction=std::max(max_fraction,trial.selected_plane_fraction);
    trial.plane_rms=xy.empty()?0.:std::sqrt(residual/xy.size());
    if(!b128MetricPlaneSupport(xy.size(),cloud.size())){
      record(trial,"PLANE_SUPPORT",0);continue;
    }
    if(trial.plane_rms>std::min(.012,.70*band)){
      record(trial,"PLANE_RMS",1);continue;
    }
    const auto rr=cv::minAreaRect(xy);
    const double theta=rr.angle*3.14159265358979323846/180.;
    const double co=std::cos(theta),sn=std::sin(theta);
    Eigen::Vector3d x=co*u+sn*v,y=-sn*u+co*v;
    std::vector<double> xx,yy;xx.reserve(xy.size());yy.reserve(xy.size());
    std::vector<Eigen::Vector2d> uv;uv.reserve(xy.size());
    for(const auto& p:xy){
      const double a=co*p.x+sn*p.y,b=-sn*p.x+co*p.y;
      xx.push_back(a);yy.push_back(b);uv.emplace_back(a,b);
    }
    std::sort(xx.begin(),xx.end());std::sort(yy.begin(),yy.end());
    const size_t trim=xx.size()/100;
    const double l=xx[trim],r=xx[xx.size()-1-trim],t=yy[trim],b=yy[yy.size()-1-trim];
    trial.width=r-l;trial.height=b-t;
    if(trial.width<.15||trial.height<.15||
       trial.width>.35+.55*.35||trial.height>.35+.55*.35){
      record(trial,"METRIC_EXTENT",2);continue;
    }
    const double a0=(l+r)*.5,b0=(t+b)*.5;
    for(double edge:{.20,.35}){
      B128MetricRect candidate=trial;
      if(!b128MetricSizeAllowed(trial.width,trial.height,edge,band)){
        record(candidate,"METRIC_SIZE",3);continue;
      }
      const double half=edge*.5;
      std::array<std::array<bool,5>,4> sides{};
      std::array<int,4> corners{};
      std::array<bool,16> interior{};
      for(const auto& p:uv){
        const double a=p.x()-a0,b=p.y()-b0;
        if(std::abs(a)>half+side_tol||std::abs(b)>half+side_tol)continue;
        const int ia=std::clamp(int((a+half)/edge*5),0,4);
        const int ib=std::clamp(int((b+half)/edge*5),0,4);
        if(std::abs(a+half)<=side_tol)sides[0][ib]=true;
        if(std::abs(a-half)<=side_tol)sides[1][ib]=true;
        if(std::abs(b+half)<=side_tol)sides[2][ia]=true;
        if(std::abs(b-half)<=side_tol)sides[3][ia]=true;
        if(std::abs(a)<=half&&std::abs(b)<=half){
          const int ia4=std::clamp(int((a+half)/edge*4),0,3);
          const int ib4=std::clamp(int((b+half)/edge*4),0,3);
          interior[ia4*4+ib4]=true;
        }
        for(int j=0;j<4;++j){
          const double ca=(j&1)?half:-half,cb=(j&2)?half:-half;
          if(std::hypot(a-ca,b-cb)<=.035)++corners[j];
        }
      }
      const Eigen::Vector3d fc=origin+a0*x+b0*y;
      if(!b128MetricContactSupport(candidate,fc,x,y,half,sides,corners,interior)){
        record(candidate,"RECT_SUPPORT",4);continue;
      }
      if(!fc.allFinite()||fc.z()<.15||n.dot(fc.normalized())>-.20){
        record(candidate,"FACE_DIRECTION",5);continue;
      }
      LocalCube q;q.edge=edge;q.center=fc-half*n;
      q.axes.col(0)=x;q.axes.col(1)=y;q.axes.col(2)=x.cross(y).normalized();
      q.size_status=CadSizeStatus::NOT_MEASURED;
      q.size_raw_width_m=candidate.width;q.size_raw_height_m=candidate.height;
      q.size_corner_support=candidate.corners;q.size_side_support=candidate.sides;
      q.inferred=true; // experimental display only, never tower evidence
      // V4: selected-plane extent support plus incompatible interior points.
      // Outside spill is tolerated by this preview gate, but the unchanged
      // full-mask silhouette gate still has to pass. This is not a certified
      // surface fit. Retain V3's surface coverage for diagnosis.
      size_t plane_in=0;
      for(const auto& p:uv)
        if(std::abs(p.x()-a0)<=half+side_tol&&std::abs(p.y()-b0)<=half+side_tol)++plane_in;
      const double plane_cover=double(plane_in)/double(std::max<size_t>(1,uv.size()));
      size_t foreign=0,good=0;
      for(const auto& pt:cloud){
        const Eigen::Vector3d d=(q.axes.transpose()*(pt-q.center)).cwiseAbs();
        const double extent=d.maxCoeff();
        if(extent<half-.5*band)++foreign;
        if(extent<=half+.025&&std::abs(extent-half)<=band)++good;
      }
      const double foreign_frac=double(foreign)/double(std::max<size_t>(1,cloud.size()));
      q.coverage=plane_cover;candidate.cloud_coverage=plane_cover;
      candidate.plane_cover=plane_cover;
      candidate.foreign_fraction=foreign_frac;
      candidate.surface_coverage=double(good)/cloud.size();
      if(surface_audit){candidate.audit_volume=q;candidate.audit_band=band;}
      if(plane_cover<.90||foreign_frac>.05){record(candidate,"CLOUD_COVERAGE",6);continue;}
      std::vector<cv::Point3d> xyz;
      for(const auto& pt:q.vertices()){
        if(!pt.allFinite()||pt.z()<.15)break;
        xyz.emplace_back(pt.x(),pt.y(),pt.z());
      }
      if(xyz.size()!=8){record(candidate,"PROJECTION",7);continue;}
      std::vector<cv::Point2d> px;
      cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,px);
      std::vector<cv::Point> poly,hull;
      for(const auto& pt:px){
        if(!std::isfinite(pt.x)||!std::isfinite(pt.y)||
           pt.x<5||pt.y<5||pt.x>=mask.cols-5||pt.y>=mask.rows-5)break;
        poly.emplace_back(cvRound(pt.x),cvRound(pt.y));
      }
      if(poly.size()!=8){record(candidate,"PROJECTED_CLIP",8);continue;}
      cv::convexHull(poly,hull);
      const cv::Rect roi=bounds|cv::boundingRect(hull);
      if(roi.area()>250000){record(candidate,"PROJECTED_AREA",9);continue;}
      for(auto& pt:hull)pt-=roi.tl();
      cv::Mat silhouette=cv::Mat::zeros(roi.size(),CV_8UC1),binary,overlap;
      cv::fillConvexPoly(silhouette,hull,cv::Scalar(255));
      cv::compare(mask(roi),0,binary,cv::CMP_GT);
      cv::bitwise_and(silhouette,binary,overlap);
      const int hit=cv::countNonZero(overlap),area=cv::countNonZero(silhouette);
      candidate.mask_coverage=double(hit)/mask_area;
      candidate.mask_iou=double(hit)/std::max(1,area+mask_area-hit);
      if(!area||candidate.mask_coverage<.90||double(hit)/area<.85||candidate.mask_iou<.82){
        record(candidate,"SILHOUETTE",10);continue;
      }
      B128MetricRect accepted=candidate;accepted.cube=q;accepted.reason="PREVIEW_SUPPORTED";
      if(best&&(std::abs(best->cube->edge-edge)>.001||
          (best->cube->center-q.center).norm()>.04))ambiguous=true;
      if(!best||accepted.mask_iou>best->mask_iou)best=accepted;
    }
  }
  B128MetricRect result=best?*best:failure;
  result.plane_fraction=max_fraction;result.plane_tests=plane_tests;
  if(ambiguous){result.cube.reset();result.reason="AMBIGUOUS_RECT";}
  return result;
}
} // namespace nvwa
