#pragma once
#include <nvwa_common/physical_cad.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace nvwa {
struct B128MetricRect {
  std::optional<LocalCube> cube;
  std::string reason="NO_SUPPORTED_RECT";
  double z=0., width=0., height=0., plane_fraction=0., mask_iou=0.;
  double mask_coverage=0., cloud_coverage=0.;
  int sides=0,corners=0,interior=0;
};
// Unlike the perspective image quad, this fits the rectangle in metric
// coordinates of an actually observed plane. Its hypotheses are tested
// against the full native instance silhouette AND all current cloud points.
// No detector label, hidden-face observation or historical point is used.
// The caller must keep these initial experimental results preview-only.
inline B128MetricRect b128MetricRect(const MeasuredCuboid& measured,
    const std::vector<Eigen::Vector3d>& cloud,const cv::Mat& mask,
    const cv::Mat& K,const cv::Mat& D,bool veto_top){
  B128MetricRect out;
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
  if(out.z<2.||out.z>4.){out.reason="DISTANCE";return out;}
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
  // At most three existing measured planes. No extra RANSAC loop.
  for(size_t i=0;i<std::min<size_t>(3,measured.planes.size());++i){
    const auto& plane=measured.planes[i];
    if(plane.inliers.size()<40||!plane.normal.allFinite()||
       std::abs(plane.normal.norm()-1.)>.01||!std::isfinite(plane.offset)||
       !std::isfinite(plane.rmse)||plane.rmse>.012)continue;
    Eigen::Vector3d n=plane.normal;
    const Eigen::Vector3d origin=-plane.offset*n;
    if(n.dot(origin)>0)n=-n;
    if(std::abs(n.z())<.35)continue;
    const Eigen::Vector3d u=n.unitOrthogonal(),v=n.cross(u).normalized();
    std::vector<cv::Point2f> xy;xy.reserve(cloud.size());
    double residual=0.;
    for(const auto& p:cloud){
      const double d=signedDistance(plane,p);
      if(std::abs(d)>band)continue;
      const Eigen::Vector3d q=p-origin;
      xy.emplace_back(float(q.dot(u)),float(q.dot(v)));residual+=d*d;
    }
    out.plane_fraction=double(xy.size())/cloud.size();
    if(xy.size()<80||out.plane_fraction<.35||
       std::sqrt(residual/xy.size())>std::min(.012,.70*band)){
      out.reason="PLANE_SUPPORT";continue;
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
    out.width=r-l;out.height=b-t;
    if(out.width<.15||out.height<.15||out.width>.40||out.height>.40){
      out.reason="METRIC_EXTENT";continue;
    }
    const double a0=(l+r)*.5,b0=(t+b)*.5;
    for(double edge:{.20,.35}){
      if(edge<.25&&veto_top)continue;
      if(std::abs(out.width-edge)>.035||std::abs(out.height-edge)>.035){
        out.reason="METRIC_SIZE";continue;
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
      out.sides=0;for(const auto& side:sides)
        out.sides+=std::count(side.begin(),side.end(),true)>=4;
      out.corners=std::count_if(corners.begin(),corners.end(),[](int n){return n>=2;});
      out.interior=std::count(interior.begin(),interior.end(),true);
      if(out.sides!=4||out.corners!=4||out.interior<12){
        out.reason="RECT_SUPPORT";continue;
      }
      const Eigen::Vector3d fc=origin+a0*x+b0*y;
      if(!fc.allFinite()||fc.z()<.15||n.dot(fc.normalized())>-.20){
        out.reason="FACE_DIRECTION";continue;
      }
      LocalCube q;q.edge=edge;q.center=fc-half*n;
      q.axes.col(0)=x;q.axes.col(1)=y;q.axes.col(2)=x.cross(y).normalized();
      q.size_status=CadSizeStatus::NOT_MEASURED;
      q.size_raw_width_m=out.width;q.size_raw_height_m=out.height;
      q.size_corner_support=out.corners;q.size_side_support=out.sides;
      q.inferred=true; // experimental display only, never tower evidence
      size_t good=0;
      for(const auto& pt:cloud){
        const Eigen::Vector3d d=(q.axes.transpose()*(pt-q.center)).cwiseAbs();
        // Range-dependent residual, but not a range-dependent object size.
        if(d.maxCoeff()<=half+.025&&std::abs(d.maxCoeff()-half)<=band)++good;
      }
      q.coverage=double(good)/cloud.size();out.cloud_coverage=q.coverage;
      if(q.coverage<.85){out.reason="CLOUD_COVERAGE";continue;}
      std::vector<cv::Point3d> xyz;
      for(const auto& pt:q.vertices()){
        if(!pt.allFinite()||pt.z()<.15)break;
        xyz.emplace_back(pt.x(),pt.y(),pt.z());
      }
      if(xyz.size()!=8){out.reason="PROJECTION";continue;}
      std::vector<cv::Point2d> px;
      cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,px);
      std::vector<cv::Point> poly,hull;
      for(const auto& pt:px){
        if(!std::isfinite(pt.x)||!std::isfinite(pt.y)||
           pt.x<5||pt.y<5||pt.x>=mask.cols-5||pt.y>=mask.rows-5)break;
        poly.emplace_back(cvRound(pt.x),cvRound(pt.y));
      }
      if(poly.size()!=8){out.reason="PROJECTED_CLIP";continue;}
      cv::convexHull(poly,hull);
      const cv::Rect roi=bounds|cv::boundingRect(hull);
      if(roi.area()>250000){out.reason="PROJECTED_AREA";continue;}
      for(auto& pt:hull)pt-=roi.tl();
      cv::Mat silhouette=cv::Mat::zeros(roi.size(),CV_8UC1),binary,overlap;
      cv::fillConvexPoly(silhouette,hull,cv::Scalar(255));
      cv::compare(mask(roi),0,binary,cv::CMP_GT);
      cv::bitwise_and(silhouette,binary,overlap);
      const int hit=cv::countNonZero(overlap),area=cv::countNonZero(silhouette);
      out.mask_coverage=double(hit)/mask_area;
      out.mask_iou=double(hit)/std::max(1,area+mask_area-hit);
      if(!area||out.mask_coverage<.90||double(hit)/area<.85||out.mask_iou<.82){
        out.reason="SILHOUETTE";continue;
      }
      B128MetricRect accepted=out;accepted.cube=q;accepted.reason="PREVIEW_SUPPORTED";
      if(best&&(std::abs(best->cube->edge-edge)>.001||
          (best->cube->center-q.center).norm()>.04))ambiguous=true;
      if(!best||accepted.mask_iou>best->mask_iou)best=accepted;
    }
  }
  if(ambiguous){out.reason="AMBIGUOUS_RECT";return out;}
  return best?*best:out;
}
} // namespace nvwa
