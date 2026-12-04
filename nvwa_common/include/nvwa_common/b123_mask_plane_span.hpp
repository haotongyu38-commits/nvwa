#pragma once
// Model-free RGB silhouette / metric depth-plane extent experiment.
// Never used to certify CAD dimensions or modify the production geometry.
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>
namespace nvwa { namespace b123 {
struct MetricFace {
  cv::Vec3d normal{};
  double offset=0.,rms=0.,fraction=0.;
  size_t inliers=0;
  std::array<cv::Vec3d,4> raw{};
  bool available=false;
};
struct MaskSpan {
  bool valid=false;
  const char* reason="NO_DOMINANT_FACE";
  std::array<double,2> depth{{-1.,-1.}},rgb{{-1.,-1.}},mad{{-1.,-1.}};
  std::array<double,4> extension{{-1.,-1.,-1.,-1.}};
  std::array<int,2> scans{};
  double facing=-1.;
};
inline double spanMedian(std::vector<double> a){
  std::sort(a.begin(),a.end());const size_t n=a.size();
  return n%2?a[n/2]:(a[n/2-1]+a[n/2])*.5;
}
inline bool spanFinite(const cv::Vec3d& p){
  return std::isfinite(p[0])&&std::isfinite(p[1])&&std::isfinite(p[2]);
}
// 9 central cross-sections in the depth outline's measured coordinate frame.
// A valid section must have exactly two contour crossings, no hole bridging.
inline bool sectionSpans(const std::vector<cv::Point2d>& poly,int axis,
    double lo,double hi,double& low,double& high,double& mad,int& count){
  std::vector<double> left,right,width;
  for(int i=0;i<9;++i){
    const double line=lo+(hi-lo)*(.2+.6*(i+.5)/9.);
    std::vector<double> intersections;
    for(size_t k=0;k<poly.size();++k){
      const auto a=poly[k],b=poly[(k+1)%poly.size()];
      const double u=axis?a.y:a.x,v=axis?b.y:b.x;
      const double p=axis?a.x:a.y,q=axis?b.x:b.y;
      if((p<=line&&q>line)||(q<=line&&p>line))
        intersections.push_back(u+(v-u)*(line-p)/(q-p));
    }
    if(intersections.size()!=2)continue;
    const auto mm=std::minmax_element(intersections.begin(),intersections.end());
    left.push_back(*mm.first);right.push_back(*mm.second);
    width.push_back(*mm.second-*mm.first);
  }
  count=int(width.size());if(count<7)return false;
  low=spanMedian(left);high=spanMedian(right);
  const double med=spanMedian(width);
  for(auto& x:width)x=std::abs(x-med);
  mad=spanMedian(width);
  // A trapezoid or tilted bounding axis must not masquerade as a square.
  return high>low&&mad<=.004&&std::abs((high-low)-med)<=.004;
}
inline MaskSpan measureMaskSpan(const MetricFace& f,const cv::Mat& mask,
    const cv::Mat& K,const cv::Mat& D){
  MaskSpan r;
  if(!f.available)return r;
  if(f.inliers<80||f.fraction<.90||!std::isfinite(f.rms)||f.rms>.006){
    r.reason="WEAK_DOMINANT_PLANE";return r;
  }
  if(!spanFinite(f.normal)||!std::isfinite(f.offset)||std::abs(cv::norm(f.normal)-1.)>1e-3){
    r.reason="INVALID_PLANE";return r;
  }
  for(const auto& p:f.raw)if(!spanFinite(p)||p[2]<=.15){r.reason="INVALID_OUTLINE";return r;}
  const auto origin=f.raw[0];
  cv::Vec3d u=f.raw[1]-origin,v=f.raw[3]-origin;
  const double w=cv::norm(u),h=cv::norm(v);
  if(w<.045||h<.045||w>.8||h>.8){r.reason="INVALID_OUTLINE";return r;}
  r.depth={w,h};u/=w;v/=h;
  if(std::abs(u.dot(v))>.02||std::abs(u.dot(f.normal))>.02||std::abs(v.dot(f.normal))>.02){
    r.reason="INVALID_OUTLINE";return r;
  }
  const cv::Vec3d center=(f.raw[0]+f.raw[1]+f.raw[2]+f.raw[3])*.25;
  r.facing=std::abs(f.normal.dot(center))/cv::norm(center);
  if(!std::isfinite(r.facing)||r.facing<.85){r.reason="OBLIQUE_FACE";return r;}
  if(mask.empty()||mask.type()!=CV_8UC1){r.reason="INVALID_MASK";return r;}
  if(K.type()!=CV_64FC1||K.rows!=3||K.cols!=3||!cv::checkRange(K)||
     K.at<double>(0,0)<=0||K.at<double>(1,1)<=0){r.reason="INVALID_CALIB";return r;}
  try{
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask,contours,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_NONE);
    if(contours.empty()){r.reason="EMPTY_MASK";return r;}
    size_t best=0;double area=0.,total=0.;
    for(size_t i=0;i<contours.size();++i){
      const double a=std::abs(cv::contourArea(contours[i]));total+=a;
      if(a>area){area=a;best=i;}
    }
    if(area<400||area<.97*total){r.reason="FRAGMENTED_MASK";return r;}
    const auto& c=contours[best];const auto b=cv::boundingRect(c);
    if(b.x<2||b.y<2||b.x+b.width>mask.cols-2||b.y+b.height>mask.rows-2){
      r.reason="CLIPPED_MASK";return r;
    }
    std::vector<cv::Point> hull;cv::convexHull(c,hull);
    const double hull_area=std::abs(cv::contourArea(hull));
    if(hull_area<=0||area<.96*hull_area||
       cv::countNonZero(mask)<.95*area){r.reason="NON_RECTANGULAR_MASK";return r;}
    if(c.size()>8192){r.reason="CONTOUR_BUDGET";return r;}
    std::vector<cv::Point2d> px,ray,poly;px.reserve(c.size());
    for(const auto& p:c)px.emplace_back(p.x,p.y);
    cv::undistortPoints(px,ray,K,D);
    for(const auto& q:ray){
      const cv::Vec3d d(q.x,q.y,1.);
      const double den=f.normal.dot(d);
      if(!std::isfinite(den)||std::abs(den)<.25){r.reason="RAY_PARALLEL";return r;}
      const double z=-f.offset/den;
      if(!std::isfinite(z)||z<.15||z>4.){r.reason="RAY_OUT_OF_RANGE";return r;}
      const auto x=d*z-origin;poly.emplace_back(x.dot(u),x.dot(v));
    }
    double l[2]{},hi[2]{};
    const bool a=sectionSpans(poly,0,0.,h,l[0],hi[0],r.mad[0],r.scans[0]);
    const bool b_ok=sectionSpans(poly,1,0.,w,l[1],hi[1],r.mad[1],r.scans[1]);
    if(!a||!b_ok){r.reason="UNSTABLE_CROSS_SECTIONS";return r;}
    r.rgb={hi[0]-l[0],hi[1]-l[1]};
    r.extension={-l[0],hi[0]-w,-l[1],hi[1]-h};
    // No nominal-size prior. Reject unexplained expansion/shrinkage against
    // the actual depth footprint; this does not prove the RGB edge is physical.
    for(double d:r.extension)if(d<-.008||d>.025){r.reason="MASK_DEPTH_BOUNDARY_CONFLICT";return r;}
    r.valid=true;r.reason="OK";
  }catch(const cv::Exception&){r.reason="CV_EXCEPTION";}
  return r;
}
}} // nvwa::b123
