#pragma once
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <opencv2/calib3d.hpp>
#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>
#include <array>
namespace b54 {
struct TowerFlowResult {cv::Rect2d box;int inliers=0;double rms=0.;};
// Only clean, same-camera images. Never recursively propagate a predicted box.
inline std::optional<TowerFlowResult> followTowerBox(const cv::Mat& from,const cv::Mat& to,cv::Rect2d box){
  if(from.empty()||from.type()!=CV_8UC1||to.type()!=CV_8UC1||from.size()!=to.size()||
     !std::isfinite(box.x)||!std::isfinite(box.y)||!std::isfinite(box.width)||!std::isfinite(box.height))return {};
  const cv::Rect2d bounds(0,0,from.cols,from.rows);
  box=box&bounds;if(box.width<20||box.height<25)return {};
  const int x=int(std::ceil(box.x)),y=int(std::ceil(box.y));
  const cv::Rect roi(x,y,int(std::floor(box.x+box.width))-x,int(std::floor(box.y+box.height))-y);
  if(roi.width<20||roi.height<25)return {};
  cv::Mat mask=cv::Mat::zeros(from.size(),CV_8UC1);mask(roi).setTo(255);
  std::vector<cv::Point2f> p,q,back;std::vector<uchar> a,b;std::vector<float> ea,eb;
  cv::goodFeaturesToTrack(from,p,64,.015,7.,mask,5);
  if(p.size()<8)return {};
  cv::calcOpticalFlowPyrLK(from,to,p,q,a,ea,{21,21},3);
  cv::calcOpticalFlowPyrLK(to,from,q,back,b,eb,{21,21},3);
  std::vector<cv::Point2f> src,dst;
  for(size_t i=0;i<p.size();++i)if(a[i]&&b[i]&&ea[i]<=25.&&
    std::isfinite(q[i].x)&&std::isfinite(q[i].y)&&cv::norm(p[i]-back[i])<=1.25&&
    q[i].x>=0&&q[i].y>=0&&q[i].x<to.cols&&q[i].y<to.rows){
      src.push_back(p[i]);dst.push_back(q[i]);
    }
  if(src.size()<8)return {};
  cv::Mat inliers;
  const cv::Mat A=cv::estimateAffinePartial2D(src,dst,inliers,cv::RANSAC,2.,100,.99,10);
  if(A.empty()||A.type()!=CV_64F||!cv::checkRange(A)||inliers.total()!=src.size())return {};
  const double scale=std::hypot(A.at<double>(0,0),A.at<double>(1,0));
  const double angle=std::abs(std::atan2(A.at<double>(1,0),A.at<double>(0,0)));
  if(scale<.78||scale>1.28||angle>.30)return {};
  auto transform=[&](cv::Point2d p){return cv::Point2d(
    A.at<double>(0,0)*p.x+A.at<double>(0,1)*p.y+A.at<double>(0,2),
    A.at<double>(1,0)*p.x+A.at<double>(1,1)*p.y+A.at<double>(1,2));};
  int n=0;double err=0.;std::vector<cv::Point2f> spread;
  for(size_t i=0;i<src.size();++i)if(inliers.ptr<uchar>()[i]){
    const cv::Point2d d=transform(src[i])-cv::Point2d(dst[i]);err+=d.dot(d);++n;spread.push_back(src[i]);
  }
  if(n<8||n<.70*src.size())return {};
  const auto support=cv::boundingRect(spread);
  if(support.width<.35*box.width||support.height<.35*box.height)return {};
  const double rms=std::sqrt(err/n);if(rms>1.5)return {};
  const auto center=transform({box.x+box.width*.5,box.y+box.height*.5});
  if(cv::norm(center-cv::Point2d(box.x+box.width*.5,box.y+box.height*.5))>.35*std::max(box.width,box.height))return {};
  double x0=1e9,y0=1e9,x1=-1e9,y1=-1e9;
  for(double u:{box.x,box.x+box.width})for(double v:{box.y,box.y+box.height}){
    auto z=transform({u,v});x0=std::min(x0,z.x);y0=std::min(y0,z.y);x1=std::max(x1,z.x);y1=std::max(y1,z.y);
  }
  const cv::Rect2d result=cv::Rect2d(x0,y0,x1-x0,y1-y0)&bounds;
  if(result.width<20||result.height<25)return {};
  return TowerFlowResult{result,n,rms};
}
}
