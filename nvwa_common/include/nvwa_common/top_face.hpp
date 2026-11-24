#pragma once
#include <opencv2/imgproc.hpp>
#include <opencv2/core.hpp>
#include <array>
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>
namespace nvwa {
struct TopFaceState {
  std::string orientation="UNKNOWN";
  double red_fraction=0,blue_fraction=0,confidence=0;
  bool valid=false;
};
inline TopFaceState estimateTopFaceBgr(
    const cv::Mat& bgr,
    const std::array<cv::Point2f,4>& image_top_corners,
    int size=128) {
  TopFaceState out;
  if(bgr.empty() || bgr.type()!=CV_8UC3 || size<32)return out;
  for(auto p:image_top_corners)
    if(!std::isfinite(p.x)||!std::isfinite(p.y)||p.x<0||p.y<0||
       p.x>=bgr.cols||p.y>=bgr.rows)return out;
  std::vector<cv::Point2f> contour(image_top_corners.begin(),image_top_corners.end());
  if(!cv::isContourConvex(contour)||std::abs(cv::contourArea(contour))<100)return out;
  const std::array<cv::Point2f,4> dest{{
    cv::Point2f(0,0),cv::Point2f(float(size-1),0),
    cv::Point2f(float(size-1),float(size-1)),cv::Point2f(0,float(size-1))}};
  auto H=cv::getPerspectiveTransform(image_top_corners.data(),dest.data());
  if(!cv::checkRange(H))return out;
  cv::Mat warped,hsv;
  cv::warpPerspective(bgr,warped,H,cv::Size(size,size),
                      cv::INTER_LINEAR,cv::BORDER_CONSTANT,cv::Scalar(0,0,0));
  cv::cvtColor(warped,hsv,cv::COLOR_BGR2HSV);
  cv::Mat red_low,red_high,red,blue,blue_mask;
  cv::inRange(hsv,cv::Scalar(0,80,65),cv::Scalar(12,255,255),red_low);
  cv::inRange(hsv,cv::Scalar(170,80,65),cv::Scalar(179,255,255),red_high);
  cv::bitwise_or(red_low,red_high,red);
  cv::inRange(hsv,cv::Scalar(95,70,65),cv::Scalar(135,255,255),blue_mask);
  const int margin=size/10;
  const cv::Rect area(margin,margin,size-2*margin,size-2*margin);
  red=red(area);blue=blue_mask(area);
  const auto nred=cv::countNonZero(red),nblue=cv::countNonZero(blue);
  const double total=double(area.area());
  out.red_fraction=nred/total;out.blue_fraction=nblue/total;
  if(out.red_fraction>=.85 && out.blue_fraction<=.05){
    out.orientation="RED_UP";out.confidence=out.red_fraction;out.valid=true;return out;
  }
  if(out.blue_fraction>=.85 && out.red_fraction<=.05){
    out.orientation="BLUE_UP";out.confidence=out.blue_fraction;out.valid=true;return out;
  }
  if(nred<total*.10 || nblue<total*.10)return out;
  cv::Moments mr=cv::moments(red,true),mb=cv::moments(blue,true);
  if(mr.m00<=0||mb.m00<=0)return out;
  const double dx=mr.m10/mr.m00-mb.m10/mb.m00;
  const double dy=mr.m01/mr.m00-mb.m01/mb.m00;
  const double dominant=std::max(std::abs(dx),std::abs(dy));
  if(dominant < area.width*.18)return out;
  if(std::abs(dx)>std::abs(dy)*1.25)
    out.orientation=dx<0?"RED_LEFT":"RED_RIGHT";
  else if(std::abs(dy)>std::abs(dx)*1.25)
    out.orientation=dy<0?"RED_TOP":"RED_BOTTOM";
  else return out; // diagonal or ambiguous; no event
  out.confidence=std::min(1.0,
    std::min(out.red_fraction,out.blue_fraction)*2.0+
    dominant/(double(size)*2.0));
  out.valid=true;
  return out;
}
} // namespace nvwa
