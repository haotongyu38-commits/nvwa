#pragma once
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <array>
#include <vector>
#include <cmath>
#include <utility>

namespace nvwa {
// A same-colour *tower* component, not an individual YOLO instance.
// Actual OpenCV morphology and connected components. Same-frame input only.
struct B130MaterialRegion {
  int color=-1,area=0;
  cv::Rect box;
  cv::Mat mask;
};
inline cv::Mat b130PureMaterial(const cv::Mat& hsv,int color){
  cv::Mat mask;if(hsv.empty()||hsv.type()!=CV_8UC3||color<0||color>1)return mask;
  if(color==0){
    cv::Mat high;cv::inRange(hsv,cv::Scalar(0,85,45),cv::Scalar(18,255,255),mask);
    cv::inRange(hsv,cv::Scalar(165,85,45),cv::Scalar(179,255,255),high);
    cv::bitwise_or(mask,high,mask);
  }else cv::inRange(hsv,cv::Scalar(90,85,45),cv::Scalar(140,255,255),mask);
  return mask;
}
// Isolate only plausible current TOP200 detector masks. This is a proposal
// partition, not a size/orientation certification. The caller keeps the
// original raw masks and all ordinary geometry unchanged.
template<class Depth>
inline bool b130AddTopExclusion(const cv::Mat& native_mask,cv::Mat& exclusion,
    double fx,double fy,Depth depth){
  if(native_mask.empty()||native_mask.type()!=CV_8UC1||exclusion.empty()||
      exclusion.type()!=CV_8UC1||!(fx>0.&&fy>0.))return false;
  const auto b=cv::boundingRect(native_mask);if(b.width<4||b.height<4)return false;
  const int step=std::max(1,int(std::ceil(std::sqrt(b.area()/256.))));
  std::vector<double> zs;int material=0;
  for(int y=b.y;y<b.y+b.height;y+=step)for(int x=b.x;x<b.x+b.width;x+=step){
    if(!native_mask.at<uint8_t>(y,x))continue;
    ++material;double z=depth(x,y);
    if(std::isfinite(z)&&z>.25&&z<=4.)zs.push_back(z);
  }
  if(zs.size()<24||zs.size()<.65*material)return false;
  auto mid=zs.begin()+zs.size()/2;std::nth_element(zs.begin(),mid,zs.end());const double z=*mid;
  if(z<.9||z>4.||b.width*z/fx<.10||b.width*z/fx>.32||b.height*z/fy<.10||b.height*z/fy>.32)return false;
  cv::Mat binary,reduced;cv::compare(native_mask,cv::Scalar(0),binary,cv::CMP_GT);
  cv::resize(binary,reduced,exclusion.size(),0.,0.,cv::INTER_AREA);
  cv::compare(reduced,cv::Scalar(0),reduced,cv::CMP_GT);
  cv::bitwise_or(exclusion,reduced,exclusion);
  return true;
}
inline std::vector<B130MaterialRegion> b130MaterialRegions(const cv::Mat& hsv,int color,
    const cv::Mat& excluded=cv::Mat(),bool strict_blue=false){
  std::vector<B130MaterialRegion> out;
  auto mask=b130PureMaterial(hsv,color);if(mask.empty())return out;
  // Dark blue base material is distinct from the cyan desk in the recorded
  // scene. Narrow only proposal generation; downstream validation still
  // uses the original colour, native depth, physical dimensions and rays.
  if(color==1&&strict_blue)cv::inRange(hsv,cv::Scalar(100,110,45),cv::Scalar(140,255,255),mask);
  const bool exclude=!excluded.empty()&&excluded.type()==CV_8UC1&&excluded.size()==hsv.size();
  if(exclude)mask.setTo(0,excluded);
  cv::morphologyEx(mask,mask,cv::MORPH_CLOSE,cv::getStructuringElement(cv::MORPH_RECT,{3,3}));
  if(exclude)mask.setTo(0,excluded);
  cv::Mat labels,stats,centroids;
  const int n=cv::connectedComponentsWithStats(mask,labels,stats,centroids,8,CV_32S);
  const int min_area=std::max(60,int(250.*hsv.total()/(640.*360.)));
  const int min_h=std::max(8,int(20.*hsv.rows/360.));
  std::vector<std::pair<int,int>> ranked;
  for(int i=1;i<n;++i){
    const int w=stats.at<int>(i,cv::CC_STAT_WIDTH),h=stats.at<int>(i,cv::CC_STAT_HEIGHT);
    const int area=stats.at<int>(i,cv::CC_STAT_AREA);
    // Keep wide perspective views (0147), not only narrow frontal rectangles.
    // Size/material/depth checks are downstream, not inferred from this box.
    if(area<min_area||h<min_h||h<.8*w||h>5.*w)continue;
    if(w>hsv.cols*.8||h>hsv.rows*.95)continue;
    ranked.emplace_back(area,i);
  }
  std::sort(ranked.begin(),ranked.end(),[](auto a,auto b){return a.first!=b.first?a.first>b.first:a.second<b.second;});
  if(ranked.size()>3)ranked.resize(3);
  for(auto [area,i]:ranked){
    B130MaterialRegion r;r.color=color;r.area=area;
    r.box=cv::Rect(stats.at<int>(i,cv::CC_STAT_LEFT),stats.at<int>(i,cv::CC_STAT_TOP),
                   stats.at<int>(i,cv::CC_STAT_WIDTH),stats.at<int>(i,cv::CC_STAT_HEIGHT));
    cv::compare(labels,cv::Scalar(i),r.mask,cv::CMP_EQ);out.push_back(std::move(r));
  }
  return out;
}
} // namespace nvwa
