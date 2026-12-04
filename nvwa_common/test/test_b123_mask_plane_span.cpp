#include <nvwa_common/b123_mask_plane_span.hpp>
#include <cassert>
#include <iostream>
int main(){
  using namespace nvwa::b123;
  const cv::Mat K=(cv::Mat_<double>(3,3)<<1000,0,640,0,1000,360,0,0,1);
  for(double e:{.2,.35,.28}){
    MetricFace f;f.available=true;f.normal={0,0,-1};f.offset=1.;f.inliers=500;f.fraction=.98;
    const double a=e*.5;
    f.raw={cv::Vec3d(-a,-a,1),cv::Vec3d(a,-a,1),cv::Vec3d(a,a-.012,1),cv::Vec3d(-a,a-.012,1)};
    cv::Mat mask=cv::Mat::zeros(720,1280,CV_8UC1);
    cv::rectangle(mask,{cvRound(640-a*1000),cvRound(360-a*1000)},
      {cvRound(640+a*1000),cvRound(360+a*1000)},cv::Scalar(1),cv::FILLED);
    auto r=measureMaskSpan(f,mask,K,{});
    assert(r.valid&&std::abs(r.rgb[0]-e)<.001&&std::abs(r.rgb[1]-e)<.001);
    assert(std::abs(r.depth[1]-(e-.012))<1e-8&&std::abs(r.extension[3]-.012)<.001);
    auto weak=f;weak.fraction=.7;assert(!measureMaskSpan(weak,mask,K,{}).valid);
    auto cropped=mask.clone();cv::rectangle(cropped,{0,0},{100,100},cv::Scalar(1),cv::FILLED);
    assert(!measureMaskSpan(f,cropped,K,{}).valid);
    cv::rectangle(mask,{cvRound(640-a*1000),cvRound(360+a*1000)},
      {cvRound(640+a*1000),cvRound(360+a*1000+35)},cv::Scalar(1),cv::FILLED);
    assert(!measureMaskSpan(f,mask,K,{}).valid);
  }
  std::cout<<"PASS mask-plane span synthetic geometry (not real accuracy)\n";
}
