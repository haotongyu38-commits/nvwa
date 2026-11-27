#include <nvwa_common/preview_top_orientation.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
int main(){
  MeasuredCuboid measured;measured.longest_m=.18;
  FaceOutline f;f.side_supported.fill(true);f.corner_supported.fill(true);
  f.corners={Eigen::Vector3d(-.1,-.1,1),Eigen::Vector3d(.1,-.1,1),
    Eigen::Vector3d(.1,.1,1),Eigen::Vector3d(-.1,.1,1)};
  measured.outlines.push_back(f);
  auto project=[](const Eigen::Vector3d& p)->std::optional<cv::Point>{
    return cv::Point(int(std::lround(100+400*p.x())),int(std::lround(100+400*p.y())));
  };
  cv::Mat image(200,200,CV_8UC3,cv::Scalar(255,0,0));
  image.rowRange(0,100).setTo(cv::Scalar(0,0,255));
  auto a=previewTopOrientation(measured,image,project,true,true);
  assert(a.up=="RED_UP"&&a.red_angle<.01&&a.blue_angle>179.9);
  image.setTo(cv::Scalar(255,0,0));image.colRange(100,200).setTo(cv::Scalar(0,0,255));
  a=previewTopOrientation(measured,image,project,true,true);
  assert(a.up=="MIXED"&&std::abs(a.red_angle-90)<.01);
  image.setTo(cv::Scalar(255,0,0));image.rowRange(100,200).setTo(cv::Scalar(0,0,255));
  a=previewTopOrientation(measured,image,project,true,true);
  assert(a.up=="BLUE_UP"&&a.red_angle>179.9&&a.blue_angle<.01);
  assert(previewTopOrientation(measured,image,project,false,true).up=="UNKNOWN");
  image.setTo(cv::Scalar(255,0,0));
  assert(previewTopOrientation(measured,image,project,true,true).up=="UNKNOWN");
  // Orange-red/cyan under simulated white balance, partially supported face.
  cv::Mat hsv(200,200,CV_8UC3,cv::Scalar(92,180,150));
  hsv.rowRange(0,100).setTo(cv::Scalar(16,180,180));
  cv::cvtColor(hsv,image,cv::COLOR_HSV2BGR);
  cv::Mat mask(200,200,CV_8UC1,cv::Scalar(1));
  measured.outlines[0].side_supported[0]=false;
  measured.outlines[0].corner_supported[0]=false;
  a=previewTopOrientation(measured,image,project,true,true,mask);
  assert(a.up=="RED_UP");
  mask.rowRange(0,100).setTo(0);
  assert(previewTopOrientation(measured,image,project,true,true,mask).up=="UNKNOWN");
  measured.longest_m=.30;
  assert(previewTopOrientation(measured,image,project,true,true).up=="UNKNOWN");
  std::cout<<"PASS local preview orientation fixtures\n";
}
