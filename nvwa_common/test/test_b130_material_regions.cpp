#include <nvwa_common/b130_material_regions.hpp>
#include <cassert>
#include <iostream>
int main(){
  using namespace nvwa;
  cv::Mat hsv(360,640,CV_8UC3,cv::Scalar(0,0,80));
  assert(b130MaterialRegions(hsv,0).empty());
  assert(b130MaterialRegions(hsv,1).empty());
  // Two nearly touching same-colour blocks, seam one pixel wide.
  cv::rectangle(hsv,cv::Rect(100,80,70,68),cv::Scalar(2,220,150),-1);
  cv::rectangle(hsv,cv::Rect(100,149,70,68),cv::Scalar(178,220,150),-1);
  cv::rectangle(hsv,cv::Rect(310,70,78,154),cv::Scalar(115,220,120),-1);
  // Horizontal red clutter is not a plausible upright tower proposal.
  cv::rectangle(hsv,cv::Rect(200,310,300,12),cv::Scalar(0,230,180),-1);
  auto r=b130MaterialRegions(hsv,0);auto b=b130MaterialRegions(hsv,1);
  assert(r.size()==1&&b.size()==1);
  assert(r[0].box==cv::Rect(100,80,70,137));
  assert(b[0].box==cv::Rect(310,70,78,154));
  assert(cv::countNonZero(r[0].mask)==r[0].area);
  assert(cv::countNonZero(b[0].mask)==b[0].area);
  assert(r[0].mask.at<unsigned char>(148,130)!=0);
  cv::Mat common;cv::bitwise_and(r[0].mask,b[0].mask,common);
  assert(cv::countNonZero(common)==0);
  // A wider perspective view should reach the metric gate, not be rejected
  // by an axis-aligned 2D aspect test.
  hsv.setTo(cv::Scalar(0,0,80));
  cv::rectangle(hsv,cv::Rect(50,50,130,110),cv::Scalar(5,220,160),-1);
  assert(b130MaterialRegions(hsv,0).size()==1);
  // Bound the number of proposals even in a cluttered red scene.
  hsv.setTo(cv::Scalar(0,0,80));
  for(int i=0;i<5;++i)cv::rectangle(hsv,cv::Rect(20+i*100,50,40,90),cv::Scalar(5,220,160),-1);
  assert(b130MaterialRegions(hsv,0).size()==3);
  std::cout<<"PASS OpenCV material region proposals, hue wrap, seam closing, clutter, perspective, cap\n";
}
