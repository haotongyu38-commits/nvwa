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
  // Same-colour half of TOP200 touches a blue double stack. Removing
  // TOP pixels must not remove the lower stack or be undone by closing.
  hsv.setTo(cv::Scalar(0,0,80));
  cv::rectangle(hsv,cv::Rect(300,100,60,120),cv::Scalar(115,220,140),-1);
  cv::rectangle(hsv,cv::Rect(312,65,34,35),cv::Scalar(115,220,140),-1);
  // Cyan tabletop touching the base. Its colour is broad-blue but not
  // dark-blue material; it must not extend the strict proposal.
  cv::rectangle(hsv,cv::Rect(250,220,160,12),cv::Scalar(95,150,110),-1);
  cv::Mat top=cv::Mat::zeros(720,1280,CV_8UC1),excluded=cv::Mat::zeros(hsv.size(),CV_8UC1);
  cv::rectangle(top,cv::Rect(624,130,68,70),cv::Scalar(255),-1);
  auto depth=[](int,int){return 2.;};
  assert(b130AddTopExclusion(top,excluded,634.,634.,depth));
  auto fixed=b130MaterialRegions(hsv,1,excluded,true);
  assert(fixed.size()==1&&fixed[0].box==cv::Rect(300,100,60,120));
  cv::Mat overlap;cv::bitwise_and(fixed[0].mask,excluded,overlap);
  assert(cv::countNonZero(overlap)==0);
  cv::Mat invalid=cv::Mat::zeros(hsv.size(),CV_8UC1);
  assert(!b130AddTopExclusion(top,invalid,634.,634.,[](int,int){return 0.;}));
  assert(cv::countNonZero(invalid)==0);
  cv::rectangle(top,cv::Rect(400,200,300,400),cv::Scalar(255),-1);
  assert(!b130AddTopExclusion(top,invalid,634.,634.,depth));
  assert(cv::countNonZero(invalid)==0);
  std::cout<<"PASS OpenCV material proposals including TOP exclusion and cyan desk\n";
}
