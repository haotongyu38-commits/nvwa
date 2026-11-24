#include <nvwa_inference/top_face.hpp>
#include <cassert>
#include <iostream>
int main(){
  cv::Mat top(128,128,CV_8UC3,cv::Scalar(255,0,0)); // blue BGR
  cv::rectangle(top,cv::Rect(0,0,64,128),cv::Scalar(0,0,255),cv::FILLED);
  std::array<cv::Point2f,4> corners{{{0,0},{127,0},{127,127},{0,127}}};
  auto a=nvwa::inference::estimateTopFaceBgr(top,corners);
  assert(a.valid && a.orientation=="RED_LEFT");
  cv::Mat flipped(128,128,CV_8UC3,cv::Scalar(0,0,255));
  cv::rectangle(flipped,cv::Rect(0,0,64,128),cv::Scalar(255,0,0),cv::FILLED);
  auto b=nvwa::inference::estimateTopFaceBgr(flipped,corners);
  assert(b.valid && b.orientation=="RED_RIGHT");
  cv::Mat uncertain(128,128,CV_8UC3,cv::Scalar(128,128,128));
  auto c=nvwa::inference::estimateTopFaceBgr(uncertain,corners);
  assert(!c.valid && c.orientation=="UNKNOWN");
  std::cout<<"Top-face red/blue rectification and reversal tests passed\n";
}
