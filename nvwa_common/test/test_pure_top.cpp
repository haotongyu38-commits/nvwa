#include <nvwa_common/top_face.hpp>
#include <cassert>
int main(){
  std::array<cv::Point2f,4> corners{{{10,10},{110,10},{110,110},{10,110}}};
  cv::Mat image(128,128,CV_8UC3,cv::Scalar(0,0,255));
  auto red=nvwa::estimateTopFaceBgr(image,corners);
  assert(red.valid&&red.orientation=="RED_UP");
  image.setTo(cv::Scalar(255,0,0));
  auto blue=nvwa::estimateTopFaceBgr(image,corners);
  assert(blue.valid&&blue.orientation=="BLUE_UP");
  image.setTo(cv::Scalar(0,255,0));
  assert(!nvwa::estimateTopFaceBgr(image,corners).valid);
  corners[0].x=-1;
  assert(!nvwa::estimateTopFaceBgr(image,corners).valid);
}
