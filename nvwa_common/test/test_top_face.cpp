#include <nvwa_common/top_face.hpp>
#include <nvwa_common/nominal_face_fit.hpp>
#include <cassert>
#include <iostream>
int main(){
  cv::Mat top(128,128,CV_8UC3,cv::Scalar(255,0,0)); // blue BGR
  cv::rectangle(top,cv::Rect(0,0,64,128),cv::Scalar(0,0,255),cv::FILLED);
  std::array<cv::Point2f,4> corners{{{0,0},{127,0},{127,127},{0,127}}};
  auto a=nvwa::estimateTopFaceBgr(top,corners);
  assert(a.valid && a.orientation=="RED_LEFT");
  cv::Mat flipped(128,128,CV_8UC3,cv::Scalar(0,0,255));
  cv::rectangle(flipped,cv::Rect(0,0,64,128),cv::Scalar(255,0,0),cv::FILLED);
  auto b=nvwa::estimateTopFaceBgr(flipped,corners);
  assert(b.valid && b.orientation=="RED_RIGHT");
  cv::Mat uncertain(128,128,CV_8UC3,cv::Scalar(128,128,128));
  auto c=nvwa::estimateTopFaceBgr(uncertain,corners);
  assert(!c.valid && c.orientation=="UNKNOWN");
  // Independent 200 mm RGB square and incomplete, but distributed,
  // current depth points. Fixed dimensions do not imply accepting a
  // 350 mm hypothesis or a wrong observed RGB rectangle.
  const cv::Mat K=(cv::Mat_<double>(3,3)<<500,0,200,0,500,200,0,0,1);
  const cv::Mat D;
  nvwa::PlaneFit plane;plane.normal=Eigen::Vector3d(0,0,1);plane.offset=-1.;plane.rmse=0.;
  std::vector<Eigen::Vector3d> pts;
  for(int y=0;y<20;++y)for(int x=0;x<20;++x)
    pts.emplace_back(-.095+.19*x/19.,-.083+.166*y/19.,1.);
  const std::vector<cv::Point2d> observed{{150,150},{250,150},{250,250},{150,250}};
  std::string why;
  auto fit=nvwa::nominalFaceFromObservedQuad(plane,pts,.2,observed,K,D,why);
  assert(fit&&fit->cube.edge==.2&&fit->cube.coverage==1.);
  assert((fit->cube.center-Eigen::Vector3d(0,0,1.1)).norm()<1e-9);
  assert(!nvwa::nominalFaceFromObservedQuad(plane,pts,.35,observed,K,D,why));
  auto wrong=observed;wrong[2].y-=15;wrong[3].y-=15;
  assert(!nvwa::nominalFaceFromObservedQuad(plane,pts,.2,wrong,K,D,why));
  auto bad=pts;for(auto& p:bad)p.z()+=.025;
  assert(!nvwa::nominalFaceFromObservedQuad(plane,bad,.2,observed,K,D,why));
  std::cout<<"Top-face red/blue rectification and reversal tests passed\n";
}
