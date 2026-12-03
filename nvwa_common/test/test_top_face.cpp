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
  nvwa::MeasuredCuboid multi;multi.planes={plane,plane};multi.plane_count=2;
  multi.planes[0].inliers.resize(150);multi.planes[1].inliers.resize(200);
  nvwa::FaceOutline o;o.plane_index=1;o.untrimmed_width_m=.2;o.untrimmed_height_m=.2;
  multi.outlines.push_back(o);nvwa::NominalFaceAudit audit;
  const auto candidates=nvwa::nominalFaceCandidates(multi,audit);
  assert(!multi.single_face&&candidates.size()==1&&candidates[0]==0&&audit.best_inliers==200);
  cv::Mat scene(400,400,CV_8UC3,cv::Scalar(30,30,30));
  cv::rectangle(scene,cv::Rect(150,150,100,100),cv::Scalar(0,0,220),cv::FILLED);
  auto depth_at=[](int x,int y){return x>=150&&x<250&&y>=150&&y<250?1.:1.2;};
  auto measured=nvwa::measureObservedRgbdFace(multi,1,observed,scene,K,D,depth_at,why);
  assert(measured);
  for(double e:measured->lengths_mm)assert(std::abs(e-200.)<1e-9);
  // Same-depth color boundary is not a physical edge.
  auto same=[](int,int){return 1.;};
  assert(!nvwa::measureObservedRgbdFace(multi,1,observed,scene,K,D,same,why));
  // A true non-square observed boundary must retain its actual dimensions,
  // not be rounded or clamped to the 200 mm rule.
  cv::Mat rectangular(400,400,CV_8UC3,cv::Scalar(30,30,30));
  cv::rectangle(rectangular,cv::Rect(150,150,100,85),cv::Scalar(0,0,220),cv::FILLED);
  const std::vector<cv::Point2d> rect{{150,150},{250,150},{250,235},{150,235}};
  auto rect_depth=[](int x,int y){return x>=150&&x<250&&y>=150&&y<235?1.:1.2;};
  auto observed_rect=nvwa::measureObservedRgbdFace(multi,1,rect,rectangular,K,D,rect_depth,why);
  assert(observed_rect&&std::abs(observed_rect->lengths_mm[0]-200.)<1e-9&&std::abs(observed_rect->lengths_mm[1]-170.)<1e-9);
  assert(!nvwa::nominalFaceFromObservedQuad(plane,pts,.2,rect,K,D,why));
  // Current R geometry replaces a close biased CAD only when independent
  // measured-corner residual is not worsened. No history can create a fit.
  auto biased=fit->cube;biased.center.x()+=.008;
  assert(nvwa::rgbdRefinementCompatible(biased,fit->cube,*measured));
  biased.center.x()+=.030;
  assert(!nvwa::rgbdRefinementCompatible(biased,fit->cube,*measured));
  const auto sig=nvwa::rgbdFaceSignature(measured->corners,multi.planes[1]);
  auto adjacent=sig;adjacent.normal=Eigen::Vector3d(1,0,0);
  assert(nvwa::sameRgbdFace(sig,sig)&&!nvwa::sameRgbdFace(sig,adjacent));
  auto far=sig;far.center.z()+=.1;
  assert(!nvwa::sameRgbdFace(sig,far));
  // Opposite size is rejected explicitly by actual RGB-D side lengths.
  assert(!nvwa::nominalFaceFromObservedQuad(plane,pts,.35,observed,K,D,why)&&why=="RGBD_SIZE_GATE");
  std::cout<<"Top-face red/blue rectification and reversal tests passed\n";
}
