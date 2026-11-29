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
  assert(a.red_axis_optical.isApprox(Eigen::Vector3d(0,-1,0)));
  image.setTo(cv::Scalar(255,0,0));image.colRange(100,200).setTo(cv::Scalar(0,0,255));
  a=previewTopOrientation(measured,image,project,true,true);
  assert(a.up=="MIXED"&&std::abs(a.red_angle-90)<.01);
  assert(a.red_axis_optical.isApprox(Eigen::Vector3d(1,0,0)));
  image.setTo(cv::Scalar(255,0,0));image.rowRange(100,200).setTo(cv::Scalar(0,0,255));
  a=previewTopOrientation(measured,image,project,true,true);
  assert(a.up=="BLUE_UP"&&a.red_angle>179.9&&a.blue_angle<.01);
  assert(a.red_axis_optical.isApprox(Eigen::Vector3d(0,1,0)));
  const auto no_gravity=previewTopOrientation(measured,image,project,false,true);
  assert(no_gravity.up=="UNKNOWN"&&no_gravity.mixed_material);
  assert(!previewTopOrientation(measured,image,project,true,false).mixed_material);
  image.setTo(cv::Scalar(255,0,0));
  const auto pure=previewTopOrientation(measured,image,project,true,true);
  assert(pure.up=="UNKNOWN"&&!pure.mixed_material);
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
  // Desaturated blue inside a known mask is accepted only with a split.
  measured.outlines[0]=f;
  mask.setTo(1);image.setTo(cv::Scalar(120,97,101));
  image.rowRange(0,100).setTo(cv::Scalar(60,5,240));
  a=previewTopOrientation(measured,image,project,true,true,mask);
  assert(a.up=="RED_UP");
  image.rowRange(100,200).setTo(cv::Scalar(110,110,110));
  assert(previewTopOrientation(measured,image,project,true,true,mask).up=="UNKNOWN");
  // Dark chromatic halves are accepted only within the instance mask.
  image.setTo(cv::Scalar(40,4,4));image.rowRange(0,100).setTo(cv::Scalar(4,4,40));
  a=previewTopOrientation(measured,image,project,true,true,mask);
  assert(a.up=="RED_UP");
  assert(!previewTopOrientation(measured,image,project,true,true).mixed_material);
  // Two colored strips on only half of the transverse face are not a split.
  image.setTo(cv::Scalar(110,110,110));
  image(cv::Rect(60,60,80,40)).setTo(cv::Scalar(0,0,255));
  image(cv::Rect(60,100,40,40)).setTo(cv::Scalar(255,0,0));
  assert(!previewTopOrientation(measured,image,project,true,true,mask).mixed_material);
  // A 10 degree image-plane roll: local preview may infer direction,
  // but the main API still requires its original 5 degree tolerance.
  measured.outlines[0]=f;
  const Eigen::AngleAxisd rot(10.*3.141592653589793/180.,Eigen::Vector3d::UnitZ());
  for(auto& q:measured.outlines[0].corners)q=rot*q;
  image.setTo(cv::Scalar(255,0,0));image.rowRange(0,100).setTo(cv::Scalar(0,0,255));
  a=previewTopOrientation(measured,image,project,true,true);
  assert(a.up=="RED_UP"&&a.reason=="LOCAL_TILT_CANDIDATE"&&std::abs(a.red_angle-10)<.1);
  // Identity does not depend on up-axis quantization.
  measured.outlines[0]=f;
  const Eigen::AngleAxisd tilted(30.*3.141592653589793/180.,Eigen::Vector3d::UnitZ());
  for(auto& q:measured.outlines[0].corners)q=tilted*q;
  // Draw the split in the projected face's own frame.
  image.setTo(cv::Scalar(255,0,0));
  for(int y=0;y<image.rows;++y)for(int x=0;x<image.cols;++x)
    if(-.5*(x-100)+std::sqrt(3.)*.5*(y-100)<0)image.at<cv::Vec3b>(y,x)=cv::Vec3b(0,0,255);
  a=previewTopOrientation(measured,image,project,true,true);
  assert(a.mixed_material&&a.up=="UNKNOWN"&&a.reason=="UP_AXIS_UNCERTAIN");
  // A visible top face agrees with the split front face. Perspective
  // projection includes depth, so the horizontal face has real image area.
  MeasuredCuboid pair;pair.longest_m=.20;
  FaceOutline front=f;
  front.corners={Eigen::Vector3d(-.1,.1,1.),Eigen::Vector3d(.1,.1,1.),
    Eigen::Vector3d(.1,.3,1.),Eigen::Vector3d(-.1,.3,1.)};
  // Camera looks from above this object (positive optical y).
  FaceOutline cap=f;
  cap.corners={Eigen::Vector3d(-.1,.1,1.),Eigen::Vector3d(.1,.1,1.),
    Eigen::Vector3d(.1,.1,1.2),Eigen::Vector3d(-.1,.1,1.2)};
  pair.outlines={front,cap};
  auto persp=[](const Eigen::Vector3d& p)->std::optional<cv::Point>{
    return cv::Point(int(std::lround(100+800*p.x()/p.z())),int(std::lround(20+800*p.y()/p.z())));
  };
  cv::Mat view(300,220,CV_8UC3,cv::Scalar(255,0,0)),support(300,220,CV_8UC1,cv::Scalar(1));
  view.rowRange(0,180).setTo(cv::Scalar(0,0,255));
  auto direct=previewTopOrientation(pair,view,persp,true,true,support);
  assert(direct.mixed_material&&direct.up=="RED_UP"&&direct.local_horizontal_candidate&&direct.local_direct_color=="RED_UP");
  // This physically visible cap has incidence ~0.09, below the old 0.25 gate.
  // Keep the side-only inference when the grazing cap lacks mask evidence.
  auto no_mask=previewTopOrientation(pair,view,persp,true,true);
  assert(no_mask.mixed_material&&no_mask.up=="RED_UP"&&!no_mask.local_horizontal_candidate);
  auto sparse=support.clone();sparse.rowRange(80,105).setTo(0);
  auto no_cap_support=previewTopOrientation(pair,view,persp,true,true,sparse);
  assert(!no_cap_support.local_horizontal_candidate);
  // Corner order does not decide which side faces the camera.
  FaceOutline reversed=cap;
  std::reverse(reversed.corners.begin(),reversed.corners.end());
  pair.outlines={front,reversed};
  auto reverse_order=previewTopOrientation(pair,view,persp,true,true,support);
  assert(reverse_order.up=="RED_UP"&&reverse_order.local_horizontal_candidate);
  // A face seen from underneath must not be used as direct top color.
  FaceOutline underside=cap;
  for(auto& q:underside.corners)q.y()=-.1;
  auto underside_project=[](const Eigen::Vector3d& p)->std::optional<cv::Point>{
    return cv::Point(int(std::lround(100+800*p.x()/p.z())),int(std::lround(100+800*p.y()/p.z())));
  };
  cv::Mat underside_view(400,220,CV_8UC3,cv::Scalar(255,0,0));
  underside_view.rowRange(0,260).setTo(cv::Scalar(0,0,255));
  cv::Mat underside_support(400,220,CV_8UC1,cv::Scalar(1));
  pair.outlines={front,underside};
  auto below=previewTopOrientation(pair,underside_view,underside_project,true,true,underside_support);
  assert(below.up=="RED_UP"&&!below.local_horizontal_candidate);
  pair.outlines={cap};
  direct=previewTopOrientation(pair,view,persp,true,true,support);
  assert(!direct.mixed_material&&direct.up=="UNKNOWN"&&!direct.local_horizontal_candidate);
  pair.outlines={front,cap};
  view.rowRange(0,100).setTo(cv::Scalar(255,0,0));
  direct=previewTopOrientation(pair,view,persp,true,true,support);
  assert(direct.mixed_material&&direct.up=="UNKNOWN"&&direct.reason=="DIRECT_COLOR_CONFLICT");
  // Actual colored depth support: complete two-color face, no rectangle
  // needed. Pure color and sparse support cannot create TOP direction.
  LocalCube cube;cube.center=Eigen::Vector3d(0,0,1.1);cube.edge=.2;cube.coverage=.95;
  std::vector<ColoredDepthPoint> pts;
  for(int y=0;y<16;++y)for(int x=0;x<16;++x){
    const double u=-.09+.012*x,v=-.09+.012*y;
    pts.push_back({Eigen::Vector3d(u,v,1.),v<0?0:1});
  }
  auto cad=previewCadSplitOrientation(cube,pts,true,true);
  assert(cad.mixed_material&&cad.up=="RED_UP"&&cad.reason=="CAD_DEPTH_COLOR_AXIS");
  for(auto& q:pts)q.color=1-q.color;
  cad=previewCadSplitOrientation(cube,pts,true,true);
  assert(cad.mixed_material&&cad.up=="BLUE_UP");
  assert(previewCadSplitOrientation(cube,pts,false,true).up=="UNKNOWN");
  auto partial=pts;partial.erase(std::remove_if(partial.begin(),partial.end(),[](const auto& q){return q.point.y()>.04;}),partial.end());
  // Remove both outer strips of the lower half to fail coverage.
  partial.erase(std::remove_if(partial.begin(),partial.end(),[](const auto& q){return q.point.y()>0.;}),partial.end());
  assert(!previewCadSplitOrientation(cube,partial,true,true).mixed_material);
  for(auto& q:pts)q.color=0;
  assert(!previewCadSplitOrientation(cube,pts,true,true).mixed_material);
  // Dense RGB split can restore identity when sparse depth colors are
  // unknown, but only with actual spatial support of the visible face.
  cv::Mat dense(200,200,CV_8UC3,cv::Scalar(255,0,0));
  dense.rowRange(0,100).setTo(cv::Scalar(0,0,255));
  cv::Mat dense_mask(dense.size(),CV_8UC1,cv::Scalar(1));
  auto dense_project=[](const Eigen::Vector3d& p)->std::optional<cv::Point>{
    return cv::Point(int(std::lround(100+400*p.x()/p.z())),int(std::lround(100+400*p.y()/p.z())));
  };
  for(auto& q:pts)q.color=-1;
  auto rgb_split=previewSupportedCadRgbSplit(cube,pts,dense,dense_mask,dense_project,true,true);
  assert(rgb_split.mixed_material&&rgb_split.up=="RED_UP");
  assert(!previewSupportedCadRgbSplit(cube,partial,dense,dense_mask,dense_project,true,true).mixed_material);
  dense.setTo(cv::Scalar(255,0,0));
  assert(!previewSupportedCadRgbSplit(cube,pts,dense,dense_mask,dense_project,true,true).mixed_material);
  // Low-angle glare: remove chromatic evidence, not the underlying depth.
  // Strict dense-color path rejects it; explicit partial path can recover.
  for(size_t i=0;i<pts.size();++i)
    pts[i].color=i%5<2?-1:(pts[i].point.y()<0?0:1);
  assert(!previewCadSplitOrientation(cube,pts,true,true).mixed_material);
  const auto occluded_color=previewCadSplitOrientation(cube,pts,true,true,true);
  assert(occluded_color.mixed_material&&occluded_color.up=="RED_UP");
  assert(!previewCadSplitOrientation(cube,partial,true,true,true).mixed_material);
  for(auto& q:pts)q.color=0;
  assert(previewPureRedFront(cube,pts));
  assert(!previewPureRedFront(cube,partial));
  for(auto& q:pts)q.color=1;
  assert(!previewPureRedFront(cube,pts));
  assert(previewPureBlueFront(cube,pts));
  assert(!previewPureBlueFront(cube,partial));
  cube.edge=.35;
  for(auto& q:pts)q.color=0;
  assert(!previewPureRedFront(cube,pts));
  assert(!previewCadSplitOrientation(cube,pts,true,true).mixed_material);
  measured.longest_m=.30;
  assert(previewTopOrientation(measured,image,project,true,true).up=="UNKNOWN");
  std::cout<<"PASS local preview orientation fixtures\n";
}
