#include <nvwa_common/top_from_base_plane.hpp>
#include <nvwa_common/preview_front_face.hpp>
#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>
using namespace nvwa;
// Visibility-aware derivation of the 0.20 token standing on a verified 0.35
// base, and its refusal matrix. See docs/b132_far_token_visibility.md.
//
// The model: the CAD 0.20 cube rests centred on the measured top plane of the
// base, with the base's own yaw. For a given placement the camera sees some
// subset of its six faces, and the base's own cube hides a strip of that. The
// comparison is therefore against the VISIBLE shell, not against the whole cube
// shell: the in-plane derivation (topFromBasePlane) compares with the whole
// shell and therefore refuses every recorded far class-2 mask, whose cloud is
// 0.096-0.154 m of the token's 0.20 m height.
//
// Frame convention is the camera optical frame: x right, y down, z forward, so
// gravity-up is (0,-1,0).
static const Eigen::Vector3d kUp(0,-1,0);
static cv::Mat kMatrix(){
  cv::Mat K=cv::Mat::zeros(3,3,CV_64F);
  // Same intrinsics as the recorded 2026-12-21 far session.
  K.at<double>(0,0)=634.365478515625;K.at<double>(1,1)=633.63824462890625;
  K.at<double>(0,2)=629.3011474609375;K.at<double>(1,2)=376.05535888671875;
  K.at<double>(2,2)=1.;
  return K;
}
// A 0.35 cube whose TOP face centre is `top_centre`, upright per gravity, with
// the base's yaw `yaw_deg` about the vertical. axes.col(2) is up, so the
// vertical axis is column 2 and the depth axis is column 1 (u = col 0, v = col 1).
static LocalCube verifiedBase(const Eigen::Vector3d& top_centre,double yaw_deg=0.,
    double coverage=.92){
  const double t=yaw_deg*M_PI/180.;
  LocalCube b;
  b.axes=Eigen::Matrix3d::Zero();
  b.axes.col(0)=Eigen::Vector3d(std::cos(t),0,std::sin(t));
  b.axes.col(1)=Eigen::Vector3d(-std::sin(t),0,std::cos(t));
  b.axes.col(2)=kUp;
  b.edge=.35;
  b.center=top_centre-kUp*(b.edge*.5);
  b.coverage=coverage;
  b.inferred=false;
  b.size_status=CadSizeStatus::MEASURED;
  return b;
}
// The token's own cube standing on that plane.
static LocalCube tokenCube(const LocalCube& base,double edge=.20){
  LocalCube c=base;
  c.edge=edge;
  c.center=base.center+kUp*(base.edge*.5+edge*.5);
  return c;
}
// Which of the six faces the camera (at the origin) sees: (V1) the outward
// normal faces it. The model the header uses.
static std::vector<Eigen::Vector3d> visibleShellSamples(const LocalCube& cube,
    int gs=40){
  std::vector<Eigen::Vector3d> pts;
  const double h=cube.edge*.5;
  for(int axis=0;axis<3;++axis)for(int sign=-1;sign<=1;sign+=2){
    Eigen::Vector3d normal=Eigen::Vector3d::Zero();
    normal(static_cast<Eigen::Index>(axis))=sign>0?1.:-1.;
    const Eigen::Vector3d n=cube.axes*normal;
    const int i0=(axis+1)%3,i1=(axis+2)%3;
    for(int i=0;i<gs;++i)for(int j=0;j<gs;++j){
      Eigen::Vector3d d=normal*h;
      d(static_cast<Eigen::Index>(i0))=(-1.+2.*(i+.5)/gs)*h;
      d(static_cast<Eigen::Index>(i1))=(-1.+2.*(j+.5)/gs)*h;
      const Eigen::Vector3d p=cube.center+cube.axes*d;
      // (V1) as the header tests it: on the POINT, so a face that is exactly
      // edge-on contributes nothing rather than half a face of noise.
      if(n.dot(-p)<0.)continue;
      pts.push_back(p);
    }
  }
  return pts;
}
static std::vector<cv::Point2d> projectAll(const std::vector<Eigen::Vector3d>& pts,
    const cv::Mat& K){
  std::vector<cv::Point3d> xyz;xyz.reserve(pts.size());
  for(const auto& p:pts)xyz.emplace_back(p.x(),p.y(),p.z());
  std::vector<cv::Point2d> px;
  cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,cv::Mat::zeros(1,5,CV_64F),px);
  return px;
}
// The silhouette of a cube: the convex hull of its projected corners, filled.
// `keep_rows` < 1 keeps only the lower part of the silhouette, which is what the
// recorded far class-2 masks are (their segmentation returns the lower half of a
// real token).
static cv::Mat silhouetteMask(const LocalCube& cube,const cv::Mat& K,double keep_rows=1.,
    cv::Point2d* hull_out_centre=nullptr,double* hull_out_h=nullptr){
  const double h=cube.edge*.5;
  std::vector<Eigen::Vector3d> corners;
  for(int sx=-1;sx<=1;sx+=2)for(int sy=-1;sy<=1;sy+=2)for(int sz=-1;sz<=1;sz+=2)
    corners.push_back(cube.center+cube.axes*
      Eigen::Vector3d(h*sx,h*sy,h*sz));
  const auto px=projectAll(corners,K);
  std::vector<cv::Point> image,hull;
  for(const auto& p:px)image.emplace_back(cvRound(p.x),cvRound(p.y));
  cv::convexHull(image,hull);
  cv::Mat mask=cv::Mat::zeros(720,1280,CV_8UC1);
  cv::fillConvexPoly(mask,hull,cv::Scalar(1));
  cv::Rect box=cv::boundingRect(mask);
  if(hull_out_centre)*hull_out_centre=cv::Point2d(box.x+box.width*.5,box.y+box.height*.5);
  if(hull_out_h)*hull_out_h=box.height;
  if(keep_rows<1.){
    const int cut=box.y+int(std::lround(box.height*keep_rows));
    for(int y=0;y<cut;++y)mask.row(y).setTo(0);
  }
  return mask;
}
// The depth cloud of a mask: the samples of the token's visible shell that land
// on a mask pixel and that the base does not hide (the same (V1)/(V2) pair the
// header's model uses - a real depth image cannot see the token's underside), with
// the small deterministic depth error of a real sensor (a fraction of the range
// band, so the slab logic is exercised).
static std::vector<Eigen::Vector3d> cloudOfMask(const LocalCube& cube,const LocalCube& base,
    const cv::Mat& mask,const cv::Mat& K,double band){
  std::vector<Eigen::Vector3d> cloud;
  const auto pts=visibleShellSamples(cube);
  const auto px=projectAll(pts,K);
  const Eigen::Vector3d camera=base.axes.transpose()*(-base.center);
  const double half=base.edge*.5;
  size_t k=0;
  for(size_t i=0;i<pts.size();++i,++k){
    const int x=int(std::lround(px[i].x)),y=int(std::lround(px[i].y));
    if(x<0||y<0||x>=mask.cols||y>=mask.rows)continue;
    if(!mask.at<uint8_t>(y,x))continue;
    const Eigen::Vector3d local=base.axes.transpose()*(pts[i]-base.center);
    if(topFromBaseRayBox(camera,local-camera,Eigen::Vector3d::Zero(),half)<1.)continue;
    // Deterministic, zero-mean, +-0.25 band along the viewing ray.
    const double jitter=(((k*2654435761u)%1000u)/1000.-.5)*band*.5;
    cloud.push_back(pts[i]+pts[i].normalized()*jitter);
  }
  // A real cloud is decimated to the pipeline's point cap before it is fitted.
  while(cloud.size()>1600){
    std::vector<Eigen::Vector3d> keep;
    for(size_t i=0;i<cloud.size();i+=2)keep.push_back(cloud[i]);
    cloud.swap(keep);
  }
  return cloud;
}
static std::vector<cv::Point2d> quadOf(const LocalCube& cube,const cv::Mat& K){
  const auto full=silhouetteMask(cube,K,1.);
  std::string reason;
  const auto quad=previewFrontMaskQuad(full,1.,1.,&reason);
  assert(reason=="OK"&&quad.size()==4);
  return quad;
}
// The recorded far geometry: the camera sits BELOW the base's top plane, so the
// token's top face is invisible and only its front face and one side face are
// seen. base top centre 0.30 m above the optical axis, 3.9 m away, yaw 20 deg.
struct Scene {
  LocalCube base,token;
  cv::Mat mask,quad_mask;
  std::vector<Eigen::Vector3d> cloud;
  std::vector<cv::Point2d> quad;
  double band;
};
static Scene farScene(double keep_rows=.5,double yaw_deg=20.,double edge=.20){
  const cv::Mat K=kMatrix();
  Scene s;
  s.band=rangeDepthBand(3.9);
  s.base=verifiedBase(Eigen::Vector3d(0,-.30,3.9),yaw_deg);
  s.token=tokenCube(s.base,edge);
  s.mask=silhouetteMask(s.token,K,keep_rows);
  s.quad_mask=silhouetteMask(s.token,K,1.);
  s.cloud=cloudOfMask(s.token,s.base,s.mask,K,s.band);
  s.quad=quadOf(s.token,K);
  return s;
}
static void testRayBox(){
  // The slab test the occlusion model is built on: the entry distance along the
  // ray, one half edge each side of the centre, +inf for a miss or a box behind
  // the camera.
  const Eigen::Vector3d centre(0,0,0);
  const double half=1.;
  const Eigen::Vector3d origin(0,0,-5);
  // t is the parameter of origin + t * dir, not a metric distance: the header
  // compares it with 1 for the point at origin + dir.
  assert(std::abs(topFromBaseRayBox(origin,Eigen::Vector3d(0,0,1),centre,half)-4.)<1e-12);
  assert(std::abs(topFromBaseRayBox(origin,Eigen::Vector3d(0,0,10),centre,half)-.4)<1e-12);
  // A ray that misses the box sideways has no entry.
  assert(!std::isfinite(topFromBaseRayBox(origin,Eigen::Vector3d(0,2,1),centre,half)));
  // A ray that starts inside enters at 0, not at a negative distance.
  assert(topFromBaseRayBox(Eigen::Vector3d(0,0,0),Eigen::Vector3d(0,0,1),centre,half)==0.);
  // A box behind the camera has no entry either.
  assert(!std::isfinite(topFromBaseRayBox(origin,Eigen::Vector3d(0,0,-1),centre,half)));
  // A ray parallel to a slab and outside it misses.
  assert(!std::isfinite(topFromBaseRayBox(Eigen::Vector3d(0,1.5,0),Eigen::Vector3d(1,0,0),centre,half)));
  std::cout<<"PASS visible ray-box slab test\n";
}
static void testOcclusionModel(){
  // The base's own cube is the occluder. With the camera 0.30 m BELOW the base's
  // top plane - the recorded far geometry - the block's own top face is hidden
  // by the block in front of it, while the token's front face standing on that
  // plane is seen. Both are the same slab test the header's (V2) uses.
  const LocalCube base=verifiedBase(Eigen::Vector3d(0,-.30,3.9));
  const LocalCube token=tokenCube(base,.20);
  const double half=base.edge*.5;
  const auto local_of=[&](const Eigen::Vector3d& p){return base.axes.transpose()*(p-base.center);};
  const Eigen::Vector3d camera=base.axes.transpose()*(-base.center);
  const auto occluded=[&](const Eigen::Vector3d& p){
    const Eigen::Vector3d local=local_of(p);
    return topFromBaseRayBox(camera,local-camera,Eigen::Vector3d::Zero(),half)<1.;
  };
  // A point on the token's front face, mid height: seen.
  assert(!occluded(token.center+token.axes.col(1)*(-.10)));
  // A point on the base's OWN top face further back: hidden by the part of the
  // same block in front of it, so it can never be evidence for a token.
  assert(occluded(base.center+kUp*half+base.axes.col(1)*.10));
  // The token's bottom face - the seam with the block - is invisible too.
  assert(occluded(token.center+kUp*(-.10)+base.axes.col(1)*.10));
  // And a point on the base's front face is not hidden by itself.
  assert(!occluded(base.center+base.axes.col(1)*(-half)));
  std::cout<<"PASS visible occlusion model (the base cube hides its own far face)\n";
}
static void testPartialMaskIsAccepted(){
  const cv::Mat K=kMatrix(),D=cv::Mat::zeros(1,5,CV_64F);
  // The mask is the LOWER HALF of the token's silhouette: what the recorded
  // far segmentation actually returns for a real 0.20 token whose cloud is
  // 0.096-0.154 m of its 0.20 m height.
  const auto s=farScene(.5);
  assert(s.cloud.size()>=80&&s.cloud.size()<=1600);
  // The whole-cube shell comparison refuses it, which is the defect this path
  // exists to repair.
  const auto whole=topFromBasePlane(s.base,.20,"CAD_COVERAGE",s.cloud,s.quad,K,D,s.band);
  assert(!whole.available);
  const auto vis=topFromBaseVisibleShell(s.base,.20,s.cloud,s.quad,s.mask,K,D,s.band);
  assert(vis.available);
  assert(vis.visible_reason=="TOP_FROM_BASE_PLANE_VISIBLE_SHELL");
  // Still an INFERRED candidate at the CAD size: never a verified cube.
  assert(vis.cube.inferred);
  assert(vis.cube.size_status==CadSizeStatus::NOT_MEASURED);
  assert(std::abs(vis.cube.edge-.20)<1e-9);
  // It rests on the base's top plane with the base's yaw, centred on the base
  // footprint within the same lateral tolerance the size gates use.
  assert(std::abs((vis.cube.center-kUp*.10-(s.base.center+kUp*s.base.edge*.5)).dot(kUp))<1e-9);
  assert((vis.cube.axes-s.base.axes).norm()<1e-9);
  assert(std::abs(vis.visible_a_m)<vis.tolerance_m&&std::abs(vis.visible_b_m)<vis.tolerance_m);
  // The camera is below the token's top face, so most of the expected
  // silhouette is the front face and one side face: the visible fraction is
  // high but strictly below 1 (the top face and the far side are not visible).
  assert(vis.visible_fraction>.5&&vis.visible_fraction<1.);
  // Half the silhouette is masked, so about half of the visible shell is
  // covered - above the documented floor, below a whole shell.
  assert(vis.visible_covered_fraction>topFromBaseStripCoveredFloor);
  assert(vis.visible_covered_fraction<.75);
  // The cloud lies on the visible shell, and the outline is inside the
  // tolerance derived from the range band.
  assert(vis.visible_shell_coverage>=topFromBaseShellCoverageFloor);
  assert(vis.visible_residual_px<=vis.visible_tolerance_px);
  assert(vis.visible_tolerance_px>.5&&vis.visible_tolerance_px<20.);
  assert(vis.visible_on_shell<=vis.visible_points);
  assert(vis.visible_mask_on_base<1.);
  // The expected visible silhouette and the occlusion shadow are reported.
  assert(vis.visible_expected_px>500.);
  assert(vis.visible_observed_px>500.);
  assert(vis.visible_occlusion_height_m>-.10&&vis.visible_occlusion_height_m<.10);
  assert(vis.visible_strip_top_m>.15&&vis.visible_strip_top_m<.21);
  assert(vis.visible_trace.find("OK")!=std::string::npos);
  std::cout<<"PASS visible shell accepts a half-height mask: hypothesis="
    <<vis.visible_hypothesis<<" visible_fraction="<<vis.visible_fraction
    <<" covered="<<vis.visible_covered_fraction<<" coverage="<<vis.visible_shell_coverage
    <<" residual_px="<<vis.visible_residual_px<<" tolerance_px="<<vis.visible_tolerance_px
    <<" trace="<<vis.visible_trace<<"\n";
}
static void testTopFaceVisibleShell(){
  const cv::Mat K=kMatrix(),D=cv::Mat::zeros(1,5,CV_64F);
  // Camera ABOVE the token's top face (the near-tower geometry): the top face is
  // part of the visible shell, so the expectation is larger than the front face
  // alone. The same code path has to hold.
  const double band=rangeDepthBand(3.9);
  const LocalCube base=verifiedBase(Eigen::Vector3d(0,.40,3.9));
  const LocalCube token=tokenCube(base,.20);
  const auto mask=silhouetteMask(token,K,1.);
  auto cloud=cloudOfMask(token,base,mask,K,band);
  assert(cloud.size()>=80&&cloud.size()<=1600);
  const auto quad=quadOf(token,K);
  const auto vis=topFromBaseVisibleShell(base,.20,cloud,quad,mask,K,D,band);
  assert(vis.available);
  // The whole shell is visible from above, so nothing is occluded and the mask
  // covers all of it.
  assert(vis.visible_fraction>.95);
  assert(vis.visible_covered_fraction>.9);
  assert(vis.visible_occlusion_height_m>-.02);
  std::cout<<"PASS visible shell with the top face seen: visible_fraction="
    <<vis.visible_fraction<<" covered="<<vis.visible_covered_fraction<<"\n";
}
static void testRefusals(){
  const cv::Mat K=kMatrix(),D=cv::Mat::zeros(1,5,CV_64F);
  // (1a) A 0.35 block's mask must never become a 0.20 token. Its cloud fills a
  // 0.35 tall layer, so a third of it lies outside the 0.20 layer's slab and the
  // layer support refuses before any placement is tried. This is the recorded
  // frame_315/0 case (top_slab_support 0.597-0.642, far_mask_200=EDGE_LENGTH).
  {
    const auto s=farScene(1.,20.,.35);
    const auto vis=topFromBaseVisibleShell(s.base,.20,s.cloud,s.quad,s.mask,K,D,s.band);
    assert(!vis.available);
    assert(vis.visible_reason=="SLAB_COVERAGE"||vis.visible_reason=="SLAB_SUPPORT_LOW");
    std::cout<<"PASS 350 block mask refused: "<<vis.visible_reason
      <<" support="<<vis.support<<"\n";
  }
  // (1b) The harder case: a 0.35 block whose mask covers only the strip a 0.20
  // token's mask would cover, so the layer support is 1 and the height cannot
  // tell them apart. It is refused on its OUTLINE (or its width): the expected
  // visible silhouette of a 0.20 token is 0.20 across, and the mask is 0.35.
  {
    const auto s=farScene(.5,20.,.35);
    const auto vis=topFromBaseVisibleShell(s.base,.20,s.cloud,s.quad,s.mask,K,D,s.band);
    assert(!vis.available);
    assert(vis.visible_reason=="VISIBLE_SILHOUETTE_OVERREACH"||
           vis.visible_reason=="VISIBLE_STRIP_WIDTH"||
           vis.visible_reason=="VISIBLE_HYPOTHESIS_OFF_BASE");
    assert(vis.visible_residual_px>vis.visible_tolerance_px||
           vis.visible_reason=="VISIBLE_STRIP_WIDTH");
    std::cout<<"PASS 0.35 strip-shaped mask refused: "<<vis.visible_reason
      <<" residual_px="<<vis.visible_residual_px<<" tolerance_px="<<vis.visible_tolerance_px
      <<"\n";
  }
  // (2) A neighbour block resting BELOW the base's top plane is not evidence
  // about a token standing on it.
  {
    auto s=farScene(.5);
    for(auto& p:s.cloud)p=p-kUp*.35;                 // the layer below the base
    const auto vis=topFromBaseVisibleShell(s.base,.20,s.cloud,s.quad,s.mask,K,D,s.band);
    assert(!vis.available);
    assert(vis.visible_reason=="SLAB_SUPPORT_LOW"||vis.visible_reason=="SLAB_COVERAGE");
    std::cout<<"PASS neighbour layer refused: "<<vis.visible_reason<<"\n";
  }
  // (3) A blob that is not a visible strip: the mask covers the token AND the
  // face of the block it stands on, so its cloud runs from the block's foot to
  // the token's top. Most of it is outside the 0.20 layer, so the layer support
  // refuses it. This is the shape of a class-0 block mask that happens to
  // include the token above it.
  {
    auto s=farScene(.3);
    const double half=s.base.edge*.5;
    const Eigen::Vector3d plane=s.base.center+kUp*half;
    const Eigen::Vector3d u=s.base.axes.col(0),v=s.base.axes.col(1);
    for(int i=0;i<40;++i)for(int j=0;j<10;++j)
      s.cloud.push_back(plane+kUp*(-s.base.edge+s.base.edge*i/39.)
        +u*(-half+2.*half*j/9.)+v*(-half));
    const auto vis=topFromBaseVisibleShell(s.base,.20,s.cloud,s.quad,s.mask,K,D,s.band);
    assert(!vis.available);
    assert(vis.visible_reason=="SLAB_COVERAGE"||vis.visible_reason=="SLAB_SUPPORT_LOW");
    std::cout<<"PASS token+block front-face blob refused: "<<vis.visible_reason
      <<" support="<<vis.support<<"\n";
  }
  // (4) A blob WIDER than the token: the mask silhouettes a 0.30 wide object at
  // the token's height.
  {
    const auto s=farScene(.5,20.,.30);
    const auto vis=topFromBaseVisibleShell(s.base,.20,s.cloud,s.quad,s.mask,K,D,s.band);
    assert(!vis.available);
    // Either the outline overreaches the expected visible silhouette or the
    // measured width leaves the CAD 0.20 window; the placement centre leaves the
    // base's footprint first, which is also a refusal.
    assert(vis.visible_reason=="VISIBLE_HYPOTHESIS_OFF_BASE"||
           vis.visible_reason=="VISIBLE_SILHOUETTE_OVERREACH"||
           vis.visible_reason=="VISIBLE_SHELL_COVERAGE"||
           vis.visible_reason=="VISIBLE_STRIP_WIDTH");
    std::cout<<"PASS blob wider than the token refused: "<<vis.visible_reason<<"\n";
  }
  // (5) Ambiguity: the mask lies on the base's OWN silhouette, so it is evidence
  // about the base and not about a token standing on it. The cloud is still the
  // token's visible strip, which is exactly the case that must not be resolved
  // by explaining the base's pixels as a token.
  {
    const auto s=farScene(.5);
    const cv::Mat base_mask=silhouetteMask(s.base,K,1.);
    const auto vis=topFromBaseVisibleShell(s.base,.20,s.cloud,s.quad,base_mask,K,D,s.band);
    assert(!vis.available);
    assert(vis.visible_reason=="OCCLUDED_STRIP_AMBIGUOUS"||
           vis.visible_reason=="VISIBLE_SILHOUETTE_OVERREACH"||
           vis.visible_reason=="VISIBLE_SHELL_COVERAGE");
    assert(vis.visible_mask_on_base>.5);
    std::cout<<"PASS mask on the base's own silhouette refused: "<<vis.visible_reason
      <<" mask_on_base="<<vis.visible_mask_on_base<<"\n";
  }
  // (6) A tilted base is refused: the top plane comes from gravity
  // (baseUpMinAlignment = cos 15 deg), so a block leaning further than that has
  // no top face to rest a token on.
  {
    const cv::Mat K2=kMatrix();
    const double band=rangeDepthBand(3.9);
    LocalCube base=verifiedBase(Eigen::Vector3d(0,-.30,3.9));
    const double t=30.*M_PI/180.;                        // lean 30 deg off gravity
    base.axes.col(2)=(kUp*std::cos(t)+base.axes.col(1)*std::sin(t)).normalized();
    base.axes.col(1)=base.axes.col(2).cross(base.axes.col(0)).normalized();
    base.center=Eigen::Vector3d(0,-.30,3.9)-base.axes.col(2)*(base.edge*.5);
    const LocalCube token=tokenCube(base,.20);
    const auto mask=silhouetteMask(token,K2,1.);
    auto cloud=cloudOfMask(token,base,mask,K2,band);
    if(cloud.size()>1600)cloud.resize(1600);
    const auto quad=quadOf(base,K2);
    const auto vis=topFromBaseVisibleShell(base,.20,cloud,quad,mask,K2,D,band);
    assert(!vis.available);
    assert(vis.visible_reason=="BASE_NOT_UPRIGHT"||vis.visible_reason=="BASE_UP_AMBIGUOUS");
    std::cout<<"PASS tilted base refused: "<<vis.visible_reason<<"\n";
  }
  // (7) The preconditions of the in-plane derivation are kept unchanged.
  {
    const auto s=farScene(.5);
    assert(topFromBaseVisibleShell(s.base,.35,s.cloud,s.quad,s.mask,K,D,s.band).visible_reason==
      "NOT_TOP200");
    LocalCube inferred=s.base;inferred.inferred=true;
    assert(topFromBaseVisibleShell(inferred,.20,s.cloud,s.quad,s.mask,K,D,s.band).visible_reason==
      "BASE_NOT_VERIFIED");
    LocalCube weak=s.base;weak.coverage=.60;
    assert(topFromBaseVisibleShell(weak,.20,s.cloud,s.quad,s.mask,K,D,s.band).visible_reason==
      "BASE_NOT_VERIFIED");
    std::vector<Eigen::Vector3d> tiny(s.cloud.begin(),s.cloud.begin()+40);
    assert(topFromBaseVisibleShell(s.base,.20,tiny,s.quad,s.mask,K,D,s.band).visible_reason==
      "POINT_COUNT");
    std::cout<<"PASS visible preconditions unchanged (NOT_TOP200/BASE_NOT_VERIFIED/POINT_COUNT)\n";
  }
  // (8) A cloud floating beside the base is off the base's footprint: no
  // placement that rests the token on the base's top face can hold it.
  {
    const auto s=farScene(.5);
    std::vector<Eigen::Vector3d> off;
    for(const auto& p:s.cloud)off.push_back(p+Eigen::Vector3d(.60,0,0));
    const auto vis=topFromBaseVisibleShell(s.base,.20,off,s.quad,s.mask,K,D,s.band);
    assert(!vis.available);
    assert(vis.visible_reason=="VISIBLE_HYPOTHESIS_OFF_BASE"||
           vis.visible_reason=="SLAB_COVERAGE");
    std::cout<<"PASS cloud beside the base refused: "<<vis.visible_reason<<"\n";
  }
}
static void testCallerKeepsInferredAndReason(){
  // The caller (previewFarMaskCube) must expose the visible derivation as a
  // candidate without overwriting the independent failure that made the layer
  // eligible, and without ever producing a verified cube.
  const cv::Mat K=kMatrix(),D=cv::Mat::zeros(1,5,CV_64F);
  const auto s=farScene(.5);
  const double roi_x0=520.,roi_y0=140.,roi_x1=760.,roi_y1=420.;
  const cv::Rect roi(cvRound(roi_x0),cvRound(roi_y0),
    cvRound(roi_x1-roi_x0),cvRound(roi_y1-roi_y0));
  cv::Mat full=cv::Mat::zeros(720,1280,CV_8UC1);
  s.mask(roi).copyTo(full(roi));
  cv::Mat localK=K.clone();
  localK.at<double>(0,2)-=roi.x;localK.at<double>(1,2)-=roi.y;
  const auto out=previewFarMaskCube(s.cloud,full,K,D,roi,false,&s.base);
  // The independent 0.20 verdict is unchanged: the layer still fails its own fit.
  assert(out.top_reason=="EDGE_LENGTH");
  // The candidate exists and is inferred.
  assert(out.top_from_base);
  assert(out.top_from_base_cube.has_value());
  assert(out.top_from_base_cube->inferred);
  assert(out.top_from_base_cube->size_status==CadSizeStatus::NOT_MEASURED);
  assert(std::abs(out.top_from_base_cube->edge-.20)<1e-9);
  // No verified cube was produced by this path: the independent fit still fails.
  assert(!out.cube.has_value());
  // And the visible evidence is carried out with the per-candidate trace.
  assert(out.top_from_base_visible_reason=="TOP_FROM_BASE_PLANE_VISIBLE_SHELL");
  assert(out.top_from_base_visible_points>0);
  assert(out.top_from_base_visible_expected_px>0.);
  assert(out.top_from_base_visible_trace.find("OK")!=std::string::npos);
  std::cout<<"PASS caller keeps the candidate inferred: reason="<<out.top_reason
    <<" visible="<<out.top_from_base_visible_reason
    <<" hypothesis="<<out.top_from_base_visible_hypothesis<<"\n";
}
int main(){
  testRayBox();
  testOcclusionModel();
  testPartialMaskIsAccepted();
  testTopFaceVisibleShell();
  testRefusals();
  testCallerKeepsInferredAndReason();
  std::cout<<"ALL PASS test_b132_top_from_base_visible\n";
  return 0;
}
