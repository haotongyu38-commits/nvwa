#include <nvwa_common/top_from_base_plane.hpp>
#include <nvwa_common/preview_front_face.hpp>
#include <cassert>
#include <iostream>
#include <limits>
#include <cmath>
using namespace nvwa;
// B132 far base axis: which face of a verified base cube is its TOP face.
//
// Frame convention is the camera optical frame: x right, y down, z forward, so
// gravity-up is (0,-1,0).
//
// The bug this file pins: topFromBasePlane built the base's top plane as
//   plane = base.center + base.axes.col(2) * base.edge/2
// and the node's verified_base_for measured its height window the same way.
// axes.col(2) is only the TOP-face normal for the NEAR producer (a fit of the
// block's own top face). The b132 FAR producer fits the block's FRONT face, so
// there col(2) is that face's normal - the DEPTH axis into the block - and the
// vertical axis is whichever in-face tangent is closest to gravity, col(0) in
// one recorded mask and col(1) in the next. The assumed "top plane" was
// therefore the block's BACK face (frame_2081/0: col(2) = (0.011,-0.074,0.997),
// plane z = 2.660 while the measured front face is at 2.485), which put every
// recorded far 0.20 layer 0.33-0.39 m below it and inside no height window.
//
// The fix is baseTopPlane(): the vertical axis is chosen by gravity alignment,
// reported (column, alignment, runner-up) and refused when it is ambiguous or
// not upright. It is exercised here both on a hand-built far-style base and on
// a base cube produced by the REAL far path (previewFrontQuadCube), so the
// orientation under test is the one the far code actually produces.
static const Eigen::Vector3d kUp(0,-1,0);
static cv::Mat kMatrix(){
  cv::Mat K=cv::Mat::zeros(3,3,CV_64F);
  // Same intrinsics as the recorded 2026-12-21 session.
  K.at<double>(0,0)=634.365478515625;K.at<double>(1,1)=633.63824462890625;
  K.at<double>(0,2)=629.3011474609375;K.at<double>(1,2)=376.05535888671875;
  K.at<double>(2,2)=1.;
  return K;
}
// The NEAR-style base the existing suite hand-builds: a measured TOP face, so
// axes.col(2) is up. Kept here as the regression control: nothing about it may
// change.
static LocalCube nearStyleBase(const Eigen::Vector3d& top_centre,double coverage=.92){
  LocalCube b;
  b.axes=Eigen::Matrix3d::Zero();
  b.axes.col(0)=Eigen::Vector3d(1,0,0);
  b.axes.col(1)=Eigen::Vector3d(0,0,1);
  b.axes.col(2)=kUp;
  b.edge=.35;
  b.center=top_centre-kUp*(b.edge*.5);
  b.coverage=coverage;
  b.size_status=CadSizeStatus::MEASURED;
  return b;
}
// The scene both bases stand on. A 0.35 block resting below a level camera:
// its TOP face centre is (0,0.40,3.9) and its camera-facing FRONT face is the
// 0.35 x 0.35 square at z = 3.725.
static const Eigen::Vector3d kTopCentre(0,.40,3.9);
static const double kFrontZ=3.725;
// A FAR-style base: the shape fitLocalCube returns for a FRONT-face fit.
// col(2) is the measured front-face normal, i.e. the depth axis into the block;
// the vertical axis is the in-face tangent closest to gravity - col(1) in the
// canonical corner order and col(0) when the mask quad hands its corners in a
// different order. `roll_deg` rotates the base about the optical axis: a rolled
// block is still upright, a ROLLED CUBE AXIS is a tilted tower.
static LocalCube farStyleBase(bool vertical_in_col0=false,double tilt_deg=0.);
// The front face of the base block as a depth cloud plus the four corner
// pixels the Seg boundary supplies. The cube below is fitted from exactly this
// by the unchanged previewFrontQuadCube.
static std::vector<Eigen::Vector3d> frontFaceCloud(double z=kFrontZ){
  std::vector<Eigen::Vector3d> cloud;
  for(int i=0;i<21;++i)for(int j=0;j<21;++j)
    cloud.emplace_back(-.175+.35*i/20.,.40+.35*j/20.,z);
  return cloud;
}
static std::vector<cv::Point2d> frontFaceQuad(bool vertical_in_col0,const cv::Mat& K){
  const double h=.175;
  // Image order: left-to-right, top-to-bottom as the mask boundary is walked.
  // Row 0 is the block's TOP edge (the smaller optical y), so c0 -> c1 is the
  // horizontal face edge and c0 -> c3 the vertical one. Swapping the start
  // corner moves the vertical tangent into the other cube column, which is
  // exactly what the recorded masks do (frame_2081: col(1) vertical,
  // frame_1988: col(0) vertical).
  std::vector<cv::Point3d> xyz;
  if(!vertical_in_col0){
    xyz.emplace_back(-h,.40,kFrontZ);xyz.emplace_back(h,.40,kFrontZ);
    xyz.emplace_back(h,.75,kFrontZ);xyz.emplace_back(-h,.75,kFrontZ);
  }else{
    xyz.emplace_back(h,.40,kFrontZ);xyz.emplace_back(h,.75,kFrontZ);
    xyz.emplace_back(-h,.75,kFrontZ);xyz.emplace_back(-h,.40,kFrontZ);
  }
  std::vector<cv::Point2d> pixels;
  cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,cv::Mat::zeros(1,5,CV_64F),pixels);
  return pixels;
}
static LocalCube farStyleBase(bool vertical_in_col0,double tilt_deg){
  const cv::Mat K=kMatrix(),D=cv::Mat::zeros(1,5,CV_64F);
  const auto cloud=frontFaceCloud();
  MeasuredCuboid m;
  // The measured plane of the block's camera-facing front face: outward normal
  // (0,0,-1) at z = kFrontZ, so signedDistance(plane,p) = kFrontZ - p.z().
  PlaneFit plane;
  plane.normal=Eigen::Vector3d(0,0,-1);
  plane.offset=kFrontZ;
  plane.rmse=0.;
  m.single_face=plane;
  std::string reason;
  auto cube=previewFrontQuadCube(m,cloud,.35,frontFaceQuad(vertical_in_col0,K),K,D,
    false,&reason);
  assert(cube);
  assert(reason=="OK");
  LocalCube q=*cube;
  if(tilt_deg!=0.){
    const Eigen::Matrix3d r=Eigen::AngleAxisd(tilt_deg*M_PI/180.,Eigen::Vector3d(0,0,1))
      .toRotationMatrix();
    q.axes=r*q.axes;
  }
  return q;
}
// The visible top face of a layer, `height` above the base top plane.
static std::vector<Eigen::Vector3d> topFace(const Eigen::Vector3d& top_centre,
    double edge,double height=.20,double lift=0.){
  std::vector<Eigen::Vector3d> cloud;
  const double h=edge*.5;
  for(int i=0;i<21;++i)for(int j=0;j<21;++j)
    cloud.push_back(top_centre+kUp*(height+lift)+
      Eigen::Vector3d(1,0,0)*(-h+edge*i/20.)+Eigen::Vector3d(0,0,1)*(-h+edge*j/20.));
  return cloud;
}
// A layer's VISIBLE surface from a level camera: a vertical patch standing on
// the base top plane, whose in-plane footprint collapses along the view.
static std::vector<Eigen::Vector3d> frontPatch(const Eigen::Vector3d& top_centre,
    double edge,double height=.20){
  std::vector<Eigen::Vector3d> cloud;
  const double h=edge*.5;
  for(int i=0;i<21;++i)for(int j=0;j<21;++j)
    cloud.emplace_back(top_centre.x()-h+edge*i/20.,top_centre.y()-height*j/20.,
      top_centre.z()-h);
  return cloud;
}
static std::vector<cv::Point2d> tokenQuad(const Eigen::Vector3d& top_centre,
    double edge,const cv::Mat& K){
  const double h=edge*.5;
  std::vector<cv::Point3d> xyz;
  for(const auto& d:std::array<Eigen::Vector3d,4>{{
      Eigen::Vector3d(kUp*edge+Eigen::Vector3d(1,0,0)*(-h)+Eigen::Vector3d(0,0,1)*(-h)),
      Eigen::Vector3d(kUp*edge+Eigen::Vector3d(1,0,0)*(h)+Eigen::Vector3d(0,0,1)*(-h)),
      Eigen::Vector3d(kUp*edge+Eigen::Vector3d(1,0,0)*(h)+Eigen::Vector3d(0,0,1)*(h)),
      Eigen::Vector3d(kUp*edge+Eigen::Vector3d(1,0,0)*(-h)+Eigen::Vector3d(0,0,1)*(h))}})
    xyz.emplace_back((top_centre+d).x(),(top_centre+d).y(),(top_centre+d).z());
  std::vector<cv::Point2d> pixels;
  cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,cv::Mat::zeros(1,5,CV_64F),pixels);
  return pixels;
}
static std::vector<cv::Point2d> silhouetteQuad(const Eigen::Vector3d& top_centre,
    double edge,double height,const cv::Mat& K){
  const double half=edge*.5;
  std::vector<cv::Point3d> xyz;
  for(int sx=-1;sx<=1;sx+=2)for(int sz=-1;sz<=1;sz+=2)for(int sy=0;sy<=1;++sy)
    xyz.emplace_back(top_centre.x()+half*sx,top_centre.y()-height*sy,
      top_centre.z()+half*sz);
  std::vector<cv::Point2d> pixels;
  cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,cv::Mat::zeros(1,5,CV_64F),pixels);
  std::vector<cv::Point> image,hull;
  for(const auto& p:pixels)image.emplace_back(cvRound(p.x),cvRound(p.y));
  cv::convexHull(image,hull);
  cv::Mat mask=cv::Mat::zeros(720,1280,CV_8UC1);
  cv::fillConvexPoly(mask,hull,cv::Scalar(1));
  std::string reason;
  const auto quad=previewFrontMaskQuad(mask,1.,1.,&reason);
  assert(reason=="OK"&&quad.size()==4);
  return quad;
}
// --- (1) The axis convention of the base the far path really produces -------
static void testFarBaseAxisConvention(){
  // Canonical corner order: the vertical tangent is col(1), col(0) is the
  // horizontal face edge and col(2) is the measured front-face normal.
  const auto a=farStyleBase(false);
  assert(std::abs(a.edge-.35)<1e-12);
  assert(std::abs(a.axes.col(2).dot(kUp))<1e-9);          // depth axis is level
  assert(a.axes.col(2).z()>.999);                          // and points into the block
  assert(std::abs(a.axes.col(1).dot(kUp))>.999);           // col(1) is the vertical tangent
  assert(std::abs(a.axes.col(0).dot(kUp))<1e-9);
  // Center is the cube center one half edge behind the measured front face.
  assert((a.center-Eigen::Vector3d(0,.575,3.9)).norm()<1e-9);
  // The other corner order puts the vertical tangent in col(0): the far path
  // cannot assume a column index, which is the whole point.
  const auto b=farStyleBase(true);
  assert(std::abs(b.axes.col(0).dot(kUp))>.999);
  assert(std::abs(b.axes.col(1).dot(kUp))<1e-9);
  assert(std::abs(b.axes.col(2).dot(kUp))<1e-9);
  // baseTopPlane chooses the vertical column in both, and reports it.
  const auto ta=baseTopPlane(a),tb=baseTopPlane(b);
  assert(ta.ok&&ta.reason=="OK");
  assert(tb.ok&&tb.reason=="OK");
  assert(ta.axis==1&&tb.axis==0);
  assert((ta.up-kUp).norm()<1e-9&&(tb.up-kUp).norm()<1e-9);
  assert(ta.alignment>.999&&tb.alignment>.999);
  assert(ta.alignment-ta.runner_up>.5);
  // The top face it derives is the block's real top face, not its back face.
  assert((ta.point-kTopCentre).norm()<1e-9);
  assert((tb.point-kTopCentre).norm()<1e-9);
  // What the old col(2) assumption produced on the same cube: its BACK face,
  // one full edge behind the measured front face and 0.2475 m away from the
  // real top face centre. Asserted so the root cause cannot come back silently.
  const Eigen::Vector3d old_plane=a.center+a.axes.col(2)*(a.edge*.5);
  assert((old_plane-Eigen::Vector3d(0,.575,4.075)).norm()<1e-9);
  assert(std::abs(old_plane.z()-kFrontZ-.35)<1e-9);      // one edge into the block
  assert((old_plane-kTopCentre).norm()>.2);
  std::cout<<"PASS far base axis convention: col(2) is the depth axis"
    <<" (dot up="<<a.axes.col(2).dot(kUp)<<"), vertical tangent in col("
    <<ta.axis<<")/col("<<tb.axis<<"), top plane "
    <<ta.point.transpose()<<" vs back face z="<<old_plane.z()<<"\n";
}
// --- (2) A far-style base derives the 0.20 token ----------------------------
static void testFarBaseDerivesTop(){
  const cv::Mat K=kMatrix(),D=cv::Mat::zeros(1,5,CV_64F);
  const double band=rangeDepthBand(3.9);
  assert(std::abs(band-.024)<1e-9);
  const auto cloud=topFace(kTopCentre,.20);
  const auto quad=tokenQuad(kTopCentre,.20,K);
  // Both far corner orders, i.e. both vertical columns, derive the same token.
  for(const bool vertical_in_col0:{false,true}){
    const auto base=farStyleBase(vertical_in_col0);
    const auto ok=topFromBasePlane(base,.20,"RAY_GRAZING",cloud,quad,K,D,band);
    assert(ok.available);
    assert(ok.reason=="TOP_FROM_BASE_PLANE");
    assert(ok.trigger=="GRAZING");
    // Never an independently fitted cube.
    assert(ok.cube.inferred);
    assert(ok.cube.size_status==CadSizeStatus::NOT_MEASURED);
    assert(std::abs(ok.cube.edge-.20)<1e-9);
    // The chosen vertical axis is recorded and is the base's own column.
    assert(ok.up_axis==(vertical_in_col0?0:1));
    assert((ok.up-kUp).norm()<1e-9);
    assert(ok.up_alignment>.999);
    // The derived cube keeps the base's axes: its col(2) is STILL the base's
    // fitted-face (depth) axis, which is level, and its vertical axis is the
    // column reported in up_axis. Nothing is silently re-oriented.
    assert((ok.cube.axes-base.axes).norm()<1e-9);
    assert(std::abs(ok.cube.axes.col(2).dot(ok.up))<1e-9);
    assert(std::abs(ok.cube.axes.col(ok.up_axis).dot(ok.up))>.999);
    // It rests on the base's top plane: bottom face there, centre half the 0.20
    // edge above it, and its own top face 0.20 m above the base top plane.
    const Eigen::Vector3d plane=base.center+ok.up*(base.edge*.5);
    assert((plane-kTopCentre).norm()<1e-9);
    assert((ok.cube.center-(kTopCentre+ok.up*.10)).norm()<1e-9);
    assert(std::abs(ok.up.dot(ok.cube.center-plane)-.10)<1e-9);
    // Measured footprint, height and CAD ratio are reported as before.
    assert(std::abs(ok.edge_a_m-.20)<1e-6&&std::abs(ok.edge_b_m-.20)<1e-6);
    assert(std::abs(ok.height_m-.20)<1e-6);
    assert(std::abs(ok.ratio-.20/.35)<1e-6);
    assert(ok.coverage>=.78);
    assert(ok.grazing<.25&&ok.grazing>.01);
  }
  std::cout<<"PASS far base derives 0.20 token: up_axis reported, derived cube"
    <<" keeps the base depth axis\n";
}
// --- (3) The foreshortened trigger the recorded masks actually produce ------
static void testFarBaseForeshortenedDerives(){
  const cv::Mat K=kMatrix(),D=cv::Mat::zeros(1,5,CV_64F);
  const double band=rangeDepthBand(3.9);
  const auto base=farStyleBase(false);
  const auto cloud=frontPatch(kTopCentre,.20);
  const auto quad=silhouetteQuad(kTopCentre,.20,.20,K);
  const auto derived=topFromBasePlane(base,.20,"EDGE_LENGTH",cloud,quad,K,D,band);
  assert(derived.available);
  assert(derived.reason=="TOP_FROM_BASE_PLANE_EDGE_LENGTH");
  assert(derived.trigger=="EDGE_LENGTH");
  assert(derived.cube.inferred);
  assert(derived.cube.size_status==CadSizeStatus::NOT_MEASURED);
  assert(derived.up_axis==1&&(derived.up-kUp).norm()<1e-9);
  assert((derived.cube.axes-base.axes).norm()<1e-9);
  assert(std::abs(derived.cube.axes.col(2).dot(derived.up))<1e-9);
  assert(std::abs(derived.edge_a_m-.20)<1e-6);
  assert(derived.edge_b_m<1e-6);                       // footprint really collapsed
  assert(derived.silhouette_px>=0.);
  assert(derived.silhouette_px<=derived.silhouette_tolerance_px);
  // The near-style base produces the identical result on this input: the axis
  // rule is the only change and it does not move the accepted geometry.
  const auto near_base=nearStyleBase(kTopCentre);
  const auto control=topFromBasePlane(near_base,.20,"EDGE_LENGTH",cloud,quad,K,D,band);
  assert(control.available&&control.reason==derived.reason);
  assert(control.up_axis==2);                          // near base: col(2) is up
  assert((control.up-kUp).norm()<1e-9);
  assert((control.cube.center-derived.cube.center).norm()<1e-9);
  assert(std::abs(control.edge_a_m-derived.edge_a_m)<1e-9);
  assert(std::abs(control.silhouette_px-derived.silhouette_px)<1e-9);
  assert(std::abs(control.silhouette_tolerance_px-derived.silhouette_tolerance_px)<1e-9);
  std::cout<<"PASS far base foreshortened: up_axis="<<derived.up_axis
    <<" residual_px="<<derived.silhouette_px<<" tolerance_px="
    <<derived.silhouette_tolerance_px<<" (near-style control identical, up_axis="
    <<control.up_axis<<")\n";
}
// --- (4) The near-range base semantics are unchanged ------------------------
static void testNearStyleBaseUnchanged(){
  const cv::Mat K=kMatrix(),D=cv::Mat::zeros(1,5,CV_64F);
  const double band=rangeDepthBand(3.9);
  const auto base=nearStyleBase(kTopCentre);
  const auto tp=baseTopPlane(base);
  assert(tp.ok&&tp.reason=="OK");
  assert(tp.axis==2);                                  // the historical column
  assert((tp.up-kUp).norm()<1e-9);
  // plane = center + col(2)*edge/2, exactly as before the fix.
  assert((tp.point-(base.center+base.axes.col(2)*(base.edge*.5))).norm()<1e-9);
  const auto cloud=topFace(kTopCentre,.20);
  const auto quad=tokenQuad(kTopCentre,.20,K);
  const auto ok=topFromBasePlane(base,.20,"RAY_GRAZING",cloud,quad,K,D,band);
  assert(ok.available&&ok.reason=="TOP_FROM_BASE_PLANE");
  assert(ok.up_axis==2);
  // The two in-plane axes are still col(0), col(1) in that order, so the
  // hypothesis frame of the accepted geometry is unchanged.
  assert(std::abs(ok.edge_a_m-.20)<1e-6&&std::abs(ok.edge_b_m-.20)<1e-6);
  assert(std::abs(ok.height_m-.20)<1e-6);
  assert(std::abs(ok.ratio-.20/.35)<1e-6);
  assert((ok.cube.center-(kTopCentre+kUp*.10)).norm()<1e-9);
  assert((ok.cube.axes-base.axes).norm()<1e-9);
  std::cout<<"PASS near-style base unchanged: up_axis=2, plane on col(2),"
    <<" edge="<<ok.edge_a_m<<" height="<<ok.height_m<<" ratio="<<ok.ratio<<"\n";
}
// --- (5) A tilted or ambiguous base never yields a top ----------------------
static void testTiltedBaseIsRefused(){
  const cv::Mat K=kMatrix(),D=cv::Mat::zeros(1,5,CV_64F);
  const double band=rangeDepthBand(3.9);
  const auto cloud=topFace(kTopCentre,.20);
  const auto quad=tokenQuad(kTopCentre,.20,K);
  // A tower block leaning 30 deg about the optical axis: its most vertical
  // column is cos(30) = 0.866 from gravity, below the 0.9659 (cos 15 deg) floor
  // the stacked-preview geometry already demands of an upright block.
  const auto leaned=farStyleBase(false,30.);
  const auto tl=baseTopPlane(leaned);
  assert(!tl.ok&&tl.reason=="BASE_NOT_UPRIGHT");
  assert(tl.axis==1);
  assert(std::abs(tl.alignment-std::cos(30.*M_PI/180.))<1e-9);
  assert(std::abs(tl.runner_up-std::sin(30.*M_PI/180.))<1e-9);
  // So no top is derived from it, and the refusal names the reason.
  const auto refused=topFromBasePlane(leaned,.20,"RAY_GRAZING",cloud,quad,K,D,band);
  assert(!refused.available);
  assert(refused.reason=="BASE_NOT_UPRIGHT");
  assert(!refused.cube.edge);                    // nothing was built
  assert(refused.up_axis==1);                    // the attempt is still recorded
  // 45 deg: two columns are equidistant from gravity, so the cube cannot say
  // which face is its top. Refused as ambiguous, not resolved to either.
  const auto rolled=farStyleBase(false,45.);
  const auto tr=baseTopPlane(rolled);
  assert(!tr.ok&&tr.reason=="BASE_UP_AMBIGUOUS");
  assert(std::abs(tr.alignment-tr.runner_up)<1e-9);
  const auto ambiguous=topFromBasePlane(rolled,.20,"RAY_GRAZING",cloud,quad,K,D,band);
  assert(!ambiguous.available&&ambiguous.reason=="BASE_UP_AMBIGUOUS");
  // A base that is merely rolled about its own vertical axis stays upright and
  // still derives: roll is not a tilt.
  const auto upright_roll=farStyleBase(false);
  {
    LocalCube q=upright_roll;
    q.axes=Eigen::AngleAxisd(.7,Eigen::Vector3d(0,-1,0)).toRotationMatrix()*q.axes;
    assert(std::abs(q.axes.col(1).dot(kUp))>.999);
    const auto tq=baseTopPlane(q);
    assert(tq.ok&&tq.axis==1);
  }
  std::cout<<"PASS tilted base refused: 30deg -> "<<tl.reason
    <<", 45deg -> "<<tr.reason<<", yaw/roll about up still derives\n";
}
// --- (6) The unchanged refusals, now on a far-style base --------------------
static void testFarBaseRefusals(){
  const cv::Mat K=kMatrix(),D=cv::Mat::zeros(1,5,CV_64F);
  const double band=rangeDepthBand(3.9);
  const auto base=farStyleBase(false);
  const auto cloud=topFace(kTopCentre,.20);
  const auto quad=tokenQuad(kTopCentre,.20,K);
  // Only the 0.20 layer, only a grazing/foreshortened failure of it.
  assert(topFromBasePlane(base,.35,"RAY_GRAZING",cloud,quad,K,D,band).reason=="NOT_TOP200");
  assert(topFromBasePlane(base,.20,"OK",cloud,quad,K,D,band).reason=="NOT_GRAZING_FAILURE");
  assert(topFromBasePlane(base,.20,"SIDE_SUPPORT",cloud,quad,K,D,band).reason==
    "NOT_GRAZING_FAILURE");
  // The reference must be a verified 0.35 cube.
  auto derived_base=base;derived_base.inferred=true;
  assert(topFromBasePlane(derived_base,.20,"RAY_GRAZING",cloud,quad,K,D,band).reason==
    "BASE_NOT_VERIFIED");
  auto low_coverage=base;low_coverage.coverage=.50;
  assert(topFromBasePlane(low_coverage,.20,"RAY_GRAZING",cloud,quad,K,D,band).reason==
    "BASE_NOT_VERIFIED");
  // A 0.20 token can never become the 0.35 base reference.
  auto wrong_edge=base;wrong_edge.edge=.20;
  assert(topFromBasePlane(wrong_edge,.20,"RAY_GRAZING",cloud,quad,K,D,band).reason==
    "BASE_EDGE");
  auto skewed=base;skewed.axes.col(0)=Eigen::Vector3d(1,.2,0);
  assert(topFromBasePlane(skewed,.20,"RAY_GRAZING",cloud,quad,K,D,band).reason==
    "BASE_NOT_VERIFIED");
  // Wrong CAD ratio: a 0.35 neighbour block or a 0.30 blob on the plane is not
  // the 0.20 token, on either trigger.
  assert(topFromBasePlane(base,.20,"RAY_GRAZING",topFace(kTopCentre,.35),
    tokenQuad(kTopCentre,.35,K),K,D,band).reason=="EDGE_LENGTH");
  assert(topFromBasePlane(base,.20,"RAY_GRAZING",topFace(kTopCentre,.30),
    tokenQuad(kTopCentre,.30,K),K,D,band).reason=="EDGE_LENGTH");
  assert(topFromBasePlane(base,.20,"EDGE_LENGTH",frontPatch(kTopCentre,.35),
    silhouetteQuad(kTopCentre,.35,.20,K),K,D,band).reason=="FOOTPRINT_TOO_LARGE");
  assert(topFromBasePlane(base,.20,"EDGE_LENGTH",frontPatch(kTopCentre,.30),
    silhouetteQuad(kTopCentre,.20,.20,K),K,D,band).reason=="FOOTPRINT_TOO_LARGE");
  // A 0.35 cube's own silhouette against the 0.20 footprint: wrong shape.
  assert(topFromBasePlane(base,.20,"EDGE_LENGTH",frontPatch(kTopCentre,.20),
    silhouetteQuad(kTopCentre,.35,.35,K),K,D,band).reason=="SILHOUETTE_RESIDUAL");
  // A token floating 0.30 m above the plane is outside the [0, 0.20] slab...
  for(const char* trigger:{"RAY_GRAZING","EDGE_LENGTH"}){
    const bool grazing=std::string(trigger)=="RAY_GRAZING";
    const auto c=grazing?topFace(kTopCentre,.20,.20,.30):[&]{
      auto lifted=frontPatch(kTopCentre,.20);
      for(auto& p:lifted)p+=kUp*.30;
      return lifted;}();
    const auto q=grazing?quad:silhouetteQuad(kTopCentre,.20,.20,K);
    assert(topFromBasePlane(base,.20,trigger,c,q,K,D,band).reason=="SLAB_SUPPORT_LOW");
  }
  // ...a token beside the base top face is not on it...
  assert(topFromBasePlane(base,.20,"RAY_GRAZING",
    topFace(kTopCentre+Eigen::Vector3d(1,0,0)*.30,.20),
    tokenQuad(kTopCentre+Eigen::Vector3d(1,0,0)*.30,.20,K),K,D,band).reason=="OFF_BASE");
  // ...and a token OVERHANGING it is not either: centred on the base top edge,
  // half of its footprint is outside the block.
  const Eigen::Vector3d overhang=kTopCentre+Eigen::Vector3d(1,0,0)*.175;
  const auto over=topFromBasePlane(base,.20,"RAY_GRAZING",topFace(overhang,.20),
    tokenQuad(overhang,.20,K),K,D,band);
  assert(!over.available);
  assert(over.reason=="OFF_BASE");
  assert(std::abs(over.edge_a_m-.20)<1e-6);      // the footprint is still a 0.20 square
  assert(over.a_max_m>.175+over.tolerance_m);    // but it reaches past the base face
  assert(over.footprint_overhang_m>.05);         // 0.275 - 0.175 = 0.100 m of overhang
  assert(std::abs(over.footprint_overhang_m-.10)<1e-6);
  // Point-count and finiteness gates are unchanged.
  std::vector<Eigen::Vector3d> small(cloud.begin(),cloud.begin()+40);
  assert(topFromBasePlane(base,.20,"RAY_GRAZING",small,quad,K,D,band).reason==
    "POINT_COUNT");
  auto broken=cloud;broken[3]=Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(),0,0);
  assert(topFromBasePlane(base,.20,"RAY_GRAZING",broken,quad,K,D,band).reason==
    "NONFINITE");
  // The refusal metrics are reported, so a refused attempt is auditable too.
  const auto refused=topFromBasePlane(base,.20,"EDGE_LENGTH",frontPatch(kTopCentre,.20),
    silhouetteQuad(kTopCentre,.20,.10,K),K,D,band);
  assert(!refused.available&&refused.reason=="SILHOUETTE_RESIDUAL");
  assert(refused.points==441&&refused.in_slab>0);
  assert(refused.height_m>.05&&refused.height_m<.20);
  assert(refused.silhouette_px>refused.silhouette_tolerance_px);
  assert(refused.up_axis==1);
  std::cout<<"PASS far base refusals: base verified, CAD ratio, floating, beside,"
    <<" overhanging (edge_a="<<over.edge_a_m<<"), point count\n";
}
// --- (7) baseTopPlane itself -------------------------------------------------
static void testBaseTopPlaneContract(){
  const auto base=farStyleBase(false);
  assert(baseTopPlane(base).ok);
  // The default gravity is the camera optical frame's up; it can be given.
  assert(baseTopPlane(base,Eigen::Vector3d(0,1,0)).up.dot(Eigen::Vector3d(0,1,0))>.999);
  // Degenerate inputs are refused, never guessed.
  auto no_edge=base;no_edge.edge=0.;
  assert(baseTopPlane(no_edge).reason=="BASE_EDGE");
  auto broken=base;broken.center=no_edge.center;
  broken.center=Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(),0,0);
  assert(baseTopPlane(broken).reason=="BASE_NOT_VERIFIED");
  auto skew=base;skew.axes.col(1)=Eigen::Vector3d(0,.9,0);
  assert(baseTopPlane(skew).reason=="BASE_NOT_VERIFIED");
  auto flipped=base;flipped.axes.col(0)=-flipped.axes.col(0);   // det = -1
  assert(baseTopPlane(flipped).reason=="BASE_NOT_VERIFIED");
  assert(baseTopPlane(base,Eigen::Vector3d::Zero()).reason=="NO_GRAVITY");
  // The chosen axis always points up, whichever sign its column has. The far
  // base is exactly that case: the mask quad's vertical edge is walked
  // top-to-bottom, so col(1) points DOWN and the sign has to come from gravity.
  assert(base.axes.col(1).dot(kUp)<-.999);
  const auto td=baseTopPlane(base);
  assert(td.ok&&td.reason=="OK"&&td.axis==1);
  assert((td.up-kUp).norm()<1e-9);                // signed to point up
  assert(std::abs(td.up.dot(base.axes.col(1))+1.)<1e-9);
  // The same cube with the column negated (and the frame kept right-handed by
  // negating a second column) points up instead and must choose the same face.
  LocalCube flipped_sign=base;
  flipped_sign.axes.col(0)=-flipped_sign.axes.col(0);
  flipped_sign.axes.col(1)=-flipped_sign.axes.col(1);
  assert(std::abs(flipped_sign.axes.determinant()-1.)<1e-12);
  const auto tf=baseTopPlane(flipped_sign);
  assert(tf.ok&&tf.axis==1&&(tf.up-kUp).norm()<1e-9);
  std::cout<<"PASS baseTopPlane contract: refusals named, up sign is gravity's\n";
}
int main(){
  testFarBaseAxisConvention();
  testFarBaseDerivesTop();
  testFarBaseForeshortenedDerives();
  testNearStyleBaseUnchanged();
  testTiltedBaseIsRefused();
  testFarBaseRefusals();
  testBaseTopPlaneContract();
  std::cout<<"PASS b132 far base axis\n";
  return 0;
}
