#include <nvwa_common/top_from_base_plane.hpp>
#include <nvwa_common/preview_front_face.hpp>
#include <cassert>
#include <iostream>
#include <limits>
#include <random>
#include <cmath>
using namespace nvwa;
// Far tower-top 0.20 layer derived from the verified 0.35 base layer.
// Frame convention is the camera optical frame: x right, y down, z forward,
// so gravity-up is (0,-1,0) and a level camera sees a horizontal top face
// almost edge-on. Recorded session 20261221: the 200 token and its 350 block
// both fail the sharp ray gate as far_mask_350=RAY_GRAZING, far_mask_200=
// RAY_GRAZING, far_mask_quad=OK at 3.873 m and 3.920 m.
static const Eigen::Vector3d kUp(0,-1,0);
// A 0.35 cube whose TOP face centre is at `top_centre`, with the same level
// yaw convention as the rest of the pipeline: axes.col(2) is up.
static LocalCube verifiedBase(const Eigen::Vector3d& top_centre,double coverage=.92){
  LocalCube b;
  b.axes=Eigen::Matrix3d::Zero();
  b.axes.col(0)=Eigen::Vector3d(1,0,0);
  b.axes.col(1)=Eigen::Vector3d(0,0,1);
  b.axes.col(2)=kUp;
  b.edge=.35;
  b.center=top_centre-kUp*(b.edge*.5);
  b.coverage=coverage;
  b.inferred=false;
  b.size_status=CadSizeStatus::MEASURED;
  return b;
}
// The visible top face of a layer: `edge` wide, `height` above the base's top
// plane (a 0.20 token rests on it, so its top face is 0.20 up), `lift` extra.
static std::vector<Eigen::Vector3d> topFace(const Eigen::Vector3d& top_centre,
    double edge,double height=.20,double lift=0.){
  std::vector<Eigen::Vector3d> cloud;
  const double h=edge*.5;
  for(int i=0;i<21;++i)for(int j=0;j<21;++j){
    const Eigen::Vector3d p=top_centre+kUp*(height+lift)+
      Eigen::Vector3d(1,0,0)*(-h+edge*i/20.)+Eigen::Vector3d(0,0,1)*(-h+edge*j/20.);
    cloud.push_back(p);
  }
  return cloud;
}
static cv::Mat kMatrix(){
  cv::Mat K=cv::Mat::zeros(3,3,CV_64F);
  // Same intrinsics as the recorded 2026-12-21 session.
  K.at<double>(0,0)=634.365478515625;K.at<double>(1,1)=633.63824462890625;
  K.at<double>(0,2)=629.3011474609375;K.at<double>(1,2)=376.05535888671875;
  K.at<double>(2,2)=1.;
  return K;
}
// The four silhouette corner rays of the token's top face. From a level camera
// at y=0 the face lies at y=+0.20, so |up . ray| is ~0.05: the grazing angle
// that makes the independent fit fail as RAY_GRAZING.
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
// A layer's VISIBLE surface from a level camera: a vertical patch at the given
// depth, `edge` wide and `height` tall, standing on the base top plane. This is
// the geometry a nearly horizontal head camera actually sees of a token, and
// its footprint along the viewing direction collapses to one plane.
static std::vector<Eigen::Vector3d> frontPatch(const Eigen::Vector3d& top_centre,
    double edge,double height=.20,double z_offset=0.){
  std::vector<Eigen::Vector3d> cloud;
  const double h=edge*.5;
  for(int i=0;i<21;++i)for(int j=0;j<21;++j)
    cloud.emplace_back(top_centre.x()-h+edge*i/20.,
      top_centre.y()-height*j/20.,top_centre.z()-h+z_offset);
  return cloud;
}
// The projected silhouette of a CAD cube standing on the base top plane, as the
// four-corner mask quad the shared extractor returns from a segmentation mask.
// `height` is the height of the object the mask actually silhouettes, so a
// non-CAD height is the way a silhouette that does not match the CAD token is
// expressed.
static std::vector<cv::Point2d> silhouetteQuad(const Eigen::Vector3d& top_centre,
    double edge,double height,const cv::Mat& K,const Eigen::Vector3d& shift=Eigen::Vector3d::Zero()){
  const double half=edge*.5;
  std::vector<cv::Point3d> xyz;
  for(int sx=-1;sx<=1;sx+=2)for(int sz=-1;sz<=1;sz+=2)for(int sy=0;sy<=1;++sy)
    xyz.emplace_back(top_centre.x()+shift.x()+half*sx,
      top_centre.y()+shift.y()-height*sy,top_centre.z()+shift.z()+half*sz);
  std::vector<cv::Point2d> pixels;
  cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,cv::Mat::zeros(1,5,CV_64F),pixels);
  std::vector<cv::Point> hull;
  std::vector<cv::Point> image;
  for(const auto& p:pixels)image.emplace_back(cvRound(p.x),cvRound(p.y));
  cv::convexHull(image,hull);
  cv::Mat mask=cv::Mat::zeros(720,1280,CV_8UC1);
  cv::fillConvexPoly(mask,hull,cv::Scalar(1));
  std::string reason;
  const auto quad=previewFrontMaskQuad(mask,1.,1.,&reason);
  assert(reason=="OK"&&quad.size()==4);
  return quad;
}
static void testDerivedTop(){
  const cv::Mat K=kMatrix(),D=cv::Mat::zeros(1,5,CV_64F);
  // Ground 0.75 m below a level camera; the 350 base top face is 0.40 m below
  // the optical axis, the 200 token rests on it and is 0.20 m tall.
  const Eigen::Vector3d top_centre(0,.40,3.9);
  const auto base=verifiedBase(top_centre);
  assert(std::abs((base.center+kUp*(base.edge*.5)-top_centre).norm())<1e-9);
  const auto cloud=topFace(top_centre,.20);
  assert(cloud.size()>=80&&cloud.size()<=1600);
  const auto quad=tokenQuad(top_centre,.20,K);
  const double band=rangeDepthBand(3.9);
  assert(std::abs(band-.024)<1e-9);            // the 24 mm far ceiling
  const auto ok=topFromBasePlane(base,.20,"RAY_GRAZING",cloud,quad,K,D,band);
  assert(ok.available);
  assert(ok.reason=="TOP_FROM_BASE_PLANE");
  // The derived cube is inferred: never an independently fitted CAD cube.
  assert(ok.cube.inferred);
  assert(ok.cube.size_status==CadSizeStatus::NOT_MEASURED);
  assert(std::abs(ok.cube.edge-.20)<1e-9);
  // It sits exactly on the base's top plane, centred on the measured footprint.
  assert((ok.cube.center-(top_centre+kUp*.10)).norm()<1e-9);
  assert((ok.cube.axes-base.axes).norm()<1e-9);         // same yaw and up axis
  // Measured footprint and height are reported so a human can audit them.
  assert(std::abs(ok.edge_a_m-.20)<1e-6&&std::abs(ok.edge_b_m-.20)<1e-6);
  assert(std::abs(ok.height_m-.20)<1e-6);
  assert(std::abs(ok.ratio-.20/.35)<1e-6);              // CAD ratio 0.5714
  assert(ok.coverage>=.78);
  // The grazing angle is recorded: |up . ray| is tiny for a level camera.
  assert(ok.grazing<.25&&ok.grazing>.01);
  std::cout<<"PASS derived top from base plane: edge="<<ok.edge_a_m
    <<" height="<<ok.height_m<<" ratio="<<ok.ratio<<" tol="<<ok.tolerance_m
    <<" grazing="<<ok.grazing<<"\n";
}
static void testToleranceIsDerived(){
  const cv::Mat K=kMatrix(),D=cv::Mat::zeros(1,5,CV_64F);
  const Eigen::Vector3d top_centre(0,.40,3.9);
  const auto base=verifiedBase(top_centre);
  const auto cloud=topFace(top_centre,.20);
  const auto quad=tokenQuad(top_centre,.20,K);
  const auto near_=topFromBasePlane(base,.20,"RAY_GRAZING",cloud,quad,K,D,.006);
  const auto far_=topFromBasePlane(base,.20,"RAY_GRAZING",cloud,quad,K,D,.024);
  assert(near_.available&&far_.available);
  // The tolerance follows the shared range noise model, it is not a constant.
  assert(near_.tolerance_m<far_.tolerance_m);
  assert(std::abs(near_.tolerance_m-(.025+rangeBoundaryRim(.006,K.at<double>(0,0))*
    std::clamp(1./std::max(near_.grazing,.35),1.,3.)))<1e-9);
  // At the 24 mm far band the accepted window stays below 350-25 = 325 mm, so
  // the two CAD edges still cannot be confused.
  assert(.20+far_.high_tolerance_m<.325);
  std::cout<<"PASS derived tolerance: near="<<near_.tolerance_m
    <<" far="<<far_.tolerance_m<<" far_high="<<.20+far_.high_tolerance_m<<"\n";
}
static void testRefusals(){
  const cv::Mat K=kMatrix(),D=cv::Mat::zeros(1,5,CV_64F);
  const Eigen::Vector3d top_centre(0,.40,3.9);
  const auto base=verifiedBase(top_centre);
  const auto cloud=topFace(top_centre,.20);
  const auto quad=tokenQuad(top_centre,.20,K);
  // EDGE_LENGTH is now the foreshortened trigger rather than a refusal, but
  // this grazing-shaped case (a mask that silhouettes only the layer's own top
  // face, seen nearly edge-on) is still refused: its silhouette is not a cube's.
  assert(topFromBasePlane(base,.20,"EDGE_LENGTH",cloud,quad,K,D,.024).reason==
    "SILHOUETTE_RESIDUAL");
  // Every other independent failure keeps the previous refusal.
  assert(topFromBasePlane(base,.20,"OK",cloud,quad,K,D,.024).reason=="NOT_GRAZING_FAILURE");
  assert(topFromBasePlane(base,.20,nullptr,cloud,quad,K,D,.024).reason=="NOT_GRAZING_FAILURE");
  // PLAIN PLANE_GRAZING is eligible too.
  assert(topFromBasePlane(base,.20,"PLANE_GRAZING",cloud,quad,K,D,.024).available);
  // Only the 0.20 layer. A 0.35 layer never uses this fallback.
  assert(topFromBasePlane(base,.35,"RAY_GRAZING",cloud,quad,K,D,.024).reason=="NOT_TOP200");
  // The base must be a VERIFIED 0.35 cube of the same object.
  auto derived_base=base;derived_base.inferred=true;
  assert(topFromBasePlane(derived_base,.20,"RAY_GRAZING",cloud,quad,K,D,.024).reason=="BASE_NOT_VERIFIED");
  auto low_coverage=base;low_coverage.coverage=.50;
  assert(topFromBasePlane(low_coverage,.20,"RAY_GRAZING",cloud,quad,K,D,.024).reason=="BASE_NOT_VERIFIED");
  auto wrong_edge=base;wrong_edge.edge=.20;
  assert(topFromBasePlane(wrong_edge,.20,"RAY_GRAZING",cloud,quad,K,D,.024).reason=="BASE_EDGE");
  auto skewed=base;skewed.axes.col(0)=Eigen::Vector3d(1,.2,0);
  assert(topFromBasePlane(skewed,.20,"RAY_GRAZING",cloud,quad,K,D,.024).reason=="BASE_NOT_VERIFIED");
  // CAD size: a 0.35 footprint is a block, not a token, and must be refused.
  const auto block_cloud=topFace(top_centre,.35);
  const auto block_quad=tokenQuad(top_centre,.35,K);
  assert(topFromBasePlane(base,.20,"RAY_GRAZING",block_cloud,block_quad,K,D,.024).reason=="EDGE_LENGTH");
  // A 0.30 footprint is neither CAD edge.
  assert(topFromBasePlane(base,.20,"RAY_GRAZING",topFace(top_centre,.30),
    tokenQuad(top_centre,.30,K),K,D,.024).reason=="EDGE_LENGTH");
  // The layer must SIT on the base plane: a token floating 0.30 m above it is
  // outside the [0, 0.20] slab and is refused, not projected down.
  const auto floating=topFace(top_centre,.20,.20,.30);
  assert(topFromBasePlane(base,.20,"RAY_GRAZING",floating,quad,K,D,.024).reason=="SLAB_SUPPORT_LOW");
  // A token beside the base's top face, not on it.
  const auto beside=topFace(top_centre+Eigen::Vector3d(1,0,0)*.30,.20);
  assert(topFromBasePlane(base,.20,"RAY_GRAZING",beside,
    tokenQuad(top_centre+Eigen::Vector3d(1,0,0)*.30,.20,K),K,D,.024).reason=="OFF_BASE");
  // Point count gates are unchanged.
  std::vector<Eigen::Vector3d> small(cloud.begin(),cloud.begin()+40);
  assert(topFromBasePlane(base,.20,"RAY_GRAZING",small,quad,K,D,.024).reason=="POINT_COUNT");
  // A cloud with no finite point is refused rather than measured.
  auto broken=cloud;broken[3]=Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(),0,0);
  assert(topFromBasePlane(base,.20,"RAY_GRAZING",broken,quad,K,D,.024).reason=="NONFINITE");
  std::cout<<"PASS refusals: grazing-only, base verified, CAD size, support, point count\n";
}
// The structural reason option 2 needs a base from OUTSIDE this call: the 0.35
// and 0.20 layers are fitted on the SAME plane and the SAME four rays, and the
// grazing gate depends on neither the CAD edge nor the layer, so
// far_mask_350 and far_mask_200 always fail with the same reason together.
static void testSharedPlaneSymmetry(){
  constexpr int width=640,height=480;
  cv::Mat K=cv::Mat::zeros(3,3,CV_64F),D=cv::Mat::zeros(1,5,CV_64F);
  K.at<double>(0,0)=634.;K.at<double>(1,1)=634.;
  K.at<double>(0,2)=320.;K.at<double>(1,2)=240.;K.at<double>(2,2)=1.;
  cv::Mat mask=cv::Mat::zeros(height,width,CV_8UC1);
  for(int y=190;y<290;++y)for(int x=40;x<600;++x)mask.at<uint8_t>(y,x)=1;
  // A face whose normal is tilted enough that the corner rays graze it, but
  // whose |normal.z| still passes the far-mask plane gate at .45.
  Eigen::Vector3d normal=(Eigen::Vector3d(.85,0,.527)).normalized();
  assert(std::abs(normal.z())>=.45);
  const Eigen::Vector3d through(0,0,3.9);
  const double offset=-normal.dot(through);
  std::vector<Eigen::Vector3d> cloud;
  for(int y=190;y<290;y+=8)for(int x=40;x<600;x+=12){
    const Eigen::Vector3d ray((x-320)/634.,(y-240)/634.,1.);
    const double denom=normal.dot(ray);
    if(std::abs(denom)<1e-3)continue;
    cloud.push_back(ray*(-offset/denom));
  }
  assert(cloud.size()>=80&&cloud.size()<=1600);
  const cv::Rect roi(36,186,568,108);
  const auto result=previewFarMaskCube(cloud,mask,K,D,roi,false);
  // Both CAD edges are refused for the same grazing reason, and nothing is
  // verified: this is exactly the recorded far_mask_350/200 evidence.
  assert(result.base_reason=="RAY_GRAZING");
  assert(result.top_reason=="RAY_GRAZING");
  assert(!result.cube);
  assert(result.reason=="NO_VERIFIED_SQUARE");
  // Without a verified base there is no fallback at all: unchanged behaviour.
  assert(result.top_from_base_reason=="NOT_ATTEMPTED");
  assert(!result.top_from_base);
  // With a verified 0.35 base supplied the derivation is attempted and, for
  // this geometry, honestly refused: the tilted face is not a 0.20 token
  // resting on the base plane, so nothing is promoted to verified.
  const auto base=verifiedBase(Eigen::Vector3d(0,0,3.9));
  const auto attempted=previewFarMaskCube(cloud,mask,K,D,roi,false,&base);
  assert(attempted.base_reason=="RAY_GRAZING");
  assert(attempted.top_reason=="RAY_GRAZING");
  assert(attempted.top_from_base_reason!="NOT_ATTEMPTED");
  assert(attempted.top_from_base_reason!="TOP_FROM_BASE_PLANE");
  assert(!attempted.top_from_base&&!attempted.top_from_base_cube);
  assert(!attempted.cube);
  std::cout<<"PASS shared-plane symmetry: 350="<<attempted.base_reason
    <<" 200="<<attempted.top_reason<<" attempted="<<attempted.top_from_base_reason<<"\n";
}
// The trigger the recorded sessions actually produce: far_mask_200=EDGE_LENGTH
// with far_mask_350=EDGE_LENGTH (40 of 475 far-mask evaluations, RAY_GRAZING 0).
// A level camera sees only the token's vertical face, so the measured footprint
// collapses along the viewing direction and the in-plane CAD edge test refuses
// it. The projected silhouette is what survives, and the forward model accepts
// it — still as an inferred candidate, never as a verified cube.
static void testForeshortenedAccept(){
  const cv::Mat K=kMatrix(),D=cv::Mat::zeros(1,5,CV_64F);
  const Eigen::Vector3d top_centre(0,.40,3.9);
  const auto base=verifiedBase(top_centre);
  const auto cloud=frontPatch(top_centre,.20);
  const auto quad=silhouetteQuad(top_centre,.20,.20,K);
  const double band=rangeDepthBand(3.9);
  const auto derived=topFromBasePlane(base,.20,"EDGE_LENGTH",cloud,quad,K,D,band);
  assert(derived.available);
  assert(derived.reason=="TOP_FROM_BASE_PLANE_EDGE_LENGTH");
  assert(derived.trigger=="EDGE_LENGTH");
  // Never verified: inferred candidate, size not independently measured.
  assert(derived.cube.inferred);
  assert(derived.cube.size_status==CadSizeStatus::NOT_MEASURED);
  assert(std::abs(derived.cube.edge-.20)<1e-9);
  assert((derived.cube.axes-base.axes).norm()<1e-9);
  // The derived cube rests on the base top plane: its bottom face IS that
  // plane, and its centre is inside the base footprint.
  const Eigen::Vector3d up=base.axes.col(2).normalized();
  assert(std::abs(up.dot(derived.cube.center-(top_centre+up*.10)))<1e-9);
  assert(derived.hypothesis_a_m>-.175&&derived.hypothesis_a_m<.175);
  assert(derived.hypothesis_b_m>-.175&&derived.hypothesis_b_m<.175);
  // The footprint really was foreshortened: the depth extent collapsed.
  assert(std::abs(derived.edge_a_m-.20)<1e-6);
  assert(derived.edge_b_m<1e-6);
  // The forward model accepted inside its own derived pixel window.
  assert(derived.silhouette_px>=0.);
  assert(derived.silhouette_px<=derived.silhouette_tolerance_px);
  assert(std::abs(derived.silhouette_tolerance_px-
    derived.tolerance_m*K.at<double>(0,0)/3.80)<1e-6);
  assert(derived.hypothesis=="MEASURED"||derived.hypothesis=="BASE"||
    derived.hypothesis=="ALIGNED");
  // The grazing trigger keeps its old in-plane acceptance: the same collapsed
  // footprint is still refused there, so nothing moved on the old path.
  assert(topFromBasePlane(base,.20,"RAY_GRAZING",cloud,quad,K,D,band).reason=="EDGE_LENGTH");
  assert(topFromBasePlane(base,.20,"PLANE_GRAZING",cloud,quad,K,D,band).reason=="EDGE_LENGTH");
  std::cout<<"PASS foreshortened accept: edge_a="<<derived.edge_a_m
    <<" edge_b="<<derived.edge_b_m<<" height="<<derived.height_m
    <<" residual_px="<<derived.silhouette_px<<" tolerance_px="
    <<derived.silhouette_tolerance_px<<" hypothesis="<<derived.hypothesis
    <<" coverage="<<derived.coverage<<"\n";
}
// Every refusal the foreshortened path must keep. The window is the lateral
// tolerance converted to pixels, so a silhouette that is genuinely a different
// shape (a taller object, a 350 block, a half-height blob like the recorded
// class-2 masks) is refused rather than slid into place.
static void testForeshortenedRefusals(){
  const cv::Mat K=kMatrix(),D=cv::Mat::zeros(1,5,CV_64F);
  const Eigen::Vector3d top_centre(0,.40,3.9);
  const auto base=verifiedBase(top_centre);
  const double band=rangeDepthBand(3.9);
  const auto cloud=frontPatch(top_centre,.20);
  const auto quad=silhouetteQuad(top_centre,.20,.20,K);
  const auto accepted=topFromBasePlane(base,.20,"EDGE_LENGTH",cloud,quad,K,D,band);
  assert(accepted.available);
  const double tol_px=accepted.silhouette_tolerance_px;
  // (1) Only the 0.20 layer, and only the three known independent failures.
  assert(topFromBasePlane(base,.35,"EDGE_LENGTH",cloud,quad,K,D,band).reason=="NOT_TOP200");
  assert(topFromBasePlane(base,.20,"SIDE_SUPPORT",cloud,quad,K,D,band).reason=="NOT_GRAZING_FAILURE");
  assert(topFromBasePlane(base,.20,"ORTHO",cloud,quad,K,D,band).reason=="NOT_GRAZING_FAILURE");
  // (2) The old non-grazing OK path is untouched: an independent success never
  // reaches the derivation at all.
  assert(topFromBasePlane(base,.20,"OK",cloud,quad,K,D,band).reason=="NOT_GRAZING_FAILURE");
  assert(!topFromBasePlane(base,.20,"OK",cloud,quad,K,D,band).available);
  // (3) No verified base: a derived, unverified, low-coverage, skewed or
  // differently sized base is refused exactly as before.
  auto derived_base=base;derived_base.inferred=true;
  assert(topFromBasePlane(derived_base,.20,"EDGE_LENGTH",cloud,quad,K,D,band).reason=="BASE_NOT_VERIFIED");
  auto low_coverage=base;low_coverage.coverage=.50;
  assert(topFromBasePlane(low_coverage,.20,"EDGE_LENGTH",cloud,quad,K,D,band).reason=="BASE_NOT_VERIFIED");
  auto wrong_edge=base;wrong_edge.edge=.20;
  assert(topFromBasePlane(wrong_edge,.20,"EDGE_LENGTH",cloud,quad,K,D,band).reason=="BASE_EDGE");
  auto skewed=base;skewed.axes.col(0)=Eigen::Vector3d(1,.2,0);
  assert(topFromBasePlane(skewed,.20,"EDGE_LENGTH",cloud,quad,K,D,band).reason=="BASE_NOT_VERIFIED");
  // (4) Wrong CAD ratio: a 0.30 or 0.35 footprint on the plane cannot be the
  // 0.20 token, and a 350 block mask is never read as a 200 token.
  const auto block_cloud=frontPatch(top_centre,.35);
  const auto block_quad=silhouetteQuad(top_centre,.35,.20,K);
  assert(topFromBasePlane(base,.20,"EDGE_LENGTH",block_cloud,block_quad,K,D,band).reason==
    "FOOTPRINT_TOO_LARGE");
  const auto wide_cloud=frontPatch(top_centre,.30);
  assert(topFromBasePlane(base,.20,"EDGE_LENGTH",wide_cloud,quad,K,D,band).reason==
    "FOOTPRINT_TOO_LARGE");
  // A 0.35 cube's own silhouette against the 0.20 token's footprint: the
  // silhouette is the wrong shape, so the forward model refuses it.
  assert(topFromBasePlane(base,.20,"EDGE_LENGTH",cloud,
    silhouetteQuad(top_centre,.35,.35,K),K,D,band).reason=="SILHOUETTE_RESIDUAL");
  // (5) A token floating 0.30 m above the plane is outside the [0, 0.20] slab.
  const auto floating=frontPatch(top_centre,.20,.20);
  std::vector<Eigen::Vector3d> lifted=floating;
  for(auto& p:lifted)p+=kUp*.30;
  assert(topFromBasePlane(base,.20,"EDGE_LENGTH",lifted,quad,K,D,band).reason==
    "SLAB_SUPPORT_LOW");
  // (6) A token beside the base's top face, not on it.
  const auto beside=frontPatch(top_centre+Eigen::Vector3d(1,0,0)*.30,.20);
  assert(topFromBasePlane(base,.20,"EDGE_LENGTH",beside,quad,K,D,band).reason=="OFF_BASE");
  // (7) The silhouette window itself, in pixels. A silhouette 40 mm taller
  // than the CAD token still passes (0.69 of the window); one 80 mm taller is
  // the marginal case, refused at 1.24 of the window; and the shape the
  // recorded class-2 masks actually have (half the CAD height, 0.095-0.106 m
  // measured) is refused outright, which is why the recorded top200 layer is
  // still not derivable.
  const auto quarter=topFromBasePlane(base,.20,"EDGE_LENGTH",cloud,
    silhouetteQuad(top_centre,.20,.24,K),K,D,band);
  assert(quarter.available);
  assert(quarter.silhouette_px>accepted.silhouette_px);
  assert(quarter.silhouette_px<=quarter.silhouette_tolerance_px);
  const auto marginal=topFromBasePlane(base,.20,"EDGE_LENGTH",cloud,
    silhouetteQuad(top_centre,.20,.28,K),K,D,band);
  assert(!marginal.available);
  assert(marginal.reason=="SILHOUETTE_RESIDUAL");
  assert(marginal.silhouette_px>marginal.silhouette_tolerance_px);
  assert(marginal.silhouette_px<1.5*marginal.silhouette_tolerance_px);
  const auto half=topFromBasePlane(base,.20,"EDGE_LENGTH",cloud,
    silhouetteQuad(top_centre,.20,.10,K),K,D,band);
  assert(!half.available);
  assert(half.reason=="SILHOUETTE_RESIDUAL");
  assert(half.silhouette_px>half.silhouette_tolerance_px);
  // Reported, not asserted as a constant: the measured height of that blob.
  assert(std::abs(half.height_m-.10)<.011);
  // The residual is in pixels and the window is the lateral tolerance at the
  // layer's own distance, so it cannot drift with a magic constant.
  assert(std::abs(half.silhouette_tolerance_px*3.80/K.at<double>(0,0)-
    half.tolerance_m)<1e-6);
  assert(tol_px>0.&&tol_px==accepted.silhouette_tolerance_px);
  // (8) A usable quad and intrinsics are required by the forward model.
  std::vector<cv::Point2d> truncated(quad.begin(),quad.begin()+3);
  assert(topFromBasePlane(base,.20,"EDGE_LENGTH",cloud,truncated,K,D,band).reason=="QUAD");
  assert(topFromBasePlane(base,.20,"EDGE_LENGTH",cloud,quad,cv::Mat(),D,band).reason=="QUAD");
  // (9) The unchanged cloud gates still apply on this trigger too.
  std::vector<Eigen::Vector3d> small(cloud.begin(),cloud.begin()+40);
  assert(topFromBasePlane(base,.20,"EDGE_LENGTH",small,quad,K,D,band).reason=="POINT_COUNT");
  auto broken=cloud;broken[3]=Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(),0,0);
  assert(topFromBasePlane(base,.20,"EDGE_LENGTH",broken,quad,K,D,band).reason=="NONFINITE");
  std::cout<<"PASS foreshortened refusals: trigger set, base verified, CAD ratio, "
    <<"floating, beside, silhouette window (in "<<quarter.silhouette_px
    <<"px, marginal "<<marginal.silhouette_px<<"px, half-height "
    <<half.silhouette_px<<"px, window "<<half.silhouette_tolerance_px<<"px)\n";
}
// End to end through the far-mask verifier: a recorded-shape class-2 blob
// (0.20 x 0.20 footprint, 0.10 m tall, resting on the verified base plane) is
// refused. The mask is real evidence that the object is not a 0.20 cube, so the
// derivation must not manufacture one; far_mask_200 keeps its EDGE_LENGTH.
static void testEndToEndHalfHeightBlobIsRefused(){
  constexpr int width=1280,height=720;
  cv::Mat K=kMatrix(),D=cv::Mat::zeros(1,5,CV_64F);
  const Eigen::Vector3d top_centre(0,.40,3.9);
  const auto base=verifiedBase(top_centre);
  // Half-height blob resting on the base plane: a vertical 0.20 x 0.10 face
  // plus its 0.20 x 0.20 top, i.e. the cloud the recorded class-2 masks
  // measure (0.095-0.106 m of height, nz 0.75-0.95).
  std::vector<Eigen::Vector3d> cloud;
  for(int i=0;i<21;++i)for(int j=0;j<11;++j)
    cloud.emplace_back(-.10+.20*i/20.,.40-.10*j/10.,3.85);
  for(int i=0;i<11;++i)for(int k=0;k<8;++k)
    cloud.emplace_back(-.10+.20*i/10.,.30,3.85+.15*k/7.);
  const auto quad=silhouetteQuad(top_centre,.20,.10,K);
  cv::Mat mask=cv::Mat::zeros(height,width,CV_8UC1);
  {
    std::vector<cv::Point> poly;
    for(const auto& p:quad)poly.emplace_back(cvRound(p.x),cvRound(p.y));
    cv::fillConvexPoly(mask,poly,cv::Scalar(1));
  }
  const cv::Rect roi(580,360,110,110);
  const auto result=previewFarMaskCube(cloud,mask,K,D,roi,false,&base);
  assert(result.top_reason=="EDGE_LENGTH");
  assert(result.base_reason=="EDGE_LENGTH");
  assert(result.reason=="NO_VERIFIED_SQUARE");
  assert(!result.top_from_base);
  assert(!result.top_from_base_cube);
  // The derivation WAS attempted on the foreshortened trigger and refused by
  // the forward model: the mask shows an object half the CAD height.
  assert(result.top_from_base_reason=="SILHOUETTE_RESIDUAL");
  assert(result.top_from_base_trigger=="EDGE_LENGTH");
  assert(result.top_from_base_silhouette_px>result.top_from_base_tolerance_px);
  // Nothing derived is ever promoted to a cube of the result.
  assert(!result.cube);
  assert(!result.top_from_base_cube);
  std::cout<<"PASS end to end half-height blob: far_mask_350="<<result.base_reason
    <<" far_mask_200="<<result.top_reason<<" top_from_base="<<result.top_from_base_reason
    <<" residual_px="<<result.top_from_base_silhouette_px
    <<" tolerance_px="<<result.top_from_base_tolerance_px<<"\n";
}

// --- Far mask boundary: the 2-px rim is the only pixel-space allowance -------
// A far Seg silhouette is the projection of the whole block, so its boundary is
// only resolved to about two pixels per side. previewFrontMaskQuad used to apply
// the fixed .94 solidity / .91 IoU constants to that boundary, which refused
// every far silhouette before any metric gate saw it. Both floors now allow the
// mask's own d=2 rim (rangeBoundaryRim), clamped by the historical constants.
static void testMaskQuadBoundaryRim(){
  std::string reason;double iou=-1.;
  // (1) A clean square still takes the historical path, bit for bit.
  cv::Mat square=cv::Mat::zeros(200,200,CV_8UC1);
  cv::rectangle(square,cv::Rect(50,50,80,80),cv::Scalar(1),cv::FILLED);
  const auto q0=previewFrontMaskQuad(square,1.,1.,&reason,&iou);
  assert(reason=="OK"&&q0.size()==4&&iou>=.91);
  for(const auto& p:q0)
    assert(p.x>=48.5&&p.x<=131.5&&p.y>=48.5&&p.y<=131.5);
  // (2) The same square with a 2-px-deep, 40-px-wide notch on one side: the
  // convex deficit (80 px) is far below the rim band of this boundary, so there
  // is no evidence of an occluder and the face is still recovered.
  cv::Mat notch=square.clone();
  cv::rectangle(notch,cv::Rect(70,50,40,2),cv::Scalar(0),cv::FILLED);
  const auto q1=previewFrontMaskQuad(notch,1.,1.,&reason,&iou);
  assert(q1.size()==4&&(reason=="OK"||reason=="OK_BOUNDARY_RIM"));
  assert(iou>=.91);
  // (3) A deep L-shaped cut is a real concavity, not boundary resolution.
  cv::Mat ell=square.clone();
  cv::rectangle(ell,cv::Rect(90,50,40,40),cv::Scalar(0),cv::FILLED);
  const auto q2=previewFrontMaskQuad(ell,1.,1.,&reason,&iou);
  assert(q2.empty()&&reason=="MASK_CONCAVITY");
  // (4) The shape test is still a test. An octagon whose corners are cut 20 px
  // leaves 0.87 of itself unexplained by any inscribed quadrilateral, which is
  // more than its rim band allows: refused, with the measured IoU reported.
  const auto octagon=[&](int cut){
    cv::Mat o=cv::Mat::zeros(200,200,CV_8UC1);
    std::vector<cv::Point> p{{50+cut,50},{130-cut,50},{130,50+cut},{130,130-cut},
      {130-cut,130},{50+cut,130},{50,130-cut},{50,50+cut}};
    cv::fillConvexPoly(o,p,cv::Scalar(1));
    return o;
  };
  const auto q4=previewFrontMaskQuad(octagon(16),1.,1.,&reason,&iou);
  assert(q4.size()==4&&reason=="OK_BOUNDARY_RIM");
  assert(iou>=.91);                        // a 16-px corner cut is recovered
  const auto q5=previewFrontMaskQuad(octagon(24),1.,1.,&reason,&iou);
  assert(q5.empty()&&reason=="MASK_IOU"&&iou<.91&&iou>.70);
  // A shape with no quadrilateral reading is refused as such.
  cv::Mat triangle=cv::Mat::zeros(200,200,CV_8UC1);
  {
    std::vector<cv::Point> p{{100,40},{160,150},{40,150}};
    cv::fillConvexPoly(triangle,p,cv::Scalar(1));
  }
  const auto q6=previewFrontMaskQuad(triangle,1.,1.,&reason,&iou);
  assert(q6.empty()&&(reason=="MASK_IOU"||reason=="MASK_QUAD_FAIL"));
  // (5) Sub-pixel sampling scale (the node samples the mask at (sx,sy)
  // original pixels per mask pixel) leaves the shape decision unchanged.
  const auto q7=previewFrontMaskQuad(notch,.25,.25,&reason,&iou);
  assert(q7.size()==4&&iou>=.91);
  std::cout<<"PASS far mask quad boundary rim: clean iou="<<iou
    <<" deep cuts refused as concavity, octagon 16 accepted, octagon 24 refused as MASK_IOU\n";
}
// --- The face square measured by inverting the block's own projection --------
static cv::Mat kFarMaskFor(double edge,const Eigen::Vector3d& centre,double yaw_deg,
    cv::Rect* roi_out=nullptr){
  const cv::Mat K=kMatrix(),D=cv::Mat::zeros(1,5,CV_64F);
  const Eigen::Vector3d n=Eigen::Vector3d(.230127,.134337,.963844).normalized();
  const Eigen::Vector3d ex=Eigen::Vector3d(-n.y(),n.x(),0.).normalized();
  const Eigen::Vector3d ey=n.cross(ex).normalized();
  const double yaw=yaw_deg*M_PI/180.;
  const Eigen::Vector3d ux=std::cos(yaw)*ex+std::sin(yaw)*ey;
  const Eigen::Vector3d uy=-std::sin(yaw)*ex+std::cos(yaw)*ey;
  const double h=edge*.5;
  std::vector<cv::Point3d> xyz;
  for(int i=0;i<4;++i){
    const double sa=(i==0||i==3)?-1.:1.,sb=(i<2)?-1.:1.;
    const Eigen::Vector3d p=centre+ux*(h*sa)+uy*(h*sb);
    xyz.emplace_back(p.x(),p.y(),p.z());
    const Eigen::Vector3d q=p-n*edge;
    xyz.emplace_back(q.x(),q.y(),q.z());
  }
  std::vector<cv::Point2d> proj;
  cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,proj);
  std::vector<cv::Point> image,hull;
  for(const auto& p:proj)image.emplace_back(cvRound(p.x),cvRound(p.y));
  cv::convexHull(image,hull);
  cv::Mat mask=cv::Mat::zeros(720,1280,CV_8UC1);
  cv::fillConvexPoly(mask,hull,cv::Scalar(1));
  const cv::Rect bb=cv::boundingRect(hull);
  if(roi_out)*roi_out=cv::Rect(bb.x-6,bb.y-6,bb.width+12,bb.height+12);
  return mask;
}
static std::vector<Eigen::Vector3d> kFarFaceCloud(double edge,
    const Eigen::Vector3d& centre,double yaw_deg){
  const Eigen::Vector3d n=Eigen::Vector3d(.230127,.134337,.963844).normalized();
  const Eigen::Vector3d ex=Eigen::Vector3d(-n.y(),n.x(),0.).normalized();
  const Eigen::Vector3d ey=n.cross(ex).normalized();
  const double yaw=yaw_deg*M_PI/180.;
  const Eigen::Vector3d ux=std::cos(yaw)*ex+std::sin(yaw)*ey;
  const Eigen::Vector3d uy=-std::sin(yaw)*ex+std::cos(yaw)*ey;
  const double h=edge*.5;
  std::mt19937 rng(7);
  std::normal_distribution<double> depth_noise(0.,.005);
  std::vector<Eigen::Vector3d> cloud;
  for(int i=0;i<25;++i)for(int j=0;j<25;++j)
    cloud.push_back(centre+ux*(-h+edge*i/24.)+uy*(-h+edge*j/24.)+
      n*depth_noise(rng));
  return cloud;
}
static void testFarSilhouetteSquare(){
  const cv::Mat K=kMatrix(),D=cv::Mat::zeros(1,5,CV_64F);
  const Eigen::Vector3d centre(.30,.15,3.05);
  const double band=rangeDepthBand(3.05),rms_limit=rangePlaneRmsFromBand(band);
  const auto cloud350=kFarFaceCloud(.35,centre,10.);
  // A 0.35 cube whose mask is its own silhouette: the fit must recover the
  // face edge from the projected silhouette, not the silhouette's width.
  MeasuredCuboid m;
  m.single_face=ransacPlane(cloud350,band,80,100,43);
  assert(m.single_face);
  m.single_face->rmse=0.;
  cv::Rect roi;const cv::Mat mask350=kFarMaskFor(.35,centre,10.,&roi);
  const auto fit=fitFarSilhouetteSquare(m,mask350,K,D,band,rms_limit);
  assert(fit.ok&&fit.reason=="SILHOUETTE_SQUARE");
  assert(fit.quad.size()==4);
  // The measured edge is within the derived far size tolerance of 0.35 and is
  // NOT the silhouette's larger in-plane width.
  const double tol=rangeSizeTolerance(band,.025,K.at<double>(0,0));
  assert(std::abs(fit.edge_m-.35)<tol);
  assert(fit.mask_iou>=fit.iou_floor);
  assert(fit.iou_floor<.91&&fit.iou_floor>.60);    // the rim band, not a constant
  // The mask it was measured from spans more than the face: that is the whole
  // reason the quad-based estimate could not be used.
  double x0=1e9,x1=-1e9,y0=1e9,y1=-1e9;
  for(const auto& p:fit.quad){
    x0=std::min(x0,p.x);x1=std::max(x1,p.x);
    y0=std::min(y0,p.y);y1=std::max(y1,p.y);
  }
  assert(x1-x0<roi.width&&y1-y0<roi.height);
  assert(x0>roi.x&&y0>roi.y&&x1<roi.x+roi.width&&y1<roi.y+roi.height);
  // A 0.20 token's silhouette recovers 0.20, so the fit tracks the object and
  // does not return a CAD size by construction.
  const auto cloud200=kFarFaceCloud(.20,centre,10.);
  MeasuredCuboid m200;m200.single_face=ransacPlane(cloud200,band,80,100,43);
  assert(m200.single_face);m200.single_face->rmse=0.;
  const cv::Mat mask200=kFarMaskFor(.20,centre,10.);
  const auto fit200=fitFarSilhouetteSquare(m200,mask200,K,D,band,rms_limit);
  assert(fit200.ok&&std::abs(fit200.edge_m-.20)<tol);
  assert(fit200.edge_m<.25&&std::abs(fit200.edge_m-.35)>tol);
  // Noise and a bad mask are refusals, never a square.
  cv::Mat empty=cv::Mat::zeros(720,1280,CV_8UC1);
  const auto none=fitFarSilhouetteSquare(m,empty,K,D,band,rms_limit);
  assert(!none.ok&&none.quad.empty());
  assert(none.reason=="MASK_AREA"||none.reason=="MASK_EMPTY"||
    none.reason=="MASK_SPAN"||none.reason=="PLANE");
  std::cout<<"PASS far silhouette square: edge="<<fit.edge_m<<" iou="<<fit.mask_iou
    <<" floor="<<fit.iou_floor<<" (0.20 mask recovers "<<fit200.edge_m<<")\n";
}
static void testFarMaskVerifiesOnlyAtItsOwnSize(){
  const cv::Mat K=kMatrix(),D=cv::Mat::zeros(1,5,CV_64F);
  const Eigen::Vector3d centre(.30,.15,3.05);
  // (1) A 0.35 block with its own silhouette mask verifies as a 350 base.
  cv::Rect roi350;const cv::Mat mask350=kFarMaskFor(.35,centre,10.,&roi350);
  const auto cloud350=kFarFaceCloud(.35,centre,10.);
  const auto r350=previewFarMaskCube(cloud350,mask350,K,D,roi350,false,nullptr);
  assert(r350.cube);
  assert(r350.reason=="OK");
  assert(std::abs(r350.cube->edge-.35)<rangeSizeTolerance(rangeDepthBand(3.05),.025));
  assert(!r350.cube->inferred);
  assert(r350.cube->size_status==CadSizeStatus::NOT_MEASURED);
  assert(r350.base_reason=="OK_SILHOUETTE_SQUARE"||r350.base_reason=="OK");
  // (2) The same mask shape at 0.20 measures 0.20 and is a 200 token, never a
  // 350: the far size gate keeps its derived window on the deconvolved square.
  cv::Rect roi200;const cv::Mat mask200=kFarMaskFor(.20,centre,10.,&roi200);
  const auto cloud200=kFarFaceCloud(.20,centre,10.);
  const auto r200=previewFarMaskCube(cloud200,mask200,K,D,roi200,false,nullptr);
  assert(r200.cube);
  assert(r200.cube->edge<.25);
  assert(r200.base_reason!="OK"&&r200.base_reason!="OK_SILHOUETTE_SQUARE");
  // (3) A 0.45 block is not a 350 either: the deconvolved window is the tight
  // derived one, not the +55% silhouette over-measurement window.
  cv::Rect roi450;const cv::Mat mask450=kFarMaskFor(.45,centre,10.,&roi450);
  const auto cloud450=kFarFaceCloud(.45,centre,10.);
  const auto r450=previewFarMaskCube(cloud450,mask450,K,D,roi450,false,nullptr);
  assert(r450.base_reason!="OK"&&r450.base_reason!="OK_SILHOUETTE_SQUARE");
  assert(!r450.cube||r450.cube->edge>.25);
  // (4) A neighbouring 0.20 token whose mask is a 0.35-class silhouette shape is
  // still refused as a 350 base: the size window keeps its derived tolerance on
  // the deconvolved square, and neither layer may claim the other's size.
  const auto cloud_small=kFarFaceCloud(.20,centre,10.);
  cv::Rect roi_big;const cv::Mat mask_big=kFarMaskFor(.35,centre,10.,&roi_big);
  const auto r_small=previewFarMaskCube(cloud_small,mask_big,K,D,roi_big,false,nullptr);
  assert(r_small.base_reason!="OK"&&r_small.base_reason!="OK_SILHOUETTE_SQUARE");
  assert(!r_small.cube||r_small.cube->edge<.25);
  std::cout<<"PASS far mask size: 0.35 verifies edge="<<r350.cube->edge
    <<" reason="<<r350.base_reason
    <<" | 0.20 base_reason="<<r200.base_reason
    <<" | 0.45 base_reason="<<r450.base_reason
    <<" | 0.20-cloud/0.35-mask base_reason="<<r_small.base_reason<<"\n";
}
// A better face estimate may only overturn a verdict about the OUTLINE. A
// bimodal cloud (two sheets 36 mm apart at 3 m) is refused for its cloud, and
// no re-measured quad may put a cube on it.
static void testCloudVerdictIsNotOverturnedByAFaceEstimate(){
  const cv::Mat K=kMatrix(),D=cv::Mat::zeros(1,5,CV_64F);
  const double edge=.20,z=3.0;
  std::vector<Eigen::Vector3d> split;
  for(int i=0;i<21;++i)for(int j=0;j<21;++j)
    split.emplace_back(-edge*.5+edge*i/20.,-edge*.5+edge*j/20.,
      z+((i+j)%2?.018:-.018));
  cv::Mat mask=cv::Mat::zeros(720,1280,CV_8UC1);
  const int half=cvRound(K.at<double>(0,0)*edge*.5/z);
  const int cx=cvRound(K.at<double>(0,2)),cy=cvRound(K.at<double>(1,2));
  cv::rectangle(mask,cv::Point(cx-half,cy-half),cv::Point(cx+half,cy+half),
    cv::Scalar(1),cv::FILLED);
  const cv::Rect roi(cx-half-5,cy-half-5,2*half+11,2*half+11);
  const auto refused=previewFarMaskCube(split,mask,K,D,roi,false,nullptr);
  assert(!refused.cube);
  assert(refused.top_reason=="CAD_FIT");          // the cloud refused the 0.20
  // The silhouette square was measured, and the 0.20 layer was NOT re-estimated
  // against it: its CAD_FIT stands.
  assert(refused.silhouette_reason=="SILHOUETTE_SQUARE");
  assert(refused.silhouette_top_reason=="NOT_REESTIMATED");
  // One sheet alone is a face, and then the same mask does verify.
  std::vector<Eigen::Vector3d> flat;
  for(int i=0;i<21;++i)for(int j=0;j<21;++j)
    flat.emplace_back(-edge*.5+edge*i/20.,-edge*.5+edge*j/20.,z);
  const auto accepted=previewFarMaskCube(flat,mask,K,D,roi,false,nullptr);
  assert(accepted.cube&&std::abs(accepted.cube->edge-edge)<1e-8);
  std::cout<<"PASS cloud verdict kept: split sheets far_mask_200="<<refused.top_reason
    <<" sil_200="<<refused.silhouette_top_reason<<" flat 200 edge="
    <<accepted.cube->edge<<"\n";
}
int main(){
  testDerivedTop();
  testToleranceIsDerived();
  testRefusals();
  testSharedPlaneSymmetry();
  testForeshortenedAccept();
  testForeshortenedRefusals();
  testEndToEndHalfHeightBlobIsRefused();
  testMaskQuadBoundaryRim();
  testFarSilhouetteSquare();
  testFarMaskVerifiesOnlyAtItsOwnSize();
  testCloudVerdictIsNotOverturnedByAFaceEstimate();
  std::cout<<"PASS b132 top from base plane\n";
  return 0;
}
