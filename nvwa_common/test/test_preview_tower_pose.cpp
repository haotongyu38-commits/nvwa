#include <nvwa_common/preview_front_face.hpp>
#include <nvwa_common/preview_dual_face.hpp>
#include <nvwa_common/preview_ordered_corners.hpp>
#include <nvwa_common/tower_pose_display_filter.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
int main(){
  const cv::Mat K=(cv::Mat_<double>(3,3)<<650,0,640,0,650,360,0,0,1);
  const cv::Mat D=cv::Mat::zeros(1,5,CV_64F);
  // Far stereo noise: same physical sizes, measured native silhouettes,
  // neither missing corners nor nominal dimensions filled by the solver.
  for(double e:{.20,.35})for(double z:{2.5,3.0}){
    std::vector<Eigen::Vector3d> pts;
    for(int y=0;y<25;++y)for(int x=0;x<25;++x){
      const double u=e*(x/24.-.5),v=e*(y/24.-.5);
      const double dz=((x+y)%2?1.:-1.)*.011;
      pts.emplace_back(u*(z+dz)/z,v*(z+dz)/z,z+dz);
    }
    cv::Mat native=cv::Mat::zeros(720,1280,CV_8UC1);
    const int half=cvRound(650*e*.5/z);
    cv::rectangle(native,cv::Point(640-half,360-half),cv::Point(640+half,360+half),cv::Scalar(1),cv::FILLED);
    const cv::Rect roi(640-half-5,360-half-5,2*half+11,2*half+11);
    const auto far=previewFarMaskCube(pts,native,K,D,roi,false);
    assert(far.cube&&far.reason=="OK"&&std::abs(far.cube->edge-e)<1e-8);
    assert((far.cube->center-Eigen::Vector3d(0,0,z+e*.5)).norm()<.025);
    assert(far.cube->coverage>=.78&&far.cube->size_status==CadSizeStatus::NOT_MEASURED);
    if(e<.25)assert(!previewFarMaskCube(pts,native,K,D,roi,true).cube);
    auto dirty=pts;
    for(size_t i=0;i<200;++i)dirty[i].z()+=.10;
    assert(!previewFarMaskCube(dirty,native,K,D,roi,false).cube);
    auto clipped=native.clone();
    cv::rectangle(clipped,cv::Point(640,360-half),cv::Point(640+half,360+half),cv::Scalar(0),cv::FILLED);
    assert(!previewFarMaskCube(pts,clipped,K,D,roi,false).cube);
  }
  Eigen::Matrix3d R;R<<1,0,0,0,0,-1,0,1,0;
  const Eigen::Vector3d center(.10,.10,1.2);
  constexpr double edge=.35;
  const auto corners=cuboidCorners(edge);
  std::vector<cv::Point3d> xyz;
  for(const auto& v:corners){
    const Eigen::Vector3d p=R*(v-Eigen::Vector3d(0,0,edge*.5))+center;
    xyz.emplace_back(p.x(),p.y(),p.z());
  }
  std::vector<cv::Point2d> uv;
  cv::projectPoints(xyz,cv::Vec3d(0,0,0),cv::Vec3d(0,0,0),K,D,uv);
  std::array<TowerPoseKeypoint,8> kp{};
  for(int i:{0,1,5,4})kp[i]={uv[i].x,uv[i].y,.95};
  std::vector<Eigen::Vector3d> cloud;
  for(int i=0;i<31;++i)for(int j=0;j<31;++j){
    const Eigen::Vector3d local(edge*(i/30.-.5),-edge*.5,edge*(j/30.-.5));
    cloud.push_back(R*local+center);
  }
  const auto m=measureVisibleEdges(cloud);
  assert(m.plane_count==1&&m.single_face&&m.corners.empty());
  const auto recovered=previewFrontFaceCube(m,cloud,edge,kp,K,D,1280,720);
  assert(recovered&&(recovered->center-center).norm()<.005);
  assert(!previewFrontFaceCube(m,cloud,.20,kp,K,D,1280,720));
  std::string why;
  assert(previewFrontFaceCube(m,cloud,edge,kp,K,D,1280,720,&why)&&why=="OK");
  assert(!previewFrontFaceCube(m,cloud,.20,kp,K,D,1280,720,&why)&&why=="EDGE_LENGTH");
  std::array<TowerPoseKeypoint,8> missing_kp{};
  assert(!previewFrontFaceCube(m,cloud,edge,missing_kp,K,D,1280,720,&why)&&why=="NO_VALID_INDEXED_FACE");
  // Frontal silhouette recovery does not need any indexed Pose point.
  cv::Mat mask=cv::Mat::zeros(360,640,CV_8UC1);
  std::vector<cv::Point> polygon;
  for(int i:{0,1,5,4})polygon.emplace_back(int(std::lround(uv[i].x*.5)),int(std::lround(uv[i].y*.5)));
  cv::fillConvexPoly(mask,polygon,cv::Scalar(1));
  const auto quad=previewFrontMaskQuad(mask,.5,.5);
  assert(quad.size()==4);
  const auto from_mask=previewFrontQuadCube(m,cloud,edge,quad,K,D,true);
  assert(from_mask&&(from_mask->center-center).norm()<.008);
  assert(!previewFrontQuadCube(m,cloud,.20,quad,K,D,true));
  assert(previewFrontQuadCube(m,cloud,edge,quad,K,D,true,&why)&&why=="OK");
  assert(!previewFrontQuadCube(m,cloud,.20,quad,K,D,true,&why)&&why=="EDGE_LENGTH");
  assert(!previewFrontQuadCube(m,std::vector<Eigen::Vector3d>(79),edge,quad,K,D,true,&why)&&why=="POINTS_LOW");
  assert(!previewFrontQuadCube(m,std::vector<Eigen::Vector3d>(1601),edge,quad,K,D,true,&why)&&why=="POINTS_HIGH");
  auto noisy_plane_fixture=m;noisy_plane_fixture.single_face->rmse=.007;
  assert(!previewFrontQuadCube(noisy_plane_fixture,cloud,edge,quad,K,D,true,&why)&&why=="PLANE_RMSE");
  assert(previewFrontMaskQuad(mask,.5,.5,&why).size()==4&&why=="OK");
  cv::Mat occluded=mask.clone();
  const auto bounds=cv::boundingRect(polygon);
  cv::rectangle(occluded,cv::Rect(bounds.x,bounds.y,bounds.width/2,bounds.height/2),cv::Scalar(0),-1);
  assert(previewFrontMaskQuad(occluded,.5,.5).empty());
  cv::Mat clipped=cv::Mat::zeros(mask.size(),mask.type());
  cv::rectangle(clipped,cv::Rect(0,50,100,100),cv::Scalar(1),-1);
  assert(previewFrontMaskQuad(clipped,.5,.5).empty());
  assert(previewFrontMaskQuad(clipped,.5,.5,&why).empty()&&why=="MASK_CLIPPED");
  cv::Mat holes=mask.clone();
  cv::rectangle(holes,cv::Rect(bounds.x+bounds.width/4,bounds.y+bounds.height/4,bounds.width/2,bounds.height/2),cv::Scalar(0),-1);
  assert(previewFrontMaskQuad(holes,.5,.5).empty());

  // Oblique metric square: mask can use the new range, Pose cannot.
  {
    const Eigen::Matrix3d rot=Eigen::AngleAxisd(.88,Eigen::Vector3d::UnitY()).toRotationMatrix();
    const Eigen::Vector3d c(0,0,1.5);
    std::vector<Eigen::Vector3d> pts;
    for(int i=0;i<25;++i)for(int j=0;j<25;++j)
      pts.push_back(c+rot*Eigen::Vector3d(edge*(i/24.-.5),edge*(j/24.-.5),-edge*.5));
    auto mm=measureVisibleEdges(pts);assert(mm.single_face);
    std::vector<cv::Point3d> corners3;
    for(const auto& p:std::array<Eigen::Vector3d,4>{{Eigen::Vector3d(-edge*.5,-edge*.5,-edge*.5),Eigen::Vector3d(edge*.5,-edge*.5,-edge*.5),
      Eigen::Vector3d(edge*.5,edge*.5,-edge*.5),Eigen::Vector3d(-edge*.5,edge*.5,-edge*.5)}}){
      const Eigen::Vector3d z=c+rot*p;corners3.emplace_back(z.x(),z.y(),z.z());
    }
    std::vector<cv::Point2d> pixels;cv::projectPoints(corners3,cv::Vec3d(),cv::Vec3d(),K,D,pixels);
    assert(previewFrontQuadCube(mm,pts,edge,pixels,K,D,true,&why)&&why=="OK");
    assert(!previewFrontQuadCube(mm,pts,edge,pixels,K,D,false,&why)&&why=="PLANE_GRAZING");
    assert(!previewFrontQuadCube(mm,pts,.20,pixels,K,D,true,&why));
  }
  // Two perpendicular faces with a shared seam; competing size fails.
  {
    LocalCube truth;truth.edge=.20;truth.center=Eigen::Vector3d(0,0,1.2);
    truth.axes=Eigen::AngleAxisd(.65,Eigen::Vector3d::UnitY()).toRotationMatrix();
    std::vector<Eigen::Vector3d> pts;
    for(int i=0;i<22;++i)for(int j=0;j<22;++j){
      const double x=.20*(i/21.-.5),y=.20*(j/21.-.5);
      pts.push_back(truth.center+truth.axes*Eigen::Vector3d(x,y,-.10));
      pts.push_back(truth.center+truth.axes*Eigen::Vector3d(.10,y,x));
    }
    const auto mm=measureVisibleEdges(pts);
    std::vector<cv::Point3d> xyz2;for(const auto& p:truth.vertices())xyz2.emplace_back(p.x(),p.y(),p.z());
    std::vector<cv::Point2d> pix;cv::projectPoints(xyz2,cv::Vec3d(),cv::Vec3d(),K,D,pix);
    std::vector<cv::Point> poly,hull;for(auto p:pix)poly.emplace_back(cvRound(p.x),cvRound(p.y));
    cv::convexHull(poly,hull);cv::Mat m2=cv::Mat::zeros(720,1280,CV_8UC1);cv::fillConvexPoly(m2,hull,cv::Scalar(255));
    const auto result=previewDualFaceCube(mm,pts,.20,m2,1.,1.,K,D,&why);
    assert(result&&(result->center-truth.center).norm()<.02);
    // T2: independently supported perpendicular planes cover the mask
    // jointly. Parallel patches, duplicate point indices and insufficient
    // support cannot satisfy the compatible plane union.
    {
      MeasuredCuboid support;
      PlaneFit a,b,c;
      a.normal=Eigen::Vector3d::UnitZ();b.normal=Eigen::Vector3d::UnitX();
      c.normal=Eigen::Vector3d::UnitY();a.rmse=b.rmse=c.rmse=.003;
      for(size_t i=0;i<60;++i)a.inliers.push_back(i);
      for(size_t i=40;i<100;++i)b.inliers.push_back(i);
      for(size_t i=100;i<140;++i)c.inliers.push_back(i);
      support.planes={a,b};
      assert(farCompatiblePlaneHits(support,140,0,1)==100);
      support.planes.push_back(c);
      assert(farCompatiblePlaneHits(support,140,0,1)==140);
      support.planes[1].normal=Eigen::Vector3d::UnitZ();
      assert(farCompatiblePlaneHits(support,140,0,1)==0);
      support.planes[1]=b;support.planes[2].rmse=.020;
      assert(farCompatiblePlaneHits(support,140,0,1)==100);
    }
    assert(!previewDualFaceCube(mm,pts,.35,m2,1.,1.,K,D,&why));
    m2.setTo(0);assert(!previewDualFaceCube(mm,pts,.20,m2,1.,1.,K,D,&why));
  }

  // Far two-face fixture: no single dominant plane; genuine full shared
  // seam, native mask, unchanged whole-cloud geometry and size checks.
  for(double e:{.20,.35}){
    LocalCube truth;truth.edge=e;truth.center=Eigen::Vector3d(0,0,2.8);
    truth.axes=Eigen::AngleAxisd(.65,Eigen::Vector3d::UnitY()).toRotationMatrix();
    std::vector<Eigen::Vector3d> pts;
    for(int i=0;i<22;++i)for(int j=0;j<22;++j){
      const double x=e*(i/21.-.5),y=e*(j/21.-.5);
      pts.push_back(truth.center+truth.axes*Eigen::Vector3d(x,y,-e*.5));
      pts.push_back(truth.center+truth.axes*Eigen::Vector3d(e*.5,y,x));
    }
    const auto mm=measureVisibleEdges(pts);
    std::vector<cv::Point3d> xyz;for(const auto& p:truth.vertices())xyz.emplace_back(p.x(),p.y(),p.z());
    std::vector<cv::Point2d> uv;cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,uv);
    std::vector<cv::Point> poly,hull;for(auto p:uv)poly.emplace_back(cvRound(p.x),cvRound(p.y));
    cv::convexHull(poly,hull);cv::Mat mask=cv::Mat::zeros(720,1280,CV_8UC1);
    cv::fillConvexPoly(mask,hull,cv::Scalar(255));
    auto roi=cv::boundingRect(hull);roi.x-=5;roi.y-=5;roi.width+=10;roi.height+=10;
    auto far=previewFarMaskCube(pts,mask,K,D,roi,false,&mm);
    assert(far.cube&&far.multi_recovered&&far.compatible_fraction>=.80);
    assert(std::abs(far.cube->edge-e)<1e-8&&far.cube->size_status==CadSizeStatus::NOT_MEASURED);
    assert((far.cube->center-truth.center).norm()<.025);
    if(e<.25)assert(!previewFarMaskCube(pts,mask,K,D,roi,true,&mm).cube);
    auto parallel=mm;for(auto& p:parallel.planes)p.normal=Eigen::Vector3d::UnitZ();
    assert(!previewFarMaskCube(pts,mask,K,D,roi,false,&parallel).cube);
  }

  // Original resolution color edge: shifted low-resolution mask seed.
  cv::Mat rgb(240,320,CV_8UC3,cv::Scalar(25,25,25));
  cv::rectangle(rgb,cv::Point(80,60),cv::Point(220,180),cv::Scalar(220,70,35),-1);
  const std::vector<cv::Point2d> truth{{79.5,59.5},{220.5,59.5},{220.5,180.5},{79.5,180.5}};
  auto seed=truth;
  for(auto& p:seed)p+=cv::Point2d(3.,-2.);
  const auto refined=previewRefineFrontRgbQuad(rgb,seed);
  assert(refined.size()==4);
  for(size_t i=0;i<4;++i)assert(cv::norm(refined[i]-truth[i])<1.);
  cv::Mat flat(rgb.size(),rgb.type(),cv::Scalar(80,80,80));
  assert(previewRefineFrontRgbQuad(flat,seed).empty());
  auto clipped_seed=seed;clipped_seed[0].x=2.;
  assert(previewRefineFrontRgbQuad(rgb,clipped_seed).empty());
  // A missing side must not produce four inferred RGB boundaries.
  cv::Mat missing_edge=rgb.clone();
  cv::rectangle(missing_edge,cv::Point(65,45),cv::Point(235,70),cv::Scalar(25,25,25),-1);
  assert(previewRefineFrontRgbQuad(missing_edge,seed).empty());

  // Joint translation: original-resolution projected CAD silhouette,
  // current depth plane, independent mask and RGB contrast.
  {
    LocalCube reference;reference.edge=.20;reference.coverage=1.;
    reference.center=Eigen::Vector3d(0,0,.65);
    const cv::Mat camera=(cv::Mat_<double>(3,3)<<700,0,320,0,700,240,0,0,1);
    const cv::Mat distortion;
    std::vector<cv::Point3d> xyz;
    for(const auto& v:reference.vertices())xyz.emplace_back(v.x(),v.y(),v.z());
    std::vector<cv::Point2d> uv;
    cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),camera,distortion,uv);
    std::vector<cv::Point> poly,hull;
    for(const auto& p:uv)poly.emplace_back(cvRound(p.x),cvRound(p.y));
    cv::convexHull(poly,hull);
    cv::Mat mask=cv::Mat::zeros(480,640,CV_8UC1);
    cv::fillConvexPoly(mask,hull,cv::Scalar(255));
    cv::Mat image=cv::Mat::zeros(480,640,CV_8UC3);
    image.setTo(cv::Scalar(150,30,220),mask);
    std::vector<Eigen::Vector3d> actual;
    for(int i=0;i<15;++i)for(int j=0;j<15;++j)
      actual.emplace_back(-.085+.17*i/14.,-.085+.17*j/14.,.55);
    const auto depth_at=[](int,int){return .55;};
    const auto invalid_depth=[](int,int){return .30;};
    const std::array<Eigen::Vector3d,3> biases{{{.003,-.002,.001},{-.003,.002,0.},{.002,.003,-.001}}};
    for(const auto& bias:biases){
      auto initial=reference;initial.center+=bias;
      const auto result=previewJointTopTranslation(initial,actual,image,mask,camera,distortion,depth_at);
      assert(result&&result->edges==4);
      assert(result->rgb_after_px<.8*result->rgb_before_px);
      assert((result->cube.center-reference.center).norm()<.001);
      assert((result->cube.axes-initial.axes).norm()<1e-12);
      assert(!previewJointTopTranslation(initial,actual,image,mask,camera,distortion,invalid_depth));
      cv::Mat flat=cv::Mat::zeros(image.size(),image.type());
      assert(!previewJointTopTranslation(initial,actual,flat,mask,camera,distortion,depth_at));
      initial.edge=.35;
      assert(!previewJointTopTranslation(initial,actual,image,mask,camera,distortion,depth_at));
    }
  }

  const auto pose=previewTowerPose(recovered->center,recovered->axes,edge,kp,K,D,1280,720,true);
  assert(pose.valid&&pose.source=="DEPTH_PNP"&&pose.pnp_method=="IPPE_FACE");
  assert(pose.points==4&&pose.pnp_rms<.1&&pose.center_delta<.005);
  assert((pose.bottom-(center-R.col(2)*edge*.5)).norm()<.005);
  assert(std::abs(pose.roll)<.1&&std::abs(pose.pitch)<.1&&std::abs(pose.yaw)<.1);
  auto bad=kp;bad[0].confidence=0.;
  assert(!previewFrontFaceCube(m,cloud,edge,bad,K,D,1280,720));
  const auto missing=previewTowerPose(center,R,edge,bad,K,D,1280,720,true);
  assert(missing.valid&&missing.source=="DEPTH");
  std::vector<Eigen::Vector3d> partial;
  for(const auto& p:cloud)if(p.x()>center.x())partial.push_back(p);
  assert(!previewFrontFaceCube(measureVisibleEdges(partial),partial,edge,kp,K,D,1280,720));
  // Complete nonplanar correspondences take the original EPNP path.
  for(int i=0;i<8;++i)kp[i]={uv[i].x,uv[i].y,.95};
  auto full=previewTowerPose(center,R,edge,kp,K,D,1280,720,true);
  assert(full.valid&&full.source=="DEPTH_PNP"&&full.pnp_method=="EPNP");
  // Inconsistent depth and vision must not silently average.
  auto conflict=previewTowerPose(center+Eigen::Vector3d(0,0,.20),R,edge,kp,K,D,1280,720,true);
  assert(conflict.valid&&conflict.source=="DEPTH");
  // Noisy measured rectangle: bounded orthogonalization, no reflection.
  Eigen::Matrix3d noisy=R;noisy.col(1)=(R.col(1)+.045*R.col(0)).normalized();
  const auto metric=towerMetricRotation(noisy);
  assert(metric&&((*metric).transpose()*(*metric)-Eigen::Matrix3d::Identity()).norm()<1e-9);
  Eigen::Matrix3d reflection=R;reflection.col(0)=-reflection.col(0);
  assert(!towerMetricRotation(reflection));
  auto single=previewTowerPose(center,R,edge,kp,K,D,1280,720,true,.9,1,false);
  auto shared=previewTowerPose(center,R,edge,kp,K,D,1280,720,true,.9,1,true);
  assert(single.valid&&shared.valid&&single.pnp_weight>shared.pnp_weight&&shared.pnp_weight<=.15);
  auto base=previewTowerPose(center,R,edge,kp,K,D,1280,720,false);
  const Eigen::Vector3d origin=base.bottom;
  const Eigen::Matrix3d turned=R*Eigen::AngleAxisd(.04,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Vector3d upper=origin+R.col(2)*.525;
  assert(refineTowerBaseOrientation(base,upper,turned,.95,.525));
  assert(base.aligned_base_layers==2&&(base.bottom-origin).norm()<1e-12);
  assert(!refineTowerBaseOrientation(base,upper+Eigen::Vector3d(.06,0,0),turned,.95,.525));
  {
    const Eigen::Matrix3d tilt=Eigen::AngleAxisd(19.*3.141592653589793/180.,Eigen::Vector3d::UnitX()).toRotationMatrix();
    const Eigen::Vector3d tilted_up=tilt*Eigen::Vector3d(0,-1,0);
    const Eigen::Vector3d tilted_center=tilt*center;
    const Eigen::Matrix3d tilted_axes=tilt*R;
    assert(!previewTowerPose(tilted_center,tilted_axes,edge,kp,K,D,1280,720,false).valid);
    const auto corrected=previewTowerPose(tilted_center,tilted_axes,edge,kp,K,D,1280,720,false,1.,2,false,tilted_up);
    assert(corrected.valid&&corrected.source=="DEPTH");
    assert((corrected.bottom-(tilted_center-tilted_up*edge*.5)).norm()<1e-8);
    assert(std::abs(corrected.roll)<1e-6&&std::abs(corrected.pitch)<1e-6);
  }
  TowerPoseDisplayFilter filter;
  auto first=previewTowerPose(center,R,edge,kp,K,D,1280,720,false);
  auto jitter=first;jitter.bottom.x()+=.010;
  assert(filter.update(first,11,3,1000000000LL).valid);
  auto smoothed=filter.update(jitter,11,3,1033000000LL);
  assert(smoothed.bottom.x()>first.bottom.x()&&smoothed.bottom.x()<jitter.bottom.x());
  // With the same bottom identity, an intermittently seen upper layer
  // must not reset the preview position filter.
  auto changed_layers=filter.update(jitter,11,2,1049000000LL);
  assert(changed_layers.bottom.x()>first.bottom.x()&&changed_layers.bottom.x()<jitter.bottom.x());
  auto single_mode=previewTowerPose(center,R,edge,kp,K,D,1280,720,true,.9,1,false);
  auto multi_mode=previewTowerPose(center,R,edge,kp,K,D,1280,720,true,.9,3,false);
  assert(std::abs(single_mode.pnp_weight-multi_mode.pnp_weight)<1e-12);
  auto motion=jitter;motion.bottom.x()+=.10;
  assert((filter.update(motion,11,3,1066000000LL).bottom-motion.bottom).norm()<1e-12);
  assert((filter.update(jitter,12,3,1099000000LL).bottom-jitter.bottom).norm()<1e-12);
  assert(!filter.update(TowerPosePreview{},12,3,1132000000LL).valid);
  assert((filter.update(first,12,3,1165000000LL).bottom-first.bottom).norm()<1e-12);
  auto near=first;near.rotation=R*Eigen::AngleAxisd(44.*3.141592653589793/180.,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  auto across=first;across.rotation=R*Eigen::AngleAxisd(46.*3.141592653589793/180.,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  towerPoseAngles(near);towerPoseAngles(across);filter.reset();
  const auto f1=filter.update(near,13,3,2000000000LL);
  const auto f2=filter.update(across,13,3,2033000000LL);
  assert(std::abs(f2.yaw-f1.yaw)<3.);
  std::cout<<"PASS tower basis, quality weighting, aligned-base correction and display jitter gates\\n";
  // Same ordered label set, a legal 90-degree whole-cube permutation.
  {
    std::array<cv::Point2d,8> projected{{{110,280},{290,280},{330,225},{150,225},
      {100,100},{300,100},{350,55},{140,55}}};
    PoseBox box;const int permutation[8]={1,2,3,0,5,6,7,4};
    for(int i=0;i<8;++i)box.keypoints[i]={float(projected[permutation[i]].x),float(projected[permutation[i]].y),.95f};
    auto aligned=alignOrderedCorners(projected,box,18.);
    assert(aligned&&aligned->count==8&&aligned->rms<.01);
    for(int i=0;i<8;++i)assert(aligned->index[i]==permutation[i]);
    std::swap(box.keypoints[0],box.keypoints[1]); // not a rigid symmetry
    assert(!alignOrderedCorners(projected,box,18.));
  }
  std::cout<<"PASS front-face depth support, IPPE, EPNP, insufficient corners and conflict gates\n";
}
