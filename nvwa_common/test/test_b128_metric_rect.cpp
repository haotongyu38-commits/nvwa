#include <nvwa_common/b128_metric_rect.hpp>
#include <nvwa_common/b129_surface_audit.hpp>
#include <nvwa_common/preview_dual_face.hpp>
#include <nvwa_common/b129_roi_split.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
// Test the production gate independently of minAreaRect's extent fitting.
// The helper only assumes optical +Y down, not a measured contact plane.
static void contactSupportFixtures(){
  const Eigen::Vector3d center(0.,0.,2.6),x=Eigen::Vector3d::UnitX(),y=Eigen::Vector3d::UnitY();
  std::array<std::array<bool,5>,4> sides{};
  for(auto& s:sides)s.fill(true);
  std::array<int,4> corners{{2,2,2,0}};
  std::array<bool,16> interior{};interior.fill(true);
  B128MetricRect a;
  sides[3].fill(false);
  assert(b128MetricContactSupport(a,center,x,y,.175,sides,corners,interior));
  assert(a.sides==3&&a.ground_side==3&&a.side_mask==7&&a.corners==3);
  sides[3].fill(true);sides[2].fill(false);
  assert(b128MetricContactSupport(a,center,x,y,.175,sides,corners,interior));
  assert(a.ground_side==3&&a.side_mask==11);
  sides[2].fill(true);sides[3].fill(false);
  interior.fill(false);for(int i=0;i<4;++i)interior[i]=true;
  assert(!b128MetricContactSupport(a,center,x,y,.175,sides,corners,interior));
  assert(a.interior==4);
  interior.fill(true);corners={{2,0,0,0}};
  assert(!b128MetricContactSupport(a,center,x,y,.175,sides,corners,interior));
  assert(a.corners==1);
  corners={{2,2,2,2}};sides[0].fill(false);
  assert(!b128MetricContactSupport(a,center,x,y,.175,sides,corners,interior));
  sides[0].fill(true);sides[3].fill(true);corners={{2,2,2,0}};
  assert(b128MetricContactSupport(a,center,x,y,.175,sides,corners,interior));
  // +X normal (Y cross Z), tested at support gate only: pure side plane
  // would fail the unchanged upstream grazing gate.
  const Eigen::Vector3d u=Eigen::Vector3d::UnitY(),v=Eigen::Vector3d::UnitZ();
  sides[1].fill(false);
  assert(b128MetricContactSupport(a,center,u,v,.175,sides,corners,interior));
  assert(a.ground_side==1&&a.side_mask==13);
  sides[1].fill(true);sides[0].fill(false);
  assert(b128MetricContactSupport(a,center,-u,-v,.175,sides,corners,interior));
  assert(a.ground_side==0&&a.side_mask==14);
}
static void contactCloudFixtures(const cv::Mat& K,const cv::Mat& D){
  constexpr double edge=.35,h=edge*.5,z=2.6;
  cv::Mat mask=cv::Mat::zeros(720,1280,CV_8UC1);
  std::vector<cv::Point3d> face{{-h,-h,z},{h,-h,z},{h,h,z},{-h,h,z}};
  std::vector<cv::Point2d> px;cv::projectPoints(face,cv::Vec3d(),cv::Vec3d(),K,D,px);
  std::vector<cv::Point> poly;for(const auto& p:px)poly.emplace_back(cvRound(p.x),cvRound(p.y));
  cv::fillConvexPoly(mask,poly,cv::Scalar(1));
  auto run=[&](bool bottom){
    std::vector<Eigen::Vector3d> cloud;
    for(int i=0;i<=30;++i)for(int j=0;j<=30;++j){
      const double a=-h+edge*i/30.,b=-h+edge*j/30.;
      // Remove the contact/upper strip except a narrow left corner
      // anchor. Removing all anchors changes minAreaRect's measured
      // extent and would conflate the gate with rectangle fitting.
      if((bottom?b:-b)>h-.050&&a>-h+.025)continue;
      cloud.emplace_back(a,b,z);
    }
    MeasuredCuboid m;PlaneFit p;p.normal=-Eigen::Vector3d::UnitZ();
    p.offset=z;p.rmse=0.;p.inliers.resize(cloud.size());
    std::iota(p.inliers.begin(),p.inliers.end(),0);m.planes.push_back(p);
    return b128MetricRect(m,cloud,mask,K,D,false);
  };
  const auto lower=run(true),upper=run(false);
  assert(lower.cube&&lower.cube->inferred&&lower.cube->size_status==CadSizeStatus::NOT_MEASURED);
  assert(lower.sides==3&&lower.ground_side>=0&&
    (lower.side_mask^(1<<lower.ground_side))==15);
  assert(lower.corners>=3&&lower.interior>=12);
  assert(upper.cube&&upper.cube->inferred&&upper.sides==3);
  assert(upper.ground_side>=0&&(upper.side_mask&(1<<upper.ground_side)));
}
static void surfaceAuditFixtures(){
  std::vector<Eigen::Vector3d> cloud{{0,0,1.9},{.1,0,2.},{0,0,2.04},{0,0,1.96},{.3,0,2.}};
  MeasuredCuboid m;PlaneFit a,b;
  a.normal=Eigen::Vector3d::UnitZ();a.inliers={0,2};
  b.normal=Eigen::Vector3d::UnitX();b.inliers={1,3};
  m.planes={a,b};m.edges.push_back({Eigen::Vector3d(0,0,2),Eigen::Vector3d(0,.2,2),0,1});
  B128MetricRect r;LocalCube q;q.center=Eigen::Vector3d(0,0,2);q.edge=.20;
  r.audit_volume=q;r.audit_band=.01;
  auto audit=b129SurfaceAudit(m,cloud,r);
  assert(audit.ownership_valid&&audit.volume_available&&audit.n==2&&audit.total==5);
  assert(audit.counts[0]==2&&audit.counts[1]==2&&audit.counts[3]==1);
  assert(audit.foreign[0]==1&&audit.foreign[1]==1&&audit.foreign[3]==0);
  assert(std::abs(audit.foreign_total-.4)<1e-9);
  assert(std::abs(audit.angles[0]-90.)<1e-9&&std::abs(audit.edge_mm[0]-200.)<1e-9);
  assert(std::isnan(audit.angles[1])&&std::isnan(audit.edge_mm[1]));
  assert(audit.foreign_front_back[0]==1&&audit.foreign_front_back[1]==1);
  r.audit_volume.reset();assert(!b129SurfaceAudit(m,cloud,r).volume_available);
  r.audit_volume=q;m.planes[1].inliers.push_back(0);
  assert(!b129SurfaceAudit(m,cloud,r).ownership_valid&&!b129SurfaceAudit(m,cloud,r).volume_available);
}
static void dualScaleFixtures(){
  const double edge=.35,half=edge*.5;
  const Eigen::Vector3d n(-std::sqrt(.5),0.,-std::sqrt(.5));
  const Eigen::Vector3d t(std::sqrt(.5),0.,-std::sqrt(.5));
  const Eigen::Vector3d line=n.cross(t).normalized(),anchor(0.,0.,2.);
  LocalCube truth;truth.edge=edge;truth.center=anchor-(n+t)*half;
  truth.axes.col(0)=n;truth.axes.col(1)=t;truth.axes.col(2)=line;
  std::vector<Eigen::Vector3d> cloud;
  MeasuredCuboid m;PlaneFit a,b;
  a.normal=n;b.normal=t;a.offset=-n.dot(anchor);b.offset=-t.dot(anchor);
  a.rmse=b.rmse=.008;
  for(int i=0;i<15;++i)for(int j=0;j<15;++j){
    const double along=-half+edge*i/14.,across=edge*j/14.;
    a.inliers.push_back(cloud.size());cloud.push_back(anchor+line*along-t*across);
    b.inliers.push_back(cloud.size());cloud.push_back(anchor+line*along-n*across);
  }
  m.planes={a,b};m.edges.push_back({anchor-half*line,anchor+half*line,0,1});
  for(int i=0;i<90;++i)cloud.emplace_back(1.+.001*i,0.,2.);
  const auto cov=dualFaceScaleCoverage(truth,cloud,rangeDepthBand(2.));
  assert(cov.assigned>=.70&&cov.surface>=.85&&cov.foreign<=.05&&cov.legacy<.85);
  cv::Mat K=(cv::Mat_<double>(3,3)<<900.,0.,640.,0.,900.,360.,0.,0.,1.);
  cv::Mat D,mask=cv::Mat::zeros(720,1280,CV_8UC1);
  std::vector<cv::Point3d> xyz;for(const auto& p:truth.vertices())xyz.emplace_back(p.x(),p.y(),p.z());
  std::vector<cv::Point2d> uv;cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,uv);
  std::vector<cv::Point> poly,hull;for(const auto& p:uv)poly.emplace_back(cvRound(p.x),cvRound(p.y));
  cv::convexHull(poly,hull);cv::fillConvexPoly(mask,hull,cv::Scalar(1));
  std::string reason;DualFaceScaleAudit audit;
  assert(!previewDualFaceCube(m,cloud,edge,mask,1.,1.,K,D,&reason));
  auto recovered=previewDualFaceCube(m,cloud,edge,mask,1.,1.,K,D,&reason,true,true,&audit);
  assert(recovered&&recovered->inferred&&recovered->size_status==CadSizeStatus::NOT_MEASURED);
  assert((recovered->center-truth.center).norm()<1e-8);
  assert(audit.pair_pass==1&&audit.coverage_evaluated==1);
  assert(audit.consumer_complete&&audit.seams==1&&audit.available_seams==1);
  assert(audit.accepted_seams==1&&audit.rejectedSeams()==0);
  assert(audit.producer_pairs==audit.producerOutcomes());
  assert(audit.producer_measured_seams==1&&audit.producer_added==0);
  // Multiple seams in one call: reason is not a histogram. The first
  // short seam is rejected and the original valid seam succeeds.
  auto two=m;
  two.edges.insert(two.edges.begin(),{anchor-.10*line,anchor+.10*line,0,1});
  DualFaceScaleAudit mixed{};
  auto mixed_result=previewDualFaceCube(two,cloud,edge,mask,1.,1.,K,D,&reason,true,true,&mixed);
  assert(mixed_result&&reason=="OK");
  assert(mixed.seam_length_rejected==1&&mixed.accepted_seams==1);
  assert(mixed.seams==2&&mixed.rejectedSeams()+mixed.accepted_seams==mixed.seams);
  assert(mixed.consumer_complete);
  auto shallow=m;
  // Remove transverse support on both faces while keeping the seam.
  auto shallow_cloud=cloud;
  for(size_t i=0;i<450;++i){
    const auto d=shallow_cloud[i]-anchor;
    shallow_cloud[i]=anchor+line*d.dot(line)+.20*(d-line*d.dot(line));
  }
  DualFaceScaleAudit short_span{};
  assert(!previewDualFaceCube(shallow,shallow_cloud,edge,mask,1.,1.,K,D,&reason,true,true,&short_span));
  assert(short_span.transverse_rejected==1&&short_span.rejectedSeams()==1);
  assert(short_span.seams==1&&short_span.accepted_seams==0);
  // R2: the supported visible seam may be shorter than the nominal edge.
  // The old measured path must remain unavailable under the new gates.
  auto shortened=m;
  shortened.edges[0].a=anchor-.160*line;
  shortened.edges[0].b=anchor+.160*line;
  shortened.planes[0].rmse=shortened.planes[1].rmse=.004;
  std::vector<Eigen::Vector3d> clean(cloud.begin(),cloud.begin()+450);
  assert(!previewDualFaceCube(shortened,clean,edge,mask,1.,1.,K,D,&reason));
  auto short_preview=previewDualFaceCube(shortened,clean,edge,mask,1.,1.,K,D,&reason,true,true);
  assert(short_preview&&short_preview->inferred&&short_preview->size_status==CadSizeStatus::NOT_MEASURED);
  assert(!dualPreviewSeamLength(.310,.35,rangeDepthBand(2.)));
  assert(dualPreviewSeamLength(.320,.35,rangeDepthBand(2.)));
  assert(!dualPreviewSeamLength(.376,.35,rangeDepthBand(2.)));
  assert(dualPreviewTransverse(.33,.06,.35));
  assert(!dualPreviewTransverse(.32,.06,.35));
  assert(!dualPreviewTransverse(.33,.05,.35));
  // Both transverse supports are full, but an asymmetric visible seam
  // is only 125 mm long. The true 350 mm center is not the seam midpoint.
  auto partial=m;
  partial.edges[0].a=anchor+.050*line;
  partial.edges[0].b=anchor+half*line;
  assert(dualJointSize(.125,.35,.35,.35,rangeDepthBand(2.)));
  assert(!dualJointSize(.125,.35,.20,.35,rangeDepthBand(2.)));
  assert(!dualJointSize(.125,.38,.35,.35,rangeDepthBand(2.)));
  assert(!dualJointSize(.35,.35,.04,.35,rangeDepthBand(2.)));
  assert(!previewDualFaceCube(partial,clean,edge,mask,1.,1.,K,D,&reason,true,true));
  DualFaceScaleAudit joint{};
  const auto fitted=previewDualFaceCube(partial,clean,edge,mask,1.,1.,K,D,&reason,true,true,&joint,true);
  assert(fitted&&fitted->inferred&&fitted->size_status==CadSizeStatus::NOT_MEASURED);
  assert((fitted->center-truth.center).norm()<.02);
  assert(joint.joint_size_pass==1&&joint.joint_accepted==1&&joint.joint_shift_mm>80.);
  assert(joint.joint_center_candidates<=5&&joint.joint_face_support>=.85);
  assert(joint.seams==joint.accepted_seams+joint.rejectedSeams());
  auto blocked=clean;
  for(int i=0;i<40;++i)blocked.emplace_back(truth.center+Eigen::Vector3d(.0001*i,0.,0.));
  DualFaceScaleAudit joint_conflict{};
  assert(!previewDualFaceCube(partial,blocked,edge,mask,1.,1.,K,D,&reason,true,true,&joint_conflict,true));
  assert(joint_conflict.joint_accepted==0&&joint_conflict.foreign_rejected==1);
  assert(joint_conflict.seams==joint_conflict.accepted_seams+joint_conflict.rejectedSeams());
  // Independently supported 9-degree deviation: measured producer's .15
  // gate misses it, but R2 can construct a preview seam without changing m.
  auto skew=m;skew.edges.clear();
  const double angle=9.*3.141592653589793/180.;
  auto& sp=skew.planes[1];
  sp.normal=t*std::cos(angle)+n*std::sin(angle);
  sp.offset=-sp.normal.dot(anchor);
  const Eigen::Vector3d across=-(n-sp.normal*sp.normal.dot(n)).normalized();
  auto skew_cloud=clean;
  for(int i=0;i<15;++i)for(int j=0;j<15;++j)
    skew_cloud[sp.inliers[i*15+j]]=anchor+line*(-half+edge*i/14.)+across*(edge*j/14.);
  assert(std::abs(skew.planes[0].normal.dot(sp.normal))>.15);
  DualFaceScaleAudit producer{};
  const auto extra=dualPreviewSeams(skew,skew_cloud,&producer);
  assert(producer.producer_pairs==1&&producer.producer_added==1);
  assert(producer.producerOutcomes()==producer.producer_pairs);
  assert(skew.edges.empty()&&extra.size()==1&&extra[0].length()>.30);
  auto nonorthogonal=skew;
  nonorthogonal.planes[1].normal=t*std::cos(.20)+n*std::sin(.20);
  assert(dualPreviewSeams(nonorthogonal,skew_cloud).empty());
  auto unsupported=skew;
  unsupported.planes[1].inliers.resize(39);
  assert(dualPreviewSeams(unsupported,skew_cloud).empty());
  for(int i=0;i<40;++i)cloud.push_back(truth.center+Eigen::Vector3d(.0001*i,0.,0.));
  DualFaceScaleAudit conflict{};
  assert(!previewDualFaceCube(m,cloud,edge,mask,1.,1.,K,D,&reason,true,true,&conflict));
  assert(reason=="CLOUD_FOREIGN");
  assert(conflict.foreign_rejected==1&&conflict.rejectedSeams()==conflict.seams);
}
static void roiSplitFixtures(){
  const cv::Mat K=(cv::Mat_<double>(3,3)<<800.,0.,640.,0.,800.,360.,0.,0.,1.);
  const cv::Mat D;
  cv::Mat mask=cv::Mat::zeros(720,1280,CV_8UC1);
  // Two separated 350mm fronts at distinct ranges, on the same sampling
  // pixel grid. Both are physical full squares; no nominal rear samples.
  std::vector<PhysicalSample> samples;
  for(int j=0;j<2;++j){
    const double z=j==0?2.:2.8;
    const int u0=j==0?400:720,v0=300;
    const int extent=j==0?140:100;
    for(int y=0;y<=extent;y+=5)for(int x=0;x<=extent;x+=5){
      const int u=u0+x,v=v0+y;
      samples.push_back({cv::Point(u,v),Eigen::Vector3d((u-640)*z/800.,(v-360)*z/800.,z)});
    }
    // Extend the raw silhouette to include the actual projected side.
    LocalCube q;q.edge=.35;q.axes=Eigen::Matrix3d::Identity();
    q.center=Eigen::Vector3d((u0+extent*.5-640)*z/800.,
      (v0+extent*.5-360)*z/800.,z+.175);
    std::vector<cv::Point3d> xyz;for(const auto& p:q.vertices())xyz.emplace_back(p.x(),p.y(),p.z());
    std::vector<cv::Point2d> uv;cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,uv);
    std::vector<cv::Point> poly,hull;for(const auto& p:uv)poly.emplace_back(cvRound(p.x),cvRound(p.y));
    cv::convexHull(poly,hull);cv::fillConvexPoly(mask,hull,cv::Scalar(1));
  }
  cv::Mat hsv(mask.size(),CV_8UC3,cv::Scalar(0,200,200));
  const auto cloud=physicalCloud(samples);
  std::vector<size_t> ids(samples.size());std::iota(ids.begin(),ids.end(),0);
  const auto groups=b129ConnectedSamples(samples,5,ids);
  assert(groups.size()==2&&groups[0].size()+groups[1].size()==samples.size());
  auto measured=measureVisibleEdges(cloud);
  const auto out=b129SplitRoi(samples,cloud,measured,5,mask,1.,1.,K,D,hsv,
    Eigen::Vector3d(0.,-1.,0.),false,[](){return true;});
  assert(out.components==2&&out.large_components==2);
  assert(out.cells.size()==2);
  for(const auto& q:out.cells){
    assert(q.inferred&&q.size_status==CadSizeStatus::NOT_MEASURED);
    assert(b129RoiCubeCloud(q,cloud));
    assert(b129RoiCubeMask(q,mask,1.,1.,K,D,hsv));
    const cv::Mat neutral(mask.size(),CV_8UC3,cv::Scalar(0,0,200));
    assert(!b129RoiCubeMask(q,mask,1.,1.,K,D,neutral));
  }
  assert(!b129CubeOverlap(out.cells[0],out.cells[1]));
  auto conflict=cloud;
  const auto& q=out.cells[0];
  for(int i=0;i<100;++i)conflict.push_back(q.center);
  assert(!b129RoiCubeCloud(q,conflict));
  const auto stopped=b129SplitRoi(samples,cloud,measured,5,mask,1.,1.,K,D,hsv,
    Eigen::Vector3d(0.,-1.,0.),false,[](){return false;});
  assert(stopped.cells.empty()&&stopped.budget_stopped>0);
}
int main(){
  roiSplitFixtures();
  dualScaleFixtures();
  surfaceAuditFixtures();
  contactSupportFixtures();
  // Admission boundaries, not a claim of a certified 244mm TOP.
  assert(b128MetricPlaneSupport(80,400));
  assert(!b128MetricPlaneSupport(80,401));
  assert(!b128MetricPlaneSupport(79,200));
  assert(b128MetricSizeAllowed(.244,.229,.20,.020));
  assert(!b128MetricSizeAllowed(.266,.229,.20,.020));
  assert(b128MetricSizeAllowed(.35,.50,.35,.020));
  assert(!b128MetricSizeAllowed(.30,.35,.35,.020));
  assert(!b128MetricSizeAllowed(.35,.543,.35,.020));
  auto eq=[](const char* a,const char* b){return std::string(a)==b;};
  assert(eq(b128MetricSkip(false,false,true,0.,0.,true,2.5),"DISABLED"));
  assert(eq(b128MetricSkip(true,true,true,0.,0.,true,2.5),"SKIP_HAS_CUBE"));
  assert(eq(b128MetricSkip(true,false,false,0.,0.,true,2.5),"SKIP_SOURCE"));
  assert(eq(b128MetricSkip(true,false,true,.41,0.,true,2.5),"SKIP_OUTLINE"));
  assert(eq(b128MetricSkip(true,false,true,0.,.41,true,2.5),"SKIP_SPAN"));
  assert(eq(b128MetricSkip(true,false,true,0.,0.,false,2.5),"SKIP_BORDER"));
  // P1 changes distance admission only, not the other skip priorities.
  assert(eq(b128MetricSkip(true,false,true,0.,0.,true,.599),"SKIP_DISTANCE"));
  for(double z:{.60,1.,1.5,1.99,2.,4.})
    assert(eq(b128MetricSkip(true,false,true,0.,0.,true,z),"ELIGIBLE"));
  assert(eq(b128MetricSkip(true,false,true,0.,0.,true,4.001),"SKIP_DISTANCE"));
  assert(eq(b128MetricSkip(true,false,true,0.,0.,true,std::numeric_limits<double>::quiet_NaN()),"SKIP_DISTANCE"));
  assert(eq(b128MetricSkip(true,false,true,.41,0.,true,1.5),"SKIP_OUTLINE"));
  assert(eq(b128MetricSkip(true,false,true,0.,.41,true,1.5),"SKIP_SPAN"));
  assert(eq(b128MetricSkip(true,false,true,0.,0.,false,1.5),"SKIP_BORDER"));
  for(size_t count=0;count<4;++count)
    assert(eq(b128RecoveryBudget(true,true,0,count,true,20000000LL),"OK"));
  assert(eq(b128RecoveryBudget(true,true,2,2,true,0),"SHARED_COUNT"));
  assert(eq(b128RecoveryBudget(true,false,2,2,true,0),"SHARED_COUNT"));
  assert(eq(b128RecoveryBudget(true,false,3,0,true,0),"FAR_COUNT"));
  assert(eq(b128RecoveryBudget(true,true,0,0,true,21000000LL),"TIME"));
  assert(eq(b128RecoveryBudget(true,true,0,0,false,0),"TIME"));
  assert(eq(b128RecoveryBudget(false,false,2,2,true,0),"OK"));
  const cv::Mat K=(cv::Mat_<double>(3,3)<<900.,0.,640.,0.,900.,360.,0.,0.,1.);
  const cv::Mat D;
  contactCloudFixtures(K,D);
  // Reproject the same synthetic physical cube at near and far ranges.
  // Moving only the cloud while keeping the far mask would test the wrong thing.
  for(double z:{1.6,2.6})for(double edge:{.20,.35}){
    const double h=edge*.5;
    const Eigen::Vector3d x(std::cos(.23),std::sin(.23),0.);
    const Eigen::Vector3d y(-std::sin(.23),std::cos(.23),0.);
    std::vector<Eigen::Vector3d> cloud;
    for(int i=0;i<20;++i)for(int j=0;j<20;++j){
      Eigen::Vector3d p=Eigen::Vector3d(0.,0.,z)+x*(-h+edge*i/19.)+y*(-h+edge*j/19.);
      p.z()+=.003*std::sin(i*5+j*3);cloud.push_back(p);
    }
    MeasuredCuboid m;PlaneFit plane;plane.normal=Eigen::Vector3d(0.,0.,-1.);
    plane.offset=z;plane.rmse=.003;plane.inliers.resize(cloud.size());
    std::iota(plane.inliers.begin(),plane.inliers.end(),0);m.planes.push_back(plane);
    LocalCube gt;gt.center=Eigen::Vector3d(0.,0.,z+h);gt.edge=edge;
    gt.axes.col(0)=x;gt.axes.col(1)=y;gt.axes.col(2)=Eigen::Vector3d::UnitZ();
    std::vector<cv::Point3d> xyz;for(const auto& q:gt.vertices())xyz.emplace_back(q.x(),q.y(),q.z());
    std::vector<cv::Point2d> px;cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,px);
    std::vector<cv::Point> poly,hull;for(const auto& q:px)poly.emplace_back(cvRound(q.x),cvRound(q.y));
    cv::convexHull(poly,hull);
    cv::Mat mask=cv::Mat::zeros(720,1280,CV_8UC1);cv::fillConvexPoly(mask,hull,cv::Scalar(1));
    auto r=b128MetricRect(m,cloud,mask,K,D,false);
    const auto observed=b128MetricRect(m,cloud,mask,K,D,false,true);
    assert(observed.reason==r.reason&&bool(observed.cube)==bool(r.cube));
    assert(observed.mask_iou==r.mask_iou&&observed.foreign_fraction==r.foreign_fraction);
    assert(observed.audit_volume&&!r.audit_volume);
    const auto surface=b129SurfaceAudit(m,cloud,observed);
    assert(surface.volume_available&&std::abs(surface.foreign_total-observed.foreign_fraction)<1e-12);
    assert(r.cube&&r.cube->inferred&&r.cube->size_status==CadSizeStatus::NOT_MEASURED);
    assert(std::abs(r.cube->edge-edge)<.001&&(r.cube->center-gt.center).norm()<.02);
    assert(r.mask_iou>=.82&&r.cloud_coverage>=.85);
    assert(r.plane_fraction>.99&&r.selected_plane_fraction>.99);
    // Later weak plane cannot erase the maximum or accepted evidence.
    auto multi=m;auto weak=plane;weak.offset=z+.10;multi.planes.push_back(weak);
    auto multi_r=b128MetricRect(multi,cloud,mask,K,D,false);
    assert(multi_r.cube&&multi_r.plane_fraction>.99&&multi_r.selected_plane==0);
    auto rms_bad=m;rms_bad.planes[0].rmse=.020;
    assert(b128MetricRect(rms_bad,cloud,mask,K,D,false).reason=="PLANE_RMS");
    assert(!b128MetricRect(m,cloud,cv::Mat::zeros(mask.size(),mask.type()),K,D,false).cube);
    cv::Mat merged=mask.clone();cv::rectangle(merged,{700,300},{850,420},cv::Scalar(1),cv::FILLED);
    assert(!b128MetricRect(m,cloud,merged,K,D,false).cube);
    // Independent nominal-size PREVIEW may test TOP despite outline veto.
    // Original veto is still used by the caller's semantic pipeline.
    auto veto_preview=b128MetricRect(m,cloud,mask,K,D,true);
    assert(veto_preview.cube&&veto_preview.cube->inferred&&
      veto_preview.cube->size_status==CadSizeStatus::NOT_MEASURED);
    assert(std::abs(veto_preview.cube->edge-edge)<.001);
    auto below_limit=cloud;for(auto& q:below_limit)q.z()-=z-.59;
    const auto rejected_range=b128MetricRect(m,below_limit,mask,K,D,false);
    assert(!rejected_range.cube&&rejected_range.reason=="DISTANCE");
    // External spill is no longer a surface-coverage veto; use points
    // away from the selected plane and outside the solid candidate.
    auto spill=cloud;
    for(int i=0;i<180;++i)spill.emplace_back(.65+.001*i,0.,z+.30);
    const auto recovered=b128MetricRect(m,spill,mask,K,D,false);
    assert(recovered.cube&&recovered.cube->inferred);
    assert(recovered.plane_cover>=.90&&recovered.foreign_fraction<=.05);
    assert(recovered.surface_coverage<.85);
    // Strictly internal points are incompatible with the solid hypothesis.
    auto foreign=cloud;
    for(int i=0;i<40;++i)foreign.emplace_back(.001*(i%5),.001*(i/5),z+h);
    const auto rejected=b128MetricRect(m,foreign,mask,K,D,false);
    assert(!rejected.cube&&rejected.reason=="CLOUD_COVERAGE");
    assert(rejected.plane_cover>=.90&&rejected.foreign_fraction>.05);
  }
  std::cout<<"PASS B128 metric-plane rectangle preview fixtures\n";
}
