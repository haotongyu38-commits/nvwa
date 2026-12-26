#include <nvwa_common/far_cloud_fusion.hpp>
#include <nvwa_common/preview_front_face.hpp>
#include <cassert>
#include <iostream>
#include <random>
#include <cmath>
using namespace nvwa;
// Multi-frame cloud support for the far-mask (0.35/0.20) verifier. All
// synthetic: a planar 0.35 face at 3.05 m whose per-pixel depth carries
// independent per-frame noise of sigma = 30 mm, which is the measured noise of
// the recorded far sessions (sigma_MAD 24-40 mm against a 24 mm shared band).
// The gates themselves are NOT relaxed anywhere in this file: the fused cloud
// is handed to the unchanged previewFarMaskCube.
static cv::Mat kMatrix(){
  cv::Mat K=cv::Mat::zeros(3,3,CV_64F);
  K.at<double>(0,0)=635.;K.at<double>(1,1)=635.;
  K.at<double>(0,2)=640.;K.at<double>(1,2)=360.;K.at<double>(2,2)=1.;
  return K;
}
// The same far face frame the other b132 tests use, so the synthetic scene is
// the recorded one: a block face at 3.05 m seen 12 deg off the optical axis.
struct FaceFrame {
  Eigen::Vector3d n,ux,uy,centre;
  FaceFrame(double edge,const Eigen::Vector3d& c,double yaw_deg):centre(c){
    n=Eigen::Vector3d(.230127,.134337,.963844).normalized();
    const Eigen::Vector3d ex=Eigen::Vector3d(-n.y(),n.x(),0.).normalized();
    const Eigen::Vector3d ey=n.cross(ex).normalized();
    const double yaw=yaw_deg*M_PI/180.;
    ux=std::cos(yaw)*ex+std::sin(yaw)*ey;
    uy=-std::sin(yaw)*ex+std::cos(yaw)*ey;
    edge_m=edge;
  }
  double edge_m;
};
// The recorded far mask is the projection of the WHOLE block, so the test
// scene is rendered the same way: each pixel's ray is intersected with the
// cubic block, which gives both the silhouette and the depth of the surface
// the camera actually sees (front face plus the visible side face).
static double boxDepth(const FaceFrame& F,const cv::Mat& K,double px,double py){
  const double fx=K.at<double>(0,0),fy=K.at<double>(1,1),cx=K.at<double>(0,2),cy=K.at<double>(1,2);
  const Eigen::Vector3d d((px-cx)/fx,(py-cy)/fy,1.);
  // The face at `centre` is the one the camera sees; the block extends away.
  const Eigen::Vector3d c=F.centre+F.n*(F.edge_m*.5);
  const double h=F.edge_m*.5;
  double tmin=0.,tmax=1e9;
  const Eigen::Vector3d axes[3]={F.ux,F.uy,F.n};
  for(const auto& a:axes){
    const double o=(-c).dot(a),dir=d.dot(a);
    if(std::abs(dir)<1e-12){if(std::abs(o)>h)return 0.;continue;}
    double t1=(-h-o)/dir,t2=(h-o)/dir;
    if(t1>t2)std::swap(t1,t2);
    tmin=std::max(tmin,t1);tmax=std::min(tmax,t2);
    if(tmin>tmax)return 0.;
  }
  return tmin>0.?tmin:0.;
}
static cv::Mat maskFor(double edge,const Eigen::Vector3d& centre,double yaw_deg,
    cv::Rect* roi_out=nullptr){
  const cv::Mat K=kMatrix(),D=cv::Mat::zeros(1,5,CV_64F);
  const FaceFrame F(edge,centre,yaw_deg);
  const double h=edge*.5;
  const Eigen::Vector3d c=centre+F.n*h;      // the block extends away from the camera
  std::vector<cv::Point3d> xyz;
  for(int i=0;i<8;++i)
    xyz.emplace_back(c.x()+F.ux.x()*(h*(i&1?1:-1))+F.uy.x()*(h*(i&2?1:-1))+F.n.x()*(h*(i&4?1:-1)),
      c.y()+F.ux.y()*(h*(i&1?1:-1))+F.uy.y()*(h*(i&2?1:-1))+F.n.y()*(h*(i&4?1:-1)),
      c.z()+F.ux.z()*(h*(i&1?1:-1))+F.uy.z()*(h*(i&2?1:-1))+F.n.z()*(h*(i&4?1:-1)));
  std::vector<cv::Point2d> proj;
  cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,proj);
  std::vector<cv::Point> image,hull;
  for(const auto& q:proj)image.emplace_back(cvRound(q.x),cvRound(q.y));
  cv::convexHull(image,hull);
  // The same mask convention as the other b132 far-mask tests: the Seg mask is
  // the convex hull of the block's projected corners, rasterized like OpenCV.
  cv::Mat mask=cv::Mat::zeros(720,1280,CV_8UC1);
  cv::fillConvexPoly(mask,hull,cv::Scalar(1));
  const cv::Rect bb=cv::boundingRect(hull);
  const int bx0=bb.x,by0=bb.y,bx1=bb.x+bb.width,by1=bb.y+bb.height;
  assert(bx1>bx0&&by1>by0);
  if(roi_out)*roi_out=cv::Rect(bx0-6,by0-6,bx1-bx0+13,by1-by0+13);
  return mask;
}
// Depth of the visible block surface along one pixel's ray plus this frame's
// own noise. Every frame draws an independent noise field over the SAME
// geometry: that is exactly what the recorded static sessions show.
struct FrameNoise {
  std::mt19937 rng;
  explicit FrameNoise(unsigned seed):rng(seed){}
  double operator()(){std::normal_distribution<double> n(0.,.030);return n(rng);}
};
// The planar face cloud of one frame: the block face itself, resampled on a
// 25x25 grid of in-plane positions then projected, with this frame's noise.
static std::vector<Eigen::Vector3d> faceCloud(const FaceFrame& F,double edge,
    unsigned seed,double bias=0.){
  const cv::Mat K=kMatrix();
  const Eigen::Vector3d n=F.n;
  const Eigen::Vector3d n0=Eigen::Vector3d(.230127,.134337,.963844).normalized();
  const Eigen::Vector3d ex=Eigen::Vector3d(-n0.y(),n0.x(),0.).normalized();
  const Eigen::Vector3d ey=n0.cross(ex).normalized();
  const Eigen::Vector3d ux=F.ux,uy=F.uy;
  const double h=edge*.5;
  std::mt19937 rng(seed);
  std::normal_distribution<double> noise(0.,.030);
  std::vector<Eigen::Vector3d> cloud;
  for(int i=0;i<25;++i)for(int j=0;j<25;++j)
    cloud.push_back(F.centre+ux*(-h+edge*i/24.)+uy*(-h+edge*j/24.)+
      n*(noise(rng)+bias));
  (void)ex;(void)ey;(void)K;
  return cloud;
}
// One observation record of the same scene as a far mask: the eroded mask
// pixels, each at its own plane depth plus this frame's own noise.
static FarCloudHistoryFrame observation(const cv::Mat& mask,const cv::Rect& roi,
    const FaceFrame& F,const cv::Mat& K,int sequence,int64_t stamp_ns,unsigned seed,
    double bias=0.,int class_id=0){
  FrameNoise field(seed);
  std::vector<double> cache(size_t(mask.cols)*size_t(mask.rows),0.);
  std::vector<uint8_t> have(cache.size(),0);
  return farCloudHistoryFrame(mask,roi,class_id,sequence,stamp_ns,[&](int x,int y){
    const size_t q=size_t(y)*size_t(mask.cols)+size_t(x);
    if(!have[q]){cache[q]=boxDepth(F,K,double(x),double(y))+field()+bias;have[q]=1;}
    return float(cache[q]);
  });
}
// The current frame's samples at the same pixels, so a fused pixel is always
// the same physical point seen twice - never two points averaged into one.
static std::vector<PhysicalSample> samplesOf(const FarCloudHistoryFrame& h,
    const cv::Mat& K,const FaceFrame& F,const cv::Mat& D){
  std::vector<PhysicalSample> out;
  std::vector<cv::Point2d> uv,norm;
  for(const auto& key:h.pixel)uv.emplace_back(double(int(key%uint32_t(h.width))),
    double(int(key/uint32_t(h.width))));
  if(uv.empty())return out;
  cv::undistortPoints(uv,norm,K,D);
  // The pipeline's own 1600-point cap: a far mask is thinned uniformly before
  // any geometry sees it, and the fused cloud is capped the same way.
  const size_t cap=std::min<size_t>(1600,uv.size());
  for(size_t k=0;k<cap;++k){
    const size_t i=uv.size()>1600?k*uv.size()/1600:k;
    const double z=h.depth[i];
    out.push_back({cv::Point(int(uv[i].x),int(uv[i].y)),
      Eigen::Vector3d(norm[i].x*z,norm[i].y*z,z)});
  }
  (void)F;
  return out;
}
// --- The history record keeps one eroded-mask pixel per physical point ------
static void testHistoryFrameLattice(){
  cv::Mat mask=cv::Mat::zeros(120,160,CV_8UC1);
  cv::rectangle(mask,cv::Rect(20,20,100,70),cv::Scalar(1),cv::FILLED);
  const cv::Rect roi(14,14,112,82);
  const auto h=farCloudHistoryFrame(mask,roi,0,17,1000000000LL,
    [](int,int){return 3.0f;});
  assert(h.width==160&&h.height==120);
  assert(h.sequence==17&&h.class_id==0&&h.box==roi);
  assert(h.pixel.size()==h.depth.size());
  // Every stored pixel is mask-interior: the silhouette rim is never used.
  assert(h.pixel.size()==size_t(98)*size_t(68));
  for(size_t i=0;i<h.pixel.size();++i){
    const int x=int(h.pixel[i]%160),y=int(h.pixel[i]/160);
    assert(mask.at<uint8_t>(y,x));
    assert(mask.at<uint8_t>(y-1,x)&&mask.at<uint8_t>(y+1,x));
    assert(mask.at<uint8_t>(y,x-1)&&mask.at<uint8_t>(y,x+1));
    if(i)assert(h.pixel[i]>h.pixel[i-1]);   // strictly increasing, binary-searchable
  }
  // A depth outside the supported range is not an observation.
  const auto empty=farCloudHistoryFrame(mask,roi,0,18,1000000000LL,
    [](int,int){return 9.0f;});
  assert(empty.pixel.empty());
  // A thinned record stays inside the cap but keeps its pixel identities.
  const auto thin=farCloudHistoryFrame(mask,roi,0,19,1000000000LL,
    [](int,int){return 3.0f;},64);
  assert(!thin.pixel.empty()&&thin.pixel.size()<h.pixel.size());
  for(size_t i=1;i<thin.pixel.size();++i)assert(thin.pixel[i]>thin.pixel[i-1]);
  std::cout<<"PASS far cloud history frame: "<<h.pixel.size()
    <<" interior pixels, thinned to "<<thin.pixel.size()<<"\n";
}
// --- Track rules: only the same detection of the same object may be fused ---
static void testTrackRules(){
  const cv::Mat K=kMatrix(),D=cv::Mat::zeros(1,5,CV_64F);
  const Eigen::Vector3d centre(.30,.15,3.05);
  const FaceFrame F(.35,centre,10.);
  cv::Rect roi;const cv::Mat mask=maskFor(.35,centre,10.,&roi);
  const double band=std::clamp(.0032*3.05*3.05,.010,.024);
  const int64_t dt=33350000LL;      // one recorded frame interval, 33.35 ms
  const auto cur=observation(mask,roi,F,K,100,100*dt,5u);
  const auto samples=samplesOf(cur,K,F,D);
  assert(samples.size()>200);
  // (1) Nothing to fuse with.
  {
    const auto f=farCloudFusion(samples,roi,1280,720,K,D,{},0,100,100*dt,band);
    assert(!f.usable&&f.reason=="NO_HISTORY"&&f.cloud.empty());
  }
  // (2) Two frames total is not yet a fusion: MIN 3.
  {
    std::vector<FarCloudHistoryFrame> h{observation(mask,roi,F,K,99,99*dt,4u)};
    const auto f=farCloudFusion(samples,roi,1280,720,K,D,h,0,100,100*dt,band);
    assert(!f.usable&&f.reason=="TRACK_FRAMES_LOW");
  }
  // (3) A record of this very frame cannot count twice.
  {
    std::vector<FarCloudHistoryFrame> h{observation(mask,roi,F,K,100,100*dt,4u)};
    const auto f=farCloudFusion(samples,roi,1280,720,K,D,h,0,100,100*dt,band);
    assert(!f.usable&&f.reason=="TRACK_DUPLICATE");
  }
  {
    auto repeated=observation(mask,roi,F,K,99,99*dt,4u);
    const auto f=farCloudFusion(samples,roi,1280,720,K,D,{repeated,repeated},0,100,100*dt,band);
    assert(!f.usable&&f.reason=="TRACK_DUPLICATE");
  }
  {
    cv::Mat rectangle(720,1280,CV_8UC1,cv::Scalar(0));
    const cv::Rect area(570,300,120,100);
    rectangle(area).setTo(1);
    TrackReferencePose current_pose,previous_pose;
    current_pose.valid=previous_pose.valid=true;
    current_pose.translation={.04,0.,.06};
    const auto current=farCloudHistoryFrame(rectangle,area,0,100,100*dt,[](int,int){return 2.94f;});
    auto prior=farCloudHistoryFrame(rectangle,area,0,99,99*dt,[](int,int){return 3.f;});
    prior.reference_pose=previous_pose;
    auto prior2=prior;prior2.sequence=98;prior2.stamp_ns=98*dt;
    const auto current_samples=samplesOf(current,K,F,D);
    const b132::PairDepthProjection projection{635.,635.,640.,360.,{}};
    const auto static_pixels=farCloudFusion(current_samples,area,1280,720,K,D,
      {prior2,prior},0,100,100*dt,band);
    assert(!static_pixels.usable&&static_pixels.reason=="TRACK_RESET_MOVED");
    const auto aligned=farCloudFusion(current_samples,area,1280,720,K,D,
      {prior2,prior},0,100,100*dt,band,1600,&current_pose,&projection);
    assert(aligned.usable&&aligned.frames==3&&aligned.offset_max_m<.001);
    assert(std::abs(aligned.cloud.front().z()-2.94)<.001);
    current_pose.valid=false;
    const auto no_motion=farCloudFusion(current_samples,area,1280,720,K,D,
      {prior2,prior},0,100,100*dt,band,1600,&current_pose,&projection);
    assert(!no_motion.usable&&no_motion.reason=="CAMERA_REFERENCE_UNAVAILABLE");
  }
  // (4) Stale: 0.6 s is outside the 0.5 s track window, so it is UNKNOWN, not
  // reused as if it were fresh.
  {
    std::vector<FarCloudHistoryFrame> h{
      observation(mask,roi,F,K,97,100*dt-600000000LL,3u),
      observation(mask,roi,F,K,96,100*dt-633350000LL,2u)};
    const auto f=farCloudFusion(samples,roi,1280,720,K,D,h,0,100,100*dt,band);
    assert(!f.usable&&f.reason=="TRACK_RESET_STALE");
    assert(f.span_ms==0.);
  }
  // (5) Resized / moved box: a different detection, not the same object.
  {
    std::vector<FarCloudHistoryFrame> h{observation(mask,roi,F,K,99,99*dt,4u),
      observation(mask,roi,F,K,98,98*dt,3u)};
    const cv::Rect small(roi.x+roi.width/2,roi.y+roi.height/2,4,4);
    for(auto& e:h)e.box=small;
    const auto f=farCloudFusion(samples,roi,1280,720,K,D,h,0,100,100*dt,band);
    assert(!f.usable&&f.reason=="TRACK_RESET_MASK");
  }
  // (6) A different class is a different object.
  {
    std::vector<FarCloudHistoryFrame> h{
      observation(mask,roi,F,K,99,99*dt,4u,0.,2),
      observation(mask,roi,F,K,98,98*dt,3u,0.,2)};
    const auto f=farCloudFusion(samples,roi,1280,720,K,D,h,0,100,100*dt,band);
    assert(!f.usable&&f.reason=="NO_HISTORY");
  }
  // (7) A mask that no longer covers the same pixels cannot contribute.
  {
    cv::Mat other=cv::Mat::zeros(720,1280,CV_8UC1);
    cv::rectangle(other,cv::Rect(20,20,60,60),cv::Scalar(1),cv::FILLED);
    std::vector<FarCloudHistoryFrame> h{
      observation(other,roi,F,K,99,99*dt,4u),observation(other,roi,F,K,98,98*dt,3u)};
    const auto f=farCloudFusion(samples,roi,1280,720,K,D,h,0,100,100*dt,band);
    assert(!f.usable&&f.reason=="TRACK_RESET_MASK");
  }
  // (8) Three recent co-located frames of the same detection: fused, with the
  // numbers a human needs to audit which frames were used and from when.
  {
    std::vector<FarCloudHistoryFrame> h{observation(mask,roi,F,K,99,99*dt,4u),
      observation(mask,roi,F,K,98,98*dt,3u)};
    const auto f=farCloudFusion(samples,roi,1280,720,K,D,h,0,100,100*dt,band);
    assert(f.usable&&f.reason=="OK_MULTI_FRAME");
    assert(f.frames==3&&f.fused_points>200);
    assert(std::abs(f.span_ms-66.7)<.2);
    assert(f.sequences=="98,99");
    assert(f.agreement_min>.95&&f.agreement_mean>.95);
    assert(f.tolerance_m==band);            // one band, documented
    assert(f.offset_max_m<f.tolerance_m);
    // One fused point per pixel: fusion never densifies the cloud.
    assert(f.cloud.size()<=f.fused_points);
  }
  std::cout<<"PASS far cloud track rules: duplicate/stale/mask/class/frames all distinct\n";
}
// --- Fusion is a noise average of the same pixels, not a new measurement ----
static void testFusionIsAPerPixelTrimmedMean(){
  const cv::Mat K=kMatrix(),D=cv::Mat::zeros(1,5,CV_64F);
  const Eigen::Vector3d centre(.30,.15,3.05);
  const FaceFrame F(.35,centre,10.);
  cv::Rect roi;const cv::Mat mask=maskFor(.35,centre,10.,&roi);
  const double band=std::clamp(.0032*3.05*3.05,.010,.024);
  const int64_t dt=33350000LL;
  const auto cur=observation(mask,roi,F,K,100,100*dt,5u);
  const auto samples=samplesOf(cur,K,F,D);
  // Two history frames, one biased +0.20 m (a gross outlier): the trimmed mean
  // of three samples is their median, so the outlier is rejected, not averaged.
  std::vector<FarCloudHistoryFrame> h{observation(mask,roi,F,K,99,99*dt,4u),
    observation(mask,roi,F,K,98,98*dt,3u,0.20)};
  // The movement test must refuse this outright: a 200 mm shift is not noise.
  const auto moved=farCloudFusion(samples,roi,1280,720,K,D,h,0,100,100*dt,band);
  assert(!moved.usable&&moved.reason=="TRACK_RESET_MOVED");
  assert(moved.offset_max_m>moved.tolerance_m);
  // A genuine 10 mm bias inside the band is accepted and reported.
  std::vector<FarCloudHistoryFrame> h2{observation(mask,roi,F,K,99,99*dt,4u,0.010),
    observation(mask,roi,F,K,98,98*dt,3u,0.010)};
  const auto small=farCloudFusion(samples,roi,1280,720,K,D,h2,0,100,100*dt,band);
  assert(small.usable);
  assert(small.offset_max_m>0.&&small.offset_max_m<small.tolerance_m);
  // The fused depth of every point is closer to the true plane than the single
  // frame's: the truth of a point is the plane depth along its own ray, so it is
  // recovered from the point itself and needs no index alignment.
  const auto error_of=[&](const Eigen::Vector3d& p){
    const double zt=boxDepth(F,K,(p.x()/p.z()*K.at<double>(0,0))+K.at<double>(0,2),
      (p.y()/p.z()*K.at<double>(1,1))+K.at<double>(1,2));
    return zt>0.?std::abs(p.z()-zt):0.;
  };
  double err_single=0.,err_fused=0.;
  size_t n=0,m=0;
  for(const auto& s:samples){err_single+=error_of(s.point);++n;}
  for(const auto& p:small.cloud){err_fused+=error_of(p);++m;}
  assert(n>200&&m>200);
  assert(err_fused/m<err_single/n);
  assert(err_fused/m<.030);      // averaged down from sigma = 30 mm
  std::cout<<"PASS far cloud fusion is a per-pixel trimmed mean: mean |z-truth| "
    <<1000.*err_single/n<<" mm single -> "<<1000.*err_fused/m<<" mm fused (sigma 30 mm)\n";
}
// --- End to end: the unchanged verifier on a denoised cloud ---------------
// sigma = 30 mm at 3.05 m is larger than the 24 mm band the CAD shell and the
// side bins are derived from, which is why the recorded single frames fail
// CLOUD_COVERAGE / SIDE_SUPPORT. The same gates must accept the fused cloud.
static void testUnchangedGatesAcceptTheFusedCloud(){
  const cv::Mat K=kMatrix(),D=cv::Mat::zeros(1,5,CV_64F);
  const Eigen::Vector3d centre(.30,.15,3.05);
  const FaceFrame F(.35,centre,25.);
  cv::Rect roi;const cv::Mat mask=maskFor(.35,centre,25.,&roi);
  const double band=std::clamp(.0032*3.05*3.05,.010,.024);
  const int64_t dt=33350000LL;
  // The current frame's own cloud, as the pipeline builds it.
  const auto cur=observation(mask,roi,F,K,100,100*dt,5u);
  const auto samples=samplesOf(cur,K,F,D);
  const auto cloud=physicalCloud(samples);
  const auto single=previewFarMaskCube(cloud,mask,K,D,roi,false,nullptr);
  // No fusion supplied: exactly the pre-existing verdict, and no fusion fields.
  std::cout<<"  single: reason="<<single.reason<<" 350="<<single.base_reason
    <<" sil350="<<single.silhouette_base_reason<<" sil_edge="<<single.silhouette_edge_m
    <<" quad="<<single.quad_reason<<" rms="<<single.rms_m<<" band="<<single.band_m<<"\n";
  assert(single.cloud_evidence=="SINGLE");
  assert(single.fusion_reason=="NOT_ATTEMPTED");
  assert(single.single_base_reason=="--");
  assert(single.fused_frames==0);
  std::vector<FarCloudHistoryFrame> h{observation(mask,roi,F,K,99,99*dt,4u),
    observation(mask,roi,F,K,98,98*dt,3u),observation(mask,roi,F,K,97,97*dt,2u)};
  const auto fusion=farCloudFusion(samples,roi,1280,720,K,D,h,0,100,100*dt,band);
  assert(fusion.usable);
  // The same call with the fusion: the single-frame verdict stays on record.
  const auto fused=previewFarMaskCube(cloud,mask,K,D,roi,false,nullptr,&fusion);
  std::cout<<"  fused: reason="<<fused.reason<<" 350="<<fused.base_reason
    <<" fused_350="<<fused.fused_base_reason<<" cov="<<fused.fused_coverage
    <<" evidence="<<fused.cloud_evidence<<" sil_edge="<<fused.silhouette_edge_m
    <<" fused_pts="<<fused.fused_points<<" offset_mm="<<1000.*fused.fused_offset_m<<"\n";
  assert(fused.base_reason==single.base_reason||fused.base_reason=="OK_MULTI_FRAME");
  assert(fused.top_reason==single.top_reason);           // never a new 200 layer
  assert(fused.quad_reason==single.quad_reason);
  // A fusion is only used where the single-frame refusal was a CLOUD verdict;
  // the outline verdicts (EDGE_LENGTH, ORTHO, ...) are untouched.
  assert(fused.cloud_evidence=="MULTI_FRAME");
  assert(single.base_reason=="PLANE_SUPPORT_LOW"||single.base_reason=="CLOUD_COVERAGE"||
    single.base_reason=="MASK_DOMINANCE"||single.base_reason=="INTERIOR_SUPPORT"||
    single.base_reason=="SIDE_SUPPORT"||single.base_reason=="CORNER_SUPPORT"||
    single.base_reason=="CAD_FIT");
  // The single-frame refusal stays on record next to the upgraded verdict.
  assert(fused.single_base_reason==single.base_reason);
  assert(fused.reason=="OK");
  assert(fused.cube&&std::abs(fused.cube->edge-.35)<.001);
  assert(!fused.cube->inferred);
  // A measured cube from a denoised cloud, never a CAD size and never inferred.
  assert(fused.cube->size_status==CadSizeStatus::NOT_MEASURED);
  assert(fused.fusion_reason=="OK_MULTI_FRAME");
  assert(fused.fused_frames==4);
  assert(fused.fused_sequences=="97,98,99");
  assert(fused.fused_span_ms>99.&&fused.fused_span_ms<101.);
  // The denoised cloud is what cleared the gates, and its own verdict is kept.
  assert(fused.fused_coverage>=.78);
  assert(fused.fused_base_reason=="OK"||fused.fused_base_reason=="OK_SILHOUETTE_SQUARE");
  // Without the fusion the identical inputs refuse: the evidence is the cloud.
  assert(!single.cube);
  std::cout<<"PASS unchanged gates on the fused cloud: single far_mask_350="
    <<single.base_reason<<" -> "<<fused.base_reason
    <<" coverage="<<fused.fused_coverage<<" frames="<<fused.fused_frames<<"\n";
}
// --- A 0.20 token is never promoted to a 350 base by better evidence ------
static void testATokenStaysAToken(){
  const cv::Mat K=kMatrix(),D=cv::Mat::zeros(1,5,CV_64F);
  const Eigen::Vector3d centre(.30,.15,3.05);
  const FaceFrame F(.20,centre,25.);
  cv::Rect roi;const cv::Mat mask=maskFor(.20,centre,25.,&roi);
  const double band=std::clamp(.0032*3.05*3.05,.010,.024);
  const int64_t dt=33350000LL;
  const auto cur=observation(mask,roi,F,K,100,100*dt,5u);
  const auto samples=samplesOf(cur,K,F,D);
  const auto cloud=physicalCloud(samples);
  std::vector<FarCloudHistoryFrame> h{observation(mask,roi,F,K,99,99*dt,4u),
    observation(mask,roi,F,K,98,98*dt,3u),observation(mask,roi,F,K,97,97*dt,2u)};
  const auto fusion=farCloudFusion(samples,roi,1280,720,K,D,h,0,100,100*dt,band);
  const auto r=previewFarMaskCube(cloud,mask,K,D,roi,false,nullptr,&fusion);
  // Whatever happens, a 350 base is never claimed for a 0.20 object.
  if(r.cube)assert(std::abs(r.cube->edge-.20)<.02);
  assert(r.base_reason!="OK"&&r.base_reason!="OK_MULTI_FRAME");
  assert(r.cloud_evidence=="SINGLE");
  assert(!(r.cube&&r.cube->edge>.25));
  // Even a fused cloud that LOOKS like a 0.35 face must not turn this 0.20
  // object into a 350 base: the mask still measures its own silhouette.
  FarCloudFusion huge;
  huge.usable=true;huge.reason="OK_MULTI_FRAME";huge.frames=5;huge.fused_points=625;
  huge.sequences="96,97,98,99";huge.span_ms=133.4;
  const FaceFrame big(.35,centre,25.);
  for(int i=0;i<25;++i)for(int j=0;j<25;++j)
    huge.cloud.push_back(centre+big.ux*(-.175+.35*i/24.)+big.uy*(-.175+.35*j/24.));
  const auto forced=previewFarMaskCube(cloud,mask,K,D,roi,false,nullptr,&huge);
  assert(forced.cloud_evidence=="SINGLE");
  assert(forced.base_reason!="OK"&&forced.base_reason!="OK_MULTI_FRAME");
  assert(!(forced.cube&&forced.cube->edge>.25));
  std::cout<<"PASS a 0.20 token is never a 350 base: far_mask_350="<<r.base_reason
    <<" evidence="<<r.cloud_evidence<<" (a 0.35-looking fused cloud: "
    <<forced.base_reason<<")\n";
}
int main(){
  testHistoryFrameLattice();
  testTrackRules();
  testFusionIsAPerPixelTrimmedMean();
  testUnchangedGatesAcceptTheFusedCloud();
  testATokenStaysAToken();
  std::cout<<"PASS b132 far cloud fusion\n";
  return 0;
}
