#pragma once
// Multi-frame cloud support for the far-mask CAD verifier (b132).
//
// MEASURED PROBLEM (docs/b132_far_cloud_multiframe.md): at 2.6-3.1 m the far
// mask cloud of a 350 mm block is a single front face whose per-pixel depth
// noise has sigma = 24-40 mm, while the shared range-noise band saturates at
// 24 mm (clamp(.0032 z^2,.010,.024)). The 0.78 CAD shell coverage and the 4-of-5
// side-bin support are therefore measuring the sensor's noise, not the
// geometry: the residual histogram of frame_878/0 is unimodal over -140..+60 mm
// with no second-surface mode, so a multi-surface reading of the rejected
// points would be a fit to noise. The observations ARE independent across
// consecutive frames (33.35 ms apart, static rig and static tower), so the
// honest way to give the unchanged gates more evidence is to reduce the noise
// of the very same pixels instead of touching a single threshold.
//
// This file only builds that denoised cloud and the track rules that decide
// whether the pixels really are the same object. Every acceptance threshold
// stays where it is: previewFrontQuadCube / fitLocalCube / the 0.78 shell and
// the 4-of-5 side bins are re-run unchanged on the fused cloud.
#include <nvwa_common/physical_preview.hpp>
#include <nvwa_common/range_noise.hpp>
#include <nvwa_common/b132_pair_depth.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace nvwa {
// One earlier observation of the same detection: every eroded-mask pixel of
// that frame at a bounded lattice, with that frame's own depth. A pixel is
// fused at one current raster location, using camera motion when supplied.
struct FarCloudHistoryFrame {
  int class_id=-1,sequence=-1;
  int64_t stamp_ns=0;
  cv::Rect box;
  int width=0,height=0;
  std::vector<uint32_t> pixel;   // y*width+x, strictly increasing
  std::vector<float> depth;      // metres, same order
  TrackReferencePose reference_pose;
};
// Track rules. A frame older than 0.5 s, or from a different position of the
// same object, is not the same observation. The recorded captures are 33.35 ms
// apart inside one 5-frame group, so 0.5 s spans ~15 frames: far beyond any
// group, far below any plausible manual move. Four history frames plus the
// current one is the smallest set that still gives a robust trimmed mean.
constexpr int64_t farCloudMaxAgeNs=500000000LL;
constexpr size_t farCloudMaxFrames=4;
constexpr size_t farCloudMinFrames=3;
constexpr size_t farCloudHistoryPixelCap=24000;
constexpr double farCloudBoxIouFloor=.5;
// Agreement of the current sample pixels with one earlier frame: below half,
// that frame is not looking at the same detection any more.
constexpr double farCloudPixelAgreementFloor=.5;
// The movement test is a MEDIAN over the shared pixels of one frame's depth
// minus the other frames' mean. Measured on the recorded static 5-frame groups
// (5 sessions): the per-frame median offset is 0-22 mm while the mean offset is
// 4-83 mm, i.e. the mean is dominated by a minority of stereo flying pixels and
// would refuse every static tower. One depth band (24 mm at 3 m) therefore
// separates the recorded static groups from a displaced block, and the
// remaining protection is structural: a tower that moved by more than the band
// splits the fused cloud into two modes and fails the unchanged plane-coverage
// and shell gates by itself.
constexpr double farCloudMoveFractionOfBand=1.;

inline double farCloudBoxIou(const cv::Rect& a,const cv::Rect& b){
  const cv::Rect i=a&b;
  const double inter=double(i.area()),uni=double(a.area())+double(b.area())-inter;
  return uni>0.?inter/uni:0.;
}
// Build the history record of one mask in one frame. The same eroded-mask
// rule as the sampler is used, at the densest lattice whose pixel count stays
// inside the cap, so a far mask (~8 k pixels at 1280x720) is stored unthinned
// and every current sample pixel can be found again by exact pixel identity.
template<class DepthAt>
inline FarCloudHistoryFrame farCloudHistoryFrame(const cv::Mat& mask,
    const cv::Rect& box,int class_id,int sequence,int64_t stamp_ns,DepthAt depth_at,
    size_t pixel_cap=farCloudHistoryPixelCap){
  FarCloudHistoryFrame out;
  out.class_id=class_id;out.sequence=sequence;out.stamp_ns=stamp_ns;out.box=box;
  if(mask.empty()||mask.type()!=CV_8UC1||mask.cols<3||mask.rows<3)return out;
  out.width=mask.cols;out.height=mask.rows;
  const int x0=std::max(1,box.x),y0=std::max(1,box.y);
  const int x1=std::min(mask.cols-1,box.x+box.width),y1=std::min(mask.rows-1,box.y+box.height);
  if(x1<=x0||y1<=y0)return out;
  const double area=double(x1-x0)*double(y1-y0);
  const int stride=std::max(1,int(std::ceil(std::sqrt(area/double(std::max<size_t>(1,pixel_cap))))));
  out.pixel.reserve(size_t(area/(stride*stride)));
  out.depth.reserve(size_t(area/(stride*stride)));
  for(int y=y0;y<y1;y+=stride){
    const uint8_t* row=mask.ptr<uint8_t>(y);
    for(int x=x0;x<x1;x+=stride){
      if(!row[x])continue;
      if(!(row[x-1]&&row[x+1]&&mask.ptr<uint8_t>(y-1)[x]&&mask.ptr<uint8_t>(y+1)[x]))continue;
      const float v=depth_at(x,y);
      if(!(v>.15f&&v<4.f))continue;
      out.pixel.push_back(uint32_t(size_t(y)*size_t(out.width)+size_t(x)));
      out.depth.push_back(v);
    }
  }
  return out;
}
struct FarCloudFusion {
  bool usable=false;
  // OK_MULTI_FRAME, or the refusal: NO_HISTORY / TRACK_RESET_STALE /
  // TRACK_RESET_MASK / TRACK_RESET_MOVED / TRACK_DUPLICATE / TRACK_FRAMES_LOW /
  // FUSED_POINT_COUNT / POINT_COUNT.
  std::string reason="NOT_ATTEMPTED";
  // One point per fused pixel, at the CURRENT frame's sample pixels.
  std::vector<Eigen::Vector3d> cloud;
  std::string sequences="--";
  int frames=0;
  size_t current_points=0,fused_points=0;
  double span_ms=0.,offset_max_m=0.,offset_mean_max_m=0.,agreement_min=0.,agreement_mean=0.;
  double band_m=0.,tolerance_m=0.;
};
// Fuse at current sample pixels. The live B132 caller supplies acquisition
// poses; the null default is the static-rig replay API.
// `box` is the current detection's pixel box, `band_m` the depth band the
// caller's gates use, `width`/`height` the current frame size.
inline FarCloudFusion farCloudFusion(const std::vector<PhysicalSample>& current,
    const cv::Rect& box,int width,int height,const cv::Mat& K,const cv::Mat& D,
    const std::vector<FarCloudHistoryFrame>& history,int class_id,int sequence,
    int64_t stamp_ns,double band_m,size_t fused_cap=1600,
    const TrackReferencePose* capture_pose=nullptr,const b132::PairDepthProjection* camera=nullptr){
  FarCloudFusion out;
  out.current_points=current.size();
  out.band_m=band_m;
  out.tolerance_m=band_m*farCloudMoveFractionOfBand;
  if(current.size()<80){out.reason="POINT_COUNT";return out;}
  if(capture_pose&&(!capture_pose->usable()||!camera)){
    out.reason="CAMERA_REFERENCE_UNAVAILABLE";return out;
  }
  if(history.empty()){out.reason="NO_HISTORY";return out;}
  // 1. Which earlier frames are a distinct, recent, co-located observation of
  //    this detection? Newest first.
  std::vector<const FarCloudHistoryFrame*> selected;
  bool stale_seen=false,mask_seen=false,duplicate_seen=false,motion_seen=false;
  // Count at most one observation from each acquisition. Two compatible
  // masks in the same frame make its identity ambiguous.
  std::vector<int> visited_sequences;
  for(auto it=history.rbegin();it!=history.rend();++it){
    const auto& h=*it;
    if(h.class_id!=class_id)continue;
    if(h.width!=width||h.height!=height)continue;
    if(h.sequence>=sequence){if(h.sequence==sequence)duplicate_seen=true;continue;}
    if(h.stamp_ns<=0||stamp_ns<=h.stamp_ns)continue;
    if(stamp_ns-h.stamp_ns>farCloudMaxAgeNs){stale_seen=true;continue;}
    if(farCloudBoxIou(box,h.box)<farCloudBoxIouFloor){mask_seen=true;continue;}
    // A record with no usable pixel of this detection carries no evidence that
    // the mask still covers the object.
    if(h.pixel.empty()||h.pixel.size()!=h.depth.size()){mask_seen=true;continue;}
    if(std::find(visited_sequences.begin(),visited_sequences.end(),h.sequence)!=visited_sequences.end())continue;
    visited_sequences.push_back(h.sequence);
    const auto same_acquisition=[&](const FarCloudHistoryFrame& other){
      return &other!=&h&&other.sequence==h.sequence&&other.class_id==class_id&&
        other.width==width&&other.height==height&&!other.pixel.empty()&&
        farCloudBoxIou(box,other.box)>=farCloudBoxIouFloor;
    };
    if(std::any_of(history.begin(),history.end(),same_acquisition)){duplicate_seen=true;continue;}
    if(capture_pose&&!b132::pairDepthMotionBounded(*capture_pose,h.reference_pose)){
      motion_seen=true;continue;
    }
    selected.push_back(&h);
    if(selected.size()>=farCloudMaxFrames)break;
  }
  if(selected.empty()){
    out.reason=motion_seen?"CAMERA_MOTION_UNAVAILABLE":stale_seen?"TRACK_RESET_STALE":mask_seen?"TRACK_RESET_MASK":
      duplicate_seen?"TRACK_DUPLICATE":"NO_HISTORY";
    return out;
  }
  if(selected.size()+1<farCloudMinFrames){out.reason="TRACK_FRAMES_LOW";return out;}
  // 2. Per-frame agreement: the fraction of the CURRENT sample pixels that this
  //    earlier frame also sees inside its own mask with a valid depth. A frame
  //    that lost the object (or is looking at a neighbour) is dropped.
  const auto lookup=[](const FarCloudHistoryFrame& h,uint32_t key,float* z){
    const auto it=std::lower_bound(h.pixel.begin(),h.pixel.end(),key);
    if(it==h.pixel.end()||*it!=key)return false;
    *z=h.depth[size_t(it-h.pixel.begin())];
    return true;
  };
  std::vector<const FarCloudHistoryFrame*> kept;
  std::vector<std::vector<double>> measured;
  double agreement_min=1.,agreement_sum=0.;
  for(const auto* h:selected){
    const bool reproject=capture_pose&&!b132::pairDepthCameraStationary(*capture_pose,h->reference_pose);
    const auto native_depth=[&](int x,int y){
      float z=0.f;
      return lookup(*h,uint32_t(size_t(y)*width+x),&z)?double(z):0.;
    };
    std::vector<double> samples;
    samples.reserve(current.size());
    size_t hits=0;
    for(const auto& s:current){
      const auto& p=s.point;
      const double z=reproject?b132::reprojectSurfaceDepth({p.x(),p.y(),p.z()},s.pixel.x,s.pixel.y,
        width,height,*camera,*capture_pose,h->reference_pose,native_depth):native_depth(s.pixel.x,s.pixel.y);
      samples.push_back(z);
      hits+=z>.15&&z<4.;
    }
    const double agreement=double(hits)/double(current.size());
    if(agreement<farCloudPixelAgreementFloor)continue;
    kept.push_back(h);
    measured.push_back(std::move(samples));
    agreement_min=std::min(agreement_min,agreement);
    agreement_sum+=agreement;
  }
  if(kept.empty()){out.reason="TRACK_RESET_MASK";return out;}
  if(kept.size()+1<farCloudMinFrames){out.reason="TRACK_FRAMES_LOW";return out;}
  out.frames=int(kept.size())+1;
  out.agreement_min=agreement_min;
  out.agreement_mean=agreement_sum/double(kept.size());
  int64_t oldest=stamp_ns;
  for(const auto* h:kept){
    oldest=std::min(oldest,h->stamp_ns);
    if(out.sequences=="--")out.sequences=std::to_string(h->sequence);
    else out.sequences+=","+std::to_string(h->sequence);
  }
  out.span_ms=double(stamp_ns-oldest)/1e6;
  // 3. Per-pixel fusion: the trimmed mean of the samples of one pixel (drop
  //    one extreme at each end; n=3 is its median). One fused sample per pixel.
  std::vector<double> move_sum(kept.size(),0.);
  std::vector<size_t> move_n(kept.size(),0);
  std::vector<std::vector<double>> move_offsets(kept.size());
  std::vector<Eigen::Vector3d> points;
  points.reserve(current.size());
  std::vector<cv::Point> pixels;
  pixels.reserve(current.size());
  for(size_t i=0;i<current.size();++i){
    // One sample per contributing frame: frame id -1 is the current frame.
    double zs[farCloudMaxFrames+1+1];
    int ids[farCloudMaxFrames+1+1];
    int n=1;
    zs[0]=current[i].point.z();ids[0]=-1;
    for(size_t j=0;j<kept.size();++j){
      const double z=measured[j][i];
      if(!(z>.15&&z<4.))continue;
      zs[n]=z;ids[n]=int(j);++n;
    }
    if(n<int(farCloudMinFrames))continue;
    // Movement: leave-one-out offset of every contributing frame over the
    // pixels where that frame is present together with at least one other.
    // The median of these offsets is the robust statistic (see the tolerance).
    for(int a=0;a<n;++a){
      if(ids[a]<0)continue;
      double others=0.;int c=0;
      for(int b=0;b<n;++b)if(b!=a){others+=zs[b];++c;}
      if(c<1)continue;
      move_offsets[size_t(ids[a])].push_back(zs[a]-others/double(c));
      move_sum[size_t(ids[a])]+=zs[a]-others/double(c);
      ++move_n[size_t(ids[a])];
    }
    std::sort(zs,zs+n);
    const int lo=n>=3?1:0,hi=n>=3?n-1:n;
    double sum=0.;
    for(int k=lo;k<hi;++k)sum+=zs[k];
    const double fused=sum/double(hi-lo);
    if(!(fused>.15&&fused<4.))continue;
    points.emplace_back(0.,0.,fused);
    pixels.push_back(current[i].pixel);
  }
  out.fused_points=points.size();
  if(points.size()<80){out.reason="FUSED_POINT_COUNT";return out;}
  // 4. Movement gate: a tower that moved or was resized between frames cannot
  //    be the same observation, and its fused surface is a smear.
  double offset_mean_max=0.;
  for(size_t j=0;j<kept.size();++j){
    auto& o=move_offsets[j];
    if(o.empty())continue;
    std::nth_element(o.begin(),o.begin()+o.size()/2,o.end());
    out.offset_max_m=std::max(out.offset_max_m,std::abs(o[o.size()/2]));
    if(move_n[j])offset_mean_max=std::max(offset_mean_max,
      std::abs(move_sum[j]/double(move_n[j])));
  }
  out.offset_mean_max_m=offset_mean_max;
  if(!std::isfinite(out.offset_max_m)){out.reason="TRACK_RESET_MOVED";return out;}
  if(out.offset_max_m>out.tolerance_m){out.reason="TRACK_RESET_MOVED";return out;}
  // 5. Undistort exactly like the sampler, then scale by the fused depth.
  if(points.size()>fused_cap){
    std::vector<Eigen::Vector3d> sub;std::vector<cv::Point> px;
    for(size_t i=0;i<fused_cap;++i){
      const size_t j=i*points.size()/fused_cap;
      sub.push_back(points[j]);px.push_back(pixels[j]);
    }
    points.swap(sub);pixels.swap(px);
  }
  std::vector<cv::Point2d> uv,norm;
  uv.reserve(pixels.size());
  for(const auto& p:pixels)uv.emplace_back(p.x,p.y);
  cv::undistortPoints(uv,norm,K,D);
  out.cloud.reserve(points.size());
  for(size_t i=0;i<norm.size();++i){
    if(!std::isfinite(norm[i].x)||!std::isfinite(norm[i].y))continue;
    const double z=points[i].z();
    out.cloud.emplace_back(norm[i].x*z,norm[i].y*z,z);
  }
  if(out.cloud.size()<80){out.reason="FUSED_POINT_COUNT";return out;}
  out.usable=true;
  out.reason="OK_MULTI_FRAME";
  return out;
}
} // namespace nvwa
