#include <nvwa_common/preview_front_face.hpp>
#include <nvwa_common/physical_preview.hpp>
#include <nvwa_common/yolo_seg_decode.hpp>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <iostream>
#include <cstring>
#include <stdexcept>
#include <algorithm>
#include <map>
using namespace nvwa;
// Standalone replay of the far-mask (edge .35/.20) verifier on saved native
// RGB-D frames. No model inference, no camera. Only the far-mask path is
// exercised, because b132_pair_replay does not reach previewFarMaskCube.
// Usage: nvwa_b132_far_mask_replay frame_*/
// The derived-top evidence columns are probed through a detection trait so the
// same harness source also compiles against the pre-EDGE_LENGTH headers, which
// is what makes the before/after regression a real per-column diff of the same
// input.
// Frames are fed in sequence order per capture session and the multi-frame
// cloud history is maintained with the same staleness / association rules the
// node uses (far_cloud_fusion.hpp). Every FARMASK line also carries the
// single-frame verdict it was computed from, so the pre-existing per-column
// verdicts stay diffable.
namespace {
template<class T,class=void> struct HasTopSilhouette:std::false_type{};
template<class T> struct HasTopSilhouette<T,std::void_t<
  decltype(std::declval<const T&>().top_from_base_silhouette_px)>>:std::true_type{};
// Additive evidence for the derived 0.20-from-base path. Never a verified cube.
template<class T> inline std::string topFromBaseExtra(const T& r){
  if constexpr(HasTopSilhouette<T>::value)
    return " top_trigger="+r.top_from_base_trigger+
      " top_residual_px="+cv::format("%.2f",r.top_from_base_silhouette_px)+
      " top_tolerance_px="+cv::format("%.2f",r.top_from_base_tolerance_px)+
      " top_hypothesis="+r.top_from_base_hypothesis;
  else return "";
}
// Additive evidence for the base->top vertical axis choice (baseTopPlane).
// Trait-probed so the same harness source still compiles against headers that
// predate the axis fix, which keeps the before/after diff a real per-column
// comparison of the same input.
template<class T,class=void> struct HasUpAxis:std::false_type{};
template<class T> struct HasUpAxis<T,std::void_t<
  decltype(std::declval<const T&>().top_from_base_up_axis)>>:std::true_type{};
template<class T> inline std::string axisExtra(const T& r){
  if constexpr(HasUpAxis<T>::value)
    return r.top_from_base_up_axis<0?" up_axis=--":
      " up_axis="+std::to_string(r.top_from_base_up_axis)+
      " up="+cv::format("(%.3f,%.3f,%.3f)",r.top_from_base_up.x(),
        r.top_from_base_up.y(),r.top_from_base_up.z())+
      " up_alignment="+cv::format("%.4f",r.top_from_base_up_alignment)+
      " up_runner_up="+cv::format("%.4f",r.top_from_base_up_runner_up)+
      // The refused attempt's own numbers: a verdict that cannot be audited is
      // not evidence, so the measured footprint, height, shell coverage and
      // slab support are printed whether the derivation was accepted or not.
      " top_coverage="+cv::format("%.3f",r.top_from_base_coverage)+
      " top_slab_support="+cv::format("%.3f",r.top_from_base_support)+
      " top_points="+std::to_string(r.top_from_base_points)+
      " top_in_slab="+std::to_string(r.top_from_base_in_slab)+
      " top_a_m="+cv::format("%.3f,%.3f",r.top_from_base_a_min_m,r.top_from_base_a_max_m)+
      " top_b_m="+cv::format("%.3f,%.3f",r.top_from_base_b_min_m,r.top_from_base_b_max_m)+
      " top_overhang_m="+cv::format("%.3f",r.top_from_base_overhang_m)+
      " top_hyp_a="+cv::format("%.3f",r.top_from_base_hypothesis_a_m)+
      " top_hyp_b="+cv::format("%.3f",r.top_from_base_hypothesis_b_m);
  else return "";
}
// Additive evidence for the silhouette-square face measurement. Separate trait
// so the same source still compiles against headers without it.
template<class T,class=void> struct HasSilhouette:std::false_type{};
template<class T> struct HasSilhouette<T,std::void_t<
  decltype(std::declval<const T&>().silhouette_reason)>>:std::true_type{};
template<class T> inline std::string silhouetteExtra(const T& r){
  if constexpr(HasSilhouette<T>::value)
    return " sil="+r.silhouette_reason+
      " sil_iou="+cv::format("%.4f",r.silhouette_iou)+
      " sil_floor="+cv::format("%.4f",r.silhouette_iou_floor)+
      " sil_edge="+cv::format("%.4f",r.silhouette_edge_m)+
      " sil_350="+r.silhouette_base_reason+" sil_200="+r.silhouette_top_reason+
      " mask_quad_350="+r.mask_quad_base_reason+" mask_quad_200="+r.mask_quad_top_reason;
  else return "";
}
// Additive evidence for the visibility-aware derivation: the CAD 0.20 token
// compared against the part of its shell the camera can actually see. Separate
// trait so the same source still compiles against headers without it, which is
// what makes the before/after diff a real per-column comparison of one input.
template<class T,class=void> struct HasVisibleShell:std::false_type{};
template<class T> struct HasVisibleShell<T,std::void_t<
  decltype(std::declval<const T&>().top_from_base_visible_reason)>>:std::true_type{};
template<class T> inline std::string visibleExtra(const T& r){
  if constexpr(HasVisibleShell<T>::value)
    return " vis_reason="+r.top_from_base_visible_reason+
      " vis_hypothesis="+r.top_from_base_visible_hypothesis+
      " vis_a_m="+cv::format("%.3f",r.top_from_base_visible_a_m)+
      " vis_b_m="+cv::format("%.3f",r.top_from_base_visible_b_m)+
      " vis_visible_fraction="+cv::format("%.3f",r.top_from_base_visible_fraction)+
      " vis_covered="+cv::format("%.3f",r.top_from_base_visible_covered)+
      " vis_coverage="+cv::format("%.3f",r.top_from_base_visible_coverage)+
      " vis_on_shell="+std::to_string(r.top_from_base_visible_on_shell)+
      ":"+std::to_string(r.top_from_base_visible_points)+
      " vis_iou="+cv::format("%.3f",r.top_from_base_visible_iou)+
      " vis_residual_px="+cv::format("%.2f",r.top_from_base_visible_residual_px)+
      " vis_tolerance_px="+cv::format("%.2f",r.top_from_base_visible_tolerance_px)+
      " vis_expected_px="+cv::format("%.0f",r.top_from_base_visible_expected_px)+
      " vis_observed_px="+cv::format("%.0f",r.top_from_base_visible_observed_px)+
      " vis_occlusion_m="+cv::format("%.3f",r.top_from_base_visible_occlusion_m)+
      " vis_strip_m="+cv::format("%.3f,%.3f",r.top_from_base_visible_strip_bottom_m,
        r.top_from_base_visible_strip_top_m)+
      " vis_width_m="+cv::format("%.3f",r.top_from_base_visible_width_m)+
      " vis_depth_m="+cv::format("%.3f",r.top_from_base_visible_depth_m)+
      " vis_mask_on_base="+cv::format("%.3f",r.top_from_base_visible_mask_on_base)+
      " vis_trace="+r.top_from_base_visible_trace;
  else return "";
}
// Additive evidence for the multi-frame cloud support. Separate trait so the
// same source still compiles against headers without it.
template<class T,class=void> struct HasFusion:std::false_type{};
template<class T> struct HasFusion<T,std::void_t<
  decltype(std::declval<const T&>().cloud_evidence)>>:std::true_type{};
template<class T> inline std::string fusionExtra(const T& r){
  if constexpr(HasFusion<T>::value)
    return " cloud_evidence="+r.cloud_evidence+
      " fusion="+r.fusion_reason+
      " fused_frames="+std::to_string(r.fused_frames)+
      " fused_pts="+std::to_string(r.fused_points)+
      " fused_span_ms="+cv::format("%.1f",r.fused_span_ms)+
      " fused_offset_mm="+cv::format("%.2f",1000.*r.fused_offset_m)+
      " fused_agreement="+cv::format("%.3f",r.fused_agreement)+
      " fused_seqs="+r.fused_sequences+
      " fused_350="+r.fused_base_reason+
      " fused_cov="+cv::format("%.3f",r.fused_coverage)+
      " single_350_superseded="+r.single_base_reason;
  else return "";
}
inline const char* cubeName(const FarMaskCubeResult& r){
  return r.cube?(r.cube->edge<.25?"TOP200":"BASE350"):"NONE";
}
struct ReplayFrame {
  std::string path,session;
  int sequence=-1;
  int64_t stamp_ns=0;
  int width=0,height=0,depth_width=0,depth_height=0,depth_step=0,frame_number=-1;
  std::string rgb_encoding,depth_encoding;
  cv::Mat K=cv::Mat::zeros(3,3,CV_64F),D=cv::Mat::zeros(1,5,CV_64F);
  bool calibrated=false;
  std::vector<SegInstance> masks;
  std::vector<uint8_t> depth_bytes;
};
} // namespace
int main(int argc,char**argv){try{
  if(argc<2)throw std::runtime_error("Pass captured frame directories");
  // Group the captures by session and feed them in sequence order: multi-frame
  // evidence is only defined along one track of one session.
  std::map<std::string,std::vector<std::string>> sessions;
  for(int f=1;f<argc;++f){
    std::string path=argv[f];
    std::string session=path,key=path;
    const size_t marker=path.find("nvwa_b132_debug_");
    if(marker!=std::string::npos){
      const size_t slash=path.find('/',marker);
      session=path.substr(marker,slash==std::string::npos?std::string::npos:slash-marker);
    }
    const size_t fpos=path.rfind("frame_");
    if(fpos!=std::string::npos){
      const std::string tail=path.substr(fpos+6);
      key=std::string(8-std::min<size_t>(8,tail.size()),'0')+tail;
    }
    sessions[session].push_back(path);
  }
  for(auto& entry:sessions)std::sort(entry.second.begin(),entry.second.end(),
    [](const std::string& a,const std::string& b){
      const auto num=[](const std::string& p){
        const size_t at=p.rfind("frame_");
        return at==std::string::npos?std::string():p.substr(at+6);
      };
      const std::string na=num(a),nb=num(b);
      return na.size()!=nb.size()?na.size()<nb.size():na<nb;
    });
  int frames=0,mask_count=0,top_ready=0,base_ready=0,multi_frame_bases=0;
  for(auto& session:sessions){
    // Recent far observations of this session; the fusion decides which of
    // them are the same detection, the same object and the same moment.
    std::vector<nvwa::FarCloudHistoryFrame> history;
    for(const auto& path0:session.second){
      const std::string path=path0+"/";
      ReplayFrame F;F.path=path0;F.session=session.first;
      std::string line;
      std::ifstream meta(path+"meta.txt");
      if(!meta)throw std::runtime_error("Missing meta: "+path);
      while(std::getline(meta,line)){
        std::istringstream in(line);std::string name;in>>name;
        if(name=="sequence")in>>F.sequence;
        if(name=="stamp_ns")in>>F.stamp_ns;
        if(name=="rgb"){
          int rgb_step=0;in>>F.width>>F.height>>rgb_step>>std::quoted(F.rgb_encoding);
        }
        if(name=="depth")in>>F.depth_width>>F.depth_height>>F.depth_step>>std::quoted(F.depth_encoding);
        if(name=="K"){for(auto& x:cv::Mat_<double>(F.K))in>>x;F.calibrated=bool(in);}
        if(name=="D")for(auto& x:cv::Mat_<double>(F.D))in>>x;
        if(name=="mask"){
          int id;SegInstance s;auto& b=s.box;
          in>>id>>b.class_id>>b.score>>b.x1>>b.y1>>b.x2>>b.y2;
          if(id<0||id>=32)throw std::runtime_error("Invalid mask index");
          s.mask.resize(size_t(F.width)*F.height);
          std::ifstream bin(path+"mask_"+std::to_string(id)+".bin",std::ios::binary);
          if(!bin.read(reinterpret_cast<char*>(s.mask.data()),std::streamsize(s.mask.size())))
            throw std::runtime_error("Missing mask binary: "+path);
          if(F.masks.size()<=size_t(id))F.masks.resize(id+1);
          F.masks[id]=std::move(s);
        }
      }
      const auto& width=F.width;const auto& height=F.height;
      if(!F.calibrated||width<=0||F.depth_width!=width||F.depth_height!=height||
         F.depth_encoding!="16UC1"||F.depth_step<width*2||F.depth_step>width*4)
        throw std::runtime_error("Unsupported frame: "+path);
      ++frames;
      F.depth_bytes.resize(size_t(F.depth_step)*height);
      {
        std::ifstream in(path+"depth.bin",std::ios::binary);
        if(!in.read(reinterpret_cast<char*>(F.depth_bytes.data()),
           std::streamsize(F.depth_bytes.size())))
          throw std::runtime_error("Missing depth: "+path);
      }
      const auto& depth_bytes=F.depth_bytes;
      const auto& depth_step=F.depth_step;
      const auto& K=F.K;
      const auto& D=F.D;
      // Exactly the pipeline's seg sampling rule: mask erosion to interior pixels,
      // adaptive stride retry for sparse ROIs, 1600 point cap, undistortion.
      const auto sample=[&](const SegInstance& inst){
        const auto& b=inst.box;
        const int x0=std::max(1,int(std::ceil(b.x1))),y0=std::max(1,int(std::ceil(b.y1)));
        const int x1=std::min(width-1,int(std::ceil(b.x2))),y1=std::min(height-1,int(std::ceil(b.y2)));
        const double area=double(std::max(0,x1-x0))*std::max(0,y1-y0);
        const double grid_target=b.class_id==2?1500.:1000.;
        const int stride=area<=1600.?1:std::max(2,int(std::ceil(std::sqrt(area/grid_target))));
        std::vector<cv::Point2d> uv;std::vector<double> z;
        auto collect=[&](int step){
          uv.clear();z.clear();
          for(int y=y0;y<y1;y+=step)for(int x=x0;x<x1;x+=step){
            const size_t q=size_t(y)*width+x;
            if(!inst.mask[q])continue;
            uint16_t raw;std::memcpy(&raw,depth_bytes.data()+size_t(y)*depth_step+2*x,2);
            const float v=float(raw)*.001f;
            if(!std::isfinite(v)||v<.15f||v>4.f)continue;
            if(!(inst.mask[q-1]&&inst.mask[q+1]&&inst.mask[q-width]&&inst.mask[q+width]))continue;
            uv.emplace_back(x,y);z.push_back(v);
          }
        };
        collect(stride);
        if(stride>1&&uv.size()<450){
          const int floor_stride=std::max(1,int(std::ceil(std::sqrt(area/24000.))));
          const int next=std::max(floor_stride,std::min(stride-1,
            int(std::floor(stride*std::sqrt(std::max(1.,double(uv.size()))/650.)))));
          if(next<stride)collect(next);
        }
        if(uv.size()>1600){
          std::vector<cv::Point2d> sub;std::vector<double> zz;
          for(size_t i=0;i<1600;++i){const size_t j=i*uv.size()/1600;sub.push_back(uv[j]);zz.push_back(z[j]);}
          uv.swap(sub);z.swap(zz);
        }
        std::vector<PhysicalSample> out;
        if(uv.empty())return out;
        std::vector<cv::Point2d> norm;cv::undistortPoints(uv,norm,K,D);
        for(size_t i=0;i<uv.size();++i)if(std::isfinite(norm[i].x)&&std::isfinite(norm[i].y))
          out.push_back({cv::Point(int(uv[i].x),int(uv[i].y)),
            Eigen::Vector3d(norm[i].x*z[i],norm[i].y*z[i],z[i])});
        return out;
      };
      std::vector<nvwa::LocalCube> verified_bases;
      std::vector<size_t> verified_base_masks;
      // Per-mask inputs kept for the offline reachability probe after this loop.
      struct FarProbe{std::vector<Eigen::Vector3d> cloud;cv::Rect roi;std::string top_reason;size_t index=0;int cls=0;};
      std::vector<FarProbe> probes;
      std::vector<nvwa::FarCloudHistoryFrame> observations;
      for(size_t i=0;i<F.masks.size();++i){
        if(F.masks[i].mask.empty())continue;
        const auto& m=F.masks[i];const auto& b=m.box;
        const int bx0=std::max(1,int(std::ceil(b.x1)))-1,by0=std::max(1,int(std::ceil(b.y1)))-1;
        const int bx1=std::min(width-1,int(std::ceil(b.x2)))+1,by1=std::min(height-1,int(std::ceil(b.y2)))+1;
        cv::Rect roi(bx0-4,by0-4,bx1-bx0+8,by1-by0+8);
        roi&=cv::Rect(0,0,width,height);
        const auto samples=sample(m);
        const auto cloud=physicalCloud(samples);
        const cv::Mat full_mask(height,width,CV_8UC1,const_cast<uint8_t*>(m.mask.data()));
        // Depth band of the far verifier itself, so the movement tolerance is
        // expressed in the same units the gates use.
        const double far_band=std::clamp(.0032*medianDepth(cloud)*medianDepth(cloud),.010,.024);
        const auto fusion=nvwa::farCloudFusion(samples,roi,width,height,K,D,history,
          int(b.class_id),F.sequence,F.stamp_ns,far_band);
        ++mask_count;
        // The pre-existing single-frame verdict, exactly as before.
        const auto single=previewFarMaskCube(cloud,full_mask,K,D,roi,false);
        // The final verdict: identical unless a valid fused cloud verified the
        // 0.35 base layer on the same unchanged gates.
        const auto result=previewFarMaskCube(cloud,full_mask,K,D,roi,false,nullptr,&fusion);
        if(result.cube)++(result.cube->edge<.25?top_ready:base_ready);
        if(result.cube&&result.cube->edge>=.25&&!result.cube->inferred){
          verified_bases.push_back(*result.cube);verified_base_masks.push_back(i);
          if(result.cloud_evidence=="MULTI_FRAME")++multi_frame_bases;
        }
        probes.push_back({cloud,roi,result.top_reason,i,b.class_id});
        // The observation itself, for the next frames of this session. Only
        // far masks keep depth history: the near path has no coverage problem.
        if(medianDepth(cloud)>=1.5)
          observations.push_back(nvwa::farCloudHistoryFrame(full_mask,roi,
            int(b.class_id),F.sequence,F.stamp_ns,[&](int x,int y){
              uint16_t raw;std::memcpy(&raw,depth_bytes.data()+size_t(y)*depth_step+2*x,2);
              return float(raw)*.001f;
            }));
        std::cout<<"FARMASK "<<path<<i<<" class="<<b.class_id<<std::setprecision(3)<<std::fixed
          <<" score="<<b.score<<" box="<<b.x1<<","<<b.y1<<","<<b.x2<<","<<b.y2
          <<" pts="<<cloud.size()<<" reason="<<result.reason
          <<" far_mask_350="<<result.base_reason<<" far_mask_200="<<result.top_reason
          <<" quad="<<result.quad_reason<<" rect_iou="<<result.rectified_iou
          <<" z="<<result.distance_m<<" band="<<result.band_m<<" rms="<<result.rms_m
          <<" inliers="<<result.plane_hits<<":"<<result.mask_cloud_points
          <<" cube="<<cubeName(result)
          <<" cube_edge="<<(result.cube?result.cube->edge:0.)
          <<" cube_cov="<<(result.cube?result.cube->coverage:0.)
          <<" cube_inferred="<<((result.cube&&result.cube->inferred)?"true":"false")
          <<" top_from_base="<<result.top_from_base_reason
          <<" top_height_m="<<result.top_from_base_height_m
          <<" top_edge_m="<<result.top_from_base_edge_m
          <<silhouetteExtra(result)
          <<" seq="<<F.sequence
          // Regression control: the verdict this line would have carried
          // before the multi-frame evidence existed.
          <<" single_350="<<single.base_reason<<" single_200="<<single.top_reason
          <<" single_reason="<<single.reason<<" single_cube="<<cubeName(single)
          <<" single_cov="<<(single.cube?single.cube->coverage:0.)
          <<fusionExtra(result)<<"\n";
        // Option 2: the same mask with a verified 0.35 base layer taken from
        // another mask of this frame, the way the node supplies it.
        if(verified_bases.empty())continue;
        const nvwa::LocalCube* base=nullptr;double best_gap=1e9;
        for(const auto& candidate:verified_bases){
          // The same axis rule the node uses: the base's top face is chosen by
          // gravity alignment, never assumed to be column 2 (the far base's
          // col(2) is its measured front-face normal).
          const auto top_plane=nvwa::baseTopPlane(candidate);
          if(!top_plane.ok)continue;
          const Eigen::Vector3d up=top_plane.up;
          const Eigen::Vector3d plane=top_plane.point;
          std::vector<double> hs;
          for(const auto& p:cloud)if(p.allFinite())hs.push_back(up.dot(p-plane));
          if(hs.size()<80)continue;
          std::nth_element(hs.begin(),hs.begin()+hs.size()/2,hs.end());
          const double gap=hs[hs.size()/2];
          if(gap<-.06||gap>.40)continue;
          if(std::abs(gap)<best_gap){best_gap=std::abs(gap);base=&candidate;}
        }
        if(!base)continue;
        const auto derived=previewFarMaskCube(cloud,full_mask,K,D,roi,false,base);
        std::cout<<"FARBASE "<<path<<i<<" reason="<<derived.reason
          <<" far_mask_200="<<derived.top_reason
          <<" top_from_base="<<derived.top_from_base_reason
          <<" top_height_m="<<derived.top_from_base_height_m
          <<" top_edge_m="<<derived.top_from_base_edge_m
          <<" top_ratio="<<derived.top_from_base_ratio
          <<" top_tol_m="<<derived.top_from_base_tolerance_m
          <<" derived="<<(derived.top_from_base?"true":"false")
          <<topFromBaseExtra(derived)<<silhouetteExtra(derived)
          <<" base_gap_m="<<best_gap<<axisExtra(derived)<<visibleExtra(derived)<<"\n";
      }
      // Offline reachability probe: EVERY (mask, same-frame verified 0.35 base)
      // pair inside the node's own height window, independent of this loop's
      // iteration order. Diagnostics only: the pipeline itself only ever uses the
      // order-faithful FARBASE evaluation above.
      for(const auto& probe:probes){
        if(probe.top_reason=="OK")continue;
        for(size_t bi=0;bi<verified_bases.size();++bi){
          const auto& candidate=verified_bases[bi];
          // Same gravity-selected top face as the node and as topFromBasePlane.
          const auto top_plane=nvwa::baseTopPlane(candidate);
          if(!top_plane.ok){
            std::cout<<"FARBASE2 "<<path<<probe.index<<" base_mask="<<verified_base_masks[bi]
              <<" class="<<probe.cls<<" gap_m=-- reason=BASE_TOP_PLANE_"<<top_plane.reason
              <<" top_from_base=NOT_ATTEMPTED derived=false\n";
            continue;
          }
          const Eigen::Vector3d up=top_plane.up;
          const Eigen::Vector3d plane=top_plane.point;
          std::vector<double> hs;
          for(const auto& p:probe.cloud)if(p.allFinite())hs.push_back(up.dot(p-plane));
          if(hs.size()<80)continue;
          std::nth_element(hs.begin(),hs.begin()+hs.size()/2,hs.end());
          const double gap=hs[hs.size()/2];
          // The node's own height window. Reported even when it refuses, so the
          // payoff of a newly verified base is auditable in metres.
          if(gap<-.06||gap>.40){
            std::cout<<"FARBASE2 "<<path<<probe.index<<" base_mask="<<verified_base_masks[bi]
              <<" class="<<probe.cls<<std::setprecision(3)<<std::fixed
              <<" gap_m="<<gap<<" reason=HEIGHT_WINDOW top_from_base=NOT_ATTEMPTED"
              <<" derived=false base_up_axis="<<top_plane.axis
              <<" base_up_alignment="<<cv::format("%.4f",top_plane.alignment)<<"\n";
            continue;
          }
          const cv::Mat full_mask(height,width,CV_8UC1,const_cast<uint8_t*>(F.masks[probe.index].mask.data()));
          const auto derived=previewFarMaskCube(probe.cloud,full_mask,K,D,probe.roi,false,&candidate);
          std::cout<<"FARBASE2 "<<path<<probe.index<<" base_mask="<<verified_base_masks[bi]
            <<" class="<<probe.cls<<std::setprecision(3)<<std::fixed<<" gap_m="<<gap
            <<" reason="<<derived.reason
            <<" far_mask_200="<<derived.top_reason
            <<" top_from_base="<<derived.top_from_base_reason
            <<" top_height_m="<<derived.top_from_base_height_m
            <<" top_edge_m="<<derived.top_from_base_edge_m
            <<" top_ratio="<<derived.top_from_base_ratio
            <<" top_tol_m="<<derived.top_from_base_tolerance_m
            <<" derived="<<(derived.top_from_base?"true":"false")
            <<topFromBaseExtra(derived)<<axisExtra(derived)<<visibleExtra(derived)
            <<" base_up_axis="<<top_plane.axis
            <<" base_up_alignment="<<cv::format("%.4f",top_plane.alignment)<<"\n";
        }
      }
      (void)probes;
      // Extend the session history, newest last, and drop everything the age
      // rule can no longer accept so a stale observation is never reused.
      for(auto& o:observations)history.push_back(std::move(o));
      history.erase(std::remove_if(history.begin(),history.end(),
        [&](const nvwa::FarCloudHistoryFrame& h){
          return F.stamp_ns<h.stamp_ns||F.stamp_ns-h.stamp_ns>nvwa::farCloudMaxAgeNs;
        }),history.end());
    }
  }
  std::cout<<"SUMMARY frames="<<frames<<" masks="<<mask_count
    <<" base350_verified="<<base_ready<<" top200_verified="<<top_ready
    <<" base350_multi_frame="<<multi_frame_bases<<"\n";
  return 0;
 }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}}
