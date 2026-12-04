#pragma once
#include <nvwa_common/physical_preview_rules.hpp>
#include <nvwa_common/preview_top_orientation.hpp>
#include <nvwa_common/preview_fusion.hpp>
#include <nvwa_common/physical_cad.hpp>
#include <opencv2/imgproc.hpp>
#include <type_traits>
namespace nvwa {
struct PhysicalSample {cv::Point pixel;Eigen::Vector3d point;};
struct PhysicalSamplingAudit {
  int stride=0,probes=0,mask=0,raw_valid=0,eroded_valid=0,used=0,actual=0;
  unsigned coverage16=0; // occupied 4x4 cells of this sample's bbox
  bool available=false;
};
struct PhysicalHint {
  std::string source="RAW_MASK";
  bool inferred=false;
  std::vector<PhysicalSample> samples;
  std::optional<MeasuredCuboid> measured;
  PhysicalSamplingAudit sampling{};
};
inline std::vector<Eigen::Vector3d> physicalCloud(const std::vector<PhysicalSample>& s){
  std::vector<Eigen::Vector3d> p;p.reserve(s.size());for(const auto& q:s)p.push_back(q.point);return p;
}
inline void physicalBounds(SegInstance& s,int width,int height){
  int x0=width,y0=height,x1=0,y1=0;
  for(int y=0;y<height;++y)for(int x=0;x<width;++x)if(s.mask[size_t(y)*width+x]){
    x0=std::min(x0,x);x1=std::max(x1,x+1);y0=std::min(y0,y);y1=std::max(y1,y+1);
  }
  s.box.x1=float(x0);s.box.y1=float(y0);s.box.x2=float(x1);s.box.y2=float(y1);
}
inline double maskAgreement(const SegInstance& a,const SegInstance& b){
  if(a.mask.size()!=b.mask.size())return 0.;
  size_t na=0,nb=0,both=0;
  for(size_t i=0;i<a.mask.size();i+=7){na+=a.mask[i]!=0;nb+=b.mask[i]!=0;both+=a.mask[i]&&b.mask[i];}
  return na&&nb?double(both)/std::max(na,nb):0.;
}
inline cv::Mat smallPhysicalMask(const SegInstance& s,int w,int h,cv::Size size){
  cv::Mat m(h,w,CV_8UC1,const_cast<uint8_t*>(s.mask.data())),out;
  cv::resize(m,out,size,0,0,cv::INTER_NEAREST);return out;
}
// Reconstruct only geometry-local masks. Raw network messages are unchanged.
// Sample callback returns undistorted metric points from the current acquisition.
template<class Sample,class Project,class Budget>
void rebuildPhysicalMasks(std::vector<SegInstance>& seg,std::vector<bool>& skip,
    std::vector<PhysicalHint>& hints,int w,int h,const cv::Mat& rgb,const cv::Mat& hsv,
    bool level,bool split_model,Sample sample,Project project,Budget budget,
    const Eigen::Vector3d& up=Eigen::Vector3d(0,-1,0)){
  const size_t n=seg.size();hints.resize(n);
  if(n>16||w<=0||h<=0||skip.size()!=n)return;
  // Keep existing two-argument callers source-compatible. When present,
  // the audit is returned with the actual samples, including empty samples.
  const auto collect=[&](const SegInstance& inst,int stride,PhysicalSamplingAudit* audit){
    if constexpr(std::is_invocable_v<Sample,const SegInstance&,int,PhysicalSamplingAudit*>)
      return sample(inst,stride,audit);
    else return sample(inst,stride);
  };
  struct Part {int color=-1;};
  std::vector<Part> parts(n);
  for(size_t i=0;i<n&&budget();++i){
    if(skip[i]||!validMergeBox(seg[i].box)||seg[i].mask.size()!=size_t(w)*h)continue;
    parts[i].color=materialColor(hsv,smallPhysicalMask(seg[i],w,h,rgb.size()));
    if(parts[i].color<0)continue;
    hints[i].samples=collect(seg[i],0,&hints[i].sampling);
    hints[i].measured=measureVisibleEdges(physicalCloud(hints[i].samples));
  }
  // A red/blue pair must have compatible planes, true half dimensions,
  // a joined near-square face and an actual mixed-face color split.
  if(split_model)for(size_t i=0;i<n&&budget();++i)for(size_t j=i+1;j<n&&budget();++j){
    if(skip[i]||skip[j]||parts[i].color<0||parts[j].color<0||parts[i].color==parts[j].color)continue;
    if(mergeIntersection(seg[i].box,seg[j].box)>.45*std::min(mergeArea(seg[i].box),mergeArea(seg[j].box)))continue;
    bool adjacent=false;
    if(!hints[i].measured||!hints[j].measured)continue;
    for(const auto& a:hints[i].measured->outlines)for(const auto& b:hints[j].measured->outlines){
      if(!supportedFace(a)||!supportedFace(b))continue;
      const Eigen::Vector3d ax=a.corners[1]-a.corners[0],ay=a.corners[3]-a.corners[0];
      const Eigen::Vector3d bx=b.corners[1]-b.corners[0],by=b.corners[3]-b.corners[0];
      const double aw=std::max(ax.norm(),ay.norm()),ah=std::min(ax.norm(),ay.norm());
      const double bw=std::max(bx.norm(),by.norm()),bh=std::min(bx.norm(),by.norm());
      const Eigen::Vector3d na=ax.cross(ay).normalized(),nb=bx.cross(by).normalized();
      if(!na.allFinite()||!nb.allFinite()||!nearSize(aw,v3_material::top_edge)||!nearSize(bw,v3_material::top_edge))continue;
      const Eigen::Vector3d delta=faceCenter(b)-faceCenter(a);
      const Eigen::Vector3d axis=ax.norm()<ay.norm()?ax.normalized():ay.normalized();
      const Eigen::Vector3d across=na.cross(axis).normalized();
      const double angle=std::acos(std::clamp(std::abs(na.dot(nb)),0.,1.))*180./3.141592653589793;
      const double span=std::abs(delta.dot(axis))+(ah+bh)*.5;
      const double gap=std::abs(delta.dot(axis))-(ah+bh)*.5;
      if(std::abs(delta.dot(na))<=.012&&std::abs(delta.dot(across))<=.035&&
        splitTopHalves(ah,bh,span,(aw+bw)*.5,gap,angle))adjacent=true;
    }
    if(!adjacent)continue;
    SegInstance joined;joined.box=seg[i].box;joined.box.class_id=2;
    joined.box.score=std::min(seg[i].box.score,seg[j].box.score);
    joined.mask=seg[i].mask;for(size_t k=0;k<joined.mask.size();++k)joined.mask[k]|=seg[j].mask[k];
    physicalBounds(joined,w,h);
    PhysicalSamplingAudit joined_audit;
    auto joined_samples=collect(joined,0,&joined_audit);
    auto cloud=physicalCloud(joined_samples);auto geom=measureVisibleEdges(cloud);
    const auto cube=fitLocalCube(geom,cloud,v3_material::top_edge,false,up);if(!cube)continue;
    const auto mask=smallPhysicalMask(joined,w,h,rgb.size());
    bool mixed=false;
    for(const auto& f:geom.outlines){
      if(!supportedFace(f)||!nearSize((f.corners[1]-f.corners[0]).norm(),v3_material::top_edge)||
         !nearSize((f.corners[3]-f.corners[0]).norm(),v3_material::top_edge))continue;
      std::array<cv::Point2f,4> uv;bool ok=true;
      for(size_t k=0;k<4;++k){auto q=project(f.corners[k]);if(!q){ok=false;break;}uv[k]=cv::Point2f(float(q->x),float(q->y));}
      if(ok&&previewMixedFace(rgb,mask,uv).valid){mixed=true;break;}
    }
    if(!mixed||!budget())continue;
    // Do not count a duplicate whole-top mask or either constituent again.
    for(size_t k=0;k<n;++k)if(k!=i&&k!=j&&!skip[k]&&maskAgreement(joined,seg[k])>.80)skip[k]=true;
    skip[i]=skip[j]=true;seg.push_back(std::move(joined));skip.push_back(false);
    hints.push_back({"MERGED_COLOR_HALVES",false,std::move(joined_samples),std::move(geom),joined_audit});break;
  }
  if(!level)return;
  // Split same-colored tall masks using observed total height if complete,
  // or nominal 350 mm below the supported top boundary if cropped.
  // The split is explicitly inferred, not a measured seam.
  for(size_t i=0;i<n&&budget();++i){
    if(skip[i]||parts[i].color<0||seg.size()>=24)continue;
    const auto& box=seg[i].box;
    if(box.y1<5)continue; // top anchor not observed
    const bool clipped=box.y2>=h-6;
    std::optional<Eigen::Vector3d> vertical;
    double top=0.,upper_height=0.;
    if(!hints[i].measured)continue;
    for(const auto& f:hints[i].measured->outlines){
      if(!supportedFace(f))continue;
      const Eigen::Vector3d a=f.corners[1]-f.corners[0],b=f.corners[3]-f.corners[0];
      if(a.norm()<.05||b.norm()<.05)continue;
      const bool av=std::abs(a.normalized().dot(up))>.90,bv=std::abs(b.normalized().dot(up))>.90;
      if(av==bv)continue;
      Eigen::Vector3d v=av?a.normalized():b.normalized();
      if(v.dot(up)<0)v=-v;
      const double height=av?a.norm():b.norm(),width=av?b.norm():a.norm();
      const double upper=stackedUpperHeight(height,width,clipped);
      if(upper<=0.)continue;
      // Top horizontal edge must have actual support, not just a bounding box.
      double hi=-INFINITY;for(const auto& q:f.corners)hi=std::max(hi,q.dot(v));
      bool anchored=false;
      for(size_t k=0;k<4;++k)if(f.side_supported[k]&&
        std::abs(f.corners[k].dot(v)-hi)<.025&&std::abs(f.corners[(k+1)%4].dot(v)-hi)<.025)anchored=true;
      if(!anchored)continue;
      vertical=v;top=hi;upper_height=upper;break;
    }
    if(!vertical)continue;
    auto grid=collect(seg[i],4,nullptr);
    SegInstance upper,lower;upper.box=lower.box=box;
    // Do not manufacture a network class vote from physical color.
    upper.box.class_id=lower.box.class_id=box.class_id;
    upper.mask.assign(size_t(w)*h,0);lower.mask.assign(size_t(w)*h,0);
    size_t counts[2]{};
    for(const auto& q:grid){
      const int layer=q.point.dot(*vertical)>=top-upper_height?0:1;
      auto& m=layer?lower.mask:upper.mask;
      for(int y=std::max(0,q.pixel.y-2);y<std::min(h,q.pixel.y+2);++y)
        for(int x=std::max(0,q.pixel.x-2);x<std::min(w,q.pixel.x+2);++x){
          const size_t k=size_t(y)*w+x;if(seg[i].mask[k]&&!m[k]){m[k]=1;++counts[layer];}
        }
    }
    if(counts[0]<500||counts[1]<500||!budget())continue;
    physicalBounds(upper,w,h);physicalBounds(lower,w,h);
    if(!validMergeBox(upper.box)||!validMergeBox(lower.box))continue;
    PhysicalSamplingAudit ua,la;
    auto us=collect(upper,0,&ua),ls=collect(lower,0,&la);
    const auto uc=physicalCloud(us),lc=physicalCloud(ls);
    auto ug=measureVisibleEdges(uc),lg=measureVisibleEdges(lc);
    const auto uq=fitLocalCube(ug,uc,v3_material::base_edge,false,up);
    const auto lq=fitLocalCube(lg,lc,v3_material::base_edge,clipped,up);
    if(!uq||!lq||!physicalLayerContact(*lq,*uq,up)||!budget())continue;
    skip[i]=true;
    seg.push_back(std::move(upper));skip.push_back(false);
    hints.push_back({"INFERRED_STACK_SPLIT",true,std::move(us),std::move(ug),ua});
    seg.push_back(std::move(lower));skip.push_back(false);
    hints.push_back({"INFERRED_STACK_SPLIT",true,std::move(ls),std::move(lg),la});
  }
}
}
