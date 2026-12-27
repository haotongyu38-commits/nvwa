#pragma once
#include <nvwa_common/b132_observed_tower.hpp>

namespace nvwa::b132 {
struct PosePartnerAudit {
  int candidates=0, conflicts=0, surface_rejects=0, seam_rejects=0, accepted=0, corroborated=0;
};
namespace pose_partner {
inline Box bounds(const PoseBox& p){return {p.x1,p.y1,p.x2,p.y2};}
inline bool inside(const Box& b,int w,int h){
  return b[0]>=3&&b[1]>=3&&b[2]<=w-3&&b[3]<=h-3&&b[2]-b[0]>=28&&b[3]-b[1]>=28;
}
inline bool plausible(const Box& b,double scale){
  const double width=(b[2]-b[0])*scale,height=(b[3]-b[1])*scale;
  return width>=.25&&width<=.56&&height>=.26&&height<=.48;
}
inline bool aligned(const Box& lower,const Box& upper,double scale){
  const double shared=std::min(lower[2],upper[2])-std::max(lower[0],upper[0]);
  const double gap=(lower[1]-upper[3])*scale,span=(lower[3]-upper[1])*scale;
  return shared>=.64*std::max(lower[2]-lower[0],upper[2]-upper[0])&&
         gap>=-.08&&gap<=.04&&span>=.56&&span<=.86;
}
template<class Pixel>
bool dominantMaterial(const Pixel& c,int id){
  const int dominant=c[2*id],other=std::max(int(c[1]),int(c[2-2*id]));
  return dominant>=40&&dominant>1.30*other;
}
template<class Color>
bool material(Color& color,int x,int y,int id){
  return dominantMaterial(color(x,y),id);
}
inline bool valid(double z){return z>=.30&&z<=4.;}

// A box alone cannot stand in for an instance mask. Sample both interiors
// independently, then test the actual contour between them in the native grid.
template<class Depth,class Color>
bool surface(ObservedLayer& l,Depth& depth,Color& color){
  std::array<double,81> z{};
  int n=0;
  for(int j=0;j<9;++j)for(int i=0;i<9;++i){
    const auto& b=l.box;
    const int x=int(b[0]+(.18+.08*i)*(b[2]-b[0]));
    const int y=int(b[1]+(.18+.08*j)*(b[3]-b[1]));
    const double d=depth(x,y);
    if(valid(d)&&material(color,x,y,l.color))z[n++]=d;
  }
  if(n<60)return false;
  std::nth_element(z.begin(),z.begin()+n/2,z.begin()+n);
  const double median=z[n/2];
  const auto coherent=std::count_if(z.begin(),z.begin()+n,[&](double v){return std::abs(v-median)<=.15;});
  if(coherent<.85*n)return false;
  if(l.source==0)return std::abs(median-l.depth)<=.08;
  l.depth=median;l.valid_fraction=n/81.;l.coherent_fraction=double(coherent)/n;l.points=n;
  return true;
}

template<class Depth,class Color>
bool boundary(const ObservedLayer& lo,const ObservedLayer& hi,double scale,int h,Depth& depth,Color& color){
  const int step=std::clamp(int(std::round(.035/scale)),4,16);
  const double left=std::max(lo.box[0],hi.box[0]),right=std::min(lo.box[2],hi.box[2]);
  int tested=0,agree=0,zones=0;
  for(int col=int(std::ceil((left+.16*(right-left))/8));col*8<right-.16*(right-left);++col){
    ++tested;
    const int x=col*8,idx=col-hi.first_column;
    if(idx<0||size_t(idx)>=hi.column_span.size())continue;
    const auto& edge=hi.column_span[idx];
    const int y=edge[1];
    if(y<step||y>=h-step||edge[0]<0||y-edge[0]<step||std::abs(y-lo.box[1])*scale>.07)continue;
    const double a=depth(x,y-step),b=depth(x,y+step);
    if(!valid(a)||!valid(b)||std::abs(a-hi.depth)>.16||std::abs(b-lo.depth)>.16||std::abs(a-b)>.12||
       !material(color,x,y-step,hi.color)||!material(color,x,y+step,lo.color))continue;
    ++agree;
    zones|=1<<int(3*(x-left)/(right-left));
  }
  if(agree<4||agree*3<2*tested||zones!=7)return false;
  // Reject a colour stripe on a taller object continuing below the Pose box.
  const int y=int(lo.box[3])+step;
  if(y>=h)return false;
  int ends=0;
  for(int i=0;i<9;++i){
    const int x=int(lo.box[0]+(.18+.08*i)*(lo.box[2]-lo.box[0]));
    const double d=depth(x,y);
    if(!material(color,x,y,lo.color)||(valid(d)&&std::abs(d-lo.depth)>.20))++ends;
  }
  return ends>=5;
}
} // namespace pose_partner

// Only for an exact, fresh RGB-D acquisition. Append without reordering the
// existing mask pairs. Never inject these boxes into segmentation or CAD.
template<class Depth,class Color>
void appendPosePartners(std::vector<PairObservation>& pairs,const std::vector<ObservedLayer>& layers,
    const std::vector<SegInstance>& raw,const std::vector<PoseBox>& poses,size_t global_count,
    int w,int h,double fy,Depth depth,Color color,PosePartnerAudit& audit){
  using namespace pose_partner;
  if(w<32||h<32||w>4096||h>4096||!std::isfinite(fy)||fy<=0.||
     global_count>poses.size()||global_count>64||layers.size()>32||raw.size()>64||pairs.size()>=32)return;
  struct Edge {size_t i,j;int match;};
  std::vector<Edge> edges;
  for(size_t i=0;i<layers.size();++i){
    const auto& hi=layers[i];
    if(hi.source!=0||hi.index<0||size_t(hi.index)>=raw.size()||hi.vertical_clipped||
       !(hi.score>=.80&&hi.score<=1.&&hi.valid_fraction>=.60)||!valid(hi.depth)||
       hi.color<0||hi.color>1||hi.first_column<0||!inside(hi.box,w,h)||!plausible(hi.box,hi.depth/fy))continue;
    const auto& mask=raw[hi.index];
    if(mask.box.class_id!=hi.color||mask.mask.size()!=size_t(w)*h||bounds(mask.box)!=hi.box)continue;
    for(size_t j=0;j<global_count;++j){
      const auto& p=poses[j];const auto box=bounds(p);
      if(p.class_id!=1-hi.color||!(p.score>=.85f&&p.score<=1.f)||!inside(box,w,h)||
         !aligned(box,hi.box,hi.depth/fy))continue;
      ++audit.candidates;
      bool conflict=false;
      int match=-1,lower_index=-1;
      for(size_t k=0;k<pairs.size();++k){
        const auto& pair=pairs[k];const auto& lo=pair.layer[0];
        if(pair.layer[1].source==0&&pair.layer[1].index==hi.index&&
           lo.source==0&&lo.color==p.class_id&&!lo.vertical_clipped&&lo.score>=.50&&
           iou(box,lo.box)>=.65&&match<0){
          match=int(k);lower_index=lo.index;
        }else for(const auto& part:pair.layer)
          if(iou(part.box,box)>.30||iou(part.box,hi.box)>.30)conflict=true;
      }
      // A middle slice of three or four adjacent 350s can have a real
      // seam too. Do not designate it as a base in a longer column.
      const auto rival=[&](const Box& b,int cls){
        const double scale=hi.depth/fy;
        return iou(box,b)>.30||((cls==0||cls==1)&&plausible(b,scale)&&
               (aligned(b,box,scale)||aligned(hi.box,b,scale)));
      };
      for(size_t k=0;k<raw.size();++k)
        if(int(k)!=lower_index&&rival(bounds(raw[k].box),raw[k].box.class_id))conflict=true;
      for(const auto& other:layers){
        if(other.source==0&&other.index==lower_index)continue;
        if(rival(other.box,other.color)||(&other!=&hi&&iou(hi.box,other.box)>.30))conflict=true;
      }
      for(size_t k=0;k<global_count;++k)
        if(k!=j&&poses[k].score>=.50f&&rival(bounds(poses[k]),poses[k].class_id))conflict=true;
      if(conflict){++audit.conflicts;continue;}
      edges.push_back({i,j,match});
    }
  }
  if(edges.size()>8||pairs.size()+edges.size()>32){audit.conflicts+=int(edges.size());return;}
  for(const auto& e:edges){
    if(std::any_of(edges.begin(),edges.end(),[&](const auto& r){
        return &e!=&r&&(e.i==r.i||e.j==r.j);})){++audit.conflicts;continue;}
    auto hi=layers[e.i];const auto& p=poses[e.j];
    ObservedLayer lo{int(e.j),p.class_id,kPoseRgbdSource,bounds(p),p.score};
    if(!surface(lo,depth,color)||!surface(hi,depth,color)||std::abs(lo.depth-hi.depth)>.15||
       !plausible(lo.box,lo.depth/fy)||!(observedPairWeight(lo,hi,fy)>0.)){
      ++audit.surface_rejects;continue;
    }
    if(!boundary(lo,hi,hi.depth/fy,h,depth,color)){++audit.seam_rejects;continue;}
    if(e.match>=0){
      // Independent agreement can corroborate an existing native mask.
      // Preserve its box, score, depth, provenance and all CAD inputs.
      auto& pair=pairs[e.match];
      if(std::abs(lo.depth-pair.layer[0].depth)>.08){++audit.surface_rejects;continue;}
      pair.contact_supported=true;
      ++audit.corroborated;
      continue;
    }
    pairs.push_back({{lo,hi},joined(lo.box,hi.box),lo.color?"BR":"RB",
                     std::min(lo.score,hi.score),.5*(lo.depth+hi.depth)});
    pairs.back().contact_supported=true;
    ++audit.accepted;
  }
}
} // namespace nvwa::b132
