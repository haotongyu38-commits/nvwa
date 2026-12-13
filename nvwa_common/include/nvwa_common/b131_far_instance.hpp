#pragma once
#include <nvwa_common/zoom128_tiles.hpp>
#include <array>
#include <cstdint>
#include <utility>

// All indices below belong to ONE acquisition. A target is a search request,
// never an observation. This header deliberately has no ROS/TRT dependencies.
namespace nvwa::b131 {
// A current, RGB-D validated child may displace only a nominal cell or
// coast from its own parent. A neighbouring layer remains a separate conflict.
inline bool replacesPlaceholder(int parent,size_t old_index,bool placeholder,bool measured,
    int color,int old_color,double edge,double old_edge,double distance,double dz){
  return parent>=0&&size_t(parent)==old_index&&placeholder&&!measured&&
    color>=0&&color<=1&&old_color==color&&std::abs(edge-.35)<.01&&
    std::abs(old_edge-.35)<.01&&distance>=0.&&distance<=.080&&std::abs(dz)<=.060;
}

struct Target {
  int parent=-1;
  double depth=0., height=0.;
  zoom128::Tile tile{};
};

inline bool tall(const PoseBox& b,double z,double fy,int w,int h){
  if(b.class_id<0||b.class_id>1||!std::isfinite(z)||z<1.5||z>4.||
     !std::isfinite(fy)||fy<=0||!(b.x1>=5&&b.y1>=5&&b.x2<=w-5&&b.y2<=h-5))return false;
  const double width=b.x2-b.x1, height=b.y2-b.y1;
  return width>=12&&height>=1.12*width&&height*z/fy>=.52&&height*z/fy<=.95;
}

// Mask-conditioned depth prevents far background behind a close block from
// scheduling a crop. Reject clipped, sparse and multi-depth regions.
template<class Depth>
Target select(const std::vector<SegInstance>& instances,int w,int h,double fy,Depth depth){
  Target best;
  if(w<384||h<384||w>4096||h>4096||instances.size()>32)return best;
  double best_score=-1.;
  for(size_t i=0;i<instances.size();++i){
    const auto& m=instances[i];const auto& b=m.box;
    if(m.mask.size()!=size_t(w)*h||!(b.x1>=5&&b.y1>=5&&b.x2<=w-5&&b.y2<=h-5&&
       b.x2>b.x1&&b.y2>b.y1)||b.class_id<0||b.class_id>1||!std::isfinite(b.score))continue;
    if(b.y2-b.y1<1.12*(b.x2-b.x1))continue;
    const int step=std::max(1,int(std::ceil(std::sqrt(zoom128::area(b)/256.))));
    std::vector<double> zs;int count=0;
    for(int y=int(b.y1);y<b.y2;y+=step)for(int x=int(b.x1);x<b.x2;x+=step){
      if(!m.mask[size_t(y)*w+x])continue;
      ++count;const double z=depth(x,y);
      if(std::isfinite(z)&&z>.15&&z<=4.)zs.push_back(z);
    }
    if(zs.size()<32||zs.size()<.6*count)continue;
    auto mid=zs.begin()+zs.size()/2;std::nth_element(zs.begin(),mid,zs.end());
    const double z=*mid;
    if(!tall(b,z,fy,w,h))continue;
    const auto good=std::count_if(zs.begin(),zs.end(),[z](double v){return std::abs(v-z)<.32;});
    if(good<.7*zs.size())continue;
    const double height=(b.y2-b.y1)*z/fy;
    const double score=b.score+.3*double(good)/count-std::abs(height-.70);
    if(score<=best_score)continue;
    const int side=std::min({w,h,std::clamp(int(std::ceil(1.55*(b.y2-b.y1))),384,640)});
    const int x=std::clamp(int((b.x1+b.x2-side)*.5),0,w-side);
    const int y=std::clamp(int((b.y1+b.y2-side)*.5-.12*(b.y2-b.y1)),0,h-side);
    if(b.x1<x+5||b.x2>x+side-5||b.y1<y+5||b.y2>y+side-5)continue;
    best={int(i),z,height,{x,y,side,side}};best_score=score;
  }
  return best;
}

struct Children {
  int lower=-1,upper=-1;
  zoom128::SplitEvidence evidence{};
  const char* reason="NO_PAIR";
  bool valid()const{return lower>=0&&upper>=0;}
};
// Only a unique, current, mask-verified pair can supply a missing ROI.
// Unmatched material proposals and TOP never enter this path.
inline bool allowSegRoi(bool enabled,const Children& pair,
                        const std::vector<SegInstance>& masks,int layer,int pose){
  if(!enabled||pose!=-1||layer<0||layer>1||!pair.valid()||pair.lower==pair.upper||
     size_t(std::max(pair.lower,pair.upper))>=masks.size()||!pair.evidence.valid)return false;
  const int cls=masks[pair.lower].box.class_id;
  return cls>=0&&cls<=1&&cls==masks[pair.upper].box.class_id;
}

// Seg-only suggestions are allowed for remeasurement. Never publish these
// masks on the global wire or replace the parent with nominal half masks.
template<class Budget>
Children children(const SegInstance& parent,const std::vector<SegInstance>& local,
                  int w,int h,Budget budget){
  Children out;
  if(local.size()>8)return out;
  int tests=0;
  for(size_t i=0;i<local.size();++i)for(size_t j=0;j<i;++j){
    const auto& a=local[i].box;const auto& b=local[j].box;
    if(!zoom128::splitBoxes(parent.box,a,b))continue;
    const double dy=(a.y1+a.y2-b.y1-b.y2)*.5;
    const double overlap=std::min(a.x2,b.x2)-std::max(a.x1,b.x1);
    if(std::abs(dy)<.30*(parent.box.y2-parent.box.y1)||
       overlap<.50*std::min(a.x2-a.x1,b.x2-b.x1))continue;
    if(++tests>8||!budget())return {-1,-1,{},"BUDGET"};
    const auto e=zoom128::splitMaskEvidence(parent,local[i],local[j],w,h);
    if(!e.valid)continue;
    if(out.valid())return {-1,-1,{},"AMBIGUOUS"};
    out={int(dy>0?i:j),int(dy>0?j:i),e,"CURRENT_LOCAL_MASK_PAIR"};
  }
  if(!budget())return {-1,-1,{},"BUDGET"};
  return out;
}

// Each child must independently coincide with the corresponding *visible*
// support of the RGB-D solver. Layer order is bottom, then top.
inline bool agrees(const Children& pair,const std::vector<SegInstance>& local,
                   const std::array<std::array<double,4>,2>& boxes){
  if(!pair.valid()||size_t(std::max(pair.lower,pair.upper))>=local.size())return false;
  for(int j=0;j<2;++j){
    const auto& r=boxes[j];
    PoseBox q;q.x1=r[0];q.y1=r[1];q.x2=r[2];q.y2=r[3];
    if(!(bboxIoU(q,local[j?pair.upper:pair.lower].box)>=.55))return false;
  }
  return true;
}
// Coplanar cuts through a featureless panel can also produce two contact
// fits. For that case only an observed interface can support a split.
inline bool supportsLayers(bool seam,bool aligned,bool contact,double lateral_m){
  return seam||(aligned&&contact&&std::isfinite(lateral_m)&&lateral_m>=.04);
}
} // namespace nvwa::b131
