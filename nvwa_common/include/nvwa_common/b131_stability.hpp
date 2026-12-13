#pragma once
#include <optional>
#include <nvwa_common/b131_single.hpp>
#include <nvwa_common/yolo_seg_decode.hpp>

namespace nvwa::b131 {
// One geometry worker owns this filter. Only current boxes can produce output.
class OverlayFilter {
  std::vector<PoseBox> last_,now_;
  int64_t stamp_=0;
  int width_=0,height_=0;
public:
  void begin(int64_t stamp,int width,int height){
    last_.clear();
    if(stamp>stamp_&&stamp-stamp_<=100000000&&width==width_&&height==height_)
      last_.swap(now_);
    now_.clear();stamp_=stamp;width_=width;height_=height;
  }
  PoseBox update(PoseBox b,const std::vector<PoseBox>& detections){
    // Use the same current anchor across Seg, Detect and RGB-D transitions.
    const PoseBox* anchor=nullptr;
    float best=.56f;
    for(const auto& d:detections){
      if(!(d.score>=.70f&&d.score<=1.f)||d.class_id!=b.class_id)continue;
      const float iou=bboxIoU(b,d);
      if(iou>best){best=iou;anchor=&d;}
    }
    auto blend=[&](const PoseBox& q,float fraction){
      b.x1+=fraction*(q.x1-b.x1);b.x2+=fraction*(q.x2-b.x2);
      b.y1+=fraction*(q.y1-b.y1);b.y2+=fraction*(q.y2-b.y2);
    };
    // A tall or clipped detection can overlap one layer without matching its scale.
    const auto comparable=[&](const PoseBox& q){
      const float w=b.x2-b.x1,h=b.y2-b.y1;
      return q.x2-q.x1>=.70f*w&&q.x2-q.x1<=1.43f*w&&
             q.y2-q.y1>=.70f*h&&q.y2-q.y1<=1.43f*h;
    };
    if(anchor&&comparable(*anchor))blend(*anchor,.35f);
    auto match=last_.end();
    best=.50f;
    for(auto it=last_.begin();it!=last_.end();++it){
      if(it->class_id!=b.class_id||!comparable(*it))continue;
      const float iou=bboxIoU(b,*it);
      if(iou>best){match=it;best=iou;}
    }
    if(match!=last_.end()){
      const float dx=(b.x1+b.x2-match->x1-match->x2)*.5f;
      const float dy=(b.y1+b.y2-match->y1-match->y2)*.5f;
      // Damp scale changes independently. A pan on one axis should not
      // release filtering on the other. Limit center lag to 4% of each side.
      const auto shift=[](float delta,float extent){
        const float limit=std::max(1.f,.04f*extent);
        return std::clamp(.80f*delta,-limit,limit);
      };
      const float x=(b.x1+b.x2)*.5f-shift(dx,b.x2-b.x1);
      const float y=(b.y1+b.y2)*.5f-shift(dy,b.y2-b.y1);
      const auto radius=[](float current,float previous){
        return .5f*std::clamp(.18f*current+.82f*previous,.90f*current,1.10f*current);
      };
      const float rx=radius(b.x2-b.x1,match->x2-match->x1);
      const float ry=radius(b.y2-b.y1,match->y2-match->y1);
      b.x1=std::max(0.f,x-rx);b.x2=std::min(float(width_),x+rx);
      b.y1=std::max(0.f,y-ry);b.y2=std::min(float(height_),y+ry);
      last_.erase(match);
    }
    now_.push_back(b);
    return b;
  }
};

// Only issue one extra mask when exactly one independently segmented
// sibling corroborates the seam. The new mask is not a fitted cube.
template<class Sample>
std::optional<SegInstance> missingLayer(const SingleHint* pair,const std::vector<SegInstance>& segs,
    const std::vector<bool>& merged,int width,int height,Sample sample){
  if(!pair||!pair[0].seam||pair[0].seam!=pair[1].seam||
     merged.size()!=segs.size())return {};
  int anchor=-1;
  for(size_t i=0;i<segs.size();++i){
    if(merged[i])continue;
    const auto& s=segs[i];
    for(int j=0;j<2;++j){
      const auto overlap=bboxIoU(s.box,pair[j].box);
      if(overlap<.25f)continue;
      if(anchor!=-1||overlap<.62f||s.box.class_id!=pair[j].color||
         !(s.box.score>=.7f)||s.mask.size()!=size_t(width)*height)return {};
      const float edge=j?s.box.y1:s.box.y2;
      if(std::abs(edge-pair[j].seam)>.16f*(s.box.y2-s.box.y1))return {};
      int support=0;
      const auto& box=pair[j].box;
      if(!(box.x1>=2&&box.y1>=2&&box.x2<=width-2&&box.y2<=height-2&&
           box.x2>box.x1&&box.y2>box.y1))return {};
      for(int y=0;y<9;++y)for(int x=0;x<9;++x){
        const int px=int(box.x1+(x+.5)*(box.x2-box.x1)/9);
        const int py=int(box.y1+(y+.5)*(box.y2-box.y1)/9);
        support+=s.mask[size_t(py)*width+px]!=0;
      }
      if(support<45)return {};
      anchor=j;
    }
  }
  if(anchor<0)return {};
  const auto& a=pair[1-anchor];
  const auto& b=a.box;
  if(!(b.x1>=2&&b.y1>=2&&b.x2<=width-2&&b.y2<=height-2&&b.x2>b.x1&&b.y2>b.y1))return {};
  SegInstance out;
  out.box={float(width),float(height),0,0,0,a.color};
  out.mask.resize(size_t(width)*height);
  int count=0;
  const int pad=std::abs(a.slope)*5;
  for(int x=int(b.x1);x<b.x2;++x){
    const double seam=a.seam+a.slope*10.*((x-b.x1)/(b.x2-b.x1)-.5);
    const int begin=anchor?int(b.y1):std::max(0,int(b.y1)-pad);
    const int end=anchor?std::min(height,int(b.y2)+pad):int(b.y2);
    for(int y=begin;y<end;++y){
      if(anchor?y>=seam-1:y<=seam+1)continue;
      const auto v=sample(x,y);
      if(v.color!=a.color||!(std::abs(v.z-a.z)<.19))continue;
      out.mask[size_t(y)*width+x]=1;++count;
      out.box.x1=std::min(out.box.x1,float(x));out.box.x2=std::max(out.box.x2,float(x+1));
      out.box.y1=std::min(out.box.y1,float(y));out.box.y2=std::max(out.box.y2,float(y+1));
    }
  }
  if(count<.62*(b.x2-b.x1)*(b.y2-b.y1)||bboxIoU(out.box,b)<.74f)return {};
  return out;
}

// Match two independently checked components against the original segmentation.
// A tall mask must have failed geometry before it can supply pixels. Never
// replace an accepted layer or split a same-color patch by height alone.
template<class Sample>
std::vector<SegInstance> recoverComponents(const std::vector<SingleHint>& regions,
    const std::vector<SegInstance>& segs,const std::vector<bool>& merged,
    const std::vector<bool>& failed,int width,int height,Sample sample){
  if(merged.size()!=segs.size()||failed.size()!=segs.size())return {};
  for(const auto& top:regions)for(const auto& bottom:regions){
    const auto& a=top.box;const auto& b=bottom.box;
    const bool same=top.color==bottom.color;
    if(same?(!top.seam||top.seam!=bottom.seam||a.y2!=top.seam||b.y1!=bottom.seam):
             (top.seam||bottom.seam))continue;
    const float w=std::min(a.x2-a.x1,b.x2-b.x1),h=std::min(a.y2-a.y1,b.y2-b.y1);
    if(!(w>0&&h>0&&std::abs(top.z-bottom.z)<.16&&std::abs(a.y2-b.y1)<.14*h&&
         std::abs(a.x1+a.x2-b.x1-b.x2)<.42*w&&std::abs(a.y2-a.y1-b.y2+b.y1)<.32*h&&
         std::abs(a.x2-a.x1-b.x2+b.x1)<.32*w))continue;
    PoseBox whole{std::min(a.x1,b.x1),a.y1,std::max(a.x2,b.x2),b.y2,0,0};
    if(!(whole.x1>=2&&whole.y1>=2&&whole.x2<=width-2&&whole.y2<=height-2))continue;
    const SegInstance* parent=nullptr;
    bool present[2]={},conflict=false;
    const SingleHint* rows[]={&top,&bottom};
    for(size_t i=0;i<segs.size();++i){
      if(merged[i])continue;
      const auto& s=segs[i];
      if(failed[i]&&s.box.score>=.70f&&bboxIoU(whole,s.box)>=.72f&&
         s.mask.size()==size_t(width)*height&&(!same||s.box.class_id==top.color)){
        if(parent)conflict=true;
        parent=&s;continue;
      }
      for(int j=0;j<2;++j){
        float overlap=bboxIoU(s.box,rows[j]->box);
        if(overlap<.25f)continue;
        if(overlap<.60f||s.box.class_id!=rows[j]->color||s.box.score<.70f)conflict=true;
        present[j]=true;
      }
    }
    if(conflict||(present[0]&&present[1]))continue;
    if(!parent){
      if(same||(!present[0]&&!present[1]))continue;
      SingleHint pair[]={top,bottom};
      pair[0].seam=pair[1].seam=int((a.y2+b.y1)*.5);
      auto mask=missingLayer(pair,segs,merged,width,height,sample);
      if(mask){std::vector<SegInstance> out;out.push_back(std::move(*mask));return out;}
      continue;
    }
    std::vector<SegInstance> out;
    for(int j=0;j<2;++j){
      const auto& r=*rows[j];const auto& box=r.box;
      SegInstance layer;
      layer.box={float(width),float(height),0,0,0,r.color};
      if(!present[j])layer.mask.resize(size_t(width)*height);
      int count=0;
      for(int y=int(box.y1);y<box.y2;++y)for(int x=int(box.x1);x<box.x2;++x){
        const auto index=size_t(y)*width+x;
        if(!parent->mask[index])continue;
        if(same){
          const double cut=r.seam+r.slope*10.*((x-box.x1)/(box.x2-box.x1)-.5);
          if(j?y<=cut+1:y>=cut-1)continue;
        }
        const auto v=sample(x,y);
        if(v.color!=r.color||!(std::abs(v.z-r.z)<.20))continue;
        if(!present[j])layer.mask[index]=1;
        ++count;
        auto& q=layer.box;
        q.x1=std::min(q.x1,float(x));q.y1=std::min(q.y1,float(y));
        q.x2=std::max(q.x2,float(x+1));q.y2=std::max(q.y2,float(y+1));
      }
      if(count<.58*(box.x2-box.x1)*(box.y2-box.y1)||bboxIoU(layer.box,box)<.70f)return {};
      if(!present[j])out.push_back(std::move(layer));
    }
    return out;
  }
  return {};
}

// A tall segmentation can enclose two separately detected 350 blocks.
// Return only observed parent pixels. Never allocate a filled detection mask.
template<class Sample>
std::vector<SegInstance> separatePair(const SegInstance& parent,const std::vector<PoseBox>& boxes,
    int w,int h,double fx,double fy,Sample sample){
  const auto& p=parent.box;
  if(p.class_id<0||p.class_id>2||parent.mask.size()!=size_t(w)*h||p.y2-p.y1<1.14f*(p.x2-p.x1)||
     !(p.x1>=1&&p.y1>=1&&p.x2<w&&p.y2<h&&p.x2>p.x1))return {};
  const PoseBox* layers[2]={};
  for(const auto& b:boxes){
    if(b.class_id<0||b.class_id>1||!(b.score>=.80f&&b.score<=1.f)||b.x1<2||b.y1<2||b.x2>w-2||b.y2>h-2)continue;
    const int k=(b.y1+b.y2>p.y1+p.y2);
    PoseBox half=p;
    if(k)half.y1=(p.y1+p.y2)*.5f;else half.y2=(p.y1+p.y2)*.5f;
    if(bboxIoU(b,half)<.65f)continue;
    if(layers[k])return {};
    layers[k]=&b;
  }
  if(!layers[0]||!layers[1]||layers[0]->class_id==layers[1]->class_id||
     std::abs(layers[0]->y2-layers[1]->y1)>.12*(p.y2-p.y1))return {};
  SingleHint checked[2];
  for(int k=0;k<2;++k){
    checked[k]=checkSingle(*layers[k],w,h,fx,fy,sample);
    if(checked[k].color<0)return {};
  }
  if(std::abs(checked[0].z-checked[1].z)>.18)return {};
  std::vector<SegInstance> out(2);
  int counts[2]={},total=0;
  for(int k=0;k<2;++k){
    out[k].mask.resize(size_t(w)*h);
    out[k].box={float(w),float(h),0,0,0,layers[k]->class_id};
  }
  for(int y=int(p.y1);y<p.y2;++y)for(int x=int(p.x1);x<p.x2;++x){
    const auto i=size_t(y)*w+x;
    if(!parent.mask[i])continue;
    ++total;
    const auto v=sample(x,y);
    const int k=v.color==checked[0].color?0:1;
    const auto& d=*layers[k];
    if(v.color!=checked[k].color||x<d.x1||x>d.x2||y<d.y1||y>d.y2||
       !(std::abs(v.z-checked[k].z)<.25))continue;
    ++counts[k];out[k].mask[i]=1;
    auto& b=out[k].box;
    b.x1=std::min(b.x1,float(x));b.x2=std::max(b.x2,float(x+1));
    b.y1=std::min(b.y1,float(y));b.y2=std::max(b.y2,float(y+1));
  }
  if(counts[0]+counts[1]<.70*total)return {};
  for(int k=0;k<2;++k){
    const auto& b=*layers[k];
    if(counts[k]<.55*(b.x2-b.x1)*(b.y2-b.y1)||bboxIoU(b,out[k].box)<.72)return {};
  }
  return out;
}
}
