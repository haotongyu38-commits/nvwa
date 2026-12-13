#pragma once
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
      if(!(d.score>=.70f&&d.score<=1.f)||(d.class_id!=b.class_id&&d.class_id!=2))continue;
      const float iou=bboxIoU(b,d);
      if(iou>best){best=iou;anchor=&d;}
    }
    auto blend=[&](const PoseBox& q,float fraction){
      b.x1+=fraction*(q.x1-b.x1);b.x2+=fraction*(q.x2-b.x2);
      b.y1+=fraction*(q.y1-b.y1);b.y2+=fraction*(q.y2-b.y2);
    };
    if(anchor)blend(*anchor,.75f);
    auto match=last_.end();
    best=.50f;
    for(auto it=last_.begin();it!=last_.end();++it){
      if(it->class_id!=b.class_id)continue;
      const float iou=bboxIoU(b,*it);
      if(iou>best){match=it;best=iou;}
    }
    if(match!=last_.end()){
      const float dx=(b.x1+b.x2-match->x1-match->x2)*.5f;
      const float dy=(b.y1+b.y2-match->y1-match->y2)*.5f;
      const float motion=std::hypot(dx,dy)/std::max(1.f,std::min(b.x2-b.x1,b.y2-b.y1));
      // Fast camera movement follows the live center. Damp width/height separately.
      const float x=(b.x1+b.x2)*.5f,y=(b.y1+b.y2)*.5f;
      blend(*match,.73f);
      const float follow=std::clamp((motion-.012f)*10.f,0.f,1.f);
      const float tx=follow*(x-(b.x1+b.x2)*.5f),ty=follow*(y-(b.y1+b.y2)*.5f);
      b.x1+=tx;b.x2+=tx;b.y1+=ty;b.y2+=ty;
      last_.erase(match);
    }
    now_.push_back(b);
    return b;
  }
};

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
