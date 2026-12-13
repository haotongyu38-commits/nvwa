#pragma once
#include <nvwa_common/yolo_pose_decode.hpp>
#include <cstdint>
#include <string>
#include <utility>

namespace nvwa {
// CPU reference contract for raw YOLO11-seg. Prototype layout is NCHW
// [1,M,PH,PW]; detections [1,4+C+M,N] or [1,N,4+C+M].
// No objectness, integrated NMS, dynamic axes or guessed prototype layout.
struct SegInstance {
  PoseBox box;
  std::vector<uint8_t> mask; // original image grid; 0 or 1
};
struct SegFrame {
  std::string reason="INVALID_LAYOUT";
  std::vector<SegInstance> instances;
  // Nonempty only for relaxed debug previews; never serialize as geometry input.
  std::string strict_rejection{};
};
enum class SegDecodePolicy { Strict, Preview };
inline SegFrame decodeSeg(const PoseTensorView& det,const std::vector<float>& proto,
    size_t classes,size_t masks,int pw,int ph,int nw,int nh,int iw,int ih,
    LetterboxTransform lb,float conf=.5f,float iou=.5f,SegDecodePolicy policy=SegDecodePolicy::Strict,
    float proposal_max_conf=0.f){
  if(!det.values||!det.anchors||det.anchors>100000||classes<1||classes>128||
     masks<1||masks>64||det.channels!=4+classes+masks||
     pw<1||ph<1||pw>512||ph>512||nw<1||nh<1||nw>2048||nh>2048||
     iw<1||ih<1||iw>4096||ih>4096||proto.size()!=masks*size_t(pw)*ph||
     !std::isfinite(lb.scale)||lb.scale<=0||!std::isfinite(lb.pad_x)||
     !std::isfinite(lb.pad_y)||lb.pad_x<0||lb.pad_y<0||
     lb.pad_x+iw*lb.scale>nw+.51f||lb.pad_y+ih*lb.scale>nh+.51f||
     !(conf>0&&conf<=1)||!(iou>0&&iou<1)||
     (proposal_max_conf!=0.f&&(!std::isfinite(proposal_max_conf)||proposal_max_conf<=conf||proposal_max_conf>1.f)))
    return {};
  if(!std::all_of(proto.begin(),proto.end(),[](float x){return std::isfinite(x);}))
    return {"INVALID_PROTOTYPES",{}};
  struct Candidate{PoseBox box;size_t anchor;};
  std::vector<Candidate> candidates;
  std::string rejection;
  const auto preview=policy==SegDecodePolicy::Preview;
  for(size_t a=0;a<det.anchors;++a){
    int cls=-1;float score=-1;
    for(size_t c=0;c<classes;++c){
      const float p=det.at(a,4+c);
      if(!std::isfinite(p)||p<0||p>1)return {"INVALID_CLASS_SCORE",{}};
      if(p>score){score=p;cls=int(c);}
    }
    if(score<conf)continue;
    // Optional crop-only proposals: original global admission is unchanged.
    if(proposal_max_conf>0.f&&(score>=proposal_max_conf||cls>1))continue;
    const float x=det.at(a,0),y=det.at(a,1),w=det.at(a,2),h=det.at(a,3);
    PoseBox box;
    box.x1=(x-w/2-lb.pad_x)/lb.scale;box.y1=(y-h/2-lb.pad_y)/lb.scale;
    box.x2=(x+w/2-lb.pad_x)/lb.scale;box.y2=(y+h/2-lb.pad_y)/lb.scale;
    box.class_id=cls;box.score=score;
    if(!std::isfinite(box.x1)||!std::isfinite(box.y1)||!std::isfinite(box.x2)||
       !std::isfinite(box.y2)||box.x2<=box.x1||box.y2<=box.y1)
      return {"INVALID_BOX",{}};
    // Strict geometry keeps its original fail-closed contract. In debug
    // preview only, clip to visible pixels before integer conversion.
    if(box.x1<0||box.y1<0||box.x2>iw||box.y2>ih) {
      if(!preview)return {"CLIPPED_INSTANCE",{}};
      rejection="CLIPPED_INSTANCE";
      box.x1=std::clamp(box.x1,0.f,float(iw));box.x2=std::clamp(box.x2,0.f,float(iw));
      box.y1=std::clamp(box.y1,0.f,float(ih));box.y2=std::clamp(box.y2,0.f,float(ih));
      if(box.x2<=box.x1||box.y2<=box.y1)continue;
    }
    if(proposal_max_conf>0.f&&(box.x1<5||box.y1<5||box.x2>iw-5||box.y2>ih-5||
        box.x2-box.x1<12.f||box.y2-box.y1<1.12f*(box.x2-box.x1)))continue;
    candidates.push_back({box,a});
    if(candidates.size()>1024)return {"CANDIDATE_BUDGET",{}};
  }
  std::sort(candidates.begin(),candidates.end(),[](const Candidate& a,const Candidate& b){
    return a.box.score>b.box.score;});
  std::vector<Candidate> selected;
  for(const auto& c:candidates){
    bool suppressed=false;
    for(const auto& k:selected)if(bboxIoU(c.box,k.box)>iou){
      if(c.box.class_id!=k.box.class_id){
        if(!preview)return {"CLASS_CONFLICT",{}};
        if(rejection.empty())rejection="CLASS_CONFLICT";
        continue;
      }
      suppressed=true;
    }
    if(!suppressed)selected.push_back(c);
    // Limit extra mask allocations; proposals are not detections.
    if(proposal_max_conf>0.f&&selected.size()>=4)break;
    if(selected.size()>32||selected.size()*size_t(iw)*ih>64000000)
      return {"MASK_BUDGET",{}};
  }
  SegFrame out{"NO_SEGMENTATION",{}};
  const size_t plane=size_t(pw)*ph;
  for(const auto& c:selected){
    std::vector<float> logits(plane,0.f);
    for(size_t m=0;m<masks;++m){
      const float weight=det.at(c.anchor,4+classes+m);
      if(!std::isfinite(weight))return {"INVALID_COEFFICIENT",{}};
      for(size_t p=0;p<plane;++p)logits[p]+=weight*proto[m*plane+p];
    }
    if(!std::all_of(logits.begin(),logits.end(),[](float x){return std::isfinite(x);}))
      return {"INVALID_LOGITS",{}};
    SegInstance inst{c.box,std::vector<uint8_t>(size_t(iw)*ih,0)};
    size_t count=0;
    for(int y=std::max(0,int(std::floor(c.box.y1)));y<std::min(ih,int(std::ceil(c.box.y2)));++y)
      for(int x=std::max(0,int(std::floor(c.box.x1)));x<std::min(iw,int(std::ceil(c.box.x2)));++x){
        if(x+.5f<c.box.x1||x+.5f>=c.box.x2||y+.5f<c.box.y1||y+.5f>=c.box.y2)continue;
        const float u=std::clamp(( (x+.5f)*lb.scale+lb.pad_x)*pw/nw-.5f,0.f,float(pw-1));
        const float v=std::clamp(( (y+.5f)*lb.scale+lb.pad_y)*ph/nh-.5f,0.f,float(ph-1));
        const int x0=int(u),y0=int(v),x1=std::min(x0+1,pw-1),y1=std::min(y0+1,ph-1);
        const float dx=u-x0,dy=v-y0;
        const float z=(1-dy)*((1-dx)*logits[size_t(y0)*pw+x0]+dx*logits[size_t(y0)*pw+x1])+
          dy*((1-dx)*logits[size_t(y1)*pw+x0]+dx*logits[size_t(y1)*pw+x1]);
        // sigmoid(z)>0.5 iff z>0; avoid exponent overflow.
        if(z>0){inst.mask[size_t(y)*iw+x]=1;++count;}
      }
    if(count<16){
      if(!preview)return {"INSUFFICIENT_MASK",{}};
      if(rejection.empty())rejection="INSUFFICIENT_MASK";
      continue;
    }
    out.instances.push_back(std::move(inst));
  }
  if(!rejection.empty()){
    out.strict_rejection=rejection;
    out.reason="PREVIEW_"+rejection;
  }else if(!out.instances.empty())out.reason="SEG_CANDIDATES";
  return out;
}
// Safe owning-buffer entry point for runtime callers. Reject truncated buffers
// before constructing a view; the low-level view requires caller-owned length.
inline SegFrame decodeSegBuffer(const std::vector<float>& raw,size_t anchors,
    size_t classes,size_t masks,bool channels_first,const std::vector<float>& proto,
    int pw,int ph,int nw,int nh,int iw,int ih,LetterboxTransform lb,
    float conf=.5f,float iou=.5f,SegDecodePolicy policy=SegDecodePolicy::Strict,
    float proposal_max_conf=0.f){
  if(!anchors||anchors>100000||classes<1||classes>128||masks<1||masks>64||
     raw.size()!=anchors*(4+classes+masks))return {};
  return decodeSeg({raw.data(),anchors,4+classes+masks,channels_first},proto,
    classes,masks,pw,ph,nw,nh,iw,ih,lb,conf,iou,policy,proposal_max_conf);
}
} // namespace nvwa
