#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

namespace nvwa {
// Raw YOLO11 Detect: cx,cy,w,h followed by C class probabilities.
// No objectness, no pose keypoints, no integrated NMS.
struct LedBox {
  float x1=0,y1=0,x2=0,y2=0,score=0;
  int color=-1;
};
struct LedDecode {
  bool valid=false;
  std::string reason="NO_LED";
  std::vector<LedBox> boxes;
};
inline float ledIou(const LedBox& a,const LedBox& b){
  const float i=std::max(0.f,std::min(a.x2,b.x2)-std::max(a.x1,b.x1))*
    std::max(0.f,std::min(a.y2,b.y2)-std::max(a.y1,b.y1));
  return i/std::max(1e-8f,(a.x2-a.x1)*(a.y2-a.y1)+(b.x2-b.x1)*(b.y2-b.y1)-i);
}
inline LedDecode decodeLed(const std::vector<float>& raw,std::size_t anchors,
    std::size_t classes,bool channels_first,float scale,float pad_x,float pad_y,
    int width,int height,float threshold=.75f,float margin=.15f,float nms=.5f){
  if(classes<2||classes>16||anchors==0||anchors>100000||
     raw.size()!=anchors*(4+classes)||width<=0||height<=0||
     !std::isfinite(scale)||scale<=0||!std::isfinite(pad_x)||!std::isfinite(pad_y)||
     !(threshold>0&&threshold<=1)||!(margin>0&&margin<=1)||!(nms>0&&nms<1))
    return {false,"INVALID_LAYOUT_OR_CONFIG",{}};
  auto at=[&](std::size_t a,std::size_t c){
    return channels_first?raw[c*anchors+a]:raw[a*(4+classes)+c];
  };
  std::vector<LedBox> candidates;
  for(std::size_t a=0;a<anchors;++a){
    float best=-1,second=-1;int cls=-1;
    for(std::size_t c=0;c<classes;++c){
      const float v=at(a,4+c);
      if(!std::isfinite(v)||v<0||v>1)return {false,"INVALID_PROBABILITY",{}};
      if(v>best){second=best;best=v;cls=int(c);}
      else second=std::max(second,v);
    }
    if(best<threshold)continue;
    if(best-second<margin)return {false,"COLOR_AMBIGUOUS",{}};
    const float x=at(a,0),y=at(a,1),w=at(a,2),h=at(a,3);
    LedBox box{(x-w/2-pad_x)/scale,(y-h/2-pad_y)/scale,
               (x+w/2-pad_x)/scale,(y+h/2-pad_y)/scale,best,cls};
    if(!std::isfinite(box.x1)||!std::isfinite(box.y1)||!std::isfinite(box.x2)||
       !std::isfinite(box.y2)||box.x2-box.x1<4||box.y2-box.y1<4)
      return {false,"INVALID_BOX",{}};
    if(box.x1<0||box.y1<0||box.x2>=width||box.y2>=height)
      return {false,"CLIPPED_LED",{}};
    candidates.push_back(box);
    if(candidates.size()>512)return {false,"TOO_MANY_CANDIDATES",{}};
  }
  std::sort(candidates.begin(),candidates.end(),[](const LedBox& a,const LedBox& b){return a.score>b.score;});
  std::vector<LedBox> selected;
  for(const auto& box:candidates){
    bool suppressed=false;
    for(const auto& kept:selected){
      if(ledIou(box,kept)>nms){
        // Different predicted colors on the same region are conflicting evidence.
        if(box.color!=kept.color)return {false,"COLOR_CONFLICT",{}};
        suppressed=true;
      }
    }
    if(!suppressed)selected.push_back(box);
  }
  if(selected.empty())return {};
  return {true,"COLOR_CANDIDATES",std::move(selected)};
}
} // namespace nvwa
