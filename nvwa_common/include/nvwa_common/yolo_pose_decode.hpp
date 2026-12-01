#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <vector>
namespace nvwa {
// Ultralytics YOLO11-Pose, 3 classes, 8 keypoints [x,y,confidence].
// Expected float tensor channels = 4 + 3 + 8*3 = 31. Does NOT include
// legacy YOLOv5 objectness. The caller must verify engine binding shape.
struct PoseKeypoint2D {float x=0,y=0,confidence=0;};
struct PoseBox {
  float x1=0,y1=0,x2=0,y2=0,score=0;
  int class_id=-1;
  std::array<PoseKeypoint2D,8> keypoints{};
};
struct PoseTensorView {
  const float* values=nullptr;
  size_t anchors=0,channels=31;
  bool channels_first=true;
  float at(size_t anchor,size_t channel)const {
    return channels_first?values[channel*anchors+anchor]:
                          values[anchor*channels+channel];
  }
};
struct LetterboxTransform {
  float scale=1,pad_x=0,pad_y=0;
};
inline float bboxIoU(const PoseBox& a,const PoseBox& b) {
  float x1=std::max(a.x1,b.x1),y1=std::max(a.y1,b.y1);
  float x2=std::min(a.x2,b.x2),y2=std::min(a.y2,b.y2);
  float intersection=std::max(0.f,x2-x1)*std::max(0.f,y2-y1);
  float A=std::max(0.f,a.x2-a.x1)*std::max(0.f,a.y2-a.y1);
  float B=std::max(0.f,b.x2-b.x1)*std::max(0.f,b.y2-b.y1);
  return intersection/std::max(1e-8f,A+B-intersection);
}
inline std::vector<PoseBox> decodeYolo11Pose(
    const PoseTensorView& output,
    LetterboxTransform lb,
    float confidence_threshold=0.5f,
    float nms_iou_threshold=0.5f,
    size_t max_detections=100,bool decode_keypoints=true) {
  if(!output.values || output.channels!=31||output.anchors==0||
     !(lb.scale>0) || confidence_threshold<0 || confidence_threshold>1 ||
     nms_iou_threshold<0 || nms_iou_threshold>1)
    throw std::invalid_argument("bad YOLO11-Pose output or letterbox");
  std::vector<PoseBox> candidates;
  candidates.reserve(std::min<size_t>(output.anchors,1000));
  auto undo=[&](float pixel,float pad){return (pixel-pad)/lb.scale;};
  for(size_t i=0;i<output.anchors;++i){
    int cls=0;
    float score=output.at(i,4);
    for(int j=1;j<3;++j)if(output.at(i,4+j)>score){
      score=output.at(i,4+j);cls=j;
    }
    if(!std::isfinite(score)||score<confidence_threshold)continue;
    const float cx=output.at(i,0),cy=output.at(i,1);
    const float w=output.at(i,2),h=output.at(i,3);
    if(!std::isfinite(cx)||!std::isfinite(cy)||!(w>0)||!(h>0))continue;
    PoseBox box;
    box.x1=undo(cx-w/2,lb.pad_x);box.y1=undo(cy-h/2,lb.pad_y);
    box.x2=undo(cx+w/2,lb.pad_x);box.y2=undo(cy+h/2,lb.pad_y);
    box.score=score;box.class_id=cls;
    if(decode_keypoints)for(int k=0;k<8;++k){
      const float x=output.at(i,7+3*k),y=output.at(i,8+3*k);
      const float c=output.at(i,9+3*k);
      box.keypoints[k]={undo(x,lb.pad_x),undo(y,lb.pad_y),c};
    }
    candidates.push_back(box);
  }
  std::sort(candidates.begin(),candidates.end(),[](const PoseBox& a,const PoseBox& b){
    return a.score>b.score;});
  std::vector<PoseBox> selected;
  for(const auto& candidate:candidates) {
    bool suppressed=false;
    for(const auto& existing:selected) {
      if(candidate.class_id==existing.class_id &&
         bboxIoU(candidate,existing)>nms_iou_threshold) {
        suppressed=true;break;
      }
    }
    if(!suppressed)selected.push_back(candidate);
    if(selected.size()>=max_detections)break;
  }
  return selected;
}
} // namespace nvwa
