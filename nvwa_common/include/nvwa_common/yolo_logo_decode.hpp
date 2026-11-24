#include <string>
#pragma once
#include <nvwa_common/yolo_pose_decode.hpp>
namespace nvwa {
struct LogoDetection {
  PoseBox box;
  bool valid=false;
  std::string reason="NO_LOGO";
};
// One-class YOLO11 Detect raw [1,5,N] / [1,N,5]. No invented physical corners.
inline LogoDetection decodeLogo(const PoseTensorView& t,LetterboxTransform lb,int width,int height,
    float confidence=.8f,float iou=.5f){
  if(!t.values||t.channels!=5||!t.anchors||t.anchors>100000||width<=0||height<=0||
     !std::isfinite(lb.scale)||lb.scale<=0||!std::isfinite(lb.pad_x)||!std::isfinite(lb.pad_y)||
     !std::isfinite(confidence)||confidence<=0||confidence>1||!std::isfinite(iou)||iou<=0||iou>=1)
    throw std::invalid_argument("Invalid logo tensor or thresholds");
  std::vector<PoseBox> boxes;
  for(size_t i=0;i<t.anchors;++i){
    const float s=t.at(i,4),x=t.at(i,0),y=t.at(i,1),w=t.at(i,2),h=t.at(i,3);
    if(!std::isfinite(s)||s<confidence||s>1||!std::isfinite(x)||!std::isfinite(y)||
       !std::isfinite(w)||!std::isfinite(h)||w<=0||h<=0)continue;
    PoseBox b;b.score=s;b.class_id=0;
    b.x1=(x-w/2-lb.pad_x)/lb.scale;b.x2=(x+w/2-lb.pad_x)/lb.scale;
    b.y1=(y-h/2-lb.pad_y)/lb.scale;b.y2=(y+h/2-lb.pad_y)/lb.scale;
    if(!std::isfinite(b.x1)||!std::isfinite(b.x2)||!std::isfinite(b.y1)||!std::isfinite(b.y2)||
       b.x2-b.x1<4||b.y2-b.y1<4)continue;
    boxes.push_back(b);
  }
  if(boxes.empty())return {};
  std::sort(boxes.begin(),boxes.end(),[](const auto& a,const auto& b){return a.score>b.score;});
  const auto& best=boxes.front();
  for(size_t i=1;i<boxes.size();++i)if(bboxIoU(best,boxes[i])<=iou)return {{},false,"AMBIGUOUS_LOGO"};
  if(best.x1<0||best.y1<0||best.x2>=width||best.y2>=height)return {{},false,"CLIPPED_LOGO"};
  return {best,true,"BBOX_CENTER_ONLY"};
}
}
