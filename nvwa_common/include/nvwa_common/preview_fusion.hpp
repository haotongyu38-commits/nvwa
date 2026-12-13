#pragma once
#include <nvwa_common/preview_size_evidence.hpp>
#include <opencv2/core.hpp>
namespace nvwa {
struct PreviewFusion {
  std::vector<int> pose_to_seg,seg_to_pose;
};
// Optional observer of the actual ROI association. The most competitive
// rejected pose is useful when a single detection covers half a stack.
struct PreviewMatchAudit {
  int pose=-1,matched=-1;
  double iou=0.,coverage=0.,score=0.,seg_gap=0.,pose_gap=0.;
  const char* reason="INVALID_OR_MERGED";
};
// Same Job acquisition only. Compare independently of class so a wrong
// high-score top cannot defeat a correct base merely by score. Require
// mutual unique best matches; ambiguous competitors remain unmatched.
inline PreviewFusion fusePreviewInstances(const std::vector<PoseBox>& poses,
    const std::vector<SegInstance>& segs,const std::vector<bool>& skip_p,
    const std::vector<bool>& skip_s,int w,int h,
    std::vector<PreviewMatchAudit>* audit=nullptr){
  if(audit)audit->assign(segs.size(),{});
  PreviewFusion out{std::vector<int>(poses.size(),-1),std::vector<int>(segs.size(),-1)};
  if(w<=0||h<=0||w>4096||h>4096||poses.size()>100||segs.size()>32)return out;
  auto clip=[&](PoseBox b){
    b.x1=std::clamp(b.x1,0.f,float(w));b.x2=std::clamp(b.x2,0.f,float(w));
    b.y1=std::clamp(b.y1,0.f,float(h));b.y2=std::clamp(b.y2,0.f,float(h));return b;
  };
  struct Best {int id=-1;double first=0,second=0;
    void offer(int i,double score){if(score>first){second=first;first=score;id=i;}else second=std::max(second,score);}
    bool unique()const{return id>=0&&first>=.50&&first-second>=.10;}
  };
  std::vector<Best> pb(poses.size()),sb(segs.size());
  for(size_t j=0;j<segs.size();++j){
    const auto& s=segs[j];
    if((j<skip_s.size()&&skip_s[j])||!validMergeBox(s.box)||s.mask.size()!=size_t(w)*h)continue;
    const auto b=clip(s.box);if(!validMergeBox(b))continue;
    const int x0=int(b.x1),y0=int(b.y1),x1=int(std::ceil(b.x2)),y1=int(std::ceil(b.y2));
    const int step=std::max(1,int(std::ceil(std::sqrt(mergeArea(b)/900.))));
    std::vector<cv::Point> samples;
    for(int y=y0;y<y1;y+=step)for(int x=x0;x<x1;x+=step)
      if(s.mask[size_t(y)*w+x])samples.emplace_back(x,y);
    auto* log=audit?&(*audit)[j]:nullptr;
    if(log)log->reason=samples.size()<24?"SPARSE_MASK":"NO_ELIGIBLE_POSE";
    if(samples.size()<24)continue;
    for(size_t i=0;i<poses.size();++i){
      if((i<skip_p.size()&&skip_p[i])||!validMergeBox(poses[i]))continue;
      const auto a=clip(poses[i]);if(!validMergeBox(a))continue;
      const double iou=bboxIoU(a,b);if(iou<.40&&!log)continue;
      size_t inside=0;
      for(const auto& q:samples)if(q.x>=a.x1&&q.x<a.x2&&q.y>=a.y1&&q.y<a.y2)++inside;
      const double coverage=double(inside)/samples.size();
      const double score=.75*iou+.25*coverage;
      const bool passes=iou>=.40&&coverage>=.65;
      if(log&&(passes?sb[j].id<0||score>sb[j].first:
          sb[j].id<0&&(log->pose<0||score>log->score))){
        log->pose=int(i);log->iou=iou;log->coverage=coverage;log->score=score;
        log->reason=iou<.40?"BOX_IOU":coverage<.65?"MASK_COVERAGE":"ELIGIBLE";
      }
      if(!passes)continue;
      pb[i].offer(int(j),score);sb[j].offer(int(i),score);
    }
  }
  for(size_t i=0;i<pb.size();++i)if(pb[i].unique()){
    const size_t j=size_t(pb[i].id);
    if(sb[j].unique()&&sb[j].id==int(i)){out.pose_to_seg[i]=int(j);out.seg_to_pose[j]=int(i);}
  }
  if(audit)for(size_t j=0;j<sb.size();++j){
    auto& a=(*audit)[j];const auto& b=sb[j];
    if(b.id<0)continue;
    const auto& p=pb[b.id];a.matched=out.seg_to_pose[j];
    a.seg_gap=b.first-b.second;a.pose_gap=p.first-p.second;
    a.reason=b.first<.50?"SCORE":!b.unique()?"SEG_AMBIGUOUS":
      p.id!=int(j)?"NON_MUTUAL":!p.unique()?"POSE_AMBIGUOUS":"MATCHED";
  }
  return out;
}
inline int materialColor(const cv::Mat& hsv,const cv::Mat& mask){
  if(hsv.type()!=CV_8UC3||mask.type()!=CV_8UC1||hsv.size()!=mask.size())return -1;
  size_t n=0,r=0,b=0;
  for(int y=0;y<hsv.rows;y+=4)for(int x=0;x<hsv.cols;x+=4){
    if(!mask.at<uint8_t>(y,x))continue;
    ++n;const auto q=hsv.at<cv::Vec3b>(y,x);
    if(q[1]<65||q[2]<50)continue;
    if(q[0]<=18||q[0]>=165)++r;
    else if(q[0]>=90&&q[0]<=140)++b;
  }
  if(n<32)return -1;
  if(r>=.65*n&&b<=.10*n)return 0;
  if(b>=.65*n&&r<=.10*n)return 1;
  return -1;
}
struct FusedClass {int id=-1;std::string reason="CLASS_CONFLICT";};
inline FusedClass previewFusedClass(int pose,int seg,bool size_reject,int color,bool oriented_top){
  if(size_reject){
    if(color==0||color==1)return {color,"SIZE_COLOR_BASE"};
    return {-1,"SIZE_COLOR_UNCERTAIN"};
  }
  if(oriented_top)return {2,"MIXED_FACE_GEOMETRY"};
  if(pose<0)return {seg,"SEG_ONLY"};
  if(seg<0)return {pose,"POSE_ONLY"};
  if(pose==seg)return {seg,"MODEL_AGREE"};
  return {-1,"CLASS_CONFLICT"};
}
// Geometric correspondence only: no canonical corner permutation inferred.
// Mutual nearest, uniqueness margin and absolute distance gate. Return
// candidate weighted pixels, never mutate raw pose labels or 3D coordinates.
struct PreviewCornerPair {size_t pose,geometry;cv::Point2d pixel;double error;};
inline std::vector<PreviewCornerPair> fusePreviewCorners(
    const std::vector<cv::Point2d>& pose,const std::vector<cv::Point2d>& geo,double gate){
  std::vector<PreviewCornerPair> out;
  if(!(gate>0)||pose.size()>8||geo.size()>64)return out;
  auto nearest=[&](const cv::Point2d& q,const std::vector<cv::Point2d>& v){
    int best=-1;double d=gate,second=gate;
    for(size_t i=0;i<v.size();++i){
      const double r=cv::norm(q-v[i]);if(!std::isfinite(r))continue;
      if(r<d){second=d;d=r;best=int(i);}else if(r<second)second=r;
    }
    return second-d>=2.?best:-1;
  };
  for(size_t i=0;i<pose.size();++i){
    const int j=nearest(pose[i],geo);
    if(j<0||nearest(geo[j],pose)!=int(i))continue;
    out.push_back({i,size_t(j),pose[i]*.25+geo[j]*.75,cv::norm(pose[i]-geo[j])});
  }
  return out;
}
}
