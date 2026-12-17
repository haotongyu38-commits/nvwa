#pragma once
#include <nvwa_common/yolo_seg_decode.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <vector>
namespace nvwa_trt {
constexpr int r9_size=384,r9_anchors=3024,r9_channels=29,r9_max_batch=8;
constexpr size_t r9_input_elements=3ULL*r9_size*r9_size;
constexpr size_t r9_output_elements=size_t(r9_channels)*r9_anchors;
struct R9Roi {
  double scale=1.,tx=0.,ty=0.;
  nvwa::PoseBox expected;
  cv::Point2d back(double x,double y)const{return {(x-tx)/scale,(y-ty)/scale};}
};
// Exact clean inference crop from build_r9_cube_keypoints.py and
// test_r9_three_yolo_live.py: mask bbox (pixel edges), 1.30 square,
// 5x5 ellipse dilation, fill 114, edge-coordinate inverse.
// Restrict isolation to mask bbox + dilation halo (identical constant
// background outside), instead of allocating a full RGB image per ROI.
inline std::optional<R9Roi> prepareR9Roi(const cv::Mat& rgb,
    const nvwa::SegInstance& seg,float* chw,double padding=1.30){
  if(!std::isfinite(padding)||padding<1.||!chw||rgb.empty()||rgb.type()!=CV_8UC3||
     seg.mask.size()!=size_t(rgb.rows)*rgb.cols)return {};
  const cv::Mat mask(rgb.rows,rgb.cols,CV_8UC1,const_cast<uint8_t*>(seg.mask.data()));
  const cv::Rect box=cv::boundingRect(mask);
  if(box.width<4||box.height<4)return {};
  const double side=padding*std::max(box.width,box.height);
  R9Roi roi;roi.scale=r9_size/side;
  roi.tx=r9_size*.5-roi.scale*(box.x+box.width*.5);
  roi.ty=r9_size*.5-roi.scale*(box.y+box.height*.5);
  roi.expected.x1=float(roi.scale*box.x+roi.tx);
  roi.expected.y1=float(roi.scale*box.y+roi.ty);
  roi.expected.x2=float(roi.scale*(box.x+box.width)+roi.tx);
  roi.expected.y2=float(roi.scale*(box.y+box.height)+roi.ty);
  const cv::Rect halo=cv::Rect(box.x-2,box.y-2,box.width+4,box.height+4)&cv::Rect(0,0,rgb.cols,rgb.rows);
  cv::Mat dilated;
  cv::dilate(mask(halo),dilated,cv::getStructuringElement(cv::MORPH_ELLIPSE,{5,5}),
    {-1,-1},1,cv::BORDER_CONSTANT|cv::BORDER_ISOLATED,cv::Scalar(0));
  cv::Mat isolated(halo.size(),CV_8UC3,cv::Scalar(114,114,114)),patch;
  rgb(halo).copyTo(isolated,dilated);
  const cv::Matx23d A(roi.scale,0.,roi.tx+(roi.scale-1.)*.5+roi.scale*halo.x,
    0.,roi.scale,roi.ty+(roi.scale-1.)*.5+roi.scale*halo.y);
  cv::warpAffine(isolated,patch,A,{r9_size,r9_size},cv::INTER_LINEAR,cv::BORDER_CONSTANT,cv::Scalar(114,114,114));
  constexpr size_t plane=size_t(r9_size)*r9_size;
  for(int y=0;y<r9_size;++y){
    const auto* row=patch.ptr<cv::Vec3b>(y);
    for(int x=0;x<r9_size;++x){
      const size_t i=size_t(y)*r9_size+x;
      for(int c=0;c<3;++c)chw[size_t(c)*plane+i]=row[x][c]*(1.f/255.f);
    }
  }
  return roi;
}
struct R9Keypoints {
  std::array<nvwa::PoseKeypoint2D,8> points{};
  int count=0;float score=0.f;
  // Audit only: eight slots per selected raw anchor, not eight valid points.
  int raw_count=0,after_conf=0;
  const char* audit_reason="NO_RAW_OUTPUT";
};
// Output [29,3024] for ONE batch element. The original detector BBox
// and class remain unchanged. Do not substitute the ROI head's class.
inline R9Keypoints decodeR9Roi(const float* raw,const R9Roi& roi,int width,int height){
  R9Keypoints result;
  if(!raw||width<=0||height<=0||!(roi.scale>0.))return result;
  auto at=[&](int a,int c){return raw[size_t(c)*r9_anchors+a];};
  int best=-1;float merit=0.f;nvwa::PoseBox best_box;
  auto candidate=[&](int a,nvwa::PoseBox& b){
    const float c=at(a,4),x=at(a,0),y=at(a,1),w=at(a,2),h=at(a,3);
    if(!std::isfinite(c)||c<.25f||c>1.f||!std::isfinite(x)||!std::isfinite(y)||
       !std::isfinite(w)||!std::isfinite(h)||w<=0||h<=0)return false;
    b.x1=x-w*.5f;b.x2=x+w*.5f;b.y1=y-h*.5f;b.y2=y+h*.5f;b.score=c;
    return nvwa::bboxIoU(b,roi.expected)>=.40f;
  };
  for(int a=0;a<r9_anchors;++a){
    nvwa::PoseBox b;if(!candidate(a,b))continue;
    const float q=b.score*nvwa::bboxIoU(b,roi.expected);
    if(q>merit){merit=q;best=a;best_box=b;}
  }
  if(best<0){result.audit_reason="NO_ROI_ANCHOR";return result;}
  auto decode=[&](int anchor){
    R9Keypoints result;
    result.score=at(anchor,4);
    result.raw_count=8;result.audit_reason="DECODED";
    for(int k=0;k<8;++k){
      const float x=at(anchor,5+3*k),y=at(anchor,6+3*k),c=at(anchor,7+3*k);
      if(std::isfinite(c)&&c>=.50f&&c<=1.f)++result.after_conf;
      if(!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(c)||c<.50f||c>1.f||
         x<0||y<0||x>=r9_size||y>=r9_size)continue;
      const auto p=roi.back(x,y);
      if(!std::isfinite(p.x)||!std::isfinite(p.y)||p.x<0||p.y<0||p.x>=width||p.y>=height)continue;
      result.points[k]={float(p.x),float(p.y),c};
    }
    // Don't fabricate or relabel coincident corners. They cannot both be used
    // as independent PnP correspondences. Conservative confidence invalidation.
    for(int i=0;i<8;++i)for(int j=i+1;j<8;++j){
      auto& a=result.points[i];auto& b=result.points[j];
      if(a.confidence<=0||b.confidence<=0)continue;
      if(std::hypot(a.x-b.x,a.y-b.y)*roi.scale<2.){
        if(a.confidence>=b.confidence)b={};else a={};
      }
    }
    for(const auto& p:result.points)if(p.confidence>=.5f)++result.count;
    if(!result.count)result.audit_reason=result.after_conf==0?"LOW_CONF":"INVALID_OR_DUPLICATE_COORDS";
    return result;
  };
  result=decode(best);
  // Only retry another complete prediction for the same instance. Never
  // combine corner indices from independently oriented cube predictions.
  float recovered_merit=0.f;
  R9Keypoints recovered;
  for(int a=0;a<r9_anchors;++a){
    if(a==best)continue;
    nvwa::PoseBox box;
    if(!candidate(a,box))continue;
    const float quality=box.score*nvwa::bboxIoU(box,roi.expected);
    if(quality<.90f*merit)continue;
    const float overlap=nvwa::bboxIoU(box,best_box);
    if(overlap<.50f){
      R9Keypoints ambiguous;
      ambiguous.audit_reason="ROI_AMBIGUOUS";
      return ambiguous;
    }
    if(result.count>=4||overlap<.80f||quality<=recovered_merit)continue;
    const auto alternative=decode(a);
    if(alternative.count<4)continue;
    // A line of confident corners cannot constrain a projected cube face.
    std::vector<cv::Point2f> points,hull;
    for(const auto& p:alternative.points)
      if(p.confidence>=.5f)points.emplace_back(p.x,p.y);
    cv::convexHull(points,hull);
    const double area=cv::contourArea(hull)*roi.scale*roi.scale;
    if(area<.03*(box.x2-box.x1)*(box.y2-box.y1))continue;
    recovered=alternative;
    recovered_merit=quality;
  }
  if(recovered_merit>0.f){
    recovered.audit_reason="SAME_INSTANCE_ANCHOR";
    return recovered;
  }
  return result;
}
// Two ROI scales can rotate the corner labels by a quarter turn. Require
// the previously supported corners to coincide under a single cyclic shift.
inline bool agreesWithPartial(const nvwa::PoseBox& partial,const R9Keypoints& retry){
  if(retry.count<4)return false;
  const double tolerance=.10*std::min(partial.x2-partial.x1,partial.y2-partial.y1);
  for(int shift=0;shift<4;++shift){
    int shared=0,observed=0;
    for(int i=0;i<8;++i){
      const auto& a=partial.keypoints[i];
      if(!(a.confidence>=.5f))continue;
      ++observed;
      const auto& b=retry.points[(i/4)*4+(i+shift)%4];
      if(b.confidence>=.5f&&std::hypot(a.x-b.x,a.y-b.y)<=tolerance)++shared;
    }
    if(shared>=2&&shared==observed)return true;
  }
  return false;
}
inline int r9ValidCorners(const nvwa::PoseBox& b){
  return int(std::count_if(b.keypoints.begin(),b.keypoints.end(),[](const auto& p){
    return std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.confidence)&&p.confidence>=.5f;
  }));
}
}
