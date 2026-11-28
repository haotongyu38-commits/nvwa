#include <nvwa_common/preview_instance_quality.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
int main(){
  const int w=100,h=100;
  SegInstance a;a.box.x1=10;a.box.y1=10;a.box.x2=80;a.box.y2=80;a.box.score=.8;a.box.class_id=0;
  a.mask.resize(w*h);
  for(int y=10;y<80;++y)for(int x=10;x<80;++x)a.mask[y*w+x]=1;
  auto b=a;b.box.score=.9;
  auto d=duplicatePreviewMasks({a,b},{false,false},w,h);
  assert(d[0]&&!d[1]);
  b.box.class_id=2;d=duplicatePreviewMasks({a,b},{false,false},w,h);
  assert(!d[0]&&!d[1]);
  cv::Mat mask(h,w,CV_8UC1,a.mask.data());
  cv::Mat hsv(h,w,CV_8UC3,cv::Scalar(0,0,160));
  assert(previewBackgroundMask(hsv,mask));
  hsv.setTo(cv::Scalar(110,180,120));assert(!previewBackgroundMask(hsv,mask));
  hsv.setTo(cv::Scalar(110,180,30));assert(!previewBackgroundMask(hsv,mask));
  PoseBox proposal=a.box;proposal.class_id=2;
  assert(topExplainedByBaseMasks(proposal,{a},{0},{},w,h));
  auto upper=a;auto lower=a;
  for(int y=0;y<h;++y)for(int x=0;x<w;++x){
    if(y>=45)upper.mask[y*w+x]=0;
    if(y<45)lower.mask[y*w+x]=0;
  }
  assert(topExplainedByBaseMasks(proposal,{upper,lower},{0,1},{},w,h));
  assert(!topExplainedByBaseMasks(proposal,{upper,lower},{0},{},w,h));
  assert(!topExplainedByBaseMasks(proposal,{upper,lower},{0,1},{0},w,h));
  auto extended=proposal;extended.y1=0;
  assert(!topExplainedByBaseMasks(extended,{a},{0},{},w,h));
  hsv.setTo(cv::Scalar(0,180,160));
  assert(previewRegionColor(hsv,proposal,w,h,&a.mask)==0);
  hsv.setTo(cv::Scalar(110,180,160));
  assert(previewRegionColor(hsv,proposal,w,h)==1);
  hsv.rowRange(0,45).setTo(cv::Scalar(0,180,160));
  assert(previewRegionColor(hsv,proposal,w,h)==2);
  hsv.setTo(cv::Scalar(0,0,160));
  assert(previewRegionColor(hsv,proposal,w,h)==-1);
  std::cout<<"PASS preview instance quality fixtures\n";
}
