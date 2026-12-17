#include "r9_roi_observation.hpp"
#include <cassert>
#include <iostream>
int main(){
  using namespace nvwa_trt;
  cv::Mat rgb(100,160,CV_8UC3,cv::Scalar(70,100,130));
  nvwa::SegInstance s;s.mask.assign(16000,0);
  for(int y=20;y<80;++y)for(int x=50;x<110;++x)s.mask[size_t(y)*160+x]=1;
  std::vector<float> in(r9_input_elements);
  auto roi=prepareR9Roi(rgb,s,in.data());assert(roi);
  const auto p=roi->back(192,192);assert(cv::norm(p-cv::Point2d(80,50))<1e-8);
  assert(std::abs(in[0]-114.f/255)<1e-6);
  assert(std::abs(in[192*384+192]-70.f/255)<1e-6);
  assert(std::abs(in[384*384+192*384+192]-100.f/255)<1e-6);
  // Compare optimized source crop against exact Python-style full-frame
  // masking and pixel-center affine, including clipped and odd-size ROIs.
  cv::Mat mask(100,160,CV_8UC1,s.mask.data()),dilated,full(100,160,CV_8UC3,cv::Scalar(114,114,114)),patch;
  cv::dilate(mask,dilated,cv::getStructuringElement(cv::MORPH_ELLIPSE,{5,5}));
  rgb.copyTo(full,dilated);
  cv::warpAffine(full,patch,cv::Matx23d(roi->scale,0,roi->tx+(roi->scale-1)*.5,0,roi->scale,roi->ty+(roi->scale-1)*.5),
    {384,384},cv::INTER_LINEAR,cv::BORDER_CONSTANT,cv::Scalar(114,114,114));
  for(int y=0;y<384;++y)for(int x=0;x<384;++x)for(int c=0;c<3;++c)
    assert(std::abs(in[size_t(c)*384*384+y*384+x]-patch.at<cv::Vec3b>(y,x)[c]/255.f)<=2.f/255);
  std::vector<float> raw(r9_output_elements,0.f);
  auto set=[&](int ch,float value){raw[size_t(ch)*r9_anchors]=value;};
  set(0,192);set(1,192);set(2,roi->expected.x2-roi->expected.x1);set(3,roi->expected.y2-roi->expected.y1);set(4,.9f);
  for(int k=0;k<8;++k){set(5+3*k,90+20*k);set(6+3*k,100+10*k);set(7+3*k,.9f);}
  set(7+3*7,.1f);
  const auto result=decodeR9Roi(raw.data(),*roi,160,100);
  assert(result.count==7&&result.points[7].confidence==0);
  assert(result.raw_count==8&&result.after_conf==7&&std::string(result.audit_reason)=="DECODED");
  assert(cv::norm(roi->back(90,100)-cv::Point2d(result.points[0].x,result.points[0].y))<1e-4);
  set(5+3,90);set(6+3,100);
  assert(decodeR9Roi(raw.data(),*roi,160,100).count==6);
  for(int k=0;k<8;++k)set(7+3*k,.1f);
  const auto low=decodeR9Roi(raw.data(),*roi,160,100);
  assert(low.count==0&&low.raw_count==8&&low.after_conf==0&&std::string(low.audit_reason)=="LOW_CONF");
  auto alt=[&](int ch,float value){raw[size_t(ch)*r9_anchors+1]=value;};
  for(int c=0;c<5;++c)alt(c,raw[size_t(c)*r9_anchors]);
  alt(4,.85f);
  for(int i=0;i<4;++i){
    alt(5+3*i,100+120*(i%2));alt(6+3*i,100+120*(i/2));alt(7+3*i,.8f);
  }
  auto recovered=decodeR9Roi(raw.data(),*roi,160,100);
  assert(recovered.count==4&&std::string(recovered.audit_reason)=="SAME_INSTANCE_ANCHOR");
  auto partial=roi->expected;
  partial.x2=partial.y2=60;partial.x1=partial.y1=0;
  partial.keypoints[0]=recovered.points[1];
  partial.keypoints[1]=recovered.points[2];
  assert(agreesWithPartial(partial,recovered));  // common cyclic permutation
  partial.keypoints[1]=recovered.points[3];
  assert(!agreesWithPartial(partial,recovered)); // independent slot reassignment
  auto zoom=prepareR9Roi(rgb,s,in.data(),1.12);
  assert(zoom&&zoom->scale>roi->scale&&cv::norm(zoom->back(192,192)-p)<1e-8);
  alt(4,.5f);assert(decodeR9Roi(raw.data(),*roi,160,100).count==0);
  alt(4,.85f);
  for(int i=0;i<4;++i){alt(5+3*i,100+20*i);alt(6+3*i,100);}
  assert(decodeR9Roi(raw.data(),*roi,160,100).count==0);
  alt(4,0.f);
  set(0,0);set(1,0);
  const auto miss=decodeR9Roi(raw.data(),*roi,160,100);
  assert(miss.count==0&&miss.raw_count==0&&std::string(miss.audit_reason)=="NO_ROI_ANCHOR");
  assert(std::string(decodeR9Roi(nullptr,*roi,160,100).audit_reason)=="NO_RAW_OUTPUT");
  std::cout<<"PASS R9 mask crop / inverse / RGB CHW / keypoint layout\n";
}
