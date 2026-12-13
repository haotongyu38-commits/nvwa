#include <nvwa_common/preview_fusion.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
int main(){
  int w=200,h=100;
  auto make=[&](int cls,int x){
    SegInstance s;s.box.class_id=cls;s.box.x1=x;s.box.x2=x+70;s.box.y1=10;s.box.y2=80;
    s.mask.resize(w*h);for(int y=10;y<80;++y)for(int xx=x;xx<x+70;++xx)s.mask[y*w+xx]=1;
    return s;
  };
  auto a=make(0,5),b=make(1,100);auto pose=a.box;pose.class_id=2;
  auto f=fusePreviewInstances({pose},{a,b},{},{},w,h);
  assert(f.pose_to_seg[0]==0&&f.seg_to_pose[0]==0&&f.seg_to_pose[1]==-1);
  f=fusePreviewInstances({pose,pose},{a,b},{},{},w,h);
  assert(f.pose_to_seg[0]==-1&&f.pose_to_seg[1]==-1);
  f=fusePreviewInstances({pose},{a,a},{},{},w,h);assert(f.pose_to_seg[0]==-1);
  std::vector<PreviewMatchAudit> log;
  auto half=pose;half.y2=46;
  for(const auto& v:std::vector<std::vector<PoseBox>>{{pose},{half},{pose,pose},{},{half,pose}}){
    const auto baseline=fusePreviewInstances(v,{a,b},{},{},w,h);
    const auto audited=fusePreviewInstances(v,{a,b},{},{},w,h,&log);
    assert(audited.pose_to_seg==baseline.pose_to_seg&&audited.seg_to_pose==baseline.seg_to_pose);
    assert(log.size()==2&&log[0].matched==audited.seg_to_pose[0]);
  }
  fusePreviewInstances({half},{a},{},{},w,h,&log);
  assert(std::string(log[0].reason)=="MASK_COVERAGE"&&log[0].coverage<.65);
  fusePreviewInstances({pose,pose},{a},{},{},w,h,&log);
  assert(std::string(log[0].reason)=="SEG_AMBIGUOUS"&&log[0].seg_gap==0.);
  assert(previewFusedClass(2,1,true,1,false).id==1);
  assert(previewFusedClass(2,1,false,1,false).id==-1);
  assert(previewFusedClass(-1,1,false,-1,false).id==1);
  assert(previewFusedClass(2,1,false,-1,true).id==2);
  auto k=fusePreviewCorners({{10,10},{40,40}},{{12,10},{42,40}},12);
  assert(k.size()==2&&std::abs(k[0].pixel.x-11.5)<.001);
  assert(fusePreviewCorners({{10,10}},{{11,10},{9,10}},12).empty());
  std::cout<<"PASS preview fusion fixtures\n";
}
