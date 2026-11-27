#include <nvwa_common/preview_size_evidence.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
static FaceOutline face(double w,double h){
  FaceOutline f;
  f.corners={Eigen::Vector3d(0,0,1),Eigen::Vector3d(w,0,1),Eigen::Vector3d(w,h,1),Eigen::Vector3d(0,h,1)};
  f.side_supported.fill(true);f.corner_supported.fill(true);return f;
}
int main(){
  MeasuredCuboid m;m.outlines={face(.33,.19)};
  auto s=previewSizeEvidence(m);assert(s.rejects_top&&s.outline_m>.32&&m.longest_m==0);
  m.outlines={face(.19,.18)};assert(!previewSizeEvidence(m).rejects_top);
  m.outlines={face(.33,.19)};m.outlines[0].side_supported[2]=false;
  assert(!previewSizeEvidence(m).rejects_top); // one-plane cropped outline remains uncertain
  m.plane_count=3;
  auto multi=previewSizeEvidence(m);
  assert(multi.rejects_top&&multi.reason=="MULTI_PLANE_OUTLINE_GT_260MM");
  m.outlines={face(.26,.19)};m.plane_count=3;
  assert(!previewSizeEvidence(m).rejects_top); // threshold is strict
  m.outlines={face(.41,.19)};
  assert(!previewSizeEvidence(m).rejects_top); // oversized merged/background mask is not a top veto
  m.outlines.clear();m.longest_m=.31;assert(previewSizeEvidence(m).rejects_top);
  m.longest_m=.50;assert(!previewSizeEvidence(m).rejects_top);
  SegInstance a;a.box.x1=10;a.box.x2=90;a.box.y1=20;a.box.y2=90;a.mask.resize(10000,1);
  auto p=a.box;p.class_id=2;p.y2=110;
  assert(previewPoseAssociation(p,{a},{false},100,100)==0);
  assert(previewPoseAssociation(p,{a,a},{false,false},100,100)==-1);
  assert(previewPoseAssociation(p,{a},{true},100,100)==-1);
  std::cout<<"PASS preview size and association fixtures\n";
}
