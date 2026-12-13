#include "b54_geometry.hpp"
#include <cassert>
#include <iostream>
int main(){
  using namespace b54;
  cv::Mat K=(cv::Mat_<double>(3,3)<<600,0,320,0,600,300,0,0,1),D;
  V up(0,-1,0);
  cv::Mat z(600,640,CV_32FC1,cv::Scalar(0)),rgb(600,640,CV_8UC3,cv::Scalar(0,0,0));
  z(cv::Rect(215,140,210,420)).setTo(1.f);
  z(cv::Rect(264,39,112,112)).setTo(1.075f);
  rgb(cv::Rect(264,39,112,56)).setTo(cv::Scalar(0,0,255));
  rgb(cv::Rect(264,95,112,56)).setTo(cv::Scalar(255,0,0));
  auto a=detect(z,rgb,K,D,up,3);
  bool top=false,base=false,tower=false;
  for(const auto& p:a.patches){top|=p.kind==1&&p.direction==0;base|=p.kind==3;}
  for(const auto& t:a.towers)tower|=t.layers==3;
  assert(top&&base&&tower);
  for(const auto& t:a.towers)if(t.layers>=2)assert(t.inferred);
  assert(a.log_summary.find("patches_z0=")!=std::string::npos);
  z.setTo(0);z(cv::Rect(110,195,420,210)).setTo(1.f);
  auto b=detect(z,{},K,D,up,3);
  for(const auto& p:b.patches)assert(p.kind!=1);
  z.setTo(0);z(cv::Rect(215,310,210,290)).setTo(1.f);
  auto c=detect(z,{},K,D,up,3);bool clipped=false;
  for(const auto& p:c.patches)clipped|=p.kind==3&&p.clipped&&p.inferred;
  assert(clipped);
  z.setTo(0);auto empty=detect(z,{},K,D,up,3);assert(empty.patches.empty()&&empty.towers.empty());
  // A horizontal top patch contributes the same nominal block as its
  // vertical face. Deliberately nonsensical in-plane lo/hi must not leak in.
  Patch lower;lower.kind=3;lower.count=2;lower.center=V(0,.35,1.);
  lower.normal=V(0,0,-1);lower.lo=-.70;lower.hi=0.;lower.inferred=true;
  lower.box={200,150,210,420};
  Patch face;face.kind=1;face.count=1;face.center=V(0,-.20,1.175);
  face.normal=up;face.horizontal=true;face.width=face.height=.20;
  face.lo=99.;face.hi=100.;face.red=.96;face.box={255,35,100,50};
  Result probe;probe.patches={lower,face};assemble(probe,up);
  assert(probe.towers.size()==1&&probe.towers[0].layers==3&&probe.towers[0].inferred);
  assert(probe.towers[0].horizontal_top_candidate&&probe.towers[0].direct_color_candidate==0);
  Patch side=face;side.horizontal=false;side.normal=V(0,0,-1);
  side.center=V(0,-.1,1.075);side.lo=0;side.hi=.2;side.direction=0;
  probe.patches.push_back(side);assemble(probe,up);
  assert(probe.towers.size()==1&&probe.towers[0].layers==3&&probe.towers[0].direction==0);
  face.normal=-up;probe.patches={lower,face};assemble(probe,up);
  assert(probe.towers.size()==1&&probe.towers[0].layers==2&&!probe.towers[0].horizontal_top_candidate);
  assert(probe.towers[0].inferred);
  face.normal=up;face.center.x()=.4;probe.patches={lower,face};assemble(probe,up);
  assert(probe.towers.size()==1&&probe.towers[0].layers==2);
  std::cout<<"PASS B54 native organized geometry fixtures\n";
}
