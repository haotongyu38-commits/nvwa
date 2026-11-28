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
  z.setTo(0);z(cv::Rect(110,195,420,210)).setTo(1.f);
  auto b=detect(z,{},K,D,up,3);
  for(const auto& p:b.patches)assert(p.kind!=1);
  z.setTo(0);z(cv::Rect(215,310,210,290)).setTo(1.f);
  auto c=detect(z,{},K,D,up,3);bool clipped=false;
  for(const auto& p:c.patches)clipped|=p.kind==3&&p.clipped&&p.inferred;
  assert(clipped);
  z.setTo(0);auto empty=detect(z,{},K,D,up,3);assert(empty.patches.empty()&&empty.towers.empty());
  std::cout<<"PASS B54 native organized geometry fixtures\n";
}
