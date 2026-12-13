#include <nvwa_common/yolo_seg_decode.hpp>
#include <cassert>
#include <iostream>
int main(){
  constexpr size_t n=4,c=3,m=1,ch=4+c+m;
  std::vector<float> det(n*ch,0.f),proto(1,1.f);
  auto set=[&](size_t a,size_t k,float v){det[k*n+a]=v;};
  auto box=[&](size_t a,float x,float w,float h,int cls,float conf){
    set(a,0,x);set(a,1,100);set(a,2,w);set(a,3,h);set(a,4+cls,conf);set(a,4+c,1.f);
  };
  box(0,100,80,120,1,.4f);box(1,250,120,80,1,.4f);
  box(2,400,80,120,2,.4f);box(3,550,80,120,1,.6f);
  auto run=[&](float conf,float cap){
    return nvwa::decodeSegBuffer(det,n,c,m,true,proto,1,1,640,640,640,640,{1,0,0},
      conf,.5f,nvwa::SegDecodePolicy::Preview,cap);
  };
  const auto normal=run(.5f,0.f),local=run(.3f,.5f);
  assert(normal.instances.size()==1&&normal.instances[0].box.score==.6f);
  assert(local.instances.size()==1&&local.instances[0].box.score==.4f&&local.instances[0].box.class_id==1);
  assert(run(.3f,.3f).instances.empty());
  std::cout<<"PASS B131 isolated crop proposal decode; global .50 output unchanged\n";
}
