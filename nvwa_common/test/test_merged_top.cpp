#include <nvwa_common/merged_top_filter.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
int main(){
  const int w=200,h=120;
  auto make=[&](int cls,int x0,int y0,int x1,int y1){
    SegInstance s;s.box.class_id=cls;s.box.score=.9;s.box.x1=x0;s.box.y1=y0;s.box.x2=x1;s.box.y2=y1;
    s.mask.resize(w*h);
    for(int y=y0;y<y1;++y)for(int x=x0;x<x1;++x)s.mask[y*w+x]=1;
    return s;
  };
  auto red=make(0,10,40,85,110),blue=make(1,90,40,165,110);
  auto big=make(2,8,38,167,112);
  auto real=make(2,90,4,130,38);
  assert(mergedTopCandidate(big.box,{red,blue},w,h));
  assert(!mergedTopCandidate(real.box,{red,blue},w,h));
  assert(!mergedTopCandidate(big.box,{red,red},w,h));
  assert(!mergedTopCandidate(big.box,{red},w,h));
  auto same=red;same.box.class_id=1;
  assert(!mergedTopCandidate(big.box,{red,same},w,h));
  assert(mergedTopCandidate(big.box,{red,blue,big},w,h));
  // An independently supported top region vetoes the heuristic.
  auto independent=make(2,8,0,167,112);
  assert(!mergedTopCandidate(independent.box,{red,blue,independent},w,h));
  auto r1=make(0,10,5,85,55),r2=make(0,10,60,85,110);
  auto b1=make(1,90,5,165,55),b2=make(1,90,60,165,110);
  auto four=make(2,8,3,167,112);
  assert(mergedTopCandidate(four.box,{r1,r2,b1,b2,four},w,h));
  std::cout<<"PASS merged-top fixtures\n";
}
