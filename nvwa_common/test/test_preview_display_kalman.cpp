#include <nvwa_common/preview_display_kalman.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
static DisplayBoxSample box(double x,int cls=2){
  DisplayBoxSample s;s.box={100+x,100,300+x,300};s.valid=true;s.cls=cls;s.score=.9;
  for(size_t k=0;k<8;++k)s.points[k]={120.+x+20.*k,150.,.9,true};
  return s;
}
int main(){
  PreviewDisplayKalman f;int64_t t=1000000000LL;
  const double jitter[]={-4,3,-2,5,-3,1,4,-5,2,0};
  double raw=0.,smooth=0.,rawkp=0.,smoothkp=0.;int n=0;
  for(int i=0;i<160;++i){
    const double dx=jitter[i%10];auto s=box(dx);
    s.points[0].x+=jitter[(i+5)%10];
    const auto a=f.update({s},t+=33333333LL)[0];
    if(i>10){
      raw+=dx*dx;smooth+=std::pow(a.sample.box[0]-100.,2);
      rawkp+=std::pow(s.points[0].x-120.,2);smoothkp+=std::pow(a.sample.points[0].x-120.,2);++n;
    }
  }
  std::cout<<"box RMS "<<std::sqrt(raw/n)<<" -> "<<std::sqrt(smooth/n)<<" px\n";
  std::cout<<"keypoint RMS "<<std::sqrt(rawkp/n)<<" -> "<<std::sqrt(smoothkp/n)<<" px\n";
  assert(smooth<raw*.6&&smoothkp<rawkp*.6);
  f.reset();double max_error=0.;
  for(int i=0;i<40;++i){
    auto s=box(4.*i);auto a=f.update({s},t+=33333333LL)[0];
    if(i>=8)max_error=std::max(max_error,std::abs(a.sample.box[0]-s.box[0]));
  }
  assert(max_error<4.);
  f.reset();for(int i=0;i<20;++i)f.update({box(0.)},t+=33333333LL);
  auto jump=box(60.);auto a=f.update({jump},t+=33333333LL)[0];
  assert(std::abs(a.sample.box[0]-100.)<1e-6); // isolated bad box
  f.update({jump},t+=33333333LL);a=f.update({jump},t+=33333333LL)[0];
  assert(a.sample.box==jump.box); // coherent relocation
  DisplayKalmanAxis axis;int rejected=0;double previous=0.;
  for(int i=0;i<120;++i){
    const double z=i%10==2||i%10==5||i%10==8?80.:0.;
    const double v=axis.update(z,i?1./30.:0.,3.,100.,40.,20.);
    if(z==80.&&std::abs(v-previous)<1e-9)++rejected;
    assert(std::abs(v-previous)<1e-9);previous=v;
  }
  assert(rejected==36);
  auto id=a.id;assert(f.update({},t+=33333333LL).empty());
  a=f.update({jump},t+=33333333LL)[0];assert(a.id==id&&a.continued);
  id=a.id;a=f.update({jump},t+=400000000LL)[0];assert(a.id!=id&&!a.continued);
  auto low=jump;low.points[0].confidence=.1;low.points[0].x+=20.;
  a=f.update({low},t+=33333333LL)[0];assert(a.sample.points[0].x==low.points[0].x);
  f.reset();auto pair=f.update({box(0.),box(250.)},t+=33333333LL);
  auto swapped=f.update({box(251.),box(1.)},t+=33333333LL);
  assert(pair[0].id==swapped[1].id&&pair[1].id==swapped[0].id);
  f.reset();f.update({box(0.),box(10.)},t+=33333333LL);
  a=f.update({box(5.)},t+=33333333LL)[0];assert(!a.continued);
  // A missed YOLO frame keeps a visibly unconfirmed prediction for at most
  // two frames; the third miss removes it instead of drawing a stale ghost.
  f.reset();
  const auto detected=f.update({box(0.)},t+=33333333LL)[0];
  assert(f.coasted().empty());
  f.update({},t+=33333333LL);
  auto coast=f.coasted();assert(coast.size()==1&&coast[0].id==detected.id);
  assert(coast[0].sample.valid&&!coast[0].sample.points[0].valid);
  f.update({},t+=33333333LL);
  coast=f.coasted();assert(coast.size()==1&&coast[0].id==detected.id);
  f.update({},t+=33333333LL);
  assert(f.coasted().empty());
  std::cout<<"PASS display KF static, motion, jump, loss, gap, low confidence, multi-target ambiguity, two-frame coast\n";
}
