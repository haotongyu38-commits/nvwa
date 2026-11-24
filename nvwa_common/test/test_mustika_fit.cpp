#include <nvwa_common/mustika_fit.hpp>
#include <cassert>
int main(){
  using namespace nvwa;
  CameraIntrinsics K{450,450,160,120};DepthFrame d;
  d.width=320;d.height=240;d.meters.resize(d.width*d.height);
  const Eigen::Vector3d center(0,0,1);const double r=.105;
  for(size_t y=0;y<d.height;++y)for(size_t x=0;x<d.width;++x){
    const Eigen::Vector3d ray((double(x)-K.cx)/K.fx,(double(y)-K.cy)/K.fy,1);
    double a=ray.squaredNorm(),b=ray.dot(center),c=center.squaredNorm()-r*r;
    double disc=b*b-a*c;
    d.meters[y*d.width+x]=disc>=0?float((b-std::sqrt(disc))/a):2.f;
  }
  auto fit=[&]{return localizeMustika(d,K,112,72,208,168,r);};
  auto result=fit();assert(result.valid&&(result.center-center).norm()<.003);
  assert(result.coverage>.95&&result.rmse_m<.003);
  auto saved=d.meters;
  for(size_t y=72;y<120;++y)for(size_t x=112;x<160;++x)d.meters[y*d.width+x]=.5f;
  assert(!fit().valid);
  d.meters.assign(d.meters.size(),.9f);assert(!fit().valid);
  d.meters.assign(d.meters.size(),0.f);assert(!fit().valid);
  d.meters=saved;assert(!localizeMustika(d,K,0,72,208,168,r).valid);
  assert(!localizeMustika(d,K,112,72,208,168,NAN).valid);
}
