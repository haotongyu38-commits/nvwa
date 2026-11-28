#include <nvwa_common/mustika_fit.hpp>
#include <cassert>
#include <iostream>
#include <iomanip>
int main(){
  using namespace nvwa;
  // Synthetic metric fixture only. Not independent real capture scenes.
  const CameraIntrinsics K{450,450,160,120};
  const double radius=.105;
  DepthFrame d;d.width=320;d.height=240;d.meters.resize(d.width*d.height);
  for(double z:{.5,.8,1.2,1.5}){
    const Eigen::Vector3d center(0,0,z);
    const double half=K.fx*radius/std::sqrt(z*z-radius*radius);
    for(size_t y=0;y<d.height;++y)for(size_t x=0;x<d.width;++x){
      const Eigen::Vector3d ray((double(x)-K.cx)/K.fx,(double(y)-K.cy)/K.fy,1);
      const double a=ray.squaredNorm(),b=ray.dot(center),c=center.squaredNorm()-radius*radius;
      const double disc=b*b-a*c;
      d.meters[y*d.width+x]=disc>=0?float((b-std::sqrt(disc))/a):3.f;
    }
    auto fit=[&](double r){return localizeMustika(d,K,K.cx-half,K.cy-half,K.cx+half,K.cy+half,r);};
    const auto result=fit(radius);
    std::cout<<"synthetic_distance_m="<<z<<" valid="<<result.valid
      <<" reason="<<result.reason<<" error_m="<<(result.center-center).norm()
      <<" coverage="<<result.coverage<<" rmse_m="<<result.rmse_m<<"\n";
    assert(result.valid);
    assert((result.center-center).norm()<.003&&result.coverage>.9&&result.rmse_m<.003);
    auto saved=d.meters;
    // Occlude an entire half of the projected candidate; not sparse aliasing.
    for(size_t y=0;y<d.height;++y)for(size_t x=0;x<d.width;++x)
      if(x<160&&saved[y*d.width+x]<2.f)d.meters[y*d.width+x]=float(z-radius-.08);
    assert(!fit(radius).valid);
    d.meters.assign(d.meters.size(),0.f);assert(!fit(radius).valid);
    d.meters=saved;assert(!fit(.07).valid);
  }
  std::cout<<"PASS synthetic Mustika four-distance geometry and negative fixtures\n";
}
