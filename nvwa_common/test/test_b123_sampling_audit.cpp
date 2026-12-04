#include <nvwa_common/physical_preview.hpp>
#include <cassert>
#include <iostream>
int main(){
  constexpr int w=64,h=64;
  std::vector<nvwa::SegInstance> seg(2);
  for(auto& m:seg){
    m.box.x1=8;m.box.y1=8;m.box.x2=56;m.box.y2=56;m.box.class_id=0;m.box.score=.9f;
    m.mask.assign(w*h,0);
    for(int y=8;y<56;++y)for(int x=8;x<56;++x)m.mask[y*w+x]=1;
  }
  seg[0].mask[20*w+20]=0; // identical bbox, distinct actual mask
  cv::Mat rgb(h,w,CV_8UC3,cv::Scalar(0,0,255));
  cv::Mat hsv(h,w,CV_8UC3,cv::Scalar(0,255,255));
  std::vector<bool> skip(2,false);
  std::vector<nvwa::PhysicalHint> hints;
  // A controlled callback deliberately returns the two admission boundary
  // counts. This tests audit propagation, not D455 sampling accuracy.
  auto sample=[](const nvwa::SegInstance& m,int,nvwa::PhysicalSamplingAudit* a){
    const int count=m.mask[20*w+20]?80:79;
    std::vector<nvwa::PhysicalSample> result;
    for(int i=0;i<count;++i)result.push_back({cv::Point(8+i%10,8+i/10),
      Eigen::Vector3d(.005*(i%10),.005*(i/10),1.)});
    if(a){a->available=true;a->stride=1;a->probes=48*48;
      a->mask=int(std::count_if(m.mask.begin(),m.mask.end(),[](uint8_t x){return x!=0;}));
      a->raw_valid=count;a->eroded_valid=count;a->used=count;a->actual=count;}
    return result;
  };
  auto project=[](const Eigen::Vector3d&)->std::optional<cv::Point>{return {};};
  nvwa::rebuildPhysicalMasks(seg,skip,hints,w,h,rgb,hsv,false,false,sample,project,[]{return true;});
  assert(hints.size()==2);
  assert(hints[0].sampling.available&&hints[1].sampling.available);
  assert(hints[0].sampling.mask+1==hints[1].sampling.mask);
  assert(hints[0].samples.size()==79&&hints[0].sampling.actual==79);
  assert(hints[1].samples.size()==80&&hints[1].sampling.actual==80);
  std::cout<<"PASS equal bbox audit isolation: 79/80 samples\n";
}
