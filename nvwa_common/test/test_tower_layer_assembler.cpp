#include <nvwa_common/tower_layer_assembler.hpp>
#include <cassert>
#include <iostream>
int main(){
  using namespace nvwa;
  TowerSite site;site.id=1;site.xyz=Eigen::Vector3d(1,2,.1);
  auto make=[&](uint32_t id,int cls,double z){
    FrameLayer l;l.detection_index=id;l.class_id=cls;
    l.map_object.translation()=Eigen::Vector3d(1,2,z);
    l.confidence=.95;l.reprojection_px=1;l.depth_supported=true;return l;
  };
  auto a=make(1,0,.1),b=make(2,1,.45),c=make(3,2,.8);
  auto result=assembleTowerFrame(site,{c,a,b});
  assert(result.geometry_consistent && result.layers.size()==3);
  assert(result.layers[0].observation.detection_index==1);
  assert(result.layers[2].support && result.layers[2].support->within_limits);
  assert(!assembleTowerFrame(site,{b,c}).geometry_consistent);
  assert(!assembleTowerFrame(site,{a,c}).geometry_consistent);
  assert(!assembleTowerFrame(site,{a,b}).geometry_consistent);
  assert(!assembleTowerFrame(site,{a,a,c}).geometry_consistent);
  auto duplicate=a;duplicate.detection_index=9;
  assert(!assembleTowerFrame(site,{a,duplicate,c}).geometry_consistent);
  c.map_object.translation().x()+=.03;
  assert(assembleTowerFrame(site,{a,b,c}).geometry_consistent);
  c.map_object.translation().x()+=.4;
  assert(!assembleTowerFrame(site,{a,b,c}).geometry_consistent);
  c=make(3,2,.8);c.depth_supported=false;
  assert(!assembleTowerFrame(site,{a,b,c}).geometry_consistent);
  std::cout<<"Tower frame assembly tests passed\n";
}
