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
  assert(assembleTowerFrame(site,{a,b},.045,.06,.0872664626,false).geometry_consistent);
  assert(!assembleTowerFrame(site,{b},.045,.06,.0872664626,false).geometry_consistent);
  assert(!assembleTowerFrame(site,{a,a,c}).geometry_consistent);
  auto duplicate=a;duplicate.detection_index=9;
  assert(!assembleTowerFrame(site,{a,duplicate,c}).geometry_consistent);
  c.map_object.translation().x()+=.03;
  assert(assembleTowerFrame(site,{a,b,c}).geometry_consistent);
  c.map_object.translation().x()+=.4;
  assert(!assembleTowerFrame(site,{a,b,c}).geometry_consistent);
  c=make(3,2,.8);c.depth_supported=false;
  assert(!assembleTowerFrame(site,{a,b,c}).geometry_consistent);
  // All 24 proper cube symmetries must retain the physical geometry and face evidence.
  c=make(3,2,.8);
  const Eigen::Vector3d center=c.map_object*Eigen::Vector3d(0,0,.1);
  const auto faces=cuboidFaces();
  int count=0;
  for(int z=0;z<6;++z)for(int x=0;x<6;++x){
    if(x==z||x==(z^1))continue;
    auto raw=c;
    raw.map_object.linear().col(0)=faces[x].normal;
    raw.map_object.linear().col(2)=faces[z].normal;
    raw.map_object.linear().col(1)=faces[z].normal.cross(faces[x].normal);
    raw.map_object.translation()=center-raw.map_object.linear()*Eigen::Vector3d(0,0,.1);
    for(int j=0;j<6;++j){
      const auto n=raw.map_object.linear()*faces[j].normal;
      raw.face_samples[j]=100+j;
      raw.face_coverage[j]=.8f+.01f*j;
      raw.face_occlusion[j]=.001f*j;
      if(n.z()>.99||n.x()>.99)raw.face_supported_mask|=uint8_t(1u<<j);
    }
    const auto fixed=uprightLayer(raw);
    assert(fixed&&fixed->map_object.matrix().isApprox(c.map_object.matrix(),1e-10));
    assert(fixed->face_supported_mask==17);
    for(int i=0;i<6;++i)for(int j=0;j<6;++j)
      if((raw.map_object.linear()*faces[j].normal).dot(faces[i].normal)>.99){
        assert(fixed->face_samples[i]==raw.face_samples[j]);
        assert(fixed->face_coverage[i]==raw.face_coverage[j]);
        assert(fixed->face_occlusion[i]==raw.face_occlusion[j]);
      }
    const auto assembled=assembleTowerFrame(site,{a,b,raw});
    assert(assembled.geometry_consistent&&assembled.layers.back().geometry.center.isApprox(center,1e-10));
    ++count;
  }
  assert(count==24);
  c.map_object.linear()=Eigen::AngleAxisd(.2,Eigen::Vector3d::UnitX()).toRotationMatrix();
  assert(!uprightLayer(c));
  assert(!assembleTowerFrame(site,{a,b,c}).geometry_consistent);
  std::cout<<"Tower frame assembly tests passed\n";
}
