#include <nvwa_common/placement_prefix.hpp>
#include <cassert>
int main(){
  using namespace nvwa;
  TaskLayerEvidence a,b,c;
  a.type="block350_red";b.type="block350_blue";c.type="top200";
  b.pose.translation().z()=.35;c.pose.translation().z()=.7;
  for(auto* p:{&a,&b,&c}){p->confidence=.99;p->reprojection_px=1;p->depth_faces=1;}
  const Eigen::Vector3d site=Eigen::Vector3d::Zero(),axis=Eigen::Vector3d::UnitZ();
  auto prefix=[&](const std::vector<TaskLayerEvidence>& l,const std::vector<std::string>& e){
    return checkPlacementPrefix(l,e,site,.03,axis,"UNKNOWN","UNKNOWN","");
  };
  assert(prefix({a},{"block350_red"}));
  assert(prefix({a,b},{"block350_red","block350_blue"}));
  assert(!prefix({a,b},{"block350_red"}));
  assert(!prefix({a},{"block350_blue"}));
  assert(!prefix({b},{"block350_blue"}));
  auto bad=b;bad.depth_faces=0;assert(!prefix({a,bad},{"block350_red","block350_blue"}));
  bad=b;bad.pose.translation().x()=.04;assert(!prefix({a,bad},{"block350_red","block350_blue"}));
  assert(checkPlacementPrefix({a,b,c},{"block350_red","block350_blue","top200"},site,.03,axis,"RED_UP","INFERRED_FROM_VISIBLE_FACE","RED_UP"));
  assert(!checkPlacementPrefix({a,b,c},{"block350_red","block350_blue","top200"},site,.03,axis,"RED_UP","INFERRED_FROM_VISIBLE_FACE","BLUE_UP"));
  assert(samePlacementGeometry({a,b},{a,b}));
  assert(!samePlacementGeometry({a,b},{a,bad}));
}
