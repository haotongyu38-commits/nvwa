#include <nvwa_common/task_tower_evidence.hpp>
#include <cassert>
int main(){
  using namespace nvwa;
  TaskLayerEvidence a,b;a.type="block350_red";b.type="top200";
  a.confidence=b.confidence=.99;a.reprojection_px=b.reprojection_px=1;
  a.depth_faces=1;b.depth_faces=4;b.pose.translation().z()=.35;
  std::vector<TaskLayerEvidence> layers{a,b};
  Eigen::Vector3d site=Eigen::Vector3d::Zero(),red=Eigen::Vector3d::UnitZ();
  auto check=[&](const std::string& color="RED_UP",const std::string& source="INFERRED_FROM_VISIBLE_FACE"){
    return checkTaskTower(layers,site,.65,red,color,source);
  };
  assert(check().valid);
  assert(!check("RED_UP","DIRECT_TOP_FACE").valid);
  layers[1].depth_faces|=16;assert(check("RED_UP","DIRECT_TOP_FACE").valid);
  assert(!check("BLUE_UP").valid);
  red=Eigen::Vector3d::UnitX();assert(check("MIXED").valid);
  layers[0].depth_faces=16;assert(!check("MIXED").valid);
  layers[0].depth_faces=1;layers[1].pose.translation().z()=.45;assert(!check("MIXED").valid);
  layers[1].pose.translation().z()=.35;layers[0].reprojection_px=3.1;assert(!check("MIXED").valid);
}
