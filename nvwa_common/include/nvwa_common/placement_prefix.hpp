#pragma once
#include <nvwa_common/task_tower_evidence.hpp>
#include <nvwa_common/pose_hypothesis.hpp>
namespace nvwa {
// Positive exterior and support geometry for the commanded prefix. Absence
// of extra material must independently come from the measured clearance region.
inline bool checkPlacementPrefix(const std::vector<TaskLayerEvidence>& layers,
    const std::vector<std::string>& expected,const Eigen::Vector3d& site,double xy_tol,
    const Eigen::Vector3d& red_axis,const std::string& color,const std::string& source,
    const std::string& target_color){
  if(expected.empty()||expected.size()>3||layers.size()!=expected.size()||
     !site.allFinite()||!std::isfinite(xy_tol)||xy_tol<=0||xy_tol>.05)return false;
  for(size_t i=0;i<layers.size();++i){
    const auto& l=layers[i];const double edge=taskLayerEdge(l.type);
    if(l.type!=expected[i]||edge<=0||(l.type=="top200"&&i+1!=layers.size())||
       !std::isfinite(l.confidence)||l.confidence<.8||l.confidence>1||
       !std::isfinite(l.reprojection_px)||l.reprojection_px<0||l.reprojection_px>3||
       (l.depth_faces&0xc0)||!(l.depth_faces&0x0f))return false;
    const auto g=layerGeometry(l.pose,edge);
    if(!g||g->tilt_rad>.0872664626||
       (g->bottom.head<2>()-site.head<2>()).norm()>xy_tol||
       (!i&&std::abs(g->bottom.z()-site.z())>.025))return false;
    if(i){
      const auto& below=layers[i-1];
      const auto contact=measureLayerContact(below.pose,taskLayerEdge(below.type),l.pose,edge);
      if(!contact||!contact->within_limits)return false;
    }
  }
  if(expected.back()=="top200"){
    if((target_color!="RED_UP"&&target_color!="BLUE_UP")||color!=target_color)return false;
    return checkTaskTower(layers,site,xy_tol,red_axis,color,source).valid;
  }
  return target_color.empty();
}
inline bool samePlacementGeometry(const std::vector<TaskLayerEvidence>& a,
    const std::vector<TaskLayerEvidence>& b){
  if(a.size()!=b.size()||a.empty())return false;
  for(size_t i=0;i<a.size();++i)
    if(a[i].type!=b[i].type||!equivalentCubeGeometry(a[i].pose,b[i].pose,taskLayerEdge(a[i].type),.005))return false;
  return true;
}
}
