#pragma once
#include <nvwa_common/layer_geometry.hpp>
#include <nvwa_common/top_orientation.hpp>
#include <cstdint>
#include <string>
#include <vector>
namespace nvwa {
struct TaskLayerEvidence {
  std::string type;
  Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();
  uint8_t depth_faces=0;
  double confidence=0,reprojection_px=0;
};
struct TaskTowerCheck {
  bool valid=false;
  std::string reason="UNKNOWN";
  double confidence=0,max_reprojection_px=0;
};
inline double taskLayerEdge(const std::string& type){
  return type=="top200"?.2:(type=="block350_red"||type=="block350_blue")?.35:0;
}
// Require measured vertical exterior faces of every layer. Hidden contacts
// and upward-facing surfaces are NOT requirements. This checks presence and
// pose-derived support only; a separate spatial-clearance witness is mandatory.
inline TaskTowerCheck checkTaskTower(const std::vector<TaskLayerEvidence>& layers,
    const Eigen::Vector3d& site,double association_radius,
    const Eigen::Vector3d& red_axis,const std::string& semantic_color,
    const std::string& semantic_source){
  TaskTowerCheck out;
  if(layers.empty()||layers.size()>3||!site.allFinite()||!std::isfinite(association_radius)||association_radius<=0||
     !red_axis.allFinite()||std::abs(red_axis.norm()-1)>1e-5||
     (semantic_source!="DIRECT_TOP_FACE"&&semantic_source!="INFERRED_FROM_VISIBLE_FACE")){
    out.reason="INVALID_TASK_INPUT";return out;
  }
  if((semantic_color=="RED_UP"&&red_axis.z()>=.996194698)||
     (semantic_color=="BLUE_UP"&&red_axis.z()<=-.996194698)||
     (semantic_color=="MIXED"&&std::abs(red_axis.z())<=.087155743)){}
  else {out.reason="COLOR_AXIS_CONFLICT";return out;}
  out.confidence=1;
  for(size_t i=0;i<layers.size();++i){
    const auto& l=layers[i];const double edge=taskLayerEdge(l.type);
    if(edge<=0||(l.type=="top200")!=(i+1==layers.size())||
       !std::isfinite(l.confidence)||l.confidence<.8||l.confidence>1||
       !std::isfinite(l.reprojection_px)||l.reprojection_px<0||l.reprojection_px>3||
       (l.depth_faces&0xc0)||!(l.depth_faces&0x0f)){
      out.reason="LAYER_EXTERIOR_UNSUPPORTED";return out;
    }
    const auto g=layerGeometry(l.pose,edge);
    if(!g||g->tilt_rad>.0872664626||
       (g->bottom.head<2>()-site.head<2>()).norm()>association_radius||
       (!i&&std::abs(g->bottom.z()-site.z())>.045)){
      out.reason="LAYER_POSE_OR_SITE_INVALID";return out;
    }
    if(i){
      const auto& below=layers[i-1];
      auto contact=measureLayerContact(below.pose,taskLayerEdge(below.type),l.pose,edge);
      if(!contact||!contact->within_limits){out.reason="INVALID_CONTACT";return out;}
    }
    out.confidence=std::min(out.confidence,l.confidence);
    out.max_reprojection_px=std::max(out.max_reprojection_px,l.reprojection_px);
  }
  const auto& top=layers.back();
  double best=-1;
  for(const auto& f:cuboidFaces())best=std::max(best,(top.pose.linear()*f.normal).dot(red_axis));
  if(best<.996194698){out.reason="COLOR_AXIS_NOT_CUBOID_FACE";return out;}
  if(semantic_source=="DIRECT_TOP_FACE"&&!(top.depth_faces&0x10)){
    out.reason="DIRECT_TOP_NOT_SUPPORTED";return out;
  }
  out.valid=true;out.reason="REQUIRED_EXTERIOR_GEOMETRY_OK";return out;
}
}
