#pragma once
#include <nvwa_common/layer_geometry.hpp>
#include <nvwa_common/tower_tracks.hpp>
#include <cstdint>
#include <array>
#include <set>
#include <string>
namespace nvwa {
struct FrameLayer {
  uint32_t detection_index=0;
  int class_id=-1;
  Eigen::Isometry3d map_object=Eigen::Isometry3d::Identity();
  double confidence=0, reprojection_px=0;
  bool depth_supported=false;
  uint8_t face_supported_mask=0;
  std::array<uint32_t,6> face_samples{};
  std::array<float,6> face_coverage{},face_occlusion{};
  bool surface_evaluated=false;
  uint32_t surface_samples=0;
  double surface_coverage=0, surface_occlusion=0, surface_rmse_m=0;
};
struct AssembledLayer {
  FrameLayer observation;
  LayerGeometry geometry;
  std::optional<LayerContact> support;
};
struct TowerAssembly {
  int site_id=-1;
  bool geometry_consistent=false;
  std::string reason="NO_LAYERS";
  std::vector<AssembledLayer> layers;
};
inline double layerEdge(int cls){return cls==2?.2:((cls==0||cls==1)?.35:0.);}
// Call with detections from ONE camera and ONE acquisition stamp only.
// This never certifies absence of hidden layers or establishes a finished reference.
inline TowerAssembly assembleTowerFrame(const TowerSite& site,
    const std::vector<FrameLayer>& observations,double base_tol=.045,
    double duplicate_tol=.06,double max_tilt=.0872664626){
  TowerAssembly out;out.site_id=site.id;
  if(site.id<1||site.id>8||!site.xyz.allFinite()||
     !std::isfinite(site.association_radius_m)||site.association_radius_m<=0||
     !std::isfinite(base_tol)||base_tol<=0||
     !std::isfinite(duplicate_tol)||duplicate_tol<=0||
     !std::isfinite(max_tilt)||max_tilt<0||max_tilt>=1.57079632679){
    out.reason="INVALID_PARAMETERS";return out;
  }
  if(observations.empty())return out;
  if(observations.size()>3){out.reason="TOO_MANY_DETECTIONS";return out;}
  std::set<uint32_t> ids;
  for(const auto& obs:observations){
    if(!ids.insert(obs.detection_index).second){out.reason="DUPLICATE_ID";return out;}
    const auto g=layerGeometry(obs.map_object,layerEdge(obs.class_id));
    if(!g||g->tilt_rad>max_tilt||!std::isfinite(obs.confidence)||
       obs.confidence<.8||obs.confidence>1||
       !std::isfinite(obs.reprojection_px)||obs.reprojection_px<0||
       obs.reprojection_px>4||!obs.depth_supported||
       (g->bottom.head<2>()-site.xyz.head<2>()).norm()>site.association_radius_m){
      out.reason="INSUFFICIENT_LAYER_GEOMETRY";return out;
    }
    for(const auto& l:out.layers)
      if((l.geometry.center-g->center).norm()<duplicate_tol){
        out.reason="DUPLICATE_GEOMETRY";return out;
      }
    out.layers.push_back({obs,*g,std::nullopt});
  }
  std::sort(out.layers.begin(),out.layers.end(),[](const auto& a,const auto& b){
    return a.geometry.bottom.z()<b.geometry.bottom.z();
  });
  if(std::abs(out.layers.front().geometry.bottom.z()-site.xyz.z())>base_tol){
    out.reason="MISSING_BASE_OR_WRONG_HEIGHT";return out;
  }
  for(size_t i=0;i<out.layers.size();++i){
    auto& l=out.layers[i];
    if(l.observation.class_id==2&&i+1!=out.layers.size()){
      out.reason="TOP_NOT_LAST";return out;
    }
    if(i){
      const auto& prev=out.layers[i-1];
      l.support=measureLayerContact(prev.observation.map_object,prev.geometry.edge_m,
        l.observation.map_object,l.geometry.edge_m,max_tilt);
      if(!l.support||!l.support->within_limits){out.reason="INVALID_CONTACT";return out;}
    }
  }
  if(out.layers.back().observation.class_id!=2){out.reason="TOP_NOT_OBSERVED";return out;}
  out.geometry_consistent=true;out.reason="CANDIDATE_GEOMETRY_OK";return out;
}
}
