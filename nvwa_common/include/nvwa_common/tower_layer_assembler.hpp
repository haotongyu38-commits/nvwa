#pragma once
#include <nvwa_common/layer_geometry.hpp>
#include <nvwa_common/top_orientation.hpp>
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
// Re-express the same cube using an upright CAD representative. The center
// and all physical vertices are unchanged; no physical color identity is inferred.
// Remap every per-face measurement along the exact signed-axis permutation.
inline std::optional<FrameLayer> uprightLayer(const FrameLayer& raw,double max_tilt=.0872664626){
  const double edge=layerEdge(raw.class_id);
  const Eigen::Matrix3d R=raw.map_object.linear();
  if(edge<=0||!raw.map_object.matrix().allFinite()||!validFaceRotation(R)||
     !std::isfinite(max_tilt)||max_tilt<0||max_tilt>=.78539816339||
     (raw.face_supported_mask&0xc0))return std::nullopt;
  const auto faces=cuboidFaces();
  int up=-1;
  double best_z=-1;
  for(int i=0;i<6;++i){
    const double z=(R*faces[i].normal).z();
    if(z>best_z){best_z=z;up=i;}
  }
  if(up<0||std::acos(std::clamp(best_z,-1.,1.))>max_tilt)return std::nullopt;
  const Eigen::Vector3d z=faces[up].normal;
  // Choose an equivalent horizontal axis nearest map +X. Any tie still
  // describes the same geometry; multiview alignment permits 90-degree yaw.
  int side=-1;double score=-2;
  for(int i=0;i<6;++i){
    if(i==up||i==(up^1))continue;
    const double s=(R*faces[i].normal).x();
    if(s>score){score=s;side=i;}
  }
  if(side<0)return std::nullopt;
  Eigen::Matrix3d rel;
  rel.col(0)=faces[side].normal;rel.col(1)=z.cross(rel.col(0));rel.col(2)=z;
  FrameLayer out=raw;
  out.map_object.linear()=R*rel;
  const Eigen::Vector3d center=raw.map_object*Eigen::Vector3d(0,0,edge/2);
  out.map_object.translation()=center-out.map_object.linear()*Eigen::Vector3d(0,0,edge/2);
  out.face_supported_mask=0;
  for(int i=0;i<6;++i){
    int j=-1;
    for(int k=0;k<6;++k)if((rel*faces[i].normal).dot(faces[k].normal)>.999999){j=k;break;}
    if(j<0)return std::nullopt;
    if(raw.face_supported_mask&(1u<<j))out.face_supported_mask|=uint8_t(1u<<i);
    out.face_samples[i]=raw.face_samples[j];
    out.face_coverage[i]=raw.face_coverage[j];
    out.face_occlusion[i]=raw.face_occlusion[j];
  }
  return out;
}
// Call with detections from ONE camera and ONE acquisition stamp only.
// This never certifies absence of hidden layers or establishes a finished reference.
inline TowerAssembly assembleTowerFrame(const TowerSite& site,
    const std::vector<FrameLayer>& observations,double base_tol=.045,
    double duplicate_tol=.06,double max_tilt=.0872664626,bool require_top=true){
  TowerAssembly out;out.site_id=site.id;
  if(site.id<1||site.id>8||!site.xyz.allFinite()||
     !std::isfinite(site.association_radius_m)||site.association_radius_m<=0||
     !std::isfinite(base_tol)||base_tol<=0||
     !std::isfinite(duplicate_tol)||duplicate_tol<=0||
     !std::isfinite(max_tilt)||max_tilt<0||max_tilt>=.78539816339){
    out.reason="INVALID_PARAMETERS";return out;
  }
  if(observations.empty())return out;
  if(observations.size()>3){out.reason="TOO_MANY_DETECTIONS";return out;}
  std::set<uint32_t> ids;
  for(const auto& raw:observations){
    const auto upright=uprightLayer(raw,max_tilt);
    if(!upright){out.reason="INVALID_CUBE_ORIENTATION";return out;}
    const auto& obs=*upright;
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
  if(require_top&&out.layers.back().observation.class_id!=2){out.reason="TOP_NOT_OBSERVED";return out;}
  out.geometry_consistent=true;out.reason="CANDIDATE_GEOMETRY_OK";return out;
}
}
