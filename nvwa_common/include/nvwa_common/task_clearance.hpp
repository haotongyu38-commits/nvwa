#pragma once
#include <nvwa_common/task_tower_evidence.hpp>
#include <nvwa_common/rgbd.hpp>
#include <limits>
namespace nvwa {
struct ClearanceRegion {
  Eigen::Vector3d min=Eigen::Vector3d::Zero(),max=Eigen::Vector3d::Zero();
  double resolution_m=.04,model_margin_m=.02;
};
struct ClearanceWitness {
  size_t sampled=0,excluded_model=0,free=0,unknown=0;
  bool evaluated=false,all_samples_free=false;
};
// A bounded lattice witness, NOT a proof of continuous empty volume.
// A valid depth return BEHIND the projected sample establishes a free ray.
// Missing data, projection outside image, and foreground occlusion stay unknown.
// Model volume + measured uncertainty margin is excluded, never called free.
inline ClearanceWitness checkTaskClearance(const ClearanceRegion& r,
    const std::vector<TaskLayerEvidence>& layers,const DepthFrame& depth,
    const CameraIntrinsics& K,const Eigen::Isometry3d& camera_map,
    double depth_margin_m=.02){
  ClearanceWitness out;
  if(!r.min.allFinite()||!r.max.allFinite()||(r.max.array()<=r.min.array()).any()||
     !std::isfinite(r.resolution_m)||r.resolution_m<.01||r.resolution_m>.05||
     !std::isfinite(r.model_margin_m)||r.model_margin_m<0||r.model_margin_m>.03||
     !std::isfinite(depth_margin_m)||depth_margin_m<=0||!depth.valid()||!K.valid()||
     !std::isfinite(K.fx)||!std::isfinite(K.fy)||!camera_map.matrix().allFinite()||
     !validFaceRotation(camera_map.linear())||layers.empty()||layers.size()>3)return out;
  std::vector<Eigen::Isometry3d> inverse;
  for(const auto& l:layers){
    const double edge=taskLayerEdge(l.type);
    if(!layerGeometry(l.pose,edge))return out;
    inverse.push_back(l.pose.inverse());
  }
  const Eigen::Vector3d extent=r.max-r.min;
  Eigen::Vector3i n;
  size_t count=1;
  for(int i=0;i<3;++i){
    const double steps=std::ceil(extent[i]/r.resolution_m);
    if(!std::isfinite(steps)||steps<1||steps>200)return out;
    n[i]=int(steps);count*=size_t(n[i]);
    if(count>100000)return out;
  }
  const Eigen::Vector3d step=extent.cwiseQuotient(n.cast<double>());
  const double radius=step.norm()*.5;
  for(int i=0;i<n.x();++i)for(int j=0;j<n.y();++j)for(int k=0;k<n.z();++k){
    const Eigen::Vector3d p=r.min+step.cwiseProduct(Eigen::Vector3d(i+.5,j+.5,k+.5));
    bool excluded=false;
    for(size_t a=0;a<layers.size();++a){
      const double edge=taskLayerEdge(layers[a].type),m=r.model_margin_m+radius;
      const Eigen::Vector3d q=inverse[a]*p;
      if(std::abs(q.x())<=edge/2+m&&std::abs(q.y())<=edge/2+m&&q.z()>=-m&&q.z()<=edge+m){excluded=true;break;}
    }
    if(excluded){++out.excluded_model;continue;}
    ++out.sampled;
    const Eigen::Vector3d q=camera_map*p;
    if(!q.allFinite()||q.z()<=.05+radius){++out.unknown;continue;}
    const double u=K.fx*q.x()/q.z()+K.cx,v=K.fy*q.y()/q.z()+K.cy;
    // Three-by-three neighborhood rejects isolated invalid/mixed pixels.
    if(!std::isfinite(u)||!std::isfinite(v)||u<1.5||v<1.5||
       u>=double(depth.width)-1.5||v>=double(depth.height)-1.5){++out.unknown;continue;}
    const int x=int(std::lround(u)),y=int(std::lround(v));
    bool free=true;
    for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){
      const float d=depth.meters[size_t(y+dy)*depth.width+size_t(x+dx)];
      if(!std::isfinite(d)||d<=q.z()+radius+depth_margin_m)free=false;
    }
    if(free)++out.free;else ++out.unknown;
  }
  out.evaluated=out.sampled>0;
  out.all_samples_free=out.evaluated&&out.unknown==0;
  return out;
}
}
