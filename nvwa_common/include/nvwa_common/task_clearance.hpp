#pragma once
#include <nvwa_common/task_tower_evidence.hpp>
#include <nvwa_common/rgbd.hpp>
#include <limits>
#include <stdexcept>
namespace nvwa {
struct ClearanceRegion {
  Eigen::Vector3d min=Eigen::Vector3d::Zero(),max=Eigen::Vector3d::Zero();
  double resolution_m=.04,model_margin_m=.02;
};
struct ClearanceWitness {
  size_t sampled=0,excluded_model=0,free=0,unknown=0;
  bool evaluated=false,all_samples_free=false;
  // Stable lattice order: 0 unknown, 1 free, 2 excluded model volume,
  // 3 observed surface near the sample (conflict; counted as unknown).
  std::vector<uint8_t> cells;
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
  out.cells.reserve(count);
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
    if(excluded){++out.excluded_model;out.cells.push_back(2);continue;}
    ++out.sampled;
    const Eigen::Vector3d q=camera_map*p;
    if(!q.allFinite()||q.z()<=.05+radius){++out.unknown;out.cells.push_back(0);continue;}
    const double u=K.fx*q.x()/q.z()+K.cx,v=K.fy*q.y()/q.z()+K.cy;
    // Three-by-three neighborhood rejects isolated invalid/mixed pixels.
    if(!std::isfinite(u)||!std::isfinite(v)||u<1.5||v<1.5||
       u>=double(depth.width)-1.5||v>=double(depth.height)-1.5){++out.unknown;out.cells.push_back(0);continue;}
    const int x=int(std::lround(u)),y=int(std::lround(v));
    bool free=true,conflict=false;
    for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){
      const float d=depth.meters[size_t(y+dy)*depth.width+size_t(x+dx)];
      const double band=radius+depth_margin_m;
      if(!std::isfinite(d)||d<=q.z()+band)free=false;
      if(std::isfinite(d)&&d>0&&std::abs(d-q.z())<=band)conflict=true;
    }
    if(free)++out.free;else ++out.unknown;
    out.cells.push_back(free?1:(conflict?3:0));
  }
  out.evaluated=out.sampled>0;
  out.all_samples_free=out.evaluated&&out.unknown==0;
  return out;
}
// Same measured region, same geometry and color axis, bounded stationary window.
// A changed model-exclusion mask invalidates the accumulated free-space witness.
// This remains sampled evidence, not a continuous-volume collision certificate.
class ClearanceAccumulator {
public:
  explicit ClearanceAccumulator(double span=2.0):span_(span){
    if(!std::isfinite(span_)||span_<=0||span_>2.0)throw std::invalid_argument("Invalid clearance window");
  }
  void reset(){anchor_.clear();cells_.clear();first_=last_=0;frames_=0;axis_.setZero();}
  ClearanceWitness add(const ClearanceWitness& w,const std::vector<TaskLayerEvidence>& layers,
      const Eigen::Vector3d& axis,double stamp){
    ClearanceWitness out;
    if(!w.evaluated||w.cells.empty()||w.cells.size()>100000||layers.empty()||layers.size()>3||
       !axis.allFinite()||std::abs(axis.norm()-1)>1e-5||!std::isfinite(stamp)||stamp<=0||
       std::any_of(w.cells.begin(),w.cells.end(),[](uint8_t x){return x>3;})||
       w.sampled!=w.free+w.unknown||w.cells.size()!=w.sampled+w.excluded_model||
       size_t(std::count(w.cells.begin(),w.cells.end(),uint8_t(1)))!=w.free||
       size_t(std::count(w.cells.begin(),w.cells.end(),uint8_t(2)))!=w.excluded_model){
      reset();return out;
    }
    if(last_>0&&stamp<=last_)return out;
    if(!anchor_.empty()&&(stamp-last_>.5||stamp-first_>span_||!compatible(layers,axis,w.cells)))reset();
    if(anchor_.empty()){anchor_=layers;axis_=axis;cells_=w.cells;first_=stamp;}
    else for(size_t i=0;i<cells_.size();++i){
      // A nearer return intersecting the sample overrides any historical free
      // ray. Keep the conflict until this bounded window expires or resets.
      if(w.cells[i]==3||cells_[i]==3)cells_[i]=3;
      else if(w.cells[i]==1)cells_[i]=1;
    }
    last_=stamp;++frames_;
    out.cells=cells_;
    for(auto x:cells_)if(x==2)++out.excluded_model;else{
      ++out.sampled;if(x==1)++out.free;else ++out.unknown;
    }
    out.evaluated=out.sampled>0;
    out.all_samples_free=out.evaluated&&out.unknown==0&&frames_>=3;
    return out;
  }
  unsigned frames()const{return frames_;}
  double firstStamp()const{return first_;}
private:
  bool compatible(const std::vector<TaskLayerEvidence>& layers,const Eigen::Vector3d& axis,
                  const std::vector<uint8_t>& cells)const{
    if(layers.size()!=anchor_.size()||cells.size()!=cells_.size()||axis.dot(axis_)<.99939)return false;
    for(size_t i=0;i<cells.size();++i)if((cells[i]==2)!=(cells_[i]==2))return false;
    for(size_t i=0;i<layers.size();++i){
      const auto& a=anchor_[i];const auto& b=layers[i];
      if(a.type!=b.type||(a.pose.translation()-b.pose.translation()).norm()>.005||
         !validFaceRotation(a.pose.linear())||!validFaceRotation(b.pose.linear()))return false;
      // Same physical cube under 90-degree yaw relabeling.
      double best=-1;
      for(int k=0;k<4;++k){
        const Eigen::Matrix3d equivalent=b.pose.linear()*Eigen::AngleAxisd(k*1.5707963267948966,Eigen::Vector3d::UnitZ()).toRotationMatrix();
        best=std::max(best,(a.pose.linear().transpose()*equivalent).trace());
      }
      if(best<2.99878)return false;
    }
    return true;
  }
  std::vector<TaskLayerEvidence> anchor_;std::vector<uint8_t> cells_;
  Eigen::Vector3d axis_=Eigen::Vector3d::Zero();
  double span_=2.0,first_=0,last_=0;unsigned frames_=0;
};

}
