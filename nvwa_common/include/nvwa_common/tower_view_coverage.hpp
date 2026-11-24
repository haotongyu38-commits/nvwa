#pragma once
#include <nvwa_common/top_orientation.hpp>
#include <cstdint>
#include <cmath>
#include <optional>
#include <vector>
#include <string>
namespace nvwa {
// Upright cube pose labels may differ by 90-degree yaw. Match spatial normals,
// not detector indices. Never use this to infer a physical color identity.
inline std::optional<uint8_t> alignFaceMask(const Eigen::Matrix3d& anchor,
    const Eigen::Matrix3d& current,uint8_t mask,double min_cos=.996194698){
  if(!validFaceRotation(anchor)||!validFaceRotation(current)||
     !std::isfinite(min_cos)||min_cos<=.707107||min_cos>1||(mask&0xc0))return std::nullopt;
  const auto f=cuboidFaces();
  uint8_t used=0,out=0;
  for(int i=0;i<6;++i){
    int best=-1;double score=-1;
    for(int j=0;j<6;++j){
      const double d=(current*f[i].normal).dot(anchor*f[j].normal);
      if(d>score){score=d;best=j;}
    }
    if(best<0||score<min_cos||(used&(1u<<best)))return std::nullopt;
    // Layer assembler defines local +Z as the upward axis.
    if(i>=4&&best!=i)return std::nullopt;
    used|=uint8_t(1u<<best);
    if(mask&(1u<<i))out|=uint8_t(1u<<best);
  }
  return out;
}
struct ViewLayer {
  int class_id=-1;
  Eigen::Vector3d center=Eigen::Vector3d::Zero();
  Eigen::Matrix3d rotation=Eigen::Matrix3d::Identity();
  uint8_t mask=0;
};
struct TowerView {
  double stamp=0;
  Eigen::Vector3d camera=Eigen::Vector3d::Zero();
  std::vector<ViewLayer> layers;
  std::string directly_measured_up="UNKNOWN";
  std::string semantic_up="UNKNOWN";
  std::string semantic_source="UNKNOWN";
  std::optional<Eigen::Vector3d> red_axis_map;
};
struct ViewCoverage {
  bool valid=false;
  std::string reason="NO_EVIDENCE";
  uint32_t views=0,frames=0;
  double first_stamp=0,last_stamp=0;
  std::vector<uint8_t> masks;
  std::string directly_measured_up="UNKNOWN";
  std::string semantic_up="UNKNOWN";
  std::string semantic_source="UNKNOWN";
  std::optional<Eigen::Vector3d> red_axis_map;
};
// Bounded, stationary-geometry candidate accumulation. No hidden-face, free-space,
// physical identity or finished-reference certification. A moved object with an
// indistinguishable symmetric pose can still be unobservable.
class TowerViewAccumulator {
public:
  void reset(){anchor_.reset();directions_.clear();result_=ViewCoverage{};}
  ViewCoverage add(const TowerView& view){
    if(!valid(view)){reset();result_.reason="INVALID_VIEW";return result_;}
    if(anchor_&&view.stamp<=result_.last_stamp){
      // Ignore duplicates or out-of-order samples; do not extend evidence lifetime.
      auto copy=result_;copy.valid=false;copy.reason="NONINCREASING_STAMP";return copy;
    }
    if(anchor_&&(view.stamp-result_.last_stamp>.75||view.stamp-anchor_->stamp>5.0))reset();
    if(anchor_&&!compatible(view)){reset();}
    if(!anchor_){
      anchor_=view;result_.first_stamp=view.stamp;
      result_.masks.assign(view.layers.size(),0);
    }
    const Eigen::Vector3d delta=view.camera-anchor_->layers.back().center;
    if(!delta.allFinite()||delta.norm()<.15){reset();result_.reason="INVALID_VIEWPOINT";return result_;}
    const Eigen::Vector3d direction=delta.normalized();
    bool distinct=true;
    for(const auto& d:directions_)if(d.dot(direction)>.965925826){distinct=false;break;}
    if(distinct&&directions_.size()<24)directions_.push_back(direction);
    for(size_t i=0;i<view.layers.size();++i){
      const auto aligned=alignFaceMask(anchor_->layers[i].rotation,view.layers[i].rotation,view.layers[i].mask);
      if(!aligned){reset();result_.reason="FACE_ALIGNMENT_FAILED";return result_;}
      result_.masks[i]|=*aligned;
    }
    if(view.directly_measured_up!="UNKNOWN")result_.directly_measured_up=view.directly_measured_up;
    if(view.red_axis_map){
      result_.red_axis_map=view.red_axis_map;result_.semantic_up=view.semantic_up;
      if(result_.semantic_source!="DIRECT_TOP_FACE")result_.semantic_source=view.semantic_source;
    }
    result_.last_stamp=view.stamp;result_.frames++;
    result_.views=static_cast<uint32_t>(directions_.size());result_.valid=true;
    result_.reason="MULTIVIEW_CANDIDATE_ONLY";return result_;
  }
private:
  static bool valid(const TowerView& v){
    if(!std::isfinite(v.stamp)||v.stamp<=0||!v.camera.allFinite()||v.layers.empty()||
       v.layers.size()>3||(v.directly_measured_up!="UNKNOWN"&&v.directly_measured_up!="RED_UP"&&v.directly_measured_up!="BLUE_UP"))return false;
    for(size_t i=0;i<v.layers.size();++i){
      const auto& l=v.layers[i];
      if(l.class_id<0||l.class_id>2||(l.class_id==2)!=(i+1==v.layers.size())||
         !l.center.allFinite()||!validFaceRotation(l.rotation)||!upwardFace(l.rotation)||
         (l.mask&0xc0))return false;
    }
    if(v.directly_measured_up!="UNKNOWN"&&!(v.layers.back().mask&(1u<<4)))return false;
    if(v.red_axis_map){
      if((v.semantic_source!="DIRECT_TOP_FACE"&&v.semantic_source!="INFERRED_FROM_VISIBLE_FACE")||
         (v.semantic_source=="DIRECT_TOP_FACE"&&!(v.layers.back().mask&(1u<<4)))||
         !v.red_axis_map->allFinite()||std::abs(v.red_axis_map->norm()-1)>1e-6||
         (v.semantic_up!="RED_UP"&&v.semantic_up!="BLUE_UP"&&v.semantic_up!="MIXED")||!v.layers.back().mask)return false;
      const double z=v.red_axis_map->z();
      if((v.semantic_up=="RED_UP"&&z<.996194698)||(v.semantic_up=="BLUE_UP"&&z>-.996194698)||
         (v.semantic_up=="MIXED"&&std::abs(z)>.087155743))return false;
      if(v.directly_measured_up!="UNKNOWN"&&v.directly_measured_up!=v.semantic_up)return false;
    }else if(v.semantic_up!="UNKNOWN"||v.semantic_source!="UNKNOWN")return false;
    return true;
  }
  bool compatible(const TowerView& v)const{
    if(v.layers.size()!=anchor_->layers.size())return false;
    // Without current color evidence, a symmetric cube could have been rotated
    // invisibly. Do not extend a previously known semantic window.
    if(result_.red_axis_map&&!v.red_axis_map)return false;
    if(result_.red_axis_map&&v.red_axis_map&&(result_.semantic_up!=v.semantic_up||
       result_.red_axis_map->dot(*v.red_axis_map)<.996194698))return false;
    if(result_.semantic_up!="UNKNOWN"&&v.directly_measured_up!="UNKNOWN"&&result_.semantic_up!=v.directly_measured_up)return false;
    if(result_.directly_measured_up!="UNKNOWN"&&v.semantic_up!="UNKNOWN"&&result_.directly_measured_up!=v.semantic_up)return false;
    if(result_.directly_measured_up!="UNKNOWN"&&v.directly_measured_up!="UNKNOWN"&&
       result_.directly_measured_up!=v.directly_measured_up)return false;
    for(size_t i=0;i<v.layers.size();++i){
      const auto& a=anchor_->layers[i];const auto& b=v.layers[i];
      if(a.class_id!=b.class_id||(a.center-b.center).norm()>.02||
         !alignFaceMask(a.rotation,b.rotation,b.mask))return false;
    }
    return true;
  }
  std::optional<TowerView> anchor_;
  std::vector<Eigen::Vector3d> directions_;
  ViewCoverage result_;
};
}
