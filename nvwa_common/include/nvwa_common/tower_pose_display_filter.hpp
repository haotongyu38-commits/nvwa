#pragma once
#include <nvwa_common/preview_tower_pose.hpp>
#include <cstdint>
namespace nvwa {
// Current-observation-only preview, never a historical measurement or an
// execution pose. The track argument is a stable tower-display identity,
// not the detector ID of the currently visible bottom block.
class TowerPoseDisplayFilter {
  TowerPosePreview previous_;
  uint64_t track_=0;
  size_t layers_=0;
  int64_t stamp_=0;
public:
  void reset(){previous_={};track_=0;layers_=0;stamp_=0;}
  TowerPosePreview update(const TowerPosePreview& raw,uint64_t track,size_t layers,int64_t stamp){
    if(!raw.valid||!track||stamp<=0){reset();return raw;}
    TowerPosePreview out=raw;
    if(previous_.valid&&track_==track&&stamp>stamp_&&stamp-stamp_<=120000000LL){
      const Eigen::Matrix3d aligned=towerUprightAxes(raw.rotation,previous_.rotation.col(0),raw.gravity_up);
      const double distance=(raw.bottom-previous_.bottom).norm();
      const double angle=towerRotationDifference(previous_.rotation,aligned);
      // Only suppress small jitter. Real motion, association jumps and
      // prolonged dropouts bypass the filter rather than dragging old data.
      if(distance<=.035&&angle<=6.){
        const double alpha=std::clamp(std::max(distance/.035,angle/6.),.18,1.);
        out.bottom=(1.-alpha)*previous_.bottom+alpha*raw.bottom;
        out.rotation=Eigen::Quaterniond(previous_.rotation).slerp(alpha,Eigen::Quaterniond(aligned)).normalized().toRotationMatrix();
        towerPoseAngles(out);
      }
      else {
        // Preserve a consistent square-symmetry representative even when
        // real motion bypasses the low-pass filter.
        out.rotation=aligned;
        towerPoseAngles(out);
      }
      // Choose the nearest equivalent square heading for display only.
      out.yaw=previous_.yaw+std::remainder(out.yaw-previous_.yaw,90.);
    }
    previous_=out;track_=track;layers_=layers;stamp_=stamp;
    return out;
  }
};
}
