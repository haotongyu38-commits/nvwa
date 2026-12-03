#pragma once
#include <nvwa_common/physical_cad.hpp>
#include <array>
#include <optional>
namespace nvwa {
// Preview only: fixed bottom/middle/top geometry, fitted exclusively from
// current independently measured CADs. Never modifies contact/size evidence.
struct PreviewTowerModel {
  LocalCube middle;
  std::array<LocalCube,3> slots;
  std::array<bool,3> observed{};
  double max_center_residual=0.,max_axis_error=0.;
};
inline std::optional<PreviewTowerModel> fitPreviewTowerModel(
    const std::array<const LocalCube*,3>& measured,
    const Eigen::Vector3d& up=Eigen::Vector3d(0,-1,0)){
  if(!measured[1]||(!measured[0]&&!measured[2]))return std::nullopt;
  const std::array<double,3> edge{{.35,.35,.20}},offset{{.35,0.,-.275}};
  const auto downAxis=[&](const LocalCube& q){
    int k=0;for(int j=1;j<3;++j)if(std::abs(q.axes.col(j).dot(up))>std::abs(q.axes.col(k).dot(up)))k=j;
    Eigen::Vector3d v=q.axes.col(k);if(v.dot(up)>0.)v=-v;return v;
  };
  for(int i=0;i<3;++i)if(measured[i]){
    const auto& q=*measured[i];
    if(q.inferred||q.coverage<.78||!q.center.allFinite()||!q.axes.allFinite()||
       !std::isfinite(q.coverage)||!std::isfinite(q.edge)||std::abs(q.edge-edge[i])>.001||
       !(q.axes.transpose()*q.axes).isApprox(Eigen::Matrix3d::Identity(),1e-5)||
       std::abs(q.axes.determinant()-1.)>1e-5||downAxis(q).dot(-up)<.9659)return std::nullopt;
  }
  const auto& mid=*measured[1];const Eigen::Vector3d md=downAxis(mid);
  // Middle orientation has greater weight: the same anchor survives either
  // missing end. Neighbor measurements may refine, not override, that axis.
  Eigen::Vector3d sum=4.*md;
  for(int i:{0,2})if(measured[i]){
    const Eigen::Vector3d d=downAxis(*measured[i]);
    if(d.dot(md)<.9659)return std::nullopt;
    sum+=d;
  }
  const Eigen::Vector3d down=sum.normalized();
  Eigen::Quaterniond align=Eigen::Quaterniond::FromTwoVectors(md,down);
  PreviewTowerModel out;out.middle=mid;out.middle.axes=align.toRotationMatrix()*mid.axes;
  Eigen::Vector3d center=4.*mid.center;double weight=4.;
  for(int i:{0,2})if(measured[i]){
    center+=measured[i]->center-offset[i]*down;weight+=1.;
  }
  out.middle.center=center/weight;
  for(int i=0;i<3;++i){
    auto& slot=out.slots[i];slot=out.middle;slot.edge=edge[i];slot.center=out.middle.center+offset[i]*down;
    slot.inferred=!measured[i];out.observed[i]=bool(measured[i]);
    if(!measured[i])continue;
    const double residual=(slot.center-measured[i]->center).norm();
    const double angle=std::acos(std::clamp(down.dot(downAxis(*measured[i])),-1.,1.));
    out.max_center_residual=std::max(out.max_center_residual,residual);
    out.max_axis_error=std::max(out.max_axis_error,angle);
    // Do not straighten a displaced or tilted stack into a plausible tower.
    if(residual>.045||angle>.2617994)return std::nullopt;
  }
  return out;
}
// Tracking-only articulated snapshot: keep measured transverse offsets and
// independent axes, but enforce nominal spacing along the validated stack axis.
// The legacy common model remains the admission gate and baseline display.
inline PreviewTowerModel b121ArticulatedModel(const PreviewTowerModel& common,
    const std::array<const LocalCube*,3>& measured){
  if(!measured[0]||!measured[1]||!measured[2])return common;
  PreviewTowerModel out=common;
  const Eigen::Vector3d down=(common.slots[0].center-common.middle.center).normalized();
  for(int k=0;k<3;++k){
    const Eigen::Vector3d diff=measured[k]->center-common.slots[k].center;
    out.slots[k].center=common.slots[k].center+diff-down*down.dot(diff);
    // Keep the individual yaw, but make support planes perpendicular to
    // the common stack axis. Otherwise exact axial center spacing is not
    // an exact face-to-face height constraint.
    int axis=0;for(int j=1;j<3;++j)
      if(std::abs(measured[k]->axes.col(j).dot(down))>std::abs(measured[k]->axes.col(axis).dot(down)))axis=j;
    Eigen::Vector3d local_down=measured[k]->axes.col(axis);
    if(local_down.dot(down)<0.)local_down=-local_down;
    out.slots[k].axes=Eigen::Quaterniond::FromTwoVectors(local_down,down).toRotationMatrix()*measured[k]->axes;
  }
  out.middle=out.slots[1];
  return out;
}
} // namespace nvwa
