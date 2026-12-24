#pragma once
#include <nvwa_common/physical_cad.hpp>
#include <array>
#include <optional>
#include <string>
#include <cstdio>
#include <cmath>
namespace nvwa {
// Preview only: fixed bottom/middle/top geometry, fitted exclusively from
// current independently measured CADs. Never modifies contact/size evidence.
struct PreviewTowerModel {
  LocalCube middle;
  std::array<LocalCube,3> slots;
  std::array<bool,3> observed{};
  double max_center_residual=0.,max_axis_error=0.;
};
// A current, independently size-supported TOP may have an uncertain local
// cube-axis fit when only one face is visible. It may participate in the
// separate center/size-only soft-contact DISPLAY path, but never in strict
// measured contact, tower pose, or action evidence.
inline bool previewTopGravityContactOnly(const LocalCube& cube,bool metric_top,
    bool inferred,bool coasted,bool cad_display_valid,double vertical_alignment){
  return metric_top&&!inferred&&!cube.inferred&&!coasted&&cad_display_valid&&
    std::isfinite(cube.edge)&&std::abs(cube.edge-.20)<=.001&&
    std::isfinite(cube.coverage)&&cube.coverage>=.78&&
    std::isfinite(vertical_alignment)&&vertical_alignment>=.90&&vertical_alignment<.9659;
}
inline std::optional<PreviewTowerModel> fitPreviewTowerModel(
    const std::array<const LocalCube*,3>& measured,
    const Eigen::Vector3d& up=Eigen::Vector3d(0,-1,0),
    std::string* why=nullptr){
  const auto fail=[&](const char* r){if(why)*why=r;return std::nullopt;};
  // Any two of the three layers may anchor the common model. The middle layer
  // stays preferred, but an occluded middle must not discard a tower whose end
  // layers are both measured. Two directly measured layers remain the minimum:
  // a single cube leaves the stack axis and the support plane unconstrained.
  int observed_count=0;
  for(int i=0;i<3;++i)if(measured[i])++observed_count;
  if(observed_count<2)return fail("LAYERS_LT_2");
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
       std::abs(q.axes.determinant()-1.)>1e-5)return fail("CUBE_INVALID");
    if(downAxis(q).dot(-up)<.9659)return fail("LAYER_TILT_GT_15DEG");
  }
  // Prefer the middle layer as the axis anchor; otherwise fall back to the
  // measured end layer that is present. The anchor keeps the greater weight.
  int anchor=1;
  if(!measured[1])anchor=measured[0]?0:2;
  const auto& anchor_cube=*measured[anchor];
  const Eigen::Vector3d md=downAxis(anchor_cube);
  // Anchor orientation has greater weight: the same axis survives either
  // missing end. Neighbor measurements may refine, not override, that axis.
  Eigen::Vector3d sum=4.*md;
  for(int i=0;i<3;++i)if(i!=anchor&&measured[i]){
    const Eigen::Vector3d d=downAxis(*measured[i]);
    if(d.dot(md)<.9659)return fail("AXIS_SPREAD_GT_15DEG");
    sum+=d;
  }
  const Eigen::Vector3d down=sum.normalized();
  Eigen::Quaterniond align=Eigen::Quaterniond::FromTwoVectors(md,down);
  PreviewTowerModel out;
  out.middle=anchor_cube;out.middle.edge=edge[1];out.middle.inferred=!measured[1];
  out.middle.axes=align.toRotationMatrix()*anchor_cube.axes;
  Eigen::Vector3d center=4.*(anchor_cube.center-offset[anchor]*down);double weight=4.;
  for(int i=0;i<3;++i)if(i!=anchor&&measured[i]){
    center+=measured[i]->center-offset[i]*down;weight+=1.;
  }
  out.middle.center=center/weight;
  for(int i=0;i<3;++i){
    auto& slot=out.slots[i];slot=out.middle;slot.edge=edge[i];slot.center=out.middle.center+offset[i]*down;
    slot.inferred=!measured[i];out.observed[i]=bool(measured[i]);
    if(!measured[i])continue;
    // The 200 mm top block rests on the 350 mm middle face and may be placed
    // anywhere inside that footprint: (350-200)/2 = 75 mm is the physical
    // limit before it falls off. A 350 mm layer is bounded by its own half
    // edge on the layer below. Only the height above the support plane is
    // fixed by the nominal stack, so the axial and tangential errors are
    // gated separately instead of forcing every layer to be concentric.
    const Eigen::Vector3d delta=slot.center-measured[i]->center;
    const double axial_err=std::abs(delta.dot(down));
    const double tangential_err=(delta-down*delta.dot(down)).norm();
    const double tangential_limit=i==2?.075:.045;
    const double residual=std::max(axial_err,std::min(tangential_err,tangential_limit));
    const double angle=std::acos(std::clamp(down.dot(downAxis(*measured[i])),-1.,1.));
    out.max_center_residual=std::max(out.max_center_residual,residual);
    out.max_axis_error=std::max(out.max_axis_error,angle);
    // Do not straighten a displaced or tilted stack into a plausible tower.
    if(axial_err>.045||tangential_err>tangential_limit||angle>.2617994){
      if(why){char b[64];
        std::snprintf(b,sizeof(b),"RESIDUAL_SLOT%d_AX%.1f_TAN%.1f_LIM%.0fMM_ANGLE_%.1fDEG_n%d",i,
          1000.*axial_err,1000.*tangential_err,1000.*tangential_limit,57.295779513*angle,observed_count);
        *why=b;}
      return std::nullopt;
    }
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
