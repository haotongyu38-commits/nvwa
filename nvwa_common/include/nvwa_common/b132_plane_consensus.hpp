#pragma once
#include <nvwa_common/physical_cad.hpp>

namespace nvwa {
struct RawBaseConsensus {
  LocalCube cube;
  MeasuredCuboid measured;
};
// A failed current raw-mask fit may retry plane membership after least squares.
// This proposes no new pixels or nominal corners. Original CAD size/coverage
// checks and the competing TOP200 fit still decide whether the retry is usable.
inline std::optional<RawBaseConsensus> recoverRawBaseConsensus(
    const std::vector<Eigen::Vector3d>& points,const Eigen::Vector3d& up){
  auto measured=measureVisibleEdges(points,-1.,true);
  if(fitLocalCube(measured,points,.20,false,up))return {};
  auto cube=fitLocalCube(measured,points,.35,false,up);
  if(!cube||cube->inferred)return {};
  return RawBaseConsensus{*cube,std::move(measured)};
}
} // namespace nvwa
