#pragma once
#include <algorithm>
#include <cmath>
#include <vector>
#include "physical_cad.hpp"
#include "span_lattice.hpp"
namespace nvwa {
// The cells of a merged face are INFERRED: the outline measures where the block
// surface ends, not where the seam is, so a cell is never verified geometry.
// Every cell must still explain its own points at the measured depth, and the
// face is all-or-nothing: one empty cell refuses the whole reading instead of
// letting empty space become a block.
inline std::vector<LocalCube> spanCellsFromFace(const FaceOutline& f,
    const PlaneFit& plane,const std::vector<Eigen::Vector3d>& cloud,
    double under=.025,double over=.045,double band=.010){
  std::vector<LocalCube> out;
  if(cloud.size()<80||!(band>0.))return out;
  const Eigen::Vector3d origin=f.corners[0];
  Eigen::Vector3d ex=f.corners[1]-f.corners[0],ey=f.corners[3]-f.corners[0];
  const double an=ex.norm(),bn=ey.norm();
  if(!(an>.05&&bn>.05))return out;
  ex/=an;ey/=bn;
  Eigen::Vector3d n=plane.normal.normalized();
  if(!n.allFinite())return out;
  if(n.dot(origin)>0.)n=-n;                       // face the camera
  const Eigen::Vector3d ez=-n;                    // into the scene
  const Eigen::Vector3d eyh=ez.cross(ex).normalized();
  if(std::abs(ex.dot(eyh))>.02)return out;        // frame is not a face
  const double sx=(f.corners[1]-origin).dot(ex);
  const double sy=(f.corners[3]-origin).dot(eyh);
  if(!(std::abs(sx)>.05&&std::abs(sy)>.05))return out;
  // Face coordinates of the points ON the measured plane. A point off the plane
  // belongs to another surface and may not vote for a block.
  std::vector<std::array<double,2>> local;
  local.reserve(cloud.size());
  for(const auto& p:cloud){
    if(std::abs(signedDistance(plane,p))>band)continue;
    const Eigen::Vector3d d=p-origin;
    local.push_back({d.dot(ex),d.dot(eyh)});
  }
  if(local.size()<80)return out;
  const double u0=std::min(0.,sx),u1=std::max(0.,sx);
  const double v0=std::min(0.,sy),v1=std::max(0.,sy);
  const double w=u1-u0,h=v1-v0;
  const auto fits=[&](double c,double e){return c>=e-under&&c<=e+over;};
  // How many blocks one CAD edge the measured extents hold. The tiling does not
  // have to cover the measured face exactly: an occluded neighbour leaves a strip
  // that belongs to it, and the recorded 688 x 437 mm case is two 350s beside an
  // 87 mm strip that is not part of the reading. What it may never do is fit a
  // tiling whose shortfall is a whole block, which is how a single 350 mm block
  // would become two.
  const double slack=.15;
  struct Candidate{double edge;int nx,ny;double score;};
  std::vector<Candidate> cands;
  for(const double e:{.35,.20}){
    for(int nx=1;nx<=5;++nx)for(int ny=1;ny<=5;++ny){
      const int cells=nx*ny;
      if(cells<2||cells>16)continue;
      // Four blocks need a face at least two blocks long in both axes. Below
      // that floor it was measured on 156 instances of which 89 already produced
      // a correct single cube: one block whose outline took in a neighbour.
      if(cells==4&&!(w>=.65&&h>=.65))continue;
      const double dw=std::abs(nx*e-w),dh=std::abs(ny*e-h);
      if(dw>slack||dh>slack)continue;
      cands.push_back({e,nx,ny,dw+dh});
    }
  }
  if(cands.empty())return out;
  std::sort(cands.begin(),cands.end(),
    [](const Candidate&a,const Candidate&b){return a.score<b.score;});
  // A reading must be unique: two tilings that fit alike say nothing.
  if(cands.size()>1&&cands[1].score-cands[0].score<.02)return out;
  const double edge=cands[0].edge;
  const int nx=cands[0].nx,ny=cands[0].ny;
  // A block must be filled, not edged: 4x4 interior sub-cells, at least 14 of
  // them occupied. The seam strip of a neighbour cannot stand in for a block and
  // empty space never becomes one.
  // A block must be filled, not edged. How filled cannot be a fixed count: at 3 m
  // a block holds about twenty points and no sampling of twenty points fills
  // fourteen of sixteen sub-cells, so a flat 14/16 refuses every far block for a
  // reason that is about the sensor, not about the block. The requirement is
  // therefore 75% of the occupancy an even fill of the same points would reach.
  const auto filled=[&](double cu,double cv){
    std::array<bool,16> hit{};
    int inside=0;
    for(const auto& l:local){
      const double u=(l[0]-cu)/edge+.5,v=(l[1]-cv)/edge+.5;
      if(u<0.||u>1.||v<0.||v>1.)continue;
      ++inside;
      hit[int(std::min(3.,v*4.)) * 4+int(std::min(3.,u*4.))]=true;
    }
    if(inside<10)return false;
    int covered=0;for(int k=0;k<16;++k)if(hit[size_t(k)])++covered;
    const double even=16.*(1.-std::exp(-inside/16.));
    const int need=int(std::ceil(.75*std::min(16.,even)));
    return covered>=need;
  };
  // The tiling may hug either edge of the measured face: an occluded neighbour
  // leaves the block against one side, and the seam is not observable.
  for(const double au:{u0,u1-edge*nx})for(const double av:{v0,v1-edge*ny}){
    // The tiling may over- or under-shoot the measured extents by the same
    // one-sided window: a 194 mm face is a 200 mm block measured 6 mm tight.
    if(au<u0-over||av<v0-over||au+edge*nx>u1+over||av+edge*ny>v1+over)continue;
    std::vector<LocalCube> cells;
    for(int i=0;i<nx;++i)for(int j=0;j<ny;++j){
      const double cu=au+edge*(i+.5),cv=av+edge*(j+.5);
      if(!filled(cu,cv))continue;
      LocalCube c;
      c.edge=edge;
      c.inferred=true;
      c.size_status=CadSizeStatus::NOT_MEASURED;
      c.size_raw_width_m=an;c.size_raw_height_m=bn;
      c.axes.col(0)=ex;c.axes.col(1)=eyh;c.axes.col(2)=ez;
      c.center=origin+ex*cu+eyh*cv+ez*(edge*.5);
      c.coverage=1.;
      cells.push_back(c);
    }
    // All of the tiling or none of it: the strip an occluded neighbour leaves is
    // outside the tiling, so a cell that is empty is a block that is not there.
    if(int(cells.size())==nx*ny)return cells;
  }
  return {};
}
// Every measured outline is tried: a merged face has no corner support, so a
// support predicate here would reject exactly the readings this exists for. The
// plane's own inliers and the per-cell grid are the evidence instead.
inline std::vector<LocalCube> spanLatticeCubes(const MeasuredCuboid& measured,
    const std::vector<Eigen::Vector3d>& cloud,double under=.025,double over=.045,double band=.010){
  if(cloud.size()<80)return {};
  for(const auto& f:measured.outlines){
    if(f.plane_index>=measured.planes.size())continue;
    if(measured.planes[f.plane_index].inliers.size()<80)continue;
    auto cells=spanCellsFromFace(f,measured.planes[f.plane_index],cloud,under,over,band);
    if(!cells.empty())return cells;               // one merged face per instance
  }
  return {};
}
}  // namespace nvwa
