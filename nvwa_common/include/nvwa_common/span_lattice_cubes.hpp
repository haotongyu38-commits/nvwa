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
  const auto lattice=fitSpanLattice(an,bn,under,over);
  if(!lattice)return out;
  Eigen::Vector3d n=plane.normal.normalized();
  if(n.dot(origin)>0.)n=-n;                       // face the camera
  const Eigen::Vector3d ez=-n;                    // into the scene
  const Eigen::Vector3d eyh=ez.cross(ex).normalized();
  if(std::abs(ex.dot(eyh))>.02)return out;        // frame is not a face
  const double sx=(f.corners[1]-origin).dot(ex);
  const double sy=(f.corners[3]-origin).dot(eyh);
  if(!(std::abs(sx)>.05&&std::abs(sy)>.05))return out;
  const double edge=lattice->edge;
  for(int i=0;i<lattice->nx;++i)for(int j=0;j<lattice->ny;++j){
    LocalCube c;
    c.edge=edge;
    c.inferred=true;
    c.size_status=CadSizeStatus::NOT_MEASURED;
    c.size_raw_width_m=an;c.size_raw_height_m=bn;
    c.axes.col(0)=ex;c.axes.col(1)=eyh;c.axes.col(2)=ez;
    const double tx=(i+.5)/lattice->nx,ty=(j+.5)/lattice->ny;
    c.center=origin+ex*(sx*tx)+eyh*(sy*ty)+ez*(edge*.5);
    // The cell must be filled, not edged: a 4x4 interior grid keeps the seam
    // strip of the neighbouring cell from standing in for a whole block.
    size_t inside=0;unsigned filled=0;
    for(const auto& p:cloud){
      const Eigen::Vector3d l=c.axes.transpose()*(p-c.center);
      if(std::abs(l.z())>edge*.5+band)continue;
      const double u=l.x()/lattice->cell_x+.5,v=l.y()/lattice->cell_y+.5;
      if(u<0.||u>1.||v<0.||v>1.)continue;
      ++inside;
      filled|=1u<<(int(std::min(3.,v*4.)) * 4+int(std::min(3.,u*4.)));
    }
    int covered=0;for(unsigned k=0;k<16;++k)if(filled&(1u<<k))++covered;
    c.coverage=covered/16.;
    if(inside<12||covered<14)return {};           // one empty cell refuses all
    out.push_back(c);
  }
  return out;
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
