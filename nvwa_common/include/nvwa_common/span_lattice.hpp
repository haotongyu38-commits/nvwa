#pragma once
#include <cmath>
#include <optional>
namespace nvwa {
// A single measured face that is longer than any CAD block cannot be one block:
// the CAD set is discrete, so a face whose extents are an integer lattice of
// 200 mm or 350 mm has exactly one consistent reading, nx*ny identical blocks
// seen as one continuous surface. Recorded at 2.5-3.2 m the merged instances
// look like this: 194 x 414 mm (two 200s stacked) and 683 x 341 mm (two 350s
// side by side), with no depth step across the seam, so no plane can split
// them.
//
// Only the two-cell reading is accepted, one axis one block and the other axis
// two blocks. A 2x2 reading was measured on 156 instances of which 89 already
// produced a correct single cube: a face of ~390 mm square is one 200 mm block
// whose outline took in a neighbouring face, not four blocks. Refusing that
// case is what keeps this a deduction instead of a guess.
//
// The outer extent is measured; the seam is not. Every cell is therefore an
// INFERRED reading and must never be promoted to verified geometry. Where no
// unique two-cell reading exists this returns nothing and the caller keeps its
// existing veto.
struct SpanLattice {
  double edge=0.;                       // 0.20 or 0.35 m
  int nx=1,ny=1;                        // cells along the two measured axes
  double cell_x=0.,cell_y=0.;           // measured per-cell size
  int cells()const{return nx*ny;}
};
// `tolerance` is the per-cell acceptance. It is deliberately tighter than the
// silhouette size tolerance: the boundary rim bias is already inside `width`
// and `height`, and a loose cell test turns one block into four.
// `under` and `over` are one-sided on purpose: a measured face is biased large,
// because the mask takes in part of the block's own side face and the boundary
// rim, and never biased small. The recorded near-range failures are 233 x 201
// and 241 x 197 mm for a 200 mm block, i.e. 33-41 mm over and nothing under.
inline std::optional<SpanLattice> fitSpanLattice(double width,double height,
    double under=.025,double over=.045){
  if(!(std::isfinite(width)&&std::isfinite(height))||!(width>0.)||!(height>0.)||
     !std::isfinite(under)||!std::isfinite(over)||!(under>0.)||!(over>0.)||
     under+over>=.075)return std::nullopt;
  // Shorter than the largest block plus its over-measurement can be one block.
  if(std::max(width,height)<=.35+over)return std::nullopt;
  std::optional<SpanLattice> best;
  int matches=0;
  // A 2x2 reading needs a face at least two blocks long in BOTH axes. Below that
  // floor it was measured on 156 instances of which 89 already produced a
  // correct single cube: that is one block whose outline took in a neighbour,
  // not four blocks. Recorded 2x2 readings are 692x674 and 699x700 mm.
  const bool wide=width>=.65&&height>=.65;
  for(const double edge:{.35,.20}){
    for(const int nx:{2,1})for(const int ny:{2,1}){
      const int cells=nx*ny;
      if(cells==4&&!wide)continue;
      if(cells<2||cells>4)continue;
      const double cx=width/nx,cy=height/ny;
      const auto fits=[](double c,double e,double u,double o){return c>=e-u&&c<=e+o;};
      if(!fits(cx,edge,under,over)||!fits(cy,edge,under,over))continue;
      ++matches;
      if(!best)best=SpanLattice{edge,nx,ny,cx,cy};
    }
  }
  if(matches!=1)return std::nullopt;    // ambiguity is not a reading
  return best;
}
}  // namespace nvwa
