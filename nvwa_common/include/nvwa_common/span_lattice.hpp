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
inline std::optional<SpanLattice> fitSpanLattice(double width,double height,
    double tolerance=.012){
  if(!(std::isfinite(width)&&std::isfinite(height))||!(width>0.)||!(height>0.)||
     !std::isfinite(tolerance)||!(tolerance>0.)||tolerance>=.075)return std::nullopt;
  // Shorter than the largest block plus its tolerance can still be one block.
  if(std::max(width,height)<=.35+tolerance)return std::nullopt;
  std::optional<SpanLattice> best;
  int matches=0;
  for(const double edge:{.35,.20}){
    for(const int nx:{2,1})for(const int ny:{2,1}){
      if(nx*ny!=2)continue;             // one block, or a 2x2 face, is not this
      const double cx=width/nx,cy=height/ny;
      if(std::abs(cx-edge)>tolerance||std::abs(cy-edge)>tolerance)continue;
      ++matches;
      if(!best)best=SpanLattice{edge,nx,ny,cx,cy};
    }
  }
  if(matches!=1)return std::nullopt;    // ambiguity is not a reading
  return best;
}
}  // namespace nvwa
