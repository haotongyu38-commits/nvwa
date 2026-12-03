#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace nvwa {
// Diagnostic only. Pixel profiles run from the interior of an observed
// raw face toward its exterior. No nominal dimensions enter this analysis.
constexpr int edge_audit_band_px=6;
constexpr int edge_audit_stations=12;
constexpr int edge_audit_samples=2*edge_audit_band_px+1;
struct EdgeAuditPixel {
  bool in_image=false,in_mask=false,valid=false,on_plane=false;
};
struct EdgeAuditProfile {
  bool resolved=false,supported=false;
  int mask_end=-1,mask_extension=-1,hole_run=-1;
  int border_valid=0,border_count=0;
  bool censored=false;
};
inline EdgeAuditProfile auditEdgeProfile(const std::array<EdgeAuditPixel,edge_audit_samples>& p) {
  EdgeAuditProfile r;
  if(!std::all_of(p.begin(),p.end(),[](const auto& q){return q.in_image;})||!p[0].in_mask)
    return r;
  int m=0;
  while(m+1<edge_audit_samples&&p[m+1].in_mask)++m;
  // Need interior and exterior evidence; a transition outside the search
  // band or a mask re-entry is unresolved, not zero loss.
  if(m<2||m>=edge_audit_samples-2||
     std::any_of(p.begin()+m+1,p.end(),[](const auto& q){return q.in_mask;})){
    r.censored=true;return r;
  }
  r.resolved=true;r.mask_end=m;
  for(int i=std::max(0,m-edge_audit_band_px+1);i<=m;++i){
    ++r.border_count;r.border_valid+=p[i].valid;
  }
  int inner=m;
  while(inner>=0&&!p[inner].valid)--inner;
  // Only a run of INVALID depth bounded on the inside by the current
  // plane is attributable to a hole. Valid off-plane depth is ambiguous.
  if(inner>=0&&p[inner].on_plane)r.hole_run=m-inner;
  r.supported=p[m].on_plane&&p[m-1].on_plane;
  // Same-plane continuation outside the mask is an inset candidate, not
  // proof of object ownership (a coplanar neighbor remains possible).
  if(p[m].on_plane){
    int outer=m;
    while(outer+1<edge_audit_samples&&p[outer+1].on_plane)++outer;
    if(outer==edge_audit_samples-1)r.censored=true;
    else if(outer>m||p[m+1].valid)r.mask_extension=outer-m;
    // An invalid exterior first pixel cannot establish zero inset.
  }
  return r;
}
inline double edgeAuditMedian(std::vector<double> v){
  if(v.empty())return -1.;
  std::sort(v.begin(),v.end());
  const size_t n=v.size();return n%2?v[n/2]:(v[n/2-1]+v[n/2])*.5;
}
} // namespace nvwa
