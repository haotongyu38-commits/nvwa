#include <nvwa_common/preview_color_evidence.hpp>
#include <nvwa_common/track_reference.hpp>
#include <nvwa_common/weighted_preview_fusion.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
int main(){
  assert(previewPhysicalColor(0,230,40,4,4,40,true)==0);
  assert(previewPhysicalColor(120,230,40,40,4,4,true)==1);
  assert(previewPhysicalColor(0,230,40,4,4,40,false)==-1);
  assert(previewPhysicalColor(0,0,40,40,40,40,true)==-1);
  assert(previewPhysicalColor(120,230,20,20,2,2,true)==-1);
  PreviewColorCount c{100,90,2};assert(c.pure()==0);
  c={100,10,85};assert(c.pure()==-1);
  c={79,79,0};assert(c.pure()==-1);
  // Reflective pixels are unknown, not opposite-color evidence.
  assert(previewChromaticBase({100,0,55})==1);
  assert(previewChromaticBase({100,55,0})==0);
  assert(previewChromaticBase({100,0,44})==-1);
  assert(previewChromaticBase({100,5,60})==-1);
  assert(previewChromaticBase({100,30,30})==-1);
  PreviewDepthSplitGrid grid{};
  for(int i=0;i<4;++i)for(int j=0;j<4;++j)
    grid[i][j]=i<2?PreviewColorCount{10,6,0}:PreviewColorCount{10,0,6};
  assert(previewPartialDepthSplit(grid)==0);
  auto missing_strip=grid;
  for(int i=0;i<4;++i)missing_strip[i][0]={};
  assert(previewPartialDepthSplit(missing_strip)==0);
  for(int i=0;i<4;++i)missing_strip[i][1]={};
  assert(previewPartialDepthSplit(missing_strip)==-1);
  auto conflicting=grid;conflicting[0][1]={10,0,10};conflicting[1][1]={10,0,10};
  assert(previewPartialDepthSplit(conflicting)==-1);
  for(auto& row:grid)for(auto& q:row)q={10,0,8};
  assert(previewPartialDepthSplit(grid)==-1);
  PreviewSplitBands bands{};
  for(auto& band:bands){band[0]={338,310,0};band[1]={338,0,310};}
  assert(previewSplitCoherent(bands,0)&&!previewSplitCoherent(bands,1));
  bands[0]={};assert(previewSplitCoherent(bands,0));
  bands[1]={};assert(!previewSplitCoherent(bands,0));
  for(auto& band:bands){band[0]={338,169,169};band[1]={338,169,169};}
  assert(!previewSplitCoherent(bands,0));
  TrackReferencePose p;p.valid=true;p.rotation={0,-1,0,1,0,0,0,0,1};p.translation={.1,.2,.3};
  std::array<double,3> x{.2,-.1,1.2};
  auto inverse=p.inverse(p.apply(x));
  for(int i=0;i<3;++i)assert(std::abs(inverse[i]-x[i])<1e-12);
  WeightedMaterialTracker tracker;
  FusionObservation a;a.has_center=true;a.center={0,0,1};a.edge=.35;
  a.cls=weightedMaterial(0,.9,0,.9,1.,0.,0,false,true);
  a.recovery_vertices_valid=true;
  a.recovery_vertices[0]={.1,.2,1.};
  constexpr int64_t t=1000000000LL;
  tracker.update({a},t,true);
  assert(tracker.recoveryWorldVertices(t).empty());
  const auto hint=tracker.recoveryWorldVertices(t+33000000);
  assert(hint.size()==1&&hint[0][0]==a.recovery_vertices[0]);
  assert(tracker.recoveryWorldVertices(t+121000000).empty());
  tracker.update({},t+33000000,true);
  assert(tracker.recoveryWorldVertices(t+66000000).size()==1);
  tracker.reset();assert(tracker.recoveryWorldVertices(t+66000000).empty());
  tracker.update({a},t+99000000,false);
  assert(tracker.recoveryWorldVertices(t+110000000).empty());
  std::cout<<"PASS local color, split coherence, inverse transform and ROI lifetime\n";
}
