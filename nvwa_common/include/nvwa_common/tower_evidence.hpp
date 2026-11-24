#pragma once
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>
namespace nvwa {
struct LayerEvidence {
  std::string type;
  double x=0,y=0,z=0;             // map-frame geometric center, metres
  double half_extent_m=0;         // measured footprint half-width
  double confidence=0;
  double reprojection_px=0;
  bool depth_verified=false;
  bool fully_observed=false;
};
struct TowerEvidenceCheck {
  bool valid=false;
  std::string reason="UNKNOWN";
  double min_confidence=0;
  double max_reprojection_px=0;
};
// Conservative *axis-aligned* screening, NOT a full physical stability proof.
// Caller must separately verify global TF, top surface orientation and full visual coverage.
inline TowerEvidenceCheck checkTowerEvidence(
    const std::vector<LayerEvidence>& layers,
    const std::vector<std::string>& expected,
    double support_overlap_m=0.065, double vertical_tol_m=0.045) {
  TowerEvidenceCheck r;
  if(!std::isfinite(support_overlap_m)||support_overlap_m<=0||
     !std::isfinite(vertical_tol_m)||vertical_tol_m<0)
    {r.reason="INVALID_GEOMETRY_THRESHOLDS";return r;}
  if(expected.empty()||expected.size()>3||layers.size()!=expected.size())
    {r.reason="WRONG_LAYER_COUNT";return r;}
  if(expected.back()!="top200" ||
     std::find(expected.begin(),expected.end()-1,"top200")!=expected.end()-1)
    {r.reason="INVALID_TOP_ORDER";return r;}
  for(size_t i=0;i<layers.size();++i) {
    const auto& l=layers[i];
    if(l.type!=expected[i]){r.reason="LAYER_TYPE_MISMATCH";return r;}
    const double side=l.type=="top200"?0.2:
      (l.type=="block350_red"||l.type=="block350_blue")?0.35:0.;
    if(side<=0){r.reason="UNKNOWN_LAYER_CLASS";return r;}
    if(!std::isfinite(l.half_extent_m)||l.half_extent_m<=0||std::abs(2*l.half_extent_m-side)>.035 ||
       !std::isfinite(l.x)||!std::isfinite(l.y)||!std::isfinite(l.z)||
       !std::isfinite(l.confidence)||l.confidence<.8||l.confidence>1.0||
       !std::isfinite(l.reprojection_px)||l.reprojection_px<0||
       l.reprojection_px>4.0||!l.depth_verified||!l.fully_observed)
       {r.reason="LAYER_EVIDENCE_INSUFFICIENT";return r;}
    if(i>0) {
      const auto& below=layers[i-1];
      const auto expected_dz=below.half_extent_m+l.half_extent_m;
      if(std::abs((l.z-below.z)-expected_dz)>vertical_tol_m)
        {r.reason="INVALID_VERTICAL_CONTACT";return r;}
      const auto overlap=[](double a,double ah,double b,double bh){
        return std::max(0.0,std::min(a+ah,b+bh)-std::max(a-ah,b-bh));
      };
      const double x_overlap=overlap(below.x,below.half_extent_m,l.x,l.half_extent_m);
      const double y_overlap=overlap(below.y,below.half_extent_m,l.y,l.half_extent_m);
      if(x_overlap<support_overlap_m || y_overlap<support_overlap_m)
        {r.reason="INSUFFICIENT_FOOTPRINT_OVERLAP";return r;}
    }
    r.min_confidence=(i==0)?l.confidence:std::min(r.min_confidence,l.confidence);
    r.max_reprojection_px=std::max(r.max_reprojection_px,l.reprojection_px);
  }
  r.valid=true;r.reason="CONSERVATIVE_GEOMETRY_OK";return r;
}
} // namespace nvwa
