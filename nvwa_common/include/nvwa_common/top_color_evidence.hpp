#pragma once
#include <nvwa_common/top_orientation.hpp>
#include <cstdint>
namespace nvwa {
struct TopColorEvidence {
  std::string color="UNKNOWN",source="UNKNOWN";
  Eigen::Vector3d red_axis_map=Eigen::Vector3d::Zero();
  bool valid=false;
};
inline TopColorEvidence inferTopColorEvidence(const Eigen::Matrix3d& rotation,
    uint8_t supported_mask,const std::array<std::string,6>& colors,
    const std::array<float,6>& confidence,const std::array<int32_t,6>& directions,
    const std::vector<int32_t>& claimed_hypotheses){
  TopColorEvidence out;
  const auto up=upwardFace(rotation);
  if(!up||(supported_mask&0xc0))return out;
  std::vector<FaceColorObservation> observations;
  for(int i=0;i<6;++i){
    if(!(supported_mask&(1u<<i))||!std::isfinite(confidence[i])||confidence[i]<.85||confidence[i]>1)continue;
    const auto c=colors[i]=="RED"?FaceColor::Red:colors[i]=="BLUE"?FaceColor::Blue:
      colors[i]=="MIXED"?FaceColor::Mixed:FaceColor::Unknown;
    if(c!=FaceColor::Unknown)observations.push_back({i,c,c==FaceColor::Mixed?directions[i]:-1});
  }
  if(observations.empty())return out;
  const auto h=redFaceHypotheses(observations);
  if(h.size()!=1||claimed_hypotheses.size()!=1||h.front()!=claimed_hypotheses.front())return out;
  const auto c=inferredUpColor(rotation,h);
  if(c==FaceColor::Unknown)return out;
  out.color=c==FaceColor::Red?"RED_UP":c==FaceColor::Blue?"BLUE_UP":"MIXED";
  out.source="INFERRED_FROM_VISIBLE_FACE";
  for(const auto& o:observations)if(o.face==*up&&o.color==c)out.source="DIRECT_TOP_FACE";
  out.red_axis_map=rotation*cuboidFaces()[h.front()].normal;
  out.valid=true;return out;
}
}
