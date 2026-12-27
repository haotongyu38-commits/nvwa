#pragma once
#include <nvwa_common/b132_observed_preview.hpp>
#include <nvwa_common/b132_top_roi.hpp>

namespace nvwa::b132 {
// A mask measured against an actual upper layer, before CAD work consumes
// the geometry budget. No extrapolation, tracking or cached coordinates.
struct NativeToken {PoseBox box;size_t pair;};
template<class Depth>
std::vector<NativeToken> nativeTokens(const std::vector<SegInstance>& masks,
    const std::vector<PairObservation>& pairs,int w,int h,double fy,Depth depth){
  std::vector<NativeToken> out;
  if(pairs.empty()||pairs.size()>32||masks.size()>64)return out;
  int checked=0;
  for(const auto& m:masks){
    if(m.box.class_id!=2||!(m.box.score>=.90&&m.box.score<=1.))continue;
    if(++checked>8)return {}; // do not resolve overload by detector order
    std::optional<size_t> owner;
    for(size_t i=0;i<pairs.size();++i)if(topAboveBase(m.box,pairs[i].layer[1].box)){
      if(owner){owner.reset();break;}
      owner=i;
    }
    // Pose-only lower layers can veto a shared token, never sponsor
    // a measured slot association.
    if(!owner||pairs[*owner].layer[0].source==kPoseRgbdSource)continue;
    const auto& upper=pairs[*owner].layer[1];
    const auto& b=upper.box;
    const PoseBox base{float(b[0]),float(b[1]),float(b[2]),float(b[3]),1.f,upper.color};
    if(currentRoiTop(m,base,w,h,fy,depth))out.push_back({m.box,*owner});
  }
  return out;
}

// The slot is the projection of a 200 mm cube on the measured middle
// block. The projection limits the search and is never itself a detection.
struct TopSlotProbe {
  uint64_t owner=0;
  Box box{};
  int seen=0,free=0,nearer=0,material=0;
};
inline bool bindNativeSlotTop(TowerDisplaySample& s,const std::vector<TowerDisplaySample>& scene,
    const std::vector<TopSlotProbe>& slots,const std::vector<PairObservation>& pairs,
    const std::vector<NativeToken>& tokens,const std::vector<PoseBox>& proposals,
    int w,int h,const std::function<double(int,int)>& depth){
  const auto& tracks=s.observed_slot_tracks;
  if(!depth||!s.current||!s.id||!s.anchor_valid||s.observed_pair_only||s.current_rgbd_pair||
     s.metric_full_observed||s.projected_history||s.projected_unconfirmed||s.remembered_full||
     s.partial_supported||s.single_slot_history||s.missing_slot!=2||s.missing_slot_state!="SIZE_UNKNOWN"||
     !tracks[0]||tracks[0]==tracks[1]||tracks[1]!=s.id||tracks[2]||tokens.empty()||
     scene.size()>32||slots.size()>32||pairs.size()>32||tokens.size()>8||proposals.size()>96)return false;
  const TopSlotProbe* slot=nullptr;
  for(const auto& probe:slots)if(probe.owner==s.id){
    if(slot)return false;
    slot=&probe;
  }
  if(!slot||slot->seen!=9||slot->free||slot->nearer||slot->material<3||
     !(area(slot->box)>0.&&slot->box[0]>=0.&&slot->box[1]>=0.&&slot->box[2]<=w&&slot->box[3]<=h))return false;
  const NativeToken* selected=nullptr;
  for(const auto& token:tokens){
    if(token.pair>=pairs.size())return false;
    const auto& p=pairs[token.pair];const auto& top=token.box;
    const Box box{top.x1,top.y1,top.x2,top.y2};
    if(!topAboveBase(top,p.layer[1].box)||!(top.score>=.90&&p.score>=.50)||
       s.type!=p.code+" PARTIAL"||p.bottom_occluded||p.depth_unavailable||
       !(std::abs(s.anchor[2]-p.layer[1].depth)<=.30&&iou(p.box,s.box)>=.60&&
         iou(box,slot->box)>=.40&&currentPairBoxCoverage(slot->box,box)>=.65))continue;
    if(selected)return false;
    for(const auto& other:slots)if(other.owner!=s.id&&currentPairBoxCoverage(other.box,box)>.25)return false;
    for(const auto& other:scene)if(&other!=&s&&other.current&&
        (other.id==s.id||currentPairBoxCoverage(other.box,box)>.25||
         currentPairBoxCoverage(other.box,p.layer[1].box)>.50))return false;
    selected=&token;
  }
  if(!selected)return false;
  const auto& p=pairs[selected->pair];
  const auto& top=selected->box;
  const Box measured{top.x1,top.y1,top.x2,top.y2};
  const auto z=surfaceDepth(measured,w,h,depth);
  if(!z||!(std::abs(*z-p.layer[1].depth)<=.28))return false;
  // ROI/pose disagreement or a second possible parent vetoes this proposal.
  if(!uniqueTopProposal(proposals,p.layer[1].box,w,h,depth,[&](const PoseBox& candidate){
    for(const auto& other:pairs)if(&other!=&p&&topAboveBase(candidate,other.layer[1].box))return false;
    return iou(measured,{candidate.x1,candidate.y1,candidate.x2,candidate.y2})>=.50;
  }))return false;
  s.type=p.code+"T PARTIAL";
  s.action="NO_ACT";s.missing_slot_state="TOP_DETECTED_UNVERIFIED";
  s.raw_veto_sources+=",CURRENT_TOP_MODEL_PROPOSAL,NATIVE_TOP_SLOT_AGREEMENT,TOP_GEOMETRY_UNVERIFIED";
  return true;
}
} // namespace nvwa::b132
