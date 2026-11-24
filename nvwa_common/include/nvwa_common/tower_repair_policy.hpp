#pragma once
#include <nvwa_common/eight_tower_history.hpp>
namespace nvwa {
// A deterministic single-tower policy, NOT permission to manipulate a tower.
// Incomplete or stale observations cannot prove missing material.
inline std::string repairSuggestion(const TowerFact& reference,const TowerFact& observed,
    bool fresh,bool unresolved){
  if(!fresh||!reference.verified||!observed.verified||reference.version==0||
     reference.tower_id<1||reference.tower_id>8||reference.tower_id!=observed.tower_id||
     reference.site_id!=reference.tower_id||observed.site_id!=observed.tower_id||
     observed.stamp_s<=reference.stamp_s||!std::isfinite(observed.confidence)||
     observed.confidence<.8||observed.confidence>1||
     (reference.top!="RED_UP"&&reference.top!="BLUE_UP"))return "OBSERVE_AGAIN";
  if(observed.layers!=reference.layers)return "INSPECT_STRUCTURE";
  if(observed.top==reference.top)return unresolved?"INSPECT_GEOMETRY_OR_CONFIRM_RECOVERY":"NONE";
  if(observed.top=="MIXED")return "FLIP_90_CANDIDATE";
  if(observed.top=="RED_UP"||observed.top=="BLUE_UP")return "FLIP_180_CANDIDATE";
  return "OBSERVE_AGAIN";
}
}
