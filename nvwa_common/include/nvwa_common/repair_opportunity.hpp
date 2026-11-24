#pragma once
#include <nvwa_common/mission_rank.hpp>
#include <nvwa_common/tower_repair_policy.hpp>
#include <cstdint>
namespace nvwa {
struct RepairOpportunity {
  TowerFact reference,observed;
  uint64_t event_version=0;
  bool fresh=false,unresolved=false;
};
// Estimates come from an independent measured/approved planner. Never infer
// reachability, actuator readiness or legal score from a vision observation.
inline std::optional<MissionCandidate> bindRepairOpportunity(
    const RepairOpportunity& o,const MissionCandidate& estimate){
  if(!o.event_version||!o.unresolved||!o.fresh||
     estimate.task!="REPAIR_TOWER"||estimate.target_id!=o.reference.tower_id)return std::nullopt;
  const auto action=repairSuggestion(o.reference,o.observed,true,true);
  if(action!="FLIP_90_CANDIDATE"&&action!="FLIP_180_CANDIDATE")return std::nullopt;
  // Bind estimates to a specific reference, anomaly generation and action.
  // A later anomaly at the same site must have a different identity.
  const auto identity="repair:"+std::to_string(o.reference.tower_id)+":"+
    std::to_string(o.reference.version)+":"+std::to_string(o.event_version)+":"+action;
  if(estimate.identity!=identity||!estimate.legal||!estimate.reachable||
     !estimate.hardware_ready||!estimate.evidence_fresh)return std::nullopt;
  return estimate;
}
}
