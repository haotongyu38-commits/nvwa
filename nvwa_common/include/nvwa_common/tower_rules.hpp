#pragma once
#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace nvwa {
// No official tower taxonomy is hardcoded. Populate only from a verified task book.
// The declared layers must be ordered from bottom to top.
struct TowerRule {
  std::string id;
  std::vector<std::string> layers;
  std::set<std::string> allowed_top_directions;
};
struct TowerEvidence {
  int tower_id=0;
  std::vector<std::string> layers;
  std::string top_direction="UNKNOWN";
  double confidence=0;
  bool pose_valid=false;
  bool geometry_valid=false;
  bool top_direction_frame_verified=false;
};
enum class RuleDecision {
  INVALID, INCOMPLETE, AMBIGUOUS, MATCHED
};
struct RuleMatch {
  RuleDecision decision=RuleDecision::INVALID;
  std::string rule_id;
  std::string reason;
};
class TowerRulebook {
public:
  explicit TowerRulebook(bool approved=false):approved_(approved){}
  void add(TowerRule rule) {
    if(rule.id.empty()||rule.layers.empty()||!ids_.insert(rule.id).second)
      throw std::invalid_argument("duplicate or empty tower rule");
    for(const auto& layer:rule.layers)
      if(layer.empty())throw std::invalid_argument("empty layer");
    rules_.push_back(std::move(rule));
  }
  RuleMatch classify(const TowerEvidence& e,double min_confidence=0.8) const {
    if(!approved_ || rules_.empty())return {RuleDecision::INVALID,"","RULEBOOK_NOT_VERIFIED"};
    if(e.tower_id<1 || e.tower_id>8 || !std::isfinite(e.confidence)||
       e.confidence<min_confidence || !e.pose_valid || !e.geometry_valid)
      return {RuleDecision::INVALID,"","INSUFFICIENT_EVIDENCE"};
    std::vector<const TowerRule*> matches;
    for(const auto& rule:rules_) {
      if(e.layers!=rule.layers)continue;
      if(!rule.allowed_top_directions.empty()){
        if(!e.top_direction_frame_verified || e.top_direction=="UNKNOWN")
          return {RuleDecision::INCOMPLETE,"","TOP_FRAME_UNVERIFIED"};
        if(!rule.allowed_top_directions.count(e.top_direction))continue;
      }
      matches.push_back(&rule);
    }
    if(matches.size()>1)return {RuleDecision::AMBIGUOUS,"","MULTIPLE_RULE_MATCHES"};
    if(matches.empty())return {RuleDecision::INCOMPLETE,"","NO_COMPLETE_RULE_MATCH"};
    return {RuleDecision::MATCHED,matches[0]->id,"RULE_MATCH"};
  }
  bool approved() const {return approved_;}
  size_t size()const {return rules_.size();}
private:
  bool approved_;
  std::set<std::string> ids_;
  std::vector<TowerRule> rules_;
};
} // namespace nvwa
