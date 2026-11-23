#include <nvwa_common/tower_rules.hpp>
#include <cassert>
#include <iostream>
int main(){
  // Synthetic fixture; NOT official ROBOCON tower definitions.
  nvwa::TowerRulebook unknown;
  nvwa::TowerEvidence e;
  e.tower_id=1;e.layers={"blue350","red350","top200"};
  e.top_direction="RED_LEFT";e.confidence=.95;
  e.pose_valid=true;e.geometry_valid=true;e.top_direction_frame_verified=true;
  assert(unknown.classify(e).decision==nvwa::RuleDecision::INVALID);
  nvwa::TowerRulebook verified(true);
  verified.add({"synthetic_case_001",{"blue350","red350","top200"},{"RED_LEFT"}});
  assert(verified.classify(e).decision==nvwa::RuleDecision::MATCHED);
  e.top_direction_frame_verified=false;
  assert(verified.classify(e).decision==nvwa::RuleDecision::INCOMPLETE);
  e.top_direction_frame_verified=true;e.top_direction="RED_RIGHT";
  assert(verified.classify(e).decision==nvwa::RuleDecision::INCOMPLETE);
  e.top_direction="RED_LEFT";e.pose_valid=false;
  assert(verified.classify(e).decision==nvwa::RuleDecision::INVALID);
  std::cout<<"Rulebook fail-closed taxonomy and evidence tests passed\n";
}
