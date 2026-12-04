#include <nvwa_common/tower_team_preview.hpp>
#include <cassert>
int main(){
  using nvwa::towerTeamPreview;
  for(const std::string team:{"RED_UP","BLUE_UP"}){
    const std::string own=team=="RED_UP"?"RED":"BLUE",other=own=="RED"?"BLUE":"RED";
    const auto keep=towerTeamPreview(team,true,"KEEP");
    assert(keep.owner==own&&keep.relation=="OWN"&&keep.up==team&&keep.action=="KEEP");
    const auto flip=towerTeamPreview(team,true,"HALF_TURN");
    assert(flip.owner==other&&flip.relation=="OPPONENT"&&flip.up==other+"_UP");
    const auto mixed=towerTeamPreview(team,true,"QUARTER_TURN");
    assert(mixed.owner=="NONE"&&mixed.relation=="UNCLAIMED");
    for(const std::string action:{"KEEP","HALF_TURN","QUARTER_TURN","UNKNOWN","NO_ACT"}){
      const auto unknown=towerTeamPreview(team,false,action);
      assert(unknown.owner=="UNKNOWN"&&unknown.action=="UNKNOWN");
    }
    assert(towerTeamPreview(team,true,"UNKNOWN").owner=="UNKNOWN");
  }
  assert(towerTeamPreview("INVALID",true,"KEEP").owner=="UNKNOWN");
}
