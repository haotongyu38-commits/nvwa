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
  using namespace nvwa;
  assert(towerTypeCode("STANDARD RRT")=="RRT");
  assert(towerTypeCode("PENDING BBT")=="BBT");
  assert(towerTypeCode("BT PARTIAL")=="BT");
  assert(towerTypeCode("BB PARTIAL")=="BB");
  assert(towerTypeCode("STANDARD RBT")=="RBT");
  assert(towerTypeCode("garbage")=="--");
  assert(towerDebugState("STANDARD BBT","STANDARD BBT",true,false,false,false).structure=="FULL");
  auto a=towerDebugState("STANDARD BBT","BT PARTIAL",false,true,false,false);
  assert(a.code=="BT"&&a.reference=="BBT"&&a.structure=="TWO"&&a.source=="CURRENT_WITH_HISTORY");
  a=towerDebugState("STANDARD RRT","",false,true,false,false);
  assert(a.code=="RRT"&&a.structure=="HISTORY"&&a.source=="HISTORY");
  assert(towerDebugState("STANDARD RRT","STANDARD RRT",false,false,false,true).structure=="THREE_PENDING");
  assert(towerDebugState("BT WRONG","BT WRONG",false,false,false,false).structure=="WRONG");
}
