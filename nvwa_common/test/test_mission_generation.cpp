#include <nvwa_common/mission_generation.hpp>
#include <cassert>
int main(){
  using namespace nvwa;
  std::array<PlanningSite,8> sites{};
  std::vector<InventoryFact> inventory{{"red-b","block350_red",10,true,true},{"red-a","block350_red",10,true,true},
    {"top","top200",10,true,true},{"ball","mustika",10,true,true}};
  MissionGoal build;build.id="build1";build.task="BUILD_TOWER";build.target=1;build.rule_id="reviewed-rule";
  build.top="RED_UP";build.objects={"block350_red","block350_red","top200"};
  build.stamp=10;build.score=20;build.probability=.9;build.travel=2;build.operation=8;
  build.approved=build.destination_verified=build.destination_empty=build.reachable=build.hardware_ready=true;
  auto gen=[&](const std::vector<MissionGoal>& g,double remaining=30.){
    return generateMissionTasks(g,inventory,sites,10.1,remaining,2,true,true,true);
  };
  auto r=gen({build});assert(r.size()==1);
  assert((r[0].source_ids==std::vector<std::string>{"red-a","red-b","top"}));
  assert(r[0].candidate.identity=="goal:build1");
  auto bad=build;bad.destination_empty=false;assert(gen({bad}).empty());
  inventory[0].available=false;assert(gen({build}).empty());inventory[0].available=true;
  inventory[0].stamp=9;assert(gen({build}).empty());inventory[0].stamp=10;
  sites[0].reference_exists=true;assert(gen({build}).empty());sites[0].reference_exists=false;
  sites[0].observed_fresh=true;assert(gen({build}).empty());sites[0].observed_fresh=false;
  assert(gen({build},11).empty());assert(gen({build,build}).empty());
  bad=build;bad.objects={"top200","block350_red"};assert(gen({bad}).empty());
  bad=build;bad.hardware_ready=false;assert(gen({bad}).empty());
  auto ball=build;ball.id="ball1";ball.task="COLLECT_MUSTIKA";ball.target=10;
  ball.rule_id.clear();ball.top.clear();ball.objects={"mustika"};
  auto transfer=ball;transfer.id="transfer1";transfer.task="TRANSFER";transfer.objects={"block350_red"};
  r=gen({ball,transfer});assert(r.size()==2&&r[0].source_ids[0]=="ball");
  TowerFact ref{2,2,7,9,.99,"RED_UP",{"block350_red","top200"},true};
  auto obs=ref;obs.stamp_s=10;obs.top="MIXED";obs.version=0;
  sites[1]={true,true,true,{ref,obs,4,true,true}};
  auto repair=build;repair.id="repair2";repair.task="REPAIR_TOWER";repair.target=2;
  repair.objects.clear();repair.top.clear();repair.rule_id.clear();repair.repair_action="FLIP_90_CANDIDATE";
  repair.destination_empty=false;
  r=gen({repair});assert(r.size()==1&&r[0].candidate.identity=="repair:2:7:4:FLIP_90_CANDIDATE");
  repair.repair_action="FLIP_180_CANDIDATE";assert(gen({repair}).empty());
  repair.repair_action="FLIP_90_CANDIDATE";sites[1].unresolved=false;assert(gen({repair}).empty());
  inventory.push_back(inventory.front());assert(gen({ball}).empty());
  assert(generateMissionTasks({build},{},sites,10.1,30,2,false,true,true).empty());
}
