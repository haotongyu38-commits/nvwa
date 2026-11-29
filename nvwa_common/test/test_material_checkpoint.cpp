#include <nvwa_common/material_checkpoint.hpp>
#include <cassert>
#include <unistd.h>
int main(){
  using namespace nvwa;
  MaterialPlan p{1,7,"goal:b","BUILD_TOWER","goal:b","rule","RED_UP",2,{"block350_red","top200"}};
  MaterialSequence s;assert(s.start(p,10,100,5,60));
  double t=10,clock=100;
  for(bool holding:{false,false,true,true,true,false}){
    t+=.1;clock+=.1;
    assert(s.feedback({1,p.operation_id,materialStageName(s.phase()),s.object(),s.stageSequence(),
      t,t,true,true,true,true,true,holding,true},t,clock));
  }
  for(int i=0;i<3;++i){
    t+=.1;clock+=.1;
    assert(s.observe({1,p.operation_id,s.object(),s.stageSequence(),2,t,t,true,true},t,clock)==(i==2));
  }
  assert(s.index()==1&&s.verifiedPlacementStamps().size()==1);
  s.cancel();
  auto c=captureMaterialCheckpoint(s,{"red","top"},"FAULT_STOP_UNCONFIRMED",t);
  assert(c.interrupted_from=="ACQUIRE"&&validMaterialCheckpoint(c));
  auto loaded=decodeMaterialCheckpoint(encodeMaterialCheckpoint(c));assert(loaded&&loaded->verified_placement_stamps==c.verified_placement_stamps);
  assert(!decodeMaterialCheckpoint(encodeMaterialCheckpoint(c)+"garbage"));
  auto broken=c;broken.source_ids={"red","red"};assert(!validMaterialCheckpoint(broken));
  const auto dir=std::filesystem::temp_directory_path()/("nvwa_material_checkpoint_"+std::to_string(::getpid()));
  std::filesystem::remove_all(dir);
  MaterialCheckpointJournal journal(dir);journal.save(c);
  std::ifstream in(dir/"material_1.txt");std::ostringstream data;data<<in.rdbuf();
  assert(decodeMaterialCheckpoint(data.str()));
  bool refused=false;try{MaterialCheckpointJournal existing(dir);}catch(const std::invalid_argument&){refused=true;}
  assert(refused);std::filesystem::remove_all(dir);
  RecoveryFacts f;f.interrupted_sequence=1;f.operation_id=p.operation_id;f.target_id=2;f.world_revision=8;
  f.stop_stamp=t+.1;f.observation_stamp=t+.2;f.first_observation_stamp=t+.15;f.stopped=f.empty_tool=f.independent_prefix_verified=true;
  f.observed_prefix={"block350_red"};f.available={{"top","top200",t+.2,true,true}};
  auto a=assessMaterialRecovery(c,f,t+.3);assert(a.reason=="REPLAN_REMAINING_SUFFIX_ONLY");
  assert(a.remaining_objects==std::vector<std::string>{"top200"}&&a.remaining_source_ids==std::vector<std::string>{"top"});
  f.first_observation_stamp=t+.05;assert(assessMaterialRecovery(c,f,t+.3).remaining_objects.empty());
  f.first_observation_stamp=t+.15;
  f.empty_tool=false;assert(assessMaterialRecovery(c,f,t+.3).remaining_objects.empty());f.empty_tool=true;
  f.observed_prefix={};assert(assessMaterialRecovery(c,f,t+.3).reason=="PREFIX_MISMATCH_MANUAL_RECONCILIATION");
  f.observed_prefix={"block350_red"};f.available[0].stamp=t;
  assert(assessMaterialRecovery(c,f,t+.3).reason=="REMAINING_INVENTORY_UNCONFIRMED");
  f.available[0].stamp=t+.2;assert(assessMaterialRecovery(c,f,t+1).remaining_objects.empty());
  auto running=c;running.phase="ACQUIRE";assert(assessMaterialRecovery(running,f,t+.3).remaining_objects.empty());
  auto full=c;full.verified_placement_stamps.push_back(t+.01);full.stamp=t+.02;
  f.observed_prefix=p.objects;f.observed_top="BLUE_UP";
  assert(assessMaterialRecovery(full,f,t+.3).reason=="TOP_COLOR_MISMATCH");
  f.observed_top="RED_UP";assert(assessMaterialRecovery(full,f,t+.3).reason=="VERIFY_AND_COMMIT_REFERENCE_ONLY");
}
