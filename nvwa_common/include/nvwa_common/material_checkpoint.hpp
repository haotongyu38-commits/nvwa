#pragma once
#include <nvwa_common/material_sequence.hpp>
#include <nvwa_common/mission_generation.hpp>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
namespace nvwa {
struct MaterialCheckpoint {
  MaterialPlan plan;
  std::vector<std::string> source_ids;
  std::vector<double> verified_placement_stamps;
  std::string phase,interrupted_from;
  size_t index=0;
  uint32_t stage_sequence=0;
  double stamp=0;
};
// Historical receipts are not evidence of present stop, possession or tower state.
inline MaterialCheckpoint captureMaterialCheckpoint(const MaterialSequence& s,
    const std::vector<std::string>& ids,const std::string& phase,double stamp){
  return {s.plan(),ids,s.verifiedPlacementStamps(),phase,materialStageName(s.failedFrom()),
    s.index(),s.stageSequence(),stamp};
}
inline bool validMaterialCheckpoint(const MaterialCheckpoint& c){
  const auto& p=c.plan;
  if(!p.sequence||!p.world_revision||!c.stage_sequence||p.identity.empty()||p.identity.size()>256||
     p.operation_id.empty()||p.operation_id.size()>256||p.rule_id.size()>256||
     p.objects.empty()||p.objects.size()>3||c.index>=p.objects.size()||
     c.verified_placement_stamps.size()>p.objects.size()||!std::isfinite(c.stamp)||c.stamp<=0||
     (!c.source_ids.empty()&&c.source_ids.size()!=p.objects.size()))return false;
  const std::set<std::string> phases{"ACQUIRE","ALIGN","GRASP","CARRY","PLACE","RELEASE","VERIFY","DONE",
    "WAIT_COMMITTED_REFERENCE","FAULT_STOP_UNCONFIRMED","FAULT"};
  if(!phases.count(c.phase))return false;
  if(c.verified_placement_stamps.size()!=c.index&&
     !(c.index+1==p.objects.size()&&c.verified_placement_stamps.size()==p.objects.size()))return false;
  double prev=0;
  for(double t:c.verified_placement_stamps){if(!std::isfinite(t)||t<=prev||t>c.stamp)return false;prev=t;}
  for(const auto& type:p.objects)if(!materialType(type))return false;
  if(p.task=="BUILD_TOWER"){
    if(p.target_id<1||p.target_id>8||p.rule_id.empty()||p.objects.back()!="top200"||
       (p.top!="RED_UP"&&p.top!="BLUE_UP"))return false;
    for(size_t i=0;i+1<p.objects.size();++i)if(p.objects[i]=="top200")return false;
  }else if(p.task!="TRANSFER"||p.target_id<0||p.objects.size()!=1)return false;
  std::set<std::string> unique;
  for(const auto& id:c.source_ids)if(!validPlanningId(id)||!unique.insert(id).second)return false;
  if((c.phase=="DONE"||c.phase=="WAIT_COMMITTED_REFERENCE")&&c.verified_placement_stamps.size()!=p.objects.size())return false;
  return true;
}
inline std::string encodeMaterialCheckpoint(const MaterialCheckpoint& c){
  if(!validMaterialCheckpoint(c))throw std::invalid_argument("Invalid material checkpoint");
  const auto& p=c.plan;
  std::ostringstream out;
  out<<std::setprecision(17)<<"NVWA_MATERIAL_CHECKPOINT_V1\n"
    <<p.sequence<<" "<<p.world_revision<<" "<<p.target_id<<" "<<c.index<<" "<<c.stage_sequence<<" "<<c.stamp<<"\n"
    <<std::quoted(p.identity)<<" "<<std::quoted(p.task)<<" "<<std::quoted(p.operation_id)<<" "
    <<std::quoted(p.rule_id)<<" "<<std::quoted(p.top)<<" "<<std::quoted(c.phase)<<" "<<std::quoted(c.interrupted_from)<<"\n";
  out<<p.objects.size();for(const auto& x:p.objects)out<<" "<<std::quoted(x);out<<"\n";
  out<<c.source_ids.size();for(const auto& x:c.source_ids)out<<" "<<std::quoted(x);out<<"\n";
  out<<c.verified_placement_stamps.size();for(double x:c.verified_placement_stamps)out<<" "<<x;out<<"\n";
  return out.str();
}
inline std::optional<MaterialCheckpoint> decodeMaterialCheckpoint(const std::string& data){
  if(data.size()>8192)return {};
  std::istringstream in(data);std::string magic;
  MaterialCheckpoint c;auto& p=c.plan;
  if(!(in>>magic)||magic!="NVWA_MATERIAL_CHECKPOINT_V1"||
     !(in>>p.sequence>>p.world_revision>>p.target_id>>c.index>>c.stage_sequence>>c.stamp
        >>std::quoted(p.identity)>>std::quoted(p.task)>>std::quoted(p.operation_id)>>std::quoted(p.rule_id)
        >>std::quoted(p.top)>>std::quoted(c.phase)>>std::quoted(c.interrupted_from)))return {};
  auto strings=[&](std::vector<std::string>& v){
    int count=-1;if(!(in>>count)||count<0||count>3)return false;
    for(int i=0;i<count;++i){std::string x;if(!(in>>std::quoted(x)))return false;v.push_back(x);}return true;
  };
  if(!strings(p.objects)||!strings(c.source_ids))return {};
  int count=-1;if(!(in>>count)||count<0||count>3)return {};
  for(int i=0;i<count;++i){double x;if(!(in>>x))return {};c.verified_placement_stamps.push_back(x);}
  std::string trailing;if(in>>trailing||!validMaterialCheckpoint(c))return {};
  return c;
}
// Explicit new directory per run prevents silently overwriting a previous session.
// Atomic rename protects against ordinary interrupted writes, not power-loss durability.
class MaterialCheckpointJournal {
public:
  explicit MaterialCheckpointJournal(const std::filesystem::path& directory):directory_(directory){
    if(directory_.empty()||!std::filesystem::create_directory(directory_))
      throw std::invalid_argument("Checkpoint session directory must be new (parent must exist)");
  }
  void save(const MaterialCheckpoint& c){
    const auto data=encodeMaterialCheckpoint(c);
    const auto dest=directory_/("material_"+std::to_string(c.plan.sequence)+".txt");
    const auto temp=std::filesystem::path(dest.string()+".tmp");
    try{
      std::ofstream out(temp,std::ios::binary|std::ios::trunc);
      out<<data;out.flush();if(!out)throw std::runtime_error("Checkpoint write failed");
      out.close();if(!out)throw std::runtime_error("Checkpoint close failed");
      std::filesystem::rename(temp,dest);
    }catch(...){std::error_code ec;std::filesystem::remove(temp,ec);throw;}
  }
private:
  std::filesystem::path directory_;
};
struct RecoveryFacts {
  uint64_t interrupted_sequence=0,world_revision=0;
  std::string operation_id;
  int target_id=-1;
  std::string observed_top;
  double stop_stamp=0,observation_stamp=0,first_observation_stamp=0;
  bool stopped=false,empty_tool=false,independent_prefix_verified=false;
  std::vector<std::string> observed_prefix;
  std::vector<InventoryFact> available;
};
struct RecoveryAdvice {
  std::string reason="REOBSERVE_AND_RECONCILE";
  std::vector<std::string> remaining_objects,remaining_source_ids;
};
// Advisory only. No state reset, actuator command or release of allocated IDs.
inline RecoveryAdvice assessMaterialRecovery(const MaterialCheckpoint& c,const RecoveryFacts& f,double now){
  RecoveryAdvice out;
  if(!validMaterialCheckpoint(c)||(c.phase!="FAULT_STOP_UNCONFIRMED"&&c.phase!="FAULT")||c.plan.task!="BUILD_TOWER"||
     c.source_ids.size()!=c.plan.objects.size()||f.interrupted_sequence!=c.plan.sequence||
     f.operation_id!=c.plan.operation_id||f.target_id!=c.plan.target_id||
     f.world_revision<c.plan.world_revision||!f.stopped||!f.empty_tool||
     !f.independent_prefix_verified||!planningFresh(f.stop_stamp,now)||!planningFresh(f.observation_stamp,now)||
     f.stop_stamp<=c.stamp||!std::isfinite(f.first_observation_stamp)||
     f.first_observation_stamp<=f.stop_stamp||f.first_observation_stamp>f.observation_stamp||f.available.size()>256)return out;
  const size_t n=c.verified_placement_stamps.size();
  const auto& p=c.plan;
  if(f.observed_prefix!=std::vector<std::string>(p.objects.begin(),p.objects.begin()+n)){
    out.reason="PREFIX_MISMATCH_MANUAL_RECONCILIATION";return out;
  }
  if(n==p.objects.size()){
    if(f.observed_top!=p.top){out.reason="TOP_COLOR_MISMATCH";return out;}
    out.reason="VERIFY_AND_COMMIT_REFERENCE_ONLY";return out;
  }
  std::map<std::string,InventoryFact> inventory;
  for(const auto& item:f.available)if(!validPlanningId(item.id)||!inventory.emplace(item.id,item).second)return out;
  for(size_t i=n;i<p.objects.size();++i){
    auto it=inventory.find(c.source_ids[i]);
    if(it==inventory.end()||it->second.type!=p.objects[i]||!it->second.available||!it->second.verified||
       !planningFresh(it->second.stamp,now)||it->second.stamp<=f.stop_stamp){
      out.reason="REMAINING_INVENTORY_UNCONFIRMED";return out;
    }
  }
  out.remaining_objects.assign(p.objects.begin()+n,p.objects.end());
  out.remaining_source_ids.assign(c.source_ids.begin()+n,c.source_ids.end());
  out.reason="REPLAN_REMAINING_SUFFIX_ONLY";
  return out;
}
}
