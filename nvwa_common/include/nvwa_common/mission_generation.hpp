#pragma once
#include <nvwa_common/repair_opportunity.hpp>
#include <array>
#include <map>
#include <set>
namespace nvwa {
struct InventoryFact {
  std::string id,type;
  double stamp=0;
  bool available=false,verified=false;
};
struct MissionGoal {
  std::string id,task,rule_id,top,repair_action;
  int target=-1;
  std::vector<std::string> objects;
  double stamp=0,score=0,probability=0,travel=0,operation=0;
  bool approved=false,destination_verified=false,destination_empty=false,reachable=false,hardware_ready=false;
};
struct PlanningSite {
  bool reference_exists=false,observed_fresh=false,unresolved=false;
  RepairOpportunity repair;
};
struct GeneratedTask {
  MissionCandidate candidate;
  std::string goal_id,rule_id,top;
  std::vector<std::string> objects,source_ids;
};
inline bool planningFresh(double t,double now,double ttl=.5){
  return std::isfinite(t)&&std::isfinite(now)&&t>0&&t<=now&&now-t<=ttl;
}
inline bool validPlanningId(const std::string& s){
  if(s.empty()||s.size()>80)return false;
  for(unsigned char c:s)if(!((c>='a'&&c<='z')||(c>='A'&&c<='Z')||(c>='0'&&c<='9')||c=='-'||c=='_'))return false;
  return true;
}
inline bool materialType(const std::string& t){return t=="block350_red"||t=="block350_blue"||t=="top200";}
inline std::vector<GeneratedTask> generateMissionTasks(const std::vector<MissionGoal>& goals,
    const std::vector<InventoryFact>& inventory,const std::array<PlanningSite,8>& sites,
    double now,double remaining,double reserve,bool approved,bool healthy,bool safe){
  std::vector<GeneratedTask> out;
  if(!approved||!healthy||!safe||goals.size()>64||inventory.size()>256||
     !std::isfinite(now)||now<=0||!std::isfinite(remaining)||!std::isfinite(reserve)||reserve<0||remaining<=reserve)return out;
  std::set<std::string> ids,goal_ids,task_ids;
  std::map<std::string,std::vector<std::string>> available;
  for(const auto& i:inventory){
    if(!validPlanningId(i.id)||!ids.insert(i.id).second)return {};
    if((materialType(i.type)||i.type=="mustika")&&i.available&&i.verified&&planningFresh(i.stamp,now))
      available[i.type].push_back(i.id);
  }
  for(auto& [type,v]:available)std::sort(v.begin(),v.end());
  for(const auto& g:goals){
    if(!validPlanningId(g.id)||!goal_ids.insert(g.id).second)return {};
    if(!g.approved||!planningFresh(g.stamp,now)||!g.destination_verified||
       !g.reachable||!g.hardware_ready||g.target<1)continue;
    GeneratedTask task;task.goal_id=g.id;task.rule_id=g.rule_id;task.top=g.top;task.objects=g.objects;
    auto& c=task.candidate;
    c={g.task,"goal:"+g.id,g.target,g.score,g.probability,g.travel,g.operation,true,true,true,true};
    if(g.task=="REPAIR_TOWER"){
      if(g.target>8||!g.objects.empty())continue;
      const auto& s=sites[size_t(g.target-1)];
      if(!s.reference_exists||!s.observed_fresh||!s.unresolved||!s.repair.event_version||
         !planningFresh(s.repair.observed.stamp_s,now,1.5))continue;
      const auto action=repairSuggestion(s.repair.reference,s.repair.observed,true,true);
      if((action!="FLIP_90_CANDIDATE"&&action!="FLIP_180_CANDIDATE")||action!=g.repair_action)continue;
      c.identity="repair:"+std::to_string(g.target)+":"+std::to_string(s.repair.reference.version)+":"+
        std::to_string(s.repair.event_version)+":"+action;
      if(!bindRepairOpportunity(s.repair,c))continue;
    }else{
      // Absence of detections or a missing reference is NOT evidence of emptiness.
      if(!g.destination_empty||!g.repair_action.empty())continue;
      if(g.task=="BUILD_TOWER"){
        if(g.target>8||!validPlanningId(g.rule_id)||g.objects.empty()||g.objects.size()>3||
           g.objects.back()!="top200"||(g.top!="RED_UP"&&g.top!="BLUE_UP"))continue;
        const auto& s=sites[size_t(g.target-1)];
        if(s.reference_exists||s.observed_fresh||s.unresolved)continue;
        bool valid=true;
        for(size_t j=0;j<g.objects.size();++j)
          if(!materialType(g.objects[j])||(g.objects[j]=="top200")!=(j+1==g.objects.size()))valid=false;
        if(!valid)continue;
      }else if(g.task=="TRANSFER"){
        if(g.objects.size()!=1||!materialType(g.objects.front())||!g.top.empty())continue;
      }else if(g.task=="COLLECT_MUSTIKA"){
        if(g.objects!=std::vector<std::string>{"mustika"}||!g.top.empty())continue;
      }else continue;
      // Alternatives may refer to the same inventory item; only one selected
      // task can execute. This is not a physical reservation or proof of pickup.
      std::map<std::string,size_t> used;
      bool sufficient=true;
      for(const auto& type:g.objects){
        auto& offset=used[type];const auto& pool=available[type];
        if(offset>=pool.size()){sufficient=false;break;}
        task.source_ids.push_back(pool[offset++]);
      }
      if(!sufficient)continue;
    }
    if(!rankMission({c},remaining,reserve,true,true))continue;
    if(!task_ids.insert(c.identity).second)return {};
    out.push_back(std::move(task));
  }
  return out;
}
}
