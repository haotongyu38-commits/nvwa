#pragma once
#include <nvwa_common/mission_generation.hpp>
namespace nvwa {
struct MaterialRecipe {
  std::string task,identity,goal,rule,top;
  int target=-1;
  std::vector<std::string> objects,source_ids;
  std::string destination;
  std::array<double,3> min{},max{};
  double radius=0;
  bool measured_destination=false;
};
inline bool validMaterialRecipe(const MaterialRecipe& p){
  if(!validPlanningId(p.goal)||p.identity!="goal:"+p.goal||p.target<1||
     p.objects.empty()||p.objects.size()>3||p.objects.size()!=p.source_ids.size())return false;
  std::set<std::string> unique;
  for(const auto& id:p.source_ids)if(!validPlanningId(id)||!unique.insert(id).second)return false;
  if(p.task=="COLLECT_MUSTIKA"){
    if(p.objects!=std::vector<std::string>{"mustika"}||!p.top.empty()||
       !p.measured_destination||!validPlanningId(p.destination)||!std::isfinite(p.radius)||p.radius<.03||p.radius>.25)return false;
    for(int i=0;i<3;++i)if(!std::isfinite(p.min[i])||!std::isfinite(p.max[i])||p.max[i]-p.min[i]<=2*p.radius)return false;
    return true;
  }
  if(p.task=="TRANSFER")return p.objects.size()==1&&materialType(p.objects.front())&&p.top.empty();
  if(p.task!="BUILD_TOWER"||p.target>8||!validPlanningId(p.rule)||p.objects.back()!="top200"||
     (p.top!="RED_UP"&&p.top!="BLUE_UP"))return false;
  for(size_t i=0;i<p.objects.size();++i)
    if(!materialType(p.objects[i])||(p.objects[i]=="top200")!=(i+1==p.objects.size()))return false;
  return true;
}
// Process-local, conservative allocation. No release after interruption.
// Not a physical reservation or persistent inventory ledger.
class MaterialSourceLedger {
public:
  bool available(const MaterialRecipe& p)const{
    if(!validMaterialRecipe(p)||used_.size()+p.source_ids.size()>4096)return false;
    for(const auto& id:p.source_ids)if(used_.count(id))return false;
    return true;
  }
  bool claim(const MaterialRecipe& p){
    if(!available(p))return false;
    used_.insert(p.source_ids.begin(),p.source_ids.end());return true;
  }
private:std::set<std::string> used_;
};
}
