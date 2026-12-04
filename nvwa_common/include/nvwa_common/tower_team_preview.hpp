#pragma once
#include <string>
#include <sstream>
#include <algorithm>
namespace nvwa {
// Rule V3 3.5.6-3.5.8: upper color, NOT base/middle material, determines
// full-tower ownership. This is a local visual candidate, never a referee
// verdict or permission to move a robot.
struct TowerTeamPreview {
  std::string team="UNKNOWN",owner="UNKNOWN",up="UNKNOWN",relation="UNKNOWN",action="UNKNOWN";
};
inline TowerTeamPreview towerTeamPreview(const std::string& target,bool current_full,
    const std::string& current_action){
  TowerTeamPreview r;
  if(target!="RED_UP"&&target!="BLUE_UP")return r;
  r.team=target=="RED_UP"?"RED":"BLUE";
  if(!current_full)return r;
  if(current_action=="QUARTER_TURN"){
    r.up="MIXED";r.owner="NONE";r.relation="UNCLAIMED";r.action=current_action;
  }else if(current_action=="KEEP"||current_action=="HALF_TURN"){
    const bool own=current_action=="KEEP";
    r.owner=own?r.team:r.team=="RED"?"BLUE":"RED";
    r.up=r.owner+"_UP";r.relation=own?"OWN":"OPPONENT";r.action=current_action;
  }
  return r;
}
// Extract only an explicit R/B/T sequence from the existing type grammar.
// Do not invent material or infer a missing layer from its nominal geometry.
inline std::string towerTypeCode(const std::string& type){
  std::istringstream tokens(type);std::string word;
  while(tokens>>word){
    if(!word.empty()&&word.size()<=3&&
       std::all_of(word.begin(),word.end(),[](char c){return c=='R'||c=='B'||c=='T';}))
      return word;
  }
  return "--";
}
struct TowerDebugState {
  std::string code="--",reference="--",structure="UNKNOWN",source="UNKNOWN";
};
inline TowerDebugState towerDebugState(const std::string& display_type,const std::string& current_type,
    bool metric_full,bool history,bool projected,bool partial){
  TowerDebugState r;r.reference=towerTypeCode(display_type);
  const auto current=towerTypeCode(current_type);
  r.code=current!="--"?current:r.reference;
  r.source=current=="--"?(history?"HISTORY":"UNKNOWN"):
    history?"CURRENT_WITH_HISTORY":projected||partial?"PARTIAL_SUPPORT":"CURRENT";
  if(current_type.find(" WRONG")!=std::string::npos||
     (current=="--"&&display_type.find(" WRONG")!=std::string::npos))r.structure="WRONG";
  else if(current=="--")r.structure=history?"HISTORY":"UNKNOWN";
  else if(metric_full&&!history&&!projected&&!partial&&current.size()==3&&
          current_type.rfind("STANDARD ",0)==0)r.structure="FULL";
  else if(current.size()==3)r.structure="THREE_PENDING";
  else if(current.size()==2)r.structure="TWO";
  else if(current.size()==1)r.structure="ONE";
  return r;
}
inline std::string towerDebugStructure(const std::string& x,bool zh){
  if(x=="FULL")return zh?"完整三层":"FULL 3 LAYERS";
  if(x=="THREE_PENDING")return zh?"三层待确认":"3 LAYERS PENDING";
  if(x=="TWO")return zh?"两层·缺层待查":"2 LAYERS PENDING";
  if(x=="ONE")return zh?"单层·待查":"1 LAYER PENDING";
  if(x=="WRONG")return zh?"结构异常":"WRONG STRUCTURE";
  if(x=="HISTORY")return zh?"历史结构":"HISTORY STRUCTURE";
  return zh?"结构待确认":"STRUCTURE UNKNOWN";
}
inline std::string towerDebugSource(const std::string& x,bool zh){
  if(x=="CURRENT")return zh?"当前观测":"CURRENT";
  if(x=="CURRENT_WITH_HISTORY")return zh?"当前观测+历史参考":"CURRENT + HISTORY";
  if(x=="PARTIAL_SUPPORT")return zh?"局部/投影参考":"PARTIAL / PROJECTED";
  if(x=="HISTORY")return zh?"历史参考":"HISTORY";
  return zh?"证据待查":"UNKNOWN";
}
inline std::string towerTeamLabel(const TowerTeamPreview& r,bool zh){
  if(r.relation=="OWN")return zh?"本队全塔·无需翻转":"OWN FULL / KEEP";
  if(r.relation=="OPPONENT")return zh?"对方全塔·翻180°夺塔":"OPP FULL / FLIP 180";
  if(r.relation=="UNCLAIMED")return zh?"双色朝上·翻90°":"MIXED UP / FLIP 90";
  return zh?"归属待查":"OWNER UNKNOWN";
}
}
