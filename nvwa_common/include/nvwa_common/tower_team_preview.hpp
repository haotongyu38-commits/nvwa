#pragma once
#include <string>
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
inline std::string towerTeamLabel(const TowerTeamPreview& r,bool zh){
  if(r.relation=="OWN")return zh?"本队全塔·无需翻转":"OWN FULL / KEEP";
  if(r.relation=="OPPONENT")return zh?"对方全塔·翻180°夺塔":"OPP FULL / FLIP 180";
  if(r.relation=="UNCLAIMED")return zh?"双色朝上·翻90°":"MIXED UP / FLIP 90";
  return zh?"归属待查":"OWNER UNKNOWN";
}
}
