#pragma once
#include <nvwa_common/led_observer.hpp>
#include <array>
#include <cstdint>
#include <string>

namespace nvwa {

enum class TrPanelPresence {Unknown,Absent,Present};
enum class TrPanelMechanism {Unknown,Ready,Busy,Fault};

struct TrPanelObservation {
  int64_t stamp_ns=0;
  std::string camera,tag_family,reason="NO_PANEL_EVIDENCE";
  int tag_id=-1;
  TrPanelPresence red_material=TrPanelPresence::Unknown;
  TrPanelPresence blue_material=TrPanelPresence::Unknown;
  TrPanelPresence top_material=TrPanelPresence::Unknown;
  TrPanelMechanism mechanism=TrPanelMechanism::Unknown;
  bool red_valid=false,blue_valid=false,top_valid=false,mechanism_valid=false;
  bool inventory_presence_valid()const{return red_valid&&blue_valid&&top_valid;}
  bool panel_valid()const{return inventory_presence_valid()&&mechanism_valid;}
};

inline TrPanelObservation combineTrPanelZones(
    const std::array<LedObservation,4>& zones,int64_t now_ns,
    int64_t ttl_ns=300000000){
  TrPanelObservation out;
  if(now_ns<=0||ttl_ns<=0){out.reason="INVALID_CLOCK_OR_TTL";return out;}
  const auto& first=zones[0];
  if(first.stamp_ns<=0||first.camera.empty()||first.tag_family.empty()||first.tag_id<0){
    out.reason="INVALID_ZONE_IDENTITY";return out;
  }
  out.stamp_ns=first.stamp_ns;out.camera=first.camera;
  out.tag_family=first.tag_family;out.tag_id=first.tag_id;
  if(now_ns<first.stamp_ns||now_ns-first.stamp_ns>=ttl_ns){
    out.reason="EXPIRED";return out;
  }
  for(const auto& z:zones){
    if(z.stamp_ns!=first.stamp_ns){out.reason="STAMP_MISMATCH";return out;}
    if(z.camera!=first.camera||z.tag_family!=first.tag_family||z.tag_id!=first.tag_id){
      out.reason="IDENTITY_MISMATCH";return out;
    }
  }
  for(const auto& z:zones)if(z.reason!=LedReason::Stable){
    out.reason="ZONE_NOT_STABLE";return out;
  }
  auto presence=[](LedColor color,LedColor expected,TrPanelPresence& value){
    if(color==expected){value=TrPanelPresence::Present;return true;}
    if(color==LedColor::Off){value=TrPanelPresence::Absent;return true;}
    value=TrPanelPresence::Unknown;return false;
  };
  out.red_valid=presence(zones[0].color,LedColor::Red,out.red_material);
  out.blue_valid=presence(zones[1].color,LedColor::Blue,out.blue_material);
  out.top_valid=presence(zones[2].color,LedColor::White,out.top_material);
  switch(zones[3].color){
    case LedColor::Green:out.mechanism=TrPanelMechanism::Ready;out.mechanism_valid=true;break;
    case LedColor::Yellow:out.mechanism=TrPanelMechanism::Busy;out.mechanism_valid=true;break;
    case LedColor::Magenta:out.mechanism=TrPanelMechanism::Fault;out.mechanism_valid=true;break;
    default:out.mechanism=TrPanelMechanism::Unknown;out.mechanism_valid=false;break;
  }
  if(out.panel_valid())out.reason="STABLE_PANEL";
  else if(out.inventory_presence_valid())out.reason="MATERIAL_ZONES_STABLE_STATUS_UNKNOWN";
  else if(out.mechanism_valid)out.reason="STATUS_STABLE_MATERIALS_UNKNOWN";
  else out.reason="PARTIAL_OR_UNKNOWN_PANEL";
  return out;
}

} // namespace nvwa
