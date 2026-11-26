#include <nvwa_common/tr_panel_state.hpp>
#include <cassert>
#include <array>
#include <iostream>
using namespace nvwa;
static LedObservation zone(LedColor color,int64_t stamp=1000000000,
                           const std::string& camera="br_head_optical",
                           const std::string& family="tag36h11",int id=7,
                           LedReason reason=LedReason::Stable){
  LedObservation z;z.color=color;z.reason=reason;z.stamp_ns=stamp;
  z.camera=camera;z.tag_family=family;z.tag_id=id;return z;
}
int main(){
  std::array<LedObservation,4> z{{
    zone(LedColor::Red),zone(LedColor::Off),zone(LedColor::White),zone(LedColor::Green)}};
  auto s=combineTrPanelZones(z,1100000000);
  assert(s.panel_valid()&&s.inventory_presence_valid());
  assert(s.red_material==TrPanelPresence::Present);
  assert(s.blue_material==TrPanelPresence::Absent);
  assert(s.top_material==TrPanelPresence::Present);
  assert(s.mechanism==TrPanelMechanism::Ready);
  z[3]=zone(LedColor::Yellow);
  s=combineTrPanelZones(z,1100000000);
  assert(s.panel_valid()&&s.mechanism==TrPanelMechanism::Busy);
  z[3]=zone(LedColor::Magenta);
  s=combineTrPanelZones(z,1100000000);
  assert(s.panel_valid()&&s.mechanism==TrPanelMechanism::Fault);
  z[3]=zone(LedColor::Off);
  s=combineTrPanelZones(z,1100000000);
  assert(s.inventory_presence_valid()&&!s.mechanism_valid);
  assert(s.mechanism==TrPanelMechanism::Unknown);
  z[0]=zone(LedColor::Blue);
  s=combineTrPanelZones(z,1100000000);
  assert(!s.red_valid&&!s.inventory_presence_valid());
  assert(s.blue_valid&&s.top_valid);
  z[0]=zone(LedColor::Red,1000000000);
  z[1]=zone(LedColor::Off,1000000001);
  s=combineTrPanelZones(z,1100000000);
  assert(s.reason=="STAMP_MISMATCH"&&!s.inventory_presence_valid());
  z[1]=zone(LedColor::Off,1000000000,"br_wrist_optical");
  s=combineTrPanelZones(z,1100000000);
  assert(s.reason=="IDENTITY_MISMATCH");
  z[1]=zone(LedColor::Off,1000000000);
  z[2]=zone(LedColor::White,1000000000,"br_head_optical","tag36h11",7,LedReason::Ambiguous);
  s=combineTrPanelZones(z,1100000000);
  assert(s.reason=="ZONE_NOT_STABLE"&&!s.panel_valid());
  z[2]=zone(LedColor::White);
  s=combineTrPanelZones(z,1300000000);
  assert(s.reason=="EXPIRED"&&!s.panel_valid());
  std::cout<<"PASS four-zone presence/status mapping, unknown, identity, stamp and TTL gates\n";
}
