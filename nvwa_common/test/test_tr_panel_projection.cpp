#include <nvwa_common/tr_panel_projection.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
static cv::Point2f mapPoint(const cv::Matx33d& H,cv::Point2f p){
  const double d=H(2,0)*p.x+H(2,1)*p.y+H(2,2);
  return {float((H(0,0)*p.x+H(0,1)*p.y+H(0,2))/d),
          float((H(1,0)*p.x+H(1,1)*p.y+H(1,2))/d)};
}
int main(){
  constexpr float h=.06f;
  const std::array<cv::Point2f,4> tag_plane{{{-h,h},{h,h},{h,-h},{-h,-h}}};
  const cv::Matx33d H(800,20,320, 10,760,240, .1,.05,1);
  TagImageQuad tag{};
  for(int i=0;i<4;++i)tag[i]=mapPoint(H,tag_plane[i]);
  PanelZoneLayout zones{{
    {{{-.20f,-.03f},{-.14f,-.03f},{-.14f,.03f},{-.20f,.03f}}},
    {{{.14f,-.03f},{.20f,-.03f},{.20f,.03f},{.14f,.03f}}},
    {{{-.03f,-.20f},{.03f,-.20f},{.03f,-.14f},{-.03f,-.14f}}},
    {{{-.03f,.14f},{.03f,.14f},{.03f,.20f},{-.03f,.20f}}}
  }};
  auto result=projectTrPanelZones(tag,zones,.12,640,480,true);
  assert(result.valid&&result.reason=="PROJECTED_PANEL_ZONES");
  const auto expected=mapPoint(H,zones[0][0]);
  assert(cv::norm(result.image_zones[0][0]-expected)<.01);
  assert(projectTrPanelZones(tag,zones,.12,640,480,false).reason=="CORNER_ORDER_UNVERIFIED");
  auto crossed=tag;std::swap(crossed[1],crossed[2]);
  assert(!projectTrPanelZones(crossed,zones,.12,640,480,true).valid);
  auto overlap=zones;overlap[1]=overlap[0];
  assert(projectTrPanelZones(tag,overlap,.12,640,480,true).reason=="LED_ZONES_OVERLAP");
  auto outside=zones;
  for(auto& p:outside[0])p.x=1.0f;
  assert(projectTrPanelZones(tag,outside,.12,640,480,true).reason=="ZONE_OUTSIDE_OR_DEGENERATE");
  assert(!projectTrPanelZones(tag,zones,0,640,480,true).valid);
  std::cout<<"PASS fixed-tag homography, zone projection, overlap, crop and corner-order gates\n";
}
