#include <nvwa_common/tr_panel_projection.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
static Eigen::Vector2d mapPoint(const Eigen::Matrix3d& H,const Eigen::Vector2d& p){
  const Eigen::Vector3d q=H*Eigen::Vector3d(p.x(),p.y(),1.);
  return {q.x()/q.z(),q.y()/q.z()};
}
int main(){
  constexpr double h=.06;
  const TagImageQuad tag_plane{{{-h,h},{h,h},{h,-h},{-h,-h}}};
  Eigen::Matrix3d H;H<<800,20,320,10,760,240,.1,.05,1;
  TagImageQuad tag{};
  for(int i=0;i<4;++i)tag[size_t(i)]=mapPoint(H,tag_plane[size_t(i)]);
  PanelZoneLayout zones{{
    {{{-.20,-.03},{-.14,-.03},{-.14,.03},{-.20,.03}}},
    {{{.14,-.03},{.20,-.03},{.20,.03},{.14,.03}}},
    {{{-.03,-.20},{.03,-.20},{.03,-.14},{-.03,-.14}}},
    {{{-.03,.14},{.03,.14},{.03,.20},{-.03,.20}}}
  }};
  auto result=projectTrPanelZones(tag,zones,.12,640,480,true);
  assert(result.valid&&result.reason=="PROJECTED_PANEL_ZONES");
  const auto expected=mapPoint(H,zones[0][0]);
  assert((result.image_zones[0][0]-expected).norm()<1e-6);
  assert(projectTrPanelZones(tag,zones,.12,640,480,false).reason=="CORNER_ORDER_UNVERIFIED");
  auto crossed=tag;std::swap(crossed[1],crossed[2]);
  assert(!projectTrPanelZones(crossed,zones,.12,640,480,true).valid);
  auto overlap=zones;overlap[1]=overlap[0];
  assert(projectTrPanelZones(tag,overlap,.12,640,480,true).reason=="LED_ZONES_OVERLAP");
  auto outside=zones;
  // Translate the entire convex rectangle outside the image without
  // collapsing it. A collapsed layout is a distinct earlier rejection.
  for(auto& p:outside[0])p.x()+=1.0;
  assert(projectTrPanelZones(tag,outside,.12,640,480,true).reason=="ZONE_OUTSIDE_OR_DEGENERATE");
  auto degenerate=zones;
  for(auto& p:degenerate[0])p.x()=1.0;
  assert(projectTrPanelZones(tag,degenerate,.12,640,480,true).reason=="INVALID_ZONE_LAYOUT");
  assert(!projectTrPanelZones(tag,zones,0,640,480,true).valid);
  std::cout<<"PASS fixed-tag homography, zone projection, overlap, crop and corner-order gates\n";
}
