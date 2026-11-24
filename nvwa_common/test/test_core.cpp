#include <nvwa_common/geometry.hpp>
#include <nvwa_common/placement.hpp>
#include <nvwa_common/ball.hpp>
#include <nvwa_common/tower.hpp>
#include <nvwa_common/interrupt.hpp>
#include <nvwa_common/topology.hpp>
#include <cassert>
#include <iostream>
int main() {
  auto corners=nvwa::cuboidCorners(.35);
  assert(std::abs(corners[4].z()-.35)<1e-12);
  std::array<nvwa::Plane,3> planes{
    nvwa::Plane(1,0,0,-1),nvwa::Plane(0,1,0,-2),nvwa::Plane(0,0,1,-3)};
  auto p=nvwa::intersectThreePlanes(planes);
  assert(p && (p.value()-Eigen::Vector3d(1,2,3)).norm()<1e-9);
  nvwa::TowerRegistry reg;
  reg.completeVerified({1,0,{"red","top"},"RED",1.0});
  assert(!reg.observe({1,1,{"red","top"},"BLUE",1.0}));
  assert(!reg.observe({1,2,{"red","top"},"BLUE",1.0}));
  assert(reg.observe({1,3,{"red","top"},"BLUE",1.0}).has_value());
  assert(!reg.observe({1,4,{"red","top"},"BLUE",1.0}));
  // A second opponent flip while the top is ALREADY incorrect is another event.
  assert(!reg.observe({1,5,{"red","top"},"MIXED",1.0}));
  assert(!reg.observe({1,6,{"red","top"},"MIXED",1.0}));
  auto next_flip=reg.observe({1,7,{"red","top"},"MIXED",1.0});
  assert(next_flip && next_flip->kind=="TOP_FLIPPED");
  assert(!reg.observe({1,8,{"red","top"},"RED",1.0}));
  assert(!reg.observe({1,9,{"red","top"},"RED",1.0}));
  auto restored=reg.observe({1,10,{"red","top"},"RED",1.0});
  assert(restored && restored->kind=="TOWER_RECOVERED");
  nvwa::InterruptManager mission;
  mission.start({"build",6,1});
  mission.pushEvent({"e1",2});
  mission.pushEvent({"e2",3});
  assert(mission.phase()==nvwa::MissionPhase::CANCEL_PENDING);
  mission.cancellationAndStopAcknowledged();
  assert(mission.active()->target_id==2);
  mission.repairVerified(4);
  assert(mission.active()->target_id==3);
  mission.repairVerified(5);
  assert(mission.active()->target_id==6 && mission.active()->world_version==5);
  auto route=nvwa::shortestRoute({{"a","ramp",2,true,false},
    {"ramp","b",3,true,false},{"a","b",1,false,false}},"a","b");
  assert(route.nodes.size()==3 && route.cost==5);
  std::vector<Eigen::Vector2d> green{{0,0},{1,0},{1,1},{0,1}};
  std::vector<Eigen::Vector2d> pts{{.5,.5},{.6,.6}};
  assert(nvwa::convexRegionContains(green,pts,.1));
  std::cout << "C++ NVWA core tests passed\n";
  return 0;
}
