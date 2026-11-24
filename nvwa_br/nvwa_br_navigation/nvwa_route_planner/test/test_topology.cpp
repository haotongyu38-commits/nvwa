// 路网最短路：许可边才参与，代价必须有限且为正。
#include <nvwa_route_planner/topology.hpp>
#include <cassert>
#include <iostream>
int main() {
  auto route = nvwa::navigation::shortestRoute(
    {{"a", "ramp", 2, true, false}, {"ramp", "b", 3, true, false},
     {"a", "b", 1, false, false}},
    "a", "b");
  assert(route.nodes.size() == 3 && route.cost == 5);
  std::cout << "route planner tests passed\n";
  return 0;
}
