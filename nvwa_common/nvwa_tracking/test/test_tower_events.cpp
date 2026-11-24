// 塔变化事件（滞回 + 锁存 + 版本）：与三身份注册表互补，各管一半职责。
#include <nvwa_tracking/tower_events.hpp>
#include <cassert>
#include <iostream>
int main() {
  nvwa::tracking::TowerEventRegistry reg;
  reg.completeVerified({1, 0, {"red", "top"}, "RED", 1.0});
  assert(!reg.observe({1, 1, {"red", "top"}, "BLUE", 1.0}));
  assert(!reg.observe({1, 2, {"red", "top"}, "BLUE", 1.0}));
  assert(reg.observe({1, 3, {"red", "top"}, "BLUE", 1.0}).has_value());
  assert(!reg.observe({1, 4, {"red", "top"}, "BLUE", 1.0}));
  std::cout << "tower event hysteresis tests passed\n";
  return 0;
}
