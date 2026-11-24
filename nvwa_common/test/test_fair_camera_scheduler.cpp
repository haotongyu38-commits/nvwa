#include <nvwa_common/fair_camera_scheduler.hpp>
#include <nvwa_common/depth_wait_budget.hpp>
#include <array>
#include <cassert>
#include <cstdint>
#include <iostream>
#include <vector>

int main() {
  using nvwa::FairCameraScheduler;
  {
    FairCameraScheduler scheduler;
    std::array<int, 2> counts{};
    for (int tick = 0; tick < 1000; ++tick) {
      assert(scheduler.dispatch(2, [&](std::size_t i) {
        assert(i == std::size_t(tick % 2));
        ++counts[i]; return true;
      }));
    }
    assert(counts[0] == 500 && counts[1] == 500);
  }
  {
    FairCameraScheduler scheduler;
    std::array<int, 2> latest{}, published{}, counts{};
    for (int tick = 1; tick <= 100; ++tick) {
      latest[0] = tick;
      if (tick % 4 == 0) latest[1] = tick;
      assert(scheduler.dispatch(2, [&](std::size_t i) {
        if (latest[i] <= published[i]) return false;
        published[i] = latest[i]; ++counts[i]; return true;
      }));
    }
    assert(counts[0] == 75 && counts[1] == 25);
    assert(published[0] == 99 && published[1] == 100);
    // No new acquisition: cannot publish a duplicate or an older frame.
    assert(scheduler.dispatch(2, [&](std::size_t i) {
      if (latest[i] <= published[i]) return false;
      published[i] = latest[i]; return true;
    }));
    assert(!scheduler.dispatch(2, [&](std::size_t i) {
      return latest[i] > published[i];
    }));
  }
  {
    FairCameraScheduler scheduler;
    assert(!scheduler.dispatch(0, [](std::size_t) { assert(false); return true; }));
    // Camera 0 disconnects (or is excluded by a task pin); 1 continues.
    for (int tick = 0; tick < 20; ++tick)
      assert(scheduler.dispatch(2, [](std::size_t i) { return i == 1; }));
    // Reconnected camera is served on the next dispatch.
    assert(scheduler.dispatch(2, [](std::size_t i) { assert(i == 0); return true; }));
    assert(!scheduler.dispatch(2, [](std::size_t) { return false; }));
    assert(scheduler.dispatch(2, [](std::size_t i) { assert(i == 1); return true; }));
  }
  {
    FairCameraScheduler scheduler;
    std::array<nvwa::DepthWaitBudget, 2> wait;
    std::vector<std::size_t> selected;
    for (int tick = 0; tick < 5; ++tick) {
      assert(scheduler.dispatch(2, [&](std::size_t i) {
        if (!wait[i].ready(true, i == 1, int64_t(tick) * 15000000LL)) return false;
        selected.push_back(i); wait[i].reset(); return true;
      }));
    }
    assert((selected == std::vector<std::size_t>{1, 1, 1, 0, 1}));
  }
  std::cout << "PASS: fair dispatch, unequal rates, latest-only eligibility, disconnect/recovery, bounded depth wait\n";
}
