#include <nvwa_common/frame_age_gate.hpp>
#include <cassert>
#include <iostream>
int main(){
  using nvwa::FrameAgeState;
  using nvwa::classifyFrameAge;
  constexpr int64_t max_age=150000000LL;
  assert(classifyFrameAge(1000000000LL,1150000000LL,max_age)==FrameAgeState::Fresh);
  assert(classifyFrameAge(1000000000LL,1150000001LL,max_age)==FrameAgeState::Stale);
  assert(classifyFrameAge(1000000001LL,1000000000LL,max_age)==FrameAgeState::Future);
  assert(classifyFrameAge(0,1000000000LL,max_age)==FrameAgeState::Invalid);
  assert(classifyFrameAge(1000000000LL,0,max_age)==FrameAgeState::Invalid);
  assert(classifyFrameAge(1000000000LL,1000000000LL,0)==FrameAgeState::Invalid);
  std::cout<<"PASS: queued frame age gate, exact freshness boundary, stale, future and invalid timestamps\n";
}
