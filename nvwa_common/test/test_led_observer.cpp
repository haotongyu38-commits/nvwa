#include <nvwa_common/led_observer.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
int main() {
  constexpr int64_t ms=1000000;
  LedObserver observer;
  LedFrame frame;
  frame.camera="br_head_optical"; frame.tag_family="test_family"; frame.tag_id=2;
  frame.unique_association=frame.roi_visible=frame.exposure_ok=true;
  auto observe=[&](int t){
    frame.stamp_ns=t*ms;
    return observer.observe(frame,frame.stamp_ns+ms);
  };
  auto stable=[&](int t, LedPixel p, LedColor expected){
    frame.pixels.assign(100,p);
    assert(observe(t).color==LedColor::Unknown);
    assert(observe(t+50).color==LedColor::Unknown);
    auto o=observe(t+100);
    assert(o.color==expected && o.reason==LedReason::Stable);
    assert(o.camera==frame.camera && o.tag_id==frame.tag_id);
  };
  stable(100,{240,0,10},LedColor::Red);
  assert(observer.current(399*ms).color==LedColor::Red);
  assert(observer.current(500*ms).reason==LedReason::Expired);
  stable(600,{0,0,230},LedColor::Blue);
  stable(800,{0,220,0},LedColor::Green);
  stable(1000,{220,220,0},LedColor::Yellow);
  stable(1200,{0,220,220},LedColor::Cyan);
  stable(1400,{220,0,220},LedColor::Magenta);
  stable(1600,{4,4,4},LedColor::Off);
  frame.roi_visible=false;
  assert(observe(1750).reason==LedReason::InvalidRoi);
  assert(observer.current(1751*ms).color==LedColor::Unknown);
  frame.roi_visible=true; frame.exposure_ok=false;
  assert(observe(1800).reason==LedReason::InvalidRoi);
  frame.exposure_ok=true;
  frame.pixels.assign(100,{255,255,255});
  assert(observe(1850).reason==LedReason::Ambiguous);
  frame.pixels.assign(100,{220,0,0});
  for(int i=0;i<50;++i) frame.pixels[i]={0,0,220};
  assert(observe(1900).reason==LedReason::Ambiguous);
  frame.pixels.assign(100,{220,0,0});
  frame.unique_association=false;
  assert(observe(1950).reason==LedReason::Unassociated);
  frame.unique_association=true;
  stable(2000,{220,0,0},LedColor::Red);
  assert(observe(2100).reason==LedReason::Duplicate);
  assert(observe(2050).reason==LedReason::InvalidStamp);
  stable(2200,{220,0,0},LedColor::Red);
  frame.camera="br_wrist_optical";
  assert(observe(2350).color==LedColor::Unknown);
  frame.tag_id=3;
  assert(observe(2400).color==LedColor::Unknown);
  assert(observe(2450).color==LedColor::Unknown);
  assert(observe(2500).color==LedColor::Red);
  assert(observer.current(2499*ms).reason==LedReason::InvalidStamp);
  assert(observe(2550).color==LedColor::Unknown);
  assert(observe(2600).color==LedColor::Unknown);
  assert(observe(2650).color==LedColor::Red);
  frame.stamp_ns=2700*ms;
  assert(observer.observe(frame,3000*ms).reason==LedReason::Expired);
  assert(observer.current(3001*ms).color==LedColor::Unknown);
  std::cout<<"LED colour, visibility, identity, duplicate and TTL regression passed\n";
}
