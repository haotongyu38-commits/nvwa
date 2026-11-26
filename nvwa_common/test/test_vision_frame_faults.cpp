#include <nvwa_common/vision_frame_tracker.hpp>
#include <cassert>
#include <iostream>
int main(){
  using namespace nvwa;
  VisionFrameTracker t(4);
  VisionFrameKey a{"a",100},b{"b",101};
  assert(t.begin(a,1).accepted);
  assert(t.record(a,0,true).progress.complete);
  auto bad=t.record(a,1,true);
  assert(!bad.accepted&&bad.progress.overflow&&!bad.progress.complete);
  assert(!t.begin(a,1).accepted);
  assert(!t.record(a,0,true).accepted);
  assert(t.begin(b,0).progress.complete);
  auto wrong=t.begin(b,1);
  assert(!wrong.accepted&&wrong.mismatch&&!wrong.progress.complete);
  assert(!t.begin(b,0).accepted);
  for(int i=0;i<100;++i){
    assert(!t.record({"bad",200+i},256,true).accepted);
    assert(t.size()<=4);
  }
  VisionFrameTracker c(2);
  c.begin({"z",1},0);c.begin({"a",2},0);c.begin({"a",3},0);
  assert(!c.get({"z",1})&&c.get({"a",2})&&c.get({"a",3}));
  std::cout<<"PASS sticky frame faults, bounded invalid-input cache and chronological eviction\n";
}
