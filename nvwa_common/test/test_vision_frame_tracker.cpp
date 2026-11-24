#include <nvwa_common/vision_frame_tracker.hpp>
#include <cassert>
#include <iostream>
int main(){
  using namespace nvwa;
  VisionFrameTracker t(8);
  const VisionFrameKey a{"front_optical",1000000000LL};
  const VisionFrameKey b{"wrist_optical",1000000000LL};

  // Keypoint messages can arrive before the separate frame heartbeat.
  auto r0=t.record(a,0,true);
  assert(r0.accepted&&r0.progress.processed==1&&!r0.progress.expected_known&&!r0.progress.complete);
  auto r1=t.record(a,1,false);
  assert(r1.accepted&&r1.progress.processed==2);
  auto start=t.begin(a,2);
  assert(start.accepted&&start.progress.complete);
  assert(start.progress.valid==1&&start.progress.rejected==1);

  // Duplicate detection indices cannot make a frame appear complete twice.
  auto duplicate=t.record(a,1,true);
  assert(!duplicate.accepted&&duplicate.duplicate);
  assert(duplicate.progress.processed==2&&duplicate.progress.valid==1);

  // The heartbeat is idempotent, but conflicting expected counts fail closed.
  auto same=t.begin(a,2);
  assert(same.accepted&&same.progress.complete);
  auto mismatch=t.begin(a,3);
  assert(!mismatch.accepted&&mismatch.mismatch);

  // Zero detections is an explicit complete frame, not an unknown legacy count.
  const VisionFrameKey empty{"front_optical",2000000000LL};
  auto none=t.begin(empty,0);
  assert(none.accepted&&none.progress.complete&&none.progress.processed==0);

  // Camera identities and acquisition stamps never cross-correlate.
  auto other=t.begin(b,1);
  assert(other.accepted&&!other.progress.complete);
  auto done=t.record(b,0,true);
  assert(done.progress.complete&&done.progress.valid==1);
  assert(t.get(a)->valid==1&&t.get(b)->valid==1);

  // Out-of-range detection indices cannot satisfy a declared frame count.
  const VisionFrameKey bad_index{"front_optical",2500000000LL};
  assert(t.begin(bad_index,2).accepted);
  auto bad=t.record(bad_index,2,true);
  assert(!bad.accepted&&bad.progress.overflow&&bad.progress.processed==0);

  // Too many detections cannot silently satisfy a declared frame count.
  const VisionFrameKey overflow{"front_optical",3000000000LL};
  assert(t.begin(overflow,1).accepted);
  assert(t.record(overflow,0,true).progress.complete);
  auto extra=t.record(overflow,1,true);
  assert(!extra.accepted&&extra.progress.overflow);

  t.eraseFrame("front_optical");
  assert(!t.get(a)&&!t.get(empty)&&!t.get(overflow)&&t.get(b));
  std::cout<<"PASS: acquisition-keyed frame completion, zero detections, duplicates, mismatch, overflow and camera isolation\n";
}
