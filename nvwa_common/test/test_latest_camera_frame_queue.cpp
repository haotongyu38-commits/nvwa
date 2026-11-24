#include <nvwa_common/latest_camera_frame_queue.hpp>
#include <cassert>
#include <iostream>
int main(){
  using Queue=nvwa::LatestCameraFrameQueue<int>;
  Queue q(2);
  assert(q.push("kinect",100,1));
  assert(q.push("kinect",200,2)); // replace stale pending frame, never queue history
  assert(q.push("d455",100,10));
  auto a=q.take();
  assert(a&&a->camera_id=="kinect"&&a->stamp_ns==200&&a->payload==2);
  auto b=q.take();
  assert(b&&b->camera_id=="d455"&&b->stamp_ns==100&&b->payload==10);
  assert(q.empty());

  // Round-robin remains fair when both camera slots stay continuously ready.
  assert(q.push("kinect",300,3));
  assert(q.push("d455",200,20));
  auto c=q.take();auto d=q.take();
  assert(c&&d&&c->camera_id=="kinect"&&d->camera_id=="d455");

  // Late/duplicate frames cannot replace a newer acquisition or be re-run.
  assert(!q.push("kinect",299,99));
  assert(!q.push("kinect",300,99));
  assert(q.push("kinect",400,4));
  auto e=q.take();assert(e&&e->camera_id=="kinect"&&e->payload==4);

  // A temporarily absent camera can rejoin without starving the other stream.
  assert(q.push("d455",300,30));
  auto f=q.take();assert(f&&f->camera_id=="d455"&&f->payload==30);
  assert(!q.take());

  // One latest slot per camera; capacity is bounded.
  assert(q.push("kinect",500,5));
  assert(!q.push("third_camera",1,7));
  assert(q.cameraCount()==2);
  const auto& stats=q.stats();
  assert(stats.at("kinect").received==7);
  assert(stats.at("kinect").superseded==1);
  assert(stats.at("kinect").stale_rejected==2);
  assert(stats.at("kinect").selected==3);
  assert(stats.at("d455").selected==3);
  std::cout<<"PASS: per-camera latest-only queue, round-robin fairness, stale rejection, reconnect and bounded capacity\n";
}
