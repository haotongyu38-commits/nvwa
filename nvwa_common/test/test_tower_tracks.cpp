#include <nvwa_common/tower_tracks.hpp>
#include <cassert>
#include <iostream>
int main(){
  std::vector<nvwa::TowerSite> sites;
  for(int i=1;i<=8;++i)sites.push_back({i,Eigen::Vector3d(double(i)*2.,0.,0.),0.65});
  nvwa::SiteTowerTracker tracker(sites,.18,2.0,3);
  for(int i=1;i<=5;++i){
    nvwa::BlockDetection d;
    d.class_id=0;d.score=.92;d.stamp_s=double(i)*.1;
    d.map_xyz=Eigen::Vector3d(2.1+0.001*i,0.04,0.01);
    auto track=tracker.observe(d);
    assert(track && track->tower_id==1 && track->class_id==0);
    assert(track->track_id==1); // frame indices are NOT the permanent site ID
  }
  auto confirmed=tracker.confirmed(1,.5);
  assert(confirmed.size()==1 && confirmed[0].consecutive_hits==5);
  assert(tracker.confirmed(1,3.0).empty()); // stale observation expires
  assert(!tracker.siteFor(Eigen::Vector3d(3,0,0))); // unknown region
  auto invalid=tracker.observe({Eigen::Vector3d(0,0,0),0,.9,.8});
  assert(!invalid);

  // Camera contributions are independent: losing Azure must not erase D455.
  nvwa::SiteTowerTracker fused(sites,.18,2.0,3);
  for(int i=1;i<=3;++i){
    nvwa::BlockDetection a;a.class_id=0;a.score=.9;a.stamp_s=i*.1;
    a.map_xyz=Eigen::Vector3d(2.1,0,.01);a.camera_frame="azure_color_optical_frame";
    assert(fused.observe(a));
    nvwa::BlockDetection b=a;b.stamp_s=i*.1+.02;b.camera_frame="d455_color_optical_frame";
    assert(fused.observe(b));
  }
  assert(fused.confirmed(1,.4).size()==1);
  assert(fused.invalidateCamera("azure_color_optical_frame")==1);
  auto from_d455=fused.confirmed(1,.4);
  assert(from_d455.size()==1&&from_d455[0].camera_observations.size()==1);
  assert(fused.invalidateCamera("d455_color_optical_frame")==1);
  assert(fused.confirmed(1,.4).empty());
  std::cout<<"Eight-site, camera-isolated tracking, invalidation and TTL tests passed\n";
}
