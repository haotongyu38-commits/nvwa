#include <nvwa_tracking/tower_tracks.hpp>
#include <cassert>
#include <iostream>
int main(){
  std::vector<nvwa::tracking::TowerSite> sites;
  for(int i=1;i<=8;++i)sites.push_back({i,Eigen::Vector3d(double(i)*2.,0.,0.),0.65});
  nvwa::tracking::SiteTowerTracker tracker(sites,.18,2.0,3);
  for(int i=1;i<=5;++i){
    nvwa::tracking::BlockDetection d;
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
  std::cout<<"Eight-site, 3D matching, TTL and stable site-ID tests passed\n";
}
