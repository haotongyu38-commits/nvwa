#include <nvwa_common/task_clearance.hpp>
#include <cassert>
int main(){
  using namespace nvwa;
  CameraIntrinsics K{100,100,80,60};
  DepthFrame d;d.width=160;d.height=120;d.meters.assign(160*120,3.f);
  TaskLayerEvidence a;a.type="top200";a.pose.translation()=Eigen::Vector3d(0,0,.8);
  ClearanceRegion r;r.min=Eigen::Vector3d(-.08,-.08,1.08);r.max=Eigen::Vector3d(.08,.08,1.24);
  auto check=[&]{return checkTaskClearance(r,{a},d,K,Eigen::Isometry3d::Identity());};
  auto v=check();assert(v.evaluated&&v.all_samples_free&&v.free==v.sampled&&v.sampled>0);
  d.meters.assign(d.meters.size(),0);v=check();assert(v.evaluated&&!v.all_samples_free&&v.unknown==v.sampled);
  d.meters.assign(d.meters.size(),.9f);v=check();assert(!v.all_samples_free&&v.unknown==v.sampled);
  d.meters.assign(d.meters.size(),3.f);r.min.x()=5;r.max.x()=5.1;v=check();assert(!v.all_samples_free&&v.unknown==v.sampled);
  r.min=Eigen::Vector3d(-.05,-.05,.85);r.max=Eigen::Vector3d(.05,.05,.95);
  v=check();assert(!v.evaluated&&!v.all_samples_free&&v.excluded_model>0);
  r.resolution_m=0;assert(!check().evaluated);
}
