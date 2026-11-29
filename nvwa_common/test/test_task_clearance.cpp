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
  ClearanceAccumulator acc;
  ClearanceWitness w;w.cells={1,0,2};w.sampled=2;w.free=1;w.unknown=1;w.excluded_model=1;w.evaluated=true;
  auto q=acc.add(w,{a},Eigen::Vector3d::UnitZ(),10);
  assert(q.free==1&&!q.all_samples_free);
  w.cells={0,1,2};q=acc.add(w,{a},Eigen::Vector3d::UnitZ(),10.1);
  assert(q.free==2&&!q.all_samples_free);
  assert(!acc.add(w,{a},Eigen::Vector3d::UnitZ(),10.1).evaluated);
  q=acc.add(w,{a},Eigen::Vector3d::UnitZ(),10.2);assert(q.all_samples_free);
  a.pose.translation().x()+=.02;q=acc.add(w,{a},Eigen::Vector3d::UnitZ(),10.3);
  assert(q.free==1&&!q.all_samples_free&&acc.frames()==1);
  w.cells={2,1,0};q=acc.add(w,{a},Eigen::Vector3d::UnitZ(),10.4);
  assert(q.free==1&&!q.all_samples_free&&acc.frames()==1);
  acc.reset();assert(acc.frames()==0);
  ClearanceAccumulator bounded(.5);
  w.cells={1,1,2};w.free=2;w.unknown=0;
  bounded.add(w,{a},Eigen::Vector3d::UnitZ(),20);
  bounded.add(w,{a},Eigen::Vector3d::UnitZ(),20.1);
  assert(bounded.add(w,{a},Eigen::Vector3d::UnitZ(),20.2).all_samples_free);
  w.cells={3,1,2};w.free=1;w.unknown=1;
  q=bounded.add(w,{a},Eigen::Vector3d::UnitZ(),20.3);
  assert(!q.all_samples_free&&q.cells[0]==3);
  w.cells={1,1,2};w.free=2;w.unknown=0;
  q=bounded.add(w,{a},Eigen::Vector3d::UnitZ(),20.4);
  assert(!q.all_samples_free&&q.cells[0]==3);
  q=bounded.add(w,{a},Eigen::Vector3d::UnitZ(),20.6);
  assert(!q.all_samples_free&&bounded.frames()==1&&q.cells[0]==1);
}
