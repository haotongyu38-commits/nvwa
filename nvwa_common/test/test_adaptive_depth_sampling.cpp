#include <nvwa_common/adaptive_depth_sampling.hpp>
#include <cassert>
#include <iostream>
int main(){
  using nvwa::adaptiveDepthSamplePlan;
  const auto sparse=adaptiveDepthSamplePlan(40000,7,123,10000,.60);
  assert(sparse.densified&&sparse.final_stride==3);
  assert(sparse.estimated_full_valid==6000);
  assert(sparse.predicted_final_valid>=600&&sparse.predicted_final_valid<=700);
  const auto sparse_ratio=adaptiveDepthSamplePlan(40000,7,1,1000,.0001);
  assert(sparse_ratio.densified&&sparse_ratio.final_stride==2);
  const auto empty=adaptiveDepthSamplePlan(40000,7,0,10000,0.);
  assert(empty.densified&&empty.final_stride==3);
  const auto healthy=adaptiveDepthSamplePlan(40000,7,520,10000,.80);
  assert(!healthy.densified&&healthy.final_stride==7);
  const auto dense=adaptiveDepthSamplePlan(1200,1,90,900,.90);
  assert(!dense.densified&&dense.final_stride==1);
  const auto bounded=adaptiveDepthSamplePlan(200000,14,0,100000,0.,640,24000);
  assert(bounded.final_stride>=3);
  assert(double(200000)/(bounded.final_stride*bounded.final_stride)<=24000.);
  std::cout<<"PASS adaptive depth density sampling plan\n";
}
