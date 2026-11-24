#include <nvwa_field_localization/field_localization.hpp>
#include <cassert>
#include <cmath>
#include <iostream>
using namespace nvwa::field;
int main(){
 SE2 truth{2.,-1.,.32};
 std::vector<PointMatch> points;
 for(auto p:std::vector<Vec2>{{0,0},{1,0},{1,1},{.2,1.4}})
  points.push_back({p,transform(truth,p),.04,true});
 auto estimate=solveFieldPose(points,{},SE2{1.8,-1.1,.25});
 assert(estimate.valid&&estimate.rank==3);
 assert(std::abs(estimate.pose.x-truth.x)<1e-4);
 assert(std::abs(estimate.pose.y-truth.y)<1e-4);
 assert(std::abs(wrap(estimate.pose.yaw-truth.yaw))<1e-4);
 LineMatch first;
 first.local_normal={1,0};first.map_normal=rotate(truth,{1,0});
 first.local_d=-.5;
 first.map_d=first.local_d-first.map_normal.x*truth.x-first.map_normal.y*truth.y;
 auto partial=solveFieldPose({}, {first}, SE2{1,-2,0});
 assert(!partial.valid&&partial.rank<3&&partial.reason=="PARTIALLY_OBSERVABLE");
 LineMatch second;
 second.local_normal={0,1};second.map_normal=rotate(truth,{0,1});
 second.local_d=-.2;
 second.map_d=second.local_d-second.map_normal.x*truth.x-second.map_normal.y*truth.y;
 auto both=solveFieldPose({}, {first,second}, SE2{1.8,-1.1,.25});
 assert(both.valid&&both.rank==3);
 assert(std::abs(both.pose.x-truth.x)<1e-3);
 assert(std::abs(both.pose.y-truth.y)<1e-3);
 assert(std::abs(wrap(both.pose.yaw-truth.yaw))<1e-3);
 std::cout<<"NVWA C++ field localization tests passed\n";
}