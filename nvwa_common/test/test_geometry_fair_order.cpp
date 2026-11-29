#include <nvwa_common/geometry_fair_order.hpp>
#include <cassert>
#include <iostream>
int main(){
  nvwa::GeometryFairOrder scheduler;
  using Box=nvwa::GeometryFairOrder::Box;
  std::vector<Box> boxes;
  for(int i=0;i<10;++i)boxes.push_back({double(i*100),0.,double(i*100+60),60.});
  std::vector<int> served(10,0);
  int64_t stamp=1000000000LL;
  for(int frame=0;frame<5;++frame){
    auto order=scheduler.order(boxes,stamp,"camera");
    std::vector<bool> deferred(boxes.size(),true);
    for(int j=0;j<2;++j){++served[order[j]];deferred[order[j]]=false;}
    scheduler.finish(deferred);stamp+=33000000LL;
  }
  for(int n:served)assert(n==1);
  auto rank=scheduler.order(boxes,stamp,"other");
  assert(rank.front()==0&&scheduler.maxDebt()==0);
  scheduler.finish(std::vector<bool>(10,true));
  rank=scheduler.order(boxes,stamp+500000000LL,"other");
  assert(rank.front()==0&&scheduler.maxDebt()==0);
  scheduler.finish(std::vector<bool>(10,true));
  auto duplicate=boxes;duplicate.push_back(boxes[0]);
  rank=scheduler.order(duplicate,stamp+533000000LL,"other");
  assert(rank.front()!=0&&rank.front()!=10);
  scheduler.finish(std::vector<bool>(11,false));
  rank=scheduler.order(duplicate,stamp+566000000LL,"other");
  assert(rank.front()==0&&scheduler.maxDebt()==0);
  std::cout<<"PASS fair geometry service, ambiguity, expiry and camera reset\n";
}
