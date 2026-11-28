#include "latest_mailbox.hpp"
#include <cassert>
#include <thread>
#include <atomic>
#include <iostream>
using namespace std::chrono_literals;
int main(){
 nvwa::optical::LatestMailbox<int> q;
 assert(!q.latest().value);
 q.publish(1);auto held=q.latest();
 for(int i=2;i<=10000;++i)q.publish(i);
 auto newest=q.latest();assert(newest.version==10000&&*newest.value==10000&&*held.value==1);
 auto timeout=q.wait_after(newest.version,1ms);assert(timeout.version==newest.version);
 std::thread producer([&]{for(int i=10001;i<=20000;++i)q.publish(i);});
 auto prev=newest;while(prev.version<20000){
  auto cur=q.wait_after(prev.version,100ms);assert(cur.version>=prev.version);
  assert(cur.value&&*cur.value==int(cur.version));prev=cur;
 }
 producer.join();assert(*q.latest().value==20000);
 std::cout<<"PASS latest-only mailbox, immutable snapshots, timeout and concurrent producer\n";
}
