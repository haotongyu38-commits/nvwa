#include "protocol.hpp"
#include <cassert>
#include <set>
#include <iostream>
using namespace nvwa::optical;
int main(){
 std::set<int> ids;
 for(int st=0;st<8;++st)for(auto s:inventory()){s.stage=st;assert(parse(payload(s))&&same(*parse(payload(s)),s));for(int p=0;p<2;++p){int id=encode(s,p);assert(ids.insert(id).second);auto d=decode(id);assert(d&&same(s,d->state)&&d->phase==p);}}
 assert(ids.size()==320&&*ids.begin()==200&&*ids.rbegin()==519);
 assert(!decode(90)&&!decode(100)&&!decode(520)&&encode({0,2,2,0},0)<0);
 assert(!parse("CMD=GO")&&!parse("STATE=PLACED;RED=4;BLUE=0;TOP=0"));
 State s{4,1,0,1};Consensus c;int64_t t=1000000000;
 assert(!c.observe(encode(s,0),t));assert(!c.observe(encode(s,0),t+100000000));assert(c.observe(encode(s,1),t+200000000));
 assert(c.current(t+250000000));assert(!c.current(t+500000000));
 c.clear();for(int i=0;i<20;++i)assert(!c.observe(encode(s,0),t+i*100000000LL));
 c.clear();c.observe(encode(s,0),t);c.observe(encode(s,0),t+100000000);assert(c.observe(encode(s,1),t+200000000));
 for(int i=3;i<17;++i)assert(c.observe(encode(s,1),t+i*100000000LL));
 assert(!c.observe(encode(s,1),t+1700000000LL)); // frozen screen despite fresh camera frames
 c.clear();c.observe(encode(s,0),t);c.observe(encode(s,0),t+100000000);assert(c.observe(encode(s,1),t+200000000));
 assert(!c.observe(encode({5,1,0,1},0),t+300000000));assert(!c.observe(encode(s,1),t+300000000));
 std::cout<<"PASS optical protocol 320 IDs and freshness\n";
}
