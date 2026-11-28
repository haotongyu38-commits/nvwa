#include "csv_demo.hpp"
#include <cassert>
#include <iostream>
using namespace nvwa::optical;
int main(int argc,char** argv){
 assert(argc==2);auto v=loadCsv(argv[1]);assert(v.size()==4&&v[0].id==0&&v[3].id==3);
 assert(v[3].text=="TEAM=BLUE;ROBOT=2;POS=1.25,2.50;STATE=OK");
 assert(!lookup(v,90));assert(csvFields("1,\"a\"\"b,c\"")[1]=="a\"b,c");
 CsvConsensus c;int64_t t=1000000000;
 c.observe(0,t);c.observe(0,t+40000000);assert(c.current(t+40000000)==-1);
 c.observe(0,t+80000000);assert(c.current(t+80000000)==0);
 c.observe(1,t+120000000);assert(c.current(t+120000000)==-1);
 c.observe(1,t+160000000);c.observe(1,t+200000000);assert(c.current(t+200000000)==1);
 assert(c.current(t+500000000)==-1);c.clear();assert(c.current(t+200000000)==-1);
 std::cout<<"PASS original CSV mapping and demo consensus\n";
}
