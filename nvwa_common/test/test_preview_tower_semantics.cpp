#include <nvwa_common/preview_tower_semantics.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
int main(){
 assert(towerDisplayCategory("STANDARD RRT","KEEP",false,false)=="COMPLETE");
 assert(towerDisplayCategory("STANDARD RBT","QUARTER_TURN",false,false)=="THREE_LAYER");
 assert(towerDisplayCategory("STANDARD BRT","UNKNOWN",false,false)=="THREE_LAYER");
 assert(towerDisplayCategory("RT WRONG","NO_ACT",false,false)=="WRONG");
 assert(towerDisplayCategory("RT PARTIAL","NO_ACT",false,false)=="PENDING");
 assert(towerDisplayCategory("STANDARD RRT","KEEP",true,false)=="HISTORY");
 assert(towerDisplayCategory("STANDARD RRT","KEEP",false,true)=="THREE_LAYER");
 assert(towerDisplayCategory("RT WRONG","NO_ACT",false,true)=="PENDING");

 assert(towerDisplayAction(true,-1,true,true)=="QUARTER_TURN");
 assert(towerDisplayAction(true,0,true,true)=="UNKNOWN");
 assert(towerDisplayAction(false,1,true,true)=="NO_ACT");
 assert(towerDisplayAction(true,0,false,true)=="KEEP");
 assert(towerDisplayAction(true,2,false,true)=="HALF_TURN");
 TowerSemanticDisplay f;int64_t t=1000000000LL;
 TowerDisplaySample full{1,{0,0,100,200},"STANDARD RRT","QUARTER_TURN",true};
 auto wrong=full;wrong.type="RT WRONG";wrong.action="NO_ACT";
 auto a=f.update({full},t+=33333333LL);assert(a.size()==1&&a[0].confirming&&a[0].value.action=="UNKNOWN");
 f.update({full},t+=33333333LL);a=f.update({full},t+=33333333LL);assert(!a[0].confirming&&a[0].value.action=="QUARTER_TURN");
 a=f.update({wrong},t+=33333333LL);assert(a[0].confirming&&a[0].value.action=="NO_ACT");
 a=f.update({},t+=33333333LL);assert(a.size()==1&&a[0].held&&!a[0].value.current&&a[0].value.action=="UNKNOWN");
 a=f.update({},t+=400000000LL);assert(a.empty());
 f.reset();for(int i=0;i<3;++i)f.update({full},t+=33333333LL);
 auto other=full;other.id=2;a=f.update({other},t+=33333333LL);assert(a.size()==1&&a[0].value.id==2);
 std::cout<<"PASS tower type/action confirmation, no-act veto, history expiry, identity conflict and red-front rule\n";
}
