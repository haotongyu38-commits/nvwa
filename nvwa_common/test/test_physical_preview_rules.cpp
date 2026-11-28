#include <nvwa_common/physical_preview_rules.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
int main(){
 static_assert(v3_material::base_edge==.35&&v3_material::top_edge==.20);
 static_assert(v3_material::tower_height==2*.35+.20);
 static_assert(v3_material::full_layers==3);
 assert(splitTopHalves(.092,.104,.196,.201,.002,3));
 assert(!splitTopHalves(.35,.35,.70,.35,0,0));
 assert(!splitTopHalves(.10,.10,.20,.20,.035,0));
 assert(!splitTopHalves(.10,.10,.20,.20,0,18));
 assert(stackedBaseCount(.689,.347,false)==2);
 assert(std::abs(stackedUpperHeight(.689,.347,false)-.3445)<1e-9);
 assert(stackedUpperHeight(.51,.35,true)==.35);
 assert(stackedUpperHeight(.51,.35,false)==0.);
 assert(stackedBaseCount(.51,.35,true)==2);
 assert(stackedBaseCount(.51,.35,false)==0);
 assert(stackedBaseCount(.689,.20,false)==0);
 LocalLayerMetric low{0,1,0,.35,.35,0,true},mid{.02,1,.35,.70,.35,0,false},top{.02,1,.70,.90,.20,2,false};
 assert(localLayerContact(low,mid)&&localLayerContact(mid,top));
 top.x=.3;assert(!localLayerContact(mid,top));
 assert(colorAxisDirection(2)==0&&colorAxisDirection(92)==1&&colorAxisDirection(177)==2&&colorAxisDirection(35)==-1);
 std::cout<<"PASS physical preview metric rules\n";
}
