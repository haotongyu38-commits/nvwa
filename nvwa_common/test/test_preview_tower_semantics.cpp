#include <nvwa_common/preview_tower_semantics.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
int main(){
 // Known-state posterior must withstand a single contradictory cue.
 PreviewCategoricalFilter<3> posterior;
 for(int i=0;i<12;++i)posterior.observe(0);
 assert(posterior.supports(0,.95));
 posterior.observe(1);
 assert(posterior.p[1]<.5&&posterior.best()==0);
 const auto before=posterior.p;
 for(int i=0;i<120;++i)posterior.observe(-1);
 assert(before==posterior.p);
 for(int i=0;i<8;++i)posterior.observe(1);
 assert(posterior.supports(1,.95));

 assert(towerDisplayCategory("STANDARD RRT","KEEP",false,false)=="COMPLETE");
 assert(towerDisplayCategory("STANDARD RBT","QUARTER_TURN",false,true)=="THREE_LAYER");
 assert(towerDisplayCategory("STANDARD BRT","UNKNOWN",false,false)=="THREE_LAYER");
 assert(towerDisplayCategory("RT WRONG","NO_ACT",false,true)=="WRONG");
 assert(towerDisplayCategory("RT PARTIAL","NO_ACT",false,false)=="PENDING");
 assert(towerDisplayCategory("STANDARD RRT","KEEP",true,false)=="HISTORY");
 assert(towerDisplayActionFromFront(true,-1,0,true)=="QUARTER_TURN");
 assert(towerDisplayActionFromFront(true,-1,1,true)=="QUARTER_TURN");
 assert(towerDisplayActionFromFront(false,1,1,true)=="NO_ACT");
 assert(towerDisplayAction(true,0,true,true)=="UNKNOWN");
 TowerSemanticDisplay f;int64_t t=1000000000LL;
 TowerDisplaySample full{1,{0,0,100,200},"STANDARD RRT","QUARTER_TURN",true,{0.,0.,.8},true};
 auto wrong=full;wrong.type="RT WRONG";wrong.action="NO_ACT";wrong.box[3]=130;
 auto partial=wrong;partial.type="RT PARTIAL";
 auto step=[&](TowerDisplaySample s){return f.update({s},t+=33333333LL).at(0);};
 auto a=step(full);const auto id=a.value.id;
 assert(a.value.action=="UNKNOWN");step(full);a=step(full);
 assert(a.value.action=="QUARTER_TURN");
 // Every fourth acquisition is wrong/partial. Category, established
 // direction and whole-box extent must survive each isolated outlier.
 for(int i=0;i<80;++i){
   auto s=i%4==3?(i%8==3?wrong:partial):full;
   if(i%4!=3&&i%2==0)s.action="UNKNOWN";
   a=step(s);assert(a.value.id==id&&a.value.type=="STANDARD RRT");
   assert(a.value.action=="QUARTER_TURN");
   if(i%4==3)assert(a.action_held&&a.current_veto&&a.value.box[3]>190);
 }
 auto remapped=full;remapped.id=123;a=step(remapped);assert(a.value.id==id);
 // Actual persistent error must change class and veto action.
 wrong.id=123;for(int i=0;i<7;++i)a=step(wrong);
 assert(a.value.type=="RT WRONG"&&a.value.action=="NO_ACT");
 assert(towerDisplayCategory(a.value.type,a.value.action,false,a.confirming)=="WRONG");
 auto hist=f.update({},t+=33333333LL);
 assert(hist.size()==1&&hist[0].held&&!hist[0].value.current&&hist[0].value.action=="UNKNOWN");
 assert(f.update({},t+=1100000000LL).empty());
 // Unknown observations do not erase the last confirmed category.
 f.reset();auto green=full;green.action="KEEP";
 for(int i=0;i<3;++i)a=step(green);
 assert(a.visual_category=="COMPLETE");
 auto weak=green;weak.action="UNKNOWN";
 for(int i=0;i<90;++i){
   a=step(i%4==3?partial:weak);
   assert(a.visual_category=="COMPLETE"&&a.value.action=="KEEP"&&a.action_held&&a.current_veto);
 }
 auto held=f.update({},t+=33333333LL);
 assert(held.size()==1&&held[0].held&&held[0].visual_category=="COMPLETE"&&held[0].current_veto);
 auto turned=green;turned.action="QUARTER_TURN";
 for(int i=0;i<8;++i)a=step(turned);
 assert(a.visual_category=="THREE_LAYER"&&a.value.action=="QUARTER_TURN");
 // Separate tower must not inherit direction from a previous identity.
 f.reset();for(int i=0;i<3;++i)step(full);
 auto other=full;other.id=8;other.anchor[0]=.3;other.box={300,0,400,200};
 a=step(other);assert(a.value.action=="UNKNOWN"||a.held);
 // Static independent whole-box KF, including variable extents.
 f.reset();double raw=0.,filtered=0.;int n=0;const double noise[]={-6,5,-3,7,-5,2,6,-7,3,0};
 for(int i=0;i<160;++i){
   auto s=full;const double dx=noise[i%10];s.box[0]+=dx;s.box[2]+=dx;s.box[3]+=noise[(i+3)%10];
   a=step(s);if(i>10){raw+=dx*dx;filtered+=a.value.box[0]*a.value.box[0];++n;}
 }
 std::cout<<"tower box RMS "<<std::sqrt(raw/n)<<" -> "<<std::sqrt(filtered/n)<<" px\n";
 assert(filtered<raw*.6);
 // CAD rectangle must exactly equal the provided projected rigid extent.
 f.reset();for(int i=0;i<100;++i){
   auto s=full;s.rigid_box=true;s.box={double(i),0.,100.+i,200.};
   a=step(s);assert(a.value.rigid_box&&a.value.box==s.box);
 }
 // A new WRONG is distinct from missing evidence from its first sample.
 f.reset();a=step(wrong);assert(a.value.type=="RT WRONG"&&a.value.action=="NO_ACT");
 f.reset();a=step(partial);assert(towerDisplayCategory(a.value.type,a.value.action,false,a.confirming)=="PENDING");
 std::cout<<"PASS tower hysteresis, four-frame outlier, blue/red, identity, history and wrong/partial separation\n";
}
