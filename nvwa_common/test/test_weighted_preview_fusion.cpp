#include <nvwa_common/weighted_preview_fusion.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
int main(){
  const auto base=weightedMaterial(2,.98,2,.95,1.,0.,0,false,true);
  assert(base.id==0&&base.scores[2]==0.);
  const auto top=weightedMaterial(-1,0,2,.9,0.,1.,-1,true,false);
  assert(top.id==2);
  assert(weightedMaterial(0,.98,1,.95,0.,.9,-1,true,false).id==2);
  assert(weightedMaterial(0,.99,0,.99,0.,0.,0,false,false).id==-1);
  assert(weightedMaterial(2,.99,2,.99,0.,0.,-1,false,false).id==-1);
  assert(weightedMaterial(2,.99,2,.99,1.,0.,-1,false,true).id==-1);
  // A high-confidence TOP vote on a pure-color cropped square is not proof.
  assert(weightedMaterial(2,.99,2,.99,0.,1.,0,false,false).id==-1);
  assert(weightedMaterial(2,.99,2,.99,0.,1.,1,false,false).id==-1);
  assert(weightedMaterial(2,.99,2,.99,0.,1.,-1,false,false).id==-1);
  // Size veto must not dilute valid red/blue BASE votes, even near the
  // previous 0.75 quality discontinuity. Color is still needed to disambiguate.
  assert(weightedMaterial(2,.99,2,.99,.74,0.,0,false,true).id==0);
  assert(weightedMaterial(2,.99,2,.99,.74,0.,1,false,true).id==1);
  assert(weightedMaterial(2,.99,2,.99,.74,0.,-1,false,true).id==-1);
  assert(weightedMaterial(2,.99,2,.99,0.,0.,0,false,true).id==-1);
  assert(weightedMaterial(2,.99,2,.99,0.,.9,-1,true,false).id==2);
  assert(weightedMaterial(2,.99,2,.99,0.,0.,-1,true,false).id==-1);
  assert(weightedMaterial(2,.99,2,.99,0.,1.,-1,true,true).id==-1);
  // A supported 350 mm span plus pure color must reclassify even
  // without a fully observable CAD cube or correct network class.
  assert(baseSpanQuality(.35,.35,1,true,1)==.75);
  assert(baseSpanQuality(.28,.30,1,true,0)==.60);
  assert(baseSpanQuality(.10,.35,2,true,1)==.75);
  assert(baseSpanQuality(.10,.35,1,true,1)==0.);
  assert(baseSpanQuality(.70,.35,2,true,1)==0.);
  assert(baseSpanQuality(.35,.41,2,true,1)==0.);
  assert(baseSpanQuality(.35,.35,2,true,-1)==0.);
  assert(baseSpanQuality(.35,.35,2,false,1)==0.);
  assert(weightedMaterial(2,.99,2,.99,baseSpanQuality(.35,.35,1,true,1),0.,1,false,true).id==1);
  assert(weightedMaterial(0,.99,0,.99,.75,0.,1,false,true).id==1);
  assert(weightedMaterial(1,.99,2,.99,.75,0.,0,false,true).id==0);
  // The network may call the physically verified top a blue or red BASE.
  assert(weightedMaterial(1,.99,1,.99,0.,.78,-1,true,false).id==2);
  assert(weightedMaterial(1,.99,1,.99,0.,.78,1,false,false).id==-1);
  assert(weightedMaterial(1,.99,1,.99,0.,.78,-1,true,true).id==-1);
  // Same-acquisition duplicate from the 894-frame fixture. Nearby
  // independent objects and conflicting/partial material must stay separate.
  FusionObservation a{{492,107,681,276},.942854,top,false};
  a.has_center=true;a.center={-.061875,-.277627,.942854};a.edge=.20;a.mixed=true;
  auto b=a;b.box[3]=277;
  assert(duplicateMeasuredTop(a,b));
  b.center[0]+=.002;assert(!duplicateMeasuredTop(a,b));
  b=a;b.box={680,107,869,276};assert(!duplicateMeasuredTop(a,b));
  b=a;b.mixed=false;assert(!duplicateMeasuredTop(a,b));
  b=a;b.veto_top=true;assert(!duplicateMeasuredTop(a,b));
  b=a;b.has_center=false;assert(!duplicateMeasuredTop(a,b));
  FusionObservation partial_base{{0,0,100,50},1.,base,true};
  partial_base.observed_color=0;
  assert(upperPartialEvidence(partial_base,false,false,.75,true)==2);
  assert(upperPartialEvidence(partial_base,false,false,0.,true)==0);
  assert(upperPartialEvidence(partial_base,false,false,.75,false)==0);
  auto screen=partial_base;
  screen.box={637.67,622.80,1278.19,720.00};screen.depth=.365;
  assert(upperPartialEvidence(screen,false,false,1.,true)==0);
  partial_base.has_center=true;partial_base.edge=.35;
  assert(upperPartialEvidence(partial_base,true,true,.75,true)==1);
  assert(upperPartialEvidence(partial_base,true,false,.75,true)==0);
  partial_base.mixed=true;assert(upperPartialEvidence(partial_base,true,true,.75,true)==0);
  PreviewFaceModeFilter mode;
  assert(mode.update(1,1,1000000000LL)==1);
  assert(mode.update(1,2,1030000000LL)==1);
  assert(mode.update(1,1,1060000000LL)==1);
  assert(mode.update(1,2,1090000000LL)==1);
  assert(mode.update(1,2,1120000000LL)==1);
  assert(mode.update(1,2,1150000000LL)==2);
  assert(mode.update(1,3,1180000000LL)==2);
  assert(mode.update(2,3,1210000000LL)==3);
  assert(mode.update(2,0,1240000000LL)==0);
  assert(mode.update(2,1,1270000000LL)==1);
  WeightedMaterialTracker tr;
  FusionObservation ob{{0,0,100,100},1.,top,false};
  assert(tr.update({ob},1000000000)[0].id==-1);
  assert(tr.update({ob},1040000000)[0].id==-1);
  auto stable=tr.update({ob},1080000000)[0];assert(stable.id==2);
  auto id=stable.track;
  ob.cls=base;ob.veto_top=true;
  assert(tr.update({ob},1120000000)[0].id==-1);
  assert(tr.update({ob},1160000000)[0].id==-1);
  assert(tr.update({ob},1200000000)[0].id==0);
  tr.update({},1240000000);
  assert(tr.update({ob},1280000000)[0].track!=id);
  // A missing 3D track may retain its ID but cannot retain its class or readiness.
  WeightedMaterialTracker coast;
  FusionObservation g=ob;g.cls=top;g.veto_top=false;g.has_center=true;g.edge=.2;g.center={0.,0.,1.};
  const auto first=coast.update({g},1000000000)[0].track;
  coast.update({g},1030000000);assert(coast.update({g},1060000000)[0].id==2);
  assert(coast.update({},1090000000).empty());
  assert(coast.recoveryBoxes(1100000000).size()==1);
  assert(coast.recoveryBoxes(1300000000).empty());
  const auto reacquired=coast.update({g},1120000000)[0];
  assert(reacquired.track==first&&reacquired.id==-1&&reacquired.count==1&&reacquired.display_id==-1);
  coast.update({g},1150000000);assert(coast.update({g},1180000000)[0].id==2);
  coast.update({},1210000000);coast.update({},1240000000);coast.update({},1270000000);
  assert(coast.update({g},1300000000)[0].track!=first);
  WeightedMaterialTracker conflict;
  auto tid=conflict.update({g},1000000000)[0].track;
  conflict.update({},1030000000);g.cls=base;g.veto_top=true;g.edge=.35;
  assert(conflict.update({g},1060000000)[0].track!=tid);
  g.cls=top;g.veto_top=false;g.edge=.2;
  assert(conflict.update({g},1090000000)[0].track!=tid);
  WeightedMaterialTracker hold;
  g.cls=top;g.edge=.2;g.veto_top=false;g.mixed=true;
  hold.update({g},2000000000);hold.update({g},2040000000);
  assert(hold.update({g},2080000000)[0].id==2);
  auto weak=g;weak.cls={};weak.mixed=false;
  auto h1=hold.update({weak},2120000000)[0];
  assert(h1.id==-1&&h1.display_id==2&&towerPreviewClass(weak,h1)==2);
  auto h2=hold.update({weak},2160000000)[0];
  assert(h2.id==-1&&h2.display_id==2);
  assert(hold.update({g},2200000000)[0].id==2);
  hold.update({weak},2240000000);hold.update({weak},2280000000);
  auto expired=hold.update({weak},2320000000)[0];
  assert(expired.id==-1&&expired.display_id==-1&&towerPreviewClass(weak,expired)==-1);
  assert(hold.update({g},2360000000)[0].id==-1);
  hold.update({g},2400000000);assert(hold.update({g},2440000000)[0].id==2);
  weak.veto_top=true;auto contradicted=hold.update({weak},2480000000)[0];
  assert(contradicted.id==-1&&contradicted.display_id==-1);
  weak.veto_top=false;weak.has_center=false;
  assert(towerPreviewClass(weak,h1)==-1);
  WeightedMaterialTracker basehold;
  auto red=g;red.cls=base;red.edge=.35;red.veto_top=true;red.mixed=false;red.observed_color=0;
  basehold.update({red},3000000000);basehold.update({red},3040000000);
  assert(basehold.update({red},3080000000)[0].id==0);
  auto blue=red;blue.cls={};blue.observed_color=1;
  assert(basehold.update({blue},3120000000)[0].display_id==-1);
  // A current positively identified top may participate in the preview
  // before the third hit, without changing the stable class.
  StableMaterial pending;
  g.cls=top;g.mixed=true;g.edge=.2;g.veto_top=false;g.has_center=true;
  assert(towerPreviewClass(g,pending)==2);
  auto no_split=g;no_split.mixed=false;assert(towerPreviewClass(no_split,pending)==-1);
  auto veto=g;veto.veto_top=true;assert(towerPreviewClass(veto,pending)==-1);
  auto no_cad=g;no_cad.has_center=false;assert(towerPreviewClass(no_cad,pending)==-1);
  assert(towerPreviewClass(red,pending)==0);
  auto wrong_color=red;wrong_color.observed_color=1;assert(towerPreviewClass(wrong_color,pending)==-1);
  TrackFlipConsensus per_track;
  for(int i=0;i<5;++i){
    auto states=per_track.update({{11,0,2.},{22,2,178.}},4000000000LL+i*40000000LL);
    assert(states[0].count==i+1&&states[1].count==i+1);
    assert(states[0].ready==(i==4)&&states[1].ready==(i==4));
  }
  auto states=per_track.update({{11,2,178.},{22,2,179.}},4200000000LL);
  assert(!states[0].ready&&states[0].count==1&&states[1].ready);
  states=per_track.update({{22,2,178.}},4240000000LL);assert(states[0].ready);
  states=per_track.update({{11,2,178.},{22,2,178.}},4280000000LL);
  assert(!states[0].ready&&states[0].count==1&&states[1].ready);
  states=per_track.update({{22,2,178.},{22,2,178.}},4320000000LL);
  assert(!states[0].ready&&!states[1].ready);
  states=per_track.update({{22,2,178.}},4360000000LL);assert(states[0].count==1);
  // A nearby unknown proposal must not steal a confirmed physical TOP ID.
  WeightedMaterialTracker cascade;
  g.cls=top;g.mixed=true;g.edge=.2;g.has_center=true;g.veto_top=false;
  const auto target_track=cascade.update({g},5000000000LL)[0].track;
  cascade.update({g},5040000000LL);assert(cascade.update({g},5080000000LL)[0].id==2);
  auto noise=g;noise.cls={};noise.mixed=false;noise.center[0]=.003;
  auto real=g;real.center[0]=.009;
  auto pair=cascade.update({noise,real},5120000000LL);
  assert(pair[1].track==target_track&&pair[1].id==2&&pair[0].track!=target_track);
  // Two equally plausible physical objects still must not claim the same ID.
  WeightedMaterialTracker duplicate;
  const auto original=duplicate.update({g},6000000000LL)[0].track;
  pair=duplicate.update({g,g},6040000000LL);
  assert(pair[0].track!=original&&pair[1].track!=original&&pair[0].track!=pair[1].track);
  FlipStabilizer flip;
  for(int i=0;i<4;++i)assert(!flip.update(1,0,2.,1000000000LL+i*40000000LL).ready);
  assert(flip.update(1,0,3.,1160000000).ready);
  assert(!flip.update(1,2,178.,1200000000).ready);
  assert(!flip.update(0,-1,-1.,1240000000).ready);
  assert(!flip.update(1,0,2.,1280000000).ready);
  assert(!flip.update(1,0,2.,1480000000).ready);
  std::cout<<"PASS weighted class and flip stability\n";
}
