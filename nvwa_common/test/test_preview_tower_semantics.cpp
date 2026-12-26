#include <nvwa_common/preview_tower_semantics.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
int main(){
 {
   TowerSemanticDisplay tracker;
   TowerDisplaySample pending{7,{100.,100.,200.,300.},"RR PARTIAL","NO_ACT",true};
   pending.anchor_valid=true;pending.anchor={0.,0.,2.3};
   pending.observed_slot_tracks={51,52,0};
   tracker.update({pending},1000000000,{},nullptr,false,true);
   auto measured=pending;
   measured.type="STANDARD RRT";measured.action="KEEP";measured.metric_full_observed=true;
   measured.observed_slot_tracks=measured.measured_slot_tracks={51,52,53};
   const auto first=tracker.update({measured},1033333333,{},nullptr,false,true);
   assert(first.size()==1&&first[0].value.metric_full_observed);
   assert(first[0].visual_category=="COMPLETE"&&towerCurrentAdvisory(first[0])=="UNKNOWN");
   const auto missing=tracker.update({pending},1066666666,{},nullptr,false,true);
   assert(missing.size()==1&&!missing[0].value.metric_full_observed);
   auto duplicate=measured;duplicate.observed_slot_tracks=duplicate.measured_slot_tracks={51,51,53};
   tracker.reset();
   tracker.update({pending},1100000000,{},nullptr,false,true);
   const auto rejected=tracker.update({duplicate},1133333333,{},nullptr,false,true);
   assert(rejected.size()==1&&!rejected[0].value.metric_full_observed);
 }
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
 assert(towerDisplayCategory("STANDARD BRT","UNKNOWN",false,false)=="COMPLETE");
 assert(towerDisplayCategory("RT WRONG","NO_ACT",false,true)=="WRONG");
 assert(towerDisplayCategory("RT PARTIAL","NO_ACT",false,false)=="PENDING");
 assert(towerDisplayCategory("STANDARD RRT","KEEP",true,false)=="HISTORY");
 assert(towerDisplayActionFromFront(true,-1,0,true)=="QUARTER_TURN");
 assert(towerDisplayActionFromFront(true,-1,1,true)=="QUARTER_TURN");
 assert(towerDisplayActionFromFront(false,1,1,true)=="NO_ACT");
 assert(towerDisplayAction(true,0,true,true)=="UNKNOWN");
 TowerSemanticDisplay f;int64_t t=1000000000LL;
 TowerDisplaySample full{1,{0,0,100,200},"STANDARD RRT","QUARTER_TURN",true,{0.,0.,.8},true};
 full.metric_full_observed=true;
 auto wrong=full;wrong.type="RT WRONG";wrong.action="NO_ACT";wrong.box[3]=130;wrong.metric_full_observed=false;
 auto partial=wrong;partial.type="RT PARTIAL";
 auto step=[&](TowerDisplaySample s){return f.update({s},t+=33333333LL).at(0);};
 auto a=step(full);const auto id=a.value.id;
 assert(a.value.action=="UNKNOWN");step(full);a=step(full);
 assert(a.value.action=="QUARTER_TURN");
 assert(towerCurrentAdvisory(a)=="QUARTER_TURN");
 // Every fourth acquisition is wrong/partial. Category, established
 // direction and whole-box extent must survive each isolated outlier.
 for(int i=0;i<80;++i){
   auto s=i%4==3?(i%8==3?wrong:partial):full;
   if(i%4!=3&&i%2==0)s.action="UNKNOWN";
   a=step(s);assert(a.value.id==id&&a.value.type=="STANDARD RRT");
   assert(a.value.action=="QUARTER_TURN");
   if(i%4==3){
     assert(a.action_held&&a.current_veto&&a.value.box[3]==130);
     assert(towerCurrentAdvisory(a)=="UNKNOWN");
   }
 }
 auto remapped=full;remapped.id=123;a=step(remapped);assert(a.value.id==id);
 // Actual persistent error must change class and veto action.
 wrong.id=123;for(int i=0;i<7;++i)a=step(wrong);
 assert(a.value.type=="RT WRONG"&&a.value.action=="NO_ACT");
 assert(towerDisplayCategory(a.value.type,a.value.action,false,a.confirming)=="WRONG");
 auto hist=f.update({},t+=33333333LL);
 assert(hist.empty()); // retain identity, not stale image pixels
 assert(f.update({},t+=1100000000LL).empty());
 // Unknown observations do not erase the last confirmed category.
 f.reset();auto green=full;green.action="KEEP";
 for(int i=0;i<3;++i)a=step(green);
 assert(a.visual_category=="COMPLETE");
 auto weak=green;weak.action="UNKNOWN";
 for(int i=0;i<90;++i){
   a=step(i%4==3?partial:weak);
   assert(a.visual_category=="COMPLETE"&&a.value.action=="KEEP"&&a.action_held&&a.current_veto);
   assert(towerCurrentAdvisory(a)=="UNKNOWN");
 }
 auto held=f.update({},t+=33333333LL);
 assert(held.empty());
 auto turned=green;turned.action="QUARTER_TURN";
 for(int i=0;i<8;++i)a=step(turned);
 assert(a.visual_category=="COMPLETE"&&a.value.action=="QUARTER_TURN");
 assert(!towerStructureHistory(a));
 // A measured tower is green even when a flip is necessary or unknown.
 f.reset();auto half=full;half.action="HALF_TURN";
 a=step(half);assert(a.visual_category=="COMPLETE"&&!towerStructureHistory(a));
 step(half);a=step(half);assert(towerCurrentAdvisory(a)=="HALF_TURN");
 auto soft=half;soft.metric_full_observed=false;soft.action="UNKNOWN";
 a=step(soft);assert(towerStructureHistory(a)&&towerCurrentAdvisory(a)=="UNKNOWN");
 f.reset();a=step(soft);assert(a.visual_category=="THREE_LAYER"&&!towerStructureHistory(a));
 // Global assignment must solve a conflict that mutual-best matching loses.
 assert(previewAssignment({{.10,.20},{.11,1e6}})==std::vector<int>({1,0}));
 assert(previewAssignment({{1e6},{1e6}})==std::vector<int>({-1,-1}));
 PreviewDisplayKalman boxes;DisplayBoxSample left,right;
 left.valid=right.valid=true;left.score=right.score=.9;
 left.box={0,0,100,100};right.box={40,0,140,100};
 auto pair=boxes.update({left,right},1000000000LL,false);
 const auto left_id=pair[0].id,right_id=pair[1].id;
 assert(left_id&&right_id&&left_id!=right_id);
 for(int i=1;i<=100;++i){
   pair=boxes.update(i%2?std::vector<DisplayBoxSample>{right,left}:std::vector<DisplayBoxSample>{left,right},
      1000000000LL+i*33333333LL,false);
   assert(pair[i%2].id==left_id&&pair[1-i%2].id==right_id);
 }
 // Current slot identity must not be inherited from the first semantic
 // sample, even when the display ID and stable category stay the same.
 {
   TowerSemanticDisplay slots_filter;
   int64_t ts=1000000000LL;
   auto seed=full;seed.observed_slot_tracks={11,12,13};
   seed.measured_slot_tracks=seed.observed_slot_tracks;
   const auto first=slots_filter.update({seed},ts).at(0);
   assert(first.value.observed_slot_tracks==seed.observed_slot_tracks);
   auto remap=seed;remap.id=123;remap.observed_slot_tracks={21,22,23};
   remap.measured_slot_tracks=remap.observed_slot_tracks;
   const auto updated=slots_filter.update({remap},ts+=33333333LL).at(0);
   assert(updated.value.id==first.value.id&&updated.current_source_id==remap.id);
   assert(updated.value.observed_slot_tracks==remap.observed_slot_tracks);
   auto cut=remap;cut.type="RT PARTIAL";cut.action="NO_ACT";
   cut.metric_full_observed=false;cut.measured_slot_tracks={};
   cut.observed_slot_tracks={0,22,23};cut.box[3]=130.;
   const auto current=slots_filter.update({cut},ts+=33333333LL).at(0);
   assert(current.value.id==first.value.id&&current.current_source_id==cut.id);
   assert(current.value.observed_slot_tracks==cut.observed_slot_tracks);
   assert(!current.value.metric_full_observed&&towerCurrentAdvisory(current)=="UNKNOWN");
   auto back=slots_filter.update({remap},ts+=33333333LL).at(0);
   assert(back.value.observed_slot_tracks==remap.observed_slot_tracks);
 }
 // The semantic result is independent from current-frame authorization.
 f.reset();auto measured=green;measured.observed_slot_tracks={11,12,13};
 measured.measured_slot_tracks=measured.observed_slot_tracks;
 for(int i=0;i<3;++i)a=step(measured);
 assert(a.semantic_action=="KEEP"&&a.semantic_state=="CURRENT"&&a.semantic_age_ns==0);
 auto dropout=measured;dropout.type="RR PARTIAL";dropout.action="NO_ACT";
 dropout.metric_full_observed=false;dropout.observed_slot_tracks={11,12,0};
 dropout.measured_slot_tracks={};dropout.missing_slot=2;dropout.missing_slot_state="SIZE_UNKNOWN";
 dropout.missing_extent_valid=true;dropout.missing_depth_support=true;
 dropout.box={0,60,100,200};dropout.missing_extent={0,0,100,200};
 a=step(dropout);
 assert(a.semantic_state=="HELD"&&a.semantic_action=="KEEP"&&a.semantic_age_ns>0);
 assert(a.current_veto&&!a.value.metric_full_observed&&towerCurrentAdvisory(a)=="UNKNOWN");
 const auto held_age=a.semantic_age_ns;
 a=step(dropout);assert(a.semantic_age_ns>held_age); // no refresh from history
 auto contradicted=measured;contradicted.action="HALF_TURN";
 a=step(contradicted);assert(a.semantic_state=="UNKNOWN"&&a.semantic_action=="UNKNOWN");
 f.reset();for(int i=0;i<3;++i)a=step(measured);
 auto current_top_conflict=measured;current_top_conflict.action="UNKNOWN";
 current_top_conflict.measured_top_action="HALF_TURN";
 a=step(current_top_conflict);
 assert(a.semantic_state=="UNKNOWN"&&towerCurrentAdvisory(a)=="UNKNOWN");
 assert(a.veto_sources.find("CURRENT_TOP_CONTRADICTS_HISTORY")!=std::string::npos);
 f.reset();for(int i=0;i<3;++i)a=step(measured);
 auto swapped=dropout;swapped.observed_slot_tracks={99,12,0};
 a=step(swapped);assert(a.semantic_state=="UNKNOWN");
 a=step(dropout);assert(a.semantic_state=="UNKNOWN"); // do not resurrect revoked evidence
 f.reset();for(int i=0;i<3;++i)a=step(measured);
 auto empty=dropout;empty.missing_slot_state="EMPTY_CANDIDATE";empty.missing_depth_support=false;
 a=step(empty);assert(a.semantic_state=="UNKNOWN"&&towerCurrentAdvisory(a)=="UNKNOWN");
 f.reset();for(int i=0;i<3;++i)a=step(measured);
 for(int i=0;i<31;++i)a=step(dropout);
 assert(a.semantic_state=="UNKNOWN"&&a.semantic_action=="UNKNOWN"&&a.semantic_age_ns<0);
 f.reset();for(int i=0;i<3;++i)a=step(measured);
 auto no_anchor=dropout;no_anchor.anchor_valid=false;
 a=step(no_anchor);assert(a.semantic_state=="UNKNOWN");
 // Completion uses current acquisition source ID, never the display serial.
 f.reset();auto source=measured;source.id=785;
 for(int i=0;i<3;++i)a=step(source);
 const auto display_id=a.value.id;
 assert(a.current_source_id==785&&display_id!=785&&a.semantic_state=="CURRENT");
 f.invalidateGravityEvidence();
 assert(f.update({},t+=33333333LL).empty());
 source.action="UNKNOWN";a=step(source);
 assert(a.value.id==display_id&&a.current_source_id==785&&a.semantic_state=="UNKNOWN");
 assert(towerCurrentAdvisory(a)=="UNKNOWN");
 // Source ID/namespace changes and a missing TOP are not new towers.
 f.reset();for(int i=0;i<3;++i)a=step(green);
 const auto stable_id=a.value.id;const auto stable_p=a.structure_p;
 auto bases=green;bases.type="RR PARTIAL";bases.action="NO_ACT";
 bases.metric_full_observed=false;bases.box={0,60,100,200};
 for(int i=0;i<120;++i){
   bases.id=(i%2?uint64_t(1)<<63:0)+100+i;
   a=step(bases);assert(a.value.id==stable_id&&a.structure_p==stable_p);
   assert(a.visual_category=="COMPLETE"&&a.current_veto&&towerStructureHistory(a));
 }
 assert(f.update({},t+=33333333LL).empty());
 // Current projected missing slot follows movement, without certifying it.
 f.reset();for(int i=0;i<3;++i)a=step(green);
 auto projected=bases;projected.id=green.id;projected.rigid_box=true;
 projected.missing_slot=2;projected.missing_slot_state="SIZE_UNKNOWN";
 projected.missing_extent_valid=true;projected.missing_depth_support=true;
 for(int i=0;i<60;++i){
   projected.box={double(i),60.,100.+i,200.};
   projected.missing_extent={double(i),0.,100.+i,200.};
   a=step(projected);
   assert(a.value.projected_history&&a.value.box==projected.missing_extent);
   assert(towerStructureHistory(a)&&!a.value.metric_full_observed&&towerCurrentAdvisory(a)=="UNKNOWN");
 }
 // Probe dropout after the full measurement expires must not make the
 // current projected extent jump, but it MUST revoke green and action.
 auto unsupported=projected;unsupported.missing_depth_support=false;
 a=step(unsupported);
 assert(a.value.projected_unconfirmed&&!a.value.projected_history);
 assert(a.value.box==unsupported.missing_extent&&a.visual_category=="PENDING");
 assert(!a.value.metric_full_observed&&towerCurrentAdvisory(a)=="UNKNOWN");
 a=step(projected);
 assert(a.value.projected_history&&!a.value.projected_unconfirmed&&a.value.box==projected.missing_extent);
 auto empty_slot_fixture=projected;empty_slot_fixture.missing_slot_state="EMPTY_CANDIDATE";
 empty_slot_fixture.missing_depth_support=false;
 a=step(empty_slot_fixture);assert(!a.value.projected_history&&!a.value.projected_unconfirmed&&a.visual_category!="COMPLETE"&&towerCurrentAdvisory(a)=="UNKNOWN");
 assert(a.value.missing_slot_state=="EMPTY_CANDIDATE");
 a=step(empty_slot_fixture);assert(a.value.missing_slot_state=="EMPTY_CANDIDATE");
 a=step(empty_slot_fixture);assert(a.value.missing_slot_state=="CONFIRMED_EMPTY");
 for(int i=0;i<8;++i)a=step(empty_slot_fixture);
 assert(a.value.type=="RR WRONG");
 f.reset();a=step(projected);assert(!a.value.projected_history&&a.value.box==projected.box);
 // Full physical evidence establishes history even while the category is
 // still PARTIAL. The next partial may project, but cannot advise a flip.
 f.reset();auto history_seed=projected;history_seed.missing_extent_valid=false;
 a=step(history_seed);
 auto first_measured=green;first_measured.rigid_box=true;
 first_measured.box={59.,0.,159.,200.};
 a=step(first_measured);
 a=step(projected);
 assert(a.value.projected_history&&towerStructureHistory(a)&&towerCurrentAdvisory(a)=="UNKNOWN");
 // One current base with an exact historical slot ID can bridge a short
 // chain dropout, but no stale pixels, fresh measurement, or current action.
 f.reset();auto slot_seed=green;slot_seed.measured_slot_tracks={11,12,13};
 for(int i=0;i<3;++i)a=step(slot_seed);
 const auto slot_history_id=a.value.id;
 TowerSingleSlotCandidate base_hint{12,1,'R',{2.,0.,102.,200.},{.005,0.,.8}};
 auto bridge=f.update({},t+=33333333LL,{base_hint});
 assert(bridge.size()==1&&bridge[0].value.id==slot_history_id);
 assert(bridge[0].value.box==base_hint.box&&bridge[0].value.single_slot_history);
 assert((bridge[0].value.observed_slot_tracks==std::array<uint64_t,3>{0,12,0}));
 assert((bridge[0].value.measured_slot_tracks==std::array<uint64_t,3>{}));
 assert(bridge[0].held&&towerStructureHistory(bridge[0])&&towerCurrentAdvisory(bridge[0])=="UNKNOWN");
 assert(f.update({},t+=33333333LL,{}).empty());
 auto bad_hint=base_hint;bad_hint.track=99;
 assert(f.update({},t+=33333333LL,{bad_hint}).empty());
 bad_hint=base_hint;bad_hint.color='B';
 assert(f.update({},t+=33333333LL,{bad_hint}).empty());
 bad_hint=base_hint;bad_hint.middle[0]=.3;
 assert(f.update({},t+=33333333LL,{bad_hint}).empty());
 assert(f.update({},t+=33333333LL,{base_hint,base_hint}).empty());
 assert(f.update({},t+=300000000LL,{base_hint}).empty());
 // Separate tower must not inherit direction from a previous identity.
 f.reset();for(int i=0;i<3;++i)step(full);
 auto other=full;other.id=8;other.anchor[0]=.3;other.box={300,0,400,200};
 a=step(other);assert(a.value.action=="UNKNOWN"||a.held);
 // Two overlapping boxes, different layer IDs and a plausible horizontal
 // 350mm displacement must never share the full tower's posterior.
 {
   TowerSemanticDisplay multi;
   int64_t ts=4000000000LL;
   auto left=full;left.id=101;left.type="STANDARD RRT";left.action="KEEP";
   left.observed_slot_tracks={11,12,13};left.measured_slot_tracks=left.observed_slot_tracks;
   auto right=left;right.id=201;right.type="STANDARD BBT";right.action="HALF_TURN";
   right.anchor[0]+=.35;right.box={35,0,135,200};
   right.observed_slot_tracks={21,22,23};right.measured_slot_tracks=right.observed_slot_tracks;
   uint64_t li=0,ri=0;
   for(int i=0;i<8;++i){
     auto pair=multi.update(i%2?std::vector<TowerDisplaySample>{right,left}:std::vector<TowerDisplaySample>{left,right},ts+=33333333LL);
     assert(pair.size()==2);
     if(i==0){li=pair[0].value.id;ri=pair[1].value.id;}
     assert(pair[i%2].value.id==li&&pair[1-i%2].value.id==ri&&li!=ri);
     if(i>=2){assert(towerCurrentAdvisory(pair[i%2])=="KEEP");assert(towerCurrentAdvisory(pair[1-i%2])=="HALF_TURN");}
   }
   // Alternating TOP track IDs and color votes must not mint tower IDs
   // when both independently measured bases still agree.
   for(int i=0;i<12;++i){
     auto flicker=left;flicker.observed_slot_tracks[2]=i%2?13:113;
     flicker.measured_slot_tracks=flicker.observed_slot_tracks;
     flicker.action=i%2?"KEEP":"HALF_TURN";flicker.measured_top_action=flicker.action;
     const auto p=multi.update({right,flicker},ts+=33333333LL);
     assert(p.size()==2&&p[0].value.id==ri&&p[1].value.id==li);
     assert(p[1].base_identity_reused&&p[1].top_action_visual=="KEEP");
     if(i%2==0)assert(towerCurrentAdvisory(p[1])=="UNKNOWN"&&!p[1].top_action_current);
   }
   for(int i=0;i<8;++i){
     const auto p=multi.update({left,right},ts+=33333333LL);
     assert(p[0].value.id==li&&p[1].value.id==ri);
   }
   auto half=right;half.id=202;half.type="BB PARTIAL";half.action="NO_ACT";
   half.metric_full_observed=false;half.measured_slot_tracks={};half.observed_slot_tracks={21,22,0};
   half.box={35,60,135,200};
   auto pair=multi.update({half,left},ts+=33333333LL);
   assert(pair.size()==2&&pair[0].value.id==ri&&pair[1].value.id==li);
   assert(towerCurrentAdvisory(pair[0])=="UNKNOWN"&&towerCurrentAdvisory(pair[1])=="KEEP");
   // Simulate a new physical stack occupying the same box/anchor and even
   // the same upstream source ID. Disjoint layer evidence must start fresh.
   auto replacement=right;replacement.observed_slot_tracks={31,32,33};
   replacement.measured_slot_tracks=replacement.observed_slot_tracks;
   pair=multi.update({left,replacement},ts+=33333333LL);
   assert(pair.size()==2&&pair[0].value.id==li&&pair[1].value.id!=ri);
   assert(towerCurrentAdvisory(pair[1])=="UNKNOWN");
   // Conflicting ownership cannot create two complete stacks.
   replacement.observed_slot_tracks[0]=11;
   assert(multi.update({left,replacement},ts+=33333333LL).empty());
 }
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
 // Actual measured full -> clipped lower layer. Keep the confirmed
 // sequence and hue, but render only current projected pixels and no action.
 f.reset();green.rigid_box=true;
 for(int i=0;i<3;++i)a=step(green);
 const auto crop_id=a.value.id;
 auto crop=partial;crop.bottom_out_of_frame=true;crop.rigid_box=true;
 crop.cropped_extent_valid=true;crop.cropped_extent={5,0,105,200};
 for(int i=0;i<240;++i){
   crop.box={double(i%10),0.,100.+i%10,130.};
   crop.cropped_extent={double(i%10),0.,100.+i%10,200.};
   a=step(crop);
   assert(a.value.id==crop_id&&a.value.remembered_full&&a.value.type=="STANDARD RRT");
   assert(a.visual_category=="COMPLETE"&&a.current_veto&&a.value.action=="NO_ACT");
   assert(a.value.box==crop.cropped_extent);
 }
 assert(f.update({},t+=33333333LL).empty());
 a=step(crop);assert(a.value.id==crop_id&&a.value.remembered_full);
 const auto posterior_before=a.structure_p;
 for(int i=0;i<1000;++i){
   a=step(crop);
   assert(a.value.id==crop_id&&a.value.remembered_full&&a.visual_category=="COMPLETE");
   assert(a.current_veto&&a.value.action=="NO_ACT"&&a.structure_p==posterior_before);
 }
 f.reset();a=step(crop);assert(!a.value.remembered_full&&a.value.type=="RT PARTIAL");
 f.reset();for(int i=0;i<3;++i)a=step(green);
 auto blue_crop=crop;blue_crop.type="BT PARTIAL";a=step(blue_crop);
 assert(!a.value.remembered_full&&a.value.action=="NO_ACT");
 // A new WRONG is distinct from missing evidence from its first sample.
 f.reset();a=step(wrong);assert(a.value.type=="RT WRONG"&&a.value.action=="NO_ACT");
 f.reset();a=step(partial);assert(towerDisplayCategory(a.value.type,a.value.action,false,a.confirming)=="PENDING");
 // B131: moving camera, both upstream layer IDs change, but the
 // independently measured pair reappears at the same radial range.
 {
   TowerSemanticDisplay tracker;
   std::vector<TowerImageLayer> masks;
   TowerDisplaySample a{105,{880,224,1016,474},"BB PARTIAL","NO_ACT",true};
   a.anchor_valid=true;a.anchor={.991,-.262,1.961};a.observed_slot_tracks={107,105,0};
   auto b=a;b.id=114;b.box={827,194,960,432};b.anchor={.831,-.382,2.027};
   b.observed_slot_tracks={111,114,0};
   const auto start=[&](){
     tracker.reset();masks.clear();
     return tracker.update({a},1000000000LL,{},&masks).at(0).value.id;
   };
   const auto id=start();
   assert(tracker.update({},1067000000LL,{},&masks).empty());
   const auto r=tracker.update({b},1133000000LL,{},&masks).at(0);
   assert(r.value.id==id&&r.current_source_id==114&&r.value.observed_slot_tracks==b.observed_slot_tracks);
   assert(!r.held&&!r.value.remembered_full&&r.current_veto);
   const auto prior=start();
   for(int i=1;i<=5;++i){
     masks={{1,{880.-i*26,224,1016.-i*26,349}}};
     assert(tracker.update({},1000000000LL+i*33333333LL,{},&masks).empty());
   }
   auto moved=b;moved.box={730,224,866,474};moved.anchor={.51,-.262,2.137};
   assert(tracker.update({moved},1200000000LL,{},&masks).at(0).value.id==prior);
   // A second blue stack at the same image height must not poison the
   // first stack's identity while its two measured layers are reacquired.
   const auto beside=start();
   masks={{1,{875,224,1011,349}},{1,{350,224,486,349}}};
   assert(tracker.update({},1067000000LL,{},&masks).empty());
   masks.clear();
   assert(tracker.update({b},1133000000LL,{},&masks).at(0).value.id==beside);
   const auto expired=start();
   assert(tracker.update({b},1850000000LL,{},&masks).at(0).value.id!=expired);
   const auto changed=start();auto other=b;other.anchor[2]+=.40;
   assert(tracker.update({other},1133000000LL,{},&masks).at(0).value.id!=changed);
   const auto ambiguous=start();
   masks={{1,{850,224,986,349}},{1,{912,224,1048,349}}};
   assert(tracker.update({},1067000000LL,{},&masks).empty());
   assert(tracker.update({b},1133000000LL,{},&masks).at(0).value.id!=ambiguous);
   const auto multiple=start();
   other=b;other.id=400;other.observed_slot_tracks={399,400,0};
   other.box={560,194,694,432};other.anchor[0]=-.4;
   auto pair=tracker.update({b,other},1133000000LL,{},&masks);
   assert(pair.size()==2&&pair[0].value.id==multiple&&
     pair[1].value.id!=multiple&&pair[0].value.id!=pair[1].value.id);
 }

  // B131: independently reconnect multiple partial towers after a pan.
  // Each old tower must claim exactly one current observation and vice versa.
  {
    TowerSemanticDisplay tracker;
    std::vector<TowerImageLayer> masks;
    int64_t ts=6000000000LL;
    TowerDisplaySample left{105,{880,224,1016,474},"BB PARTIAL","NO_ACT",true};
    left.anchor_valid=true;left.anchor={.991,-.262,1.961};left.observed_slot_tracks={107,105,0};
    TowerDisplaySample right{205,{380,224,516,474},"RR PARTIAL","NO_ACT",true};
    right.anchor_valid=true;right.anchor={-.991,-.262,1.961};right.observed_slot_tracks={207,205,0};
    const auto seeded=tracker.update({left,right},ts,{},&masks);
    assert(seeded.size()==2&&seeded[0].value.id!=seeded[1].value.id);
    const auto left_id=seeded[0].value.id,right_id=seeded[1].value.id;
    masks={{1,{854,349,990,474}},{0,{354,349,490,474}}};
    assert(tracker.update({},ts+=66666667LL,{},&masks).empty());
    auto left2=left;left2.id=114;left2.box={827,194,960,432};
    left2.anchor={.831,-.382,2.027};left2.observed_slot_tracks={111,114,0};
    auto right2=right;right2.id=214;right2.box={327,194,460,432};
    right2.anchor={-.831,-.382,2.027};right2.observed_slot_tracks={211,214,0};
    masks={{1,{828,349,964,474}},{0,{328,349,464,474}}};
    const auto recovered=tracker.update({right2,left2},ts+=66666667LL,{},&masks);
    assert(recovered.size()==2);
    assert(recovered[0].value.id==right_id&&recovered[1].value.id==left_id);
    assert(recovered[0].current_source_id==right2.id&&recovered[1].current_source_id==left2.id);
    assert(recovered[0].semantic_state=="UNKNOWN"&&recovered[1].semantic_state=="UNKNOWN");
    assert(!recovered[0].value.remembered_full&&!recovered[1].value.remembered_full);
  }
  // Ambiguous re-identification must not choose an old tower by vector order.
  {
    TowerSemanticDisplay tracker;
    std::vector<TowerImageLayer> masks{{1,{474,349,610,474}}};
    int64_t ts=7000000000LL;
    TowerDisplaySample first{701,{500,224,636,474},"BB PARTIAL","NO_ACT",true};
    first.anchor_valid=true;first.anchor={.2,-.262,2.2};first.observed_slot_tracks={7011,7012,0};
    auto second=first;second.id=801;second.observed_slot_tracks={8011,8012,0};
    const auto seeded=tracker.update({first,second},ts,{},&masks);
    assert(seeded.size()==2&&seeded[0].value.id!=seeded[1].value.id);
    auto current=first;current.id=901;current.observed_slot_tracks={9011,9012,0};
    const auto result=tracker.update({current},ts+=33333333LL,{},&masks);
    assert(result.size()==1);
    assert(result[0].value.id!=seeded[0].value.id&&result[0].value.id!=seeded[1].value.id);
  }

  // A measured two-base tower follows compatible raw masks through long
  // RGB-D/PnP gaps. The hold is display-only and never carries old slot IDs.
  {
    TowerSemanticDisplay tracker;
    int64_t ts=9000000000LL;
    TowerDisplaySample left{901,{100,100,240,360},"BB PARTIAL","NO_ACT",true};
    left.anchor_valid=true;left.anchor={-.35,-.20,1.8};
    left.observed_slot_tracks={910,911,0};left.missing_slot=2;
    left.missing_slot_state="SIZE_UNKNOWN";
    TowerDisplaySample right{902,{500,100,640,360},"RR PARTIAL","NO_ACT",true};
    right.anchor_valid=true;right.anchor={.35,-.20,1.8};
    right.observed_slot_tracks={920,921,0};right.missing_slot=2;
    right.missing_slot_state="SIZE_UNKNOWN";
    std::vector<TowerImageLayer> masks{{2,{90,90,250,370}}};
    const auto seeded=tracker.update({left,right},ts,{},&masks);
    assert(seeded.size()==2);
    const auto left_id=seeded[0].value.id,right_id=seeded[1].value.id;
    auto right_now=right;right_now.box={504,101,644,361};
    const auto gap=tracker.update({right_now},ts+=33333333LL,{},&masks);
    assert(gap.size()==2);
    const auto held=std::find_if(gap.begin(),gap.end(),[](const auto& x){return x.held;});
    assert(held!=gap.end()&&held->value.id==left_id);
    assert(held->current_source_id==0&&!held->value.current&&held->image_supported);
    assert(held->value.missing_slot==2&&held->value.missing_slot_state=="SHORT_DISPLAY_HOLD");
    assert((held->value.observed_slot_tracks==std::array<uint64_t,3>{}));
    assert((held->value.measured_slot_tracks==std::array<uint64_t,3>{}));
    assert(!held->value.metric_full_observed&&!held->value.remembered_full);
    assert(held->visual_category=="PENDING"&&held->current_veto);
    assert(towerCurrentAdvisory(*held)=="UNKNOWN");
    assert(std::any_of(gap.begin(),gap.end(),[&](const auto& x){
      return !x.held&&x.value.id==right_id&&x.current_source_id==right_now.id;
    }));
    // Repeated compatible image-only support bridges a 533ms dropout.
    auto long_gap=tracker.update({right_now},ts+=200000000LL,{},&masks);
    auto long_held=std::find_if(long_gap.begin(),long_gap.end(),[](const auto& x){return x.held;});
    assert(long_held!=long_gap.end()&&long_held->value.id==left_id&&long_held->image_supported);
    long_gap=tracker.update({right_now},ts+=300000000LL,{},&masks);
    long_held=std::find_if(long_gap.begin(),long_gap.end(),[](const auto& x){return x.held;});
    assert(long_held!=long_gap.end()&&long_held->value.id==left_id);
    long_gap=tracker.update({right_now},ts+=150000000LL,{},&masks);
    assert(std::none_of(long_gap.begin(),long_gap.end(),[](const auto& x){return x.held;}));
    auto left_now=left;left_now.id=903;left_now.box={102,100,242,360};
    const auto restored=tracker.update({right_now,left_now},ts+=33333333LL,{},&masks);
    assert(restored.size()==2);
    const auto current_left=std::find_if(restored.begin(),restored.end(),[&](const auto& x){return x.value.id==left_id;});
    assert(current_left!=restored.end()&&!current_left->held&&current_left->current_source_id==left_now.id);
  }
  // A clipped pair can follow a current base mask; its grey outline follows
  // the image translation but expires when image support disappears.
  {
    TowerSemanticDisplay tracker;
    int64_t ts=9500000000LL;
    TowerDisplaySample base{951,{100,100,240,360},"RR PARTIAL","NO_ACT",true};
    base.anchor_valid=true;base.anchor={0.,-.2,1.8};base.observed_slot_tracks={9510,9511,0};
    base.missing_slot=2;base.missing_slot_state="CLIPPED";
    std::vector<TowerImageLayer> masks{{0,{120,240,260,370}}};
    tracker.update({base},ts,{},&masks);
    const auto followed=tracker.update({},ts+=150000000LL,{},&masks);
    assert(followed.size()==1&&followed[0].held&&followed[0].image_supported);
    assert(std::abs(followed[0].value.box[0]-120.)<1.);
    assert(std::abs(followed[0].value.box[1]-110.)<1.);
    const auto expired=tracker.update({},ts+=350000000LL);
    assert(expired.empty());
  }
  // A current overlapping/contradictory observation must suppress the old
  // grey outline; without current image support the 120ms fallback still expires.
  {
    TowerSemanticDisplay tracker;
    int64_t ts=10000000000LL;
    TowerDisplaySample base{1001,{100,100,240,360},"RR PARTIAL","NO_ACT",true};
    base.anchor_valid=true;base.anchor={0.,-.2,1.8};base.observed_slot_tracks={1010,1011,0};
    base.missing_slot=2;base.missing_slot_state="SIZE_UNKNOWN";
    auto other=base;other.id=1002;other.box={500,100,640,360};
    other.anchor={.5,-.2,1.8};other.observed_slot_tracks={1020,1021,0};
    tracker.update({base,other},ts);
    auto changed=base;changed.id=1003;changed.box={104,100,244,360};
    changed.anchor={.005,-.2,1.8};changed.observed_slot_tracks={1030,1031,0};
    const auto current=tracker.update({changed,other},ts+=33333333LL);
    assert(std::none_of(current.begin(),current.end(),[](const auto& x){return x.held;}));
    tracker.reset();ts+=100000000LL;
    tracker.update({base},ts);
    const auto expired=tracker.update({},ts+=133333334LL);
    assert(expired.empty());
  }
  {
    TowerSemanticDisplay tracker;
    const int64_t now=12000000000LL;
    TowerDisplaySample regular{101,{100,100,240,360},"BB PARTIAL","NO_ACT",true};
    regular.anchor_valid=true;regular.anchor={.0,-.2,1.8};
    regular.observed_slot_tracks={110,111,0};
    regular.missing_slot=2;regular.missing_slot_state="SIZE_UNKNOWN";
    auto other=regular;
    other.id=102;other.type="RB PARTIAL";other.box={500,100,640,360};
    other.anchor={.7,-.2,1.8};other.observed_slot_tracks={120,121,0};
    const std::vector<TowerImageLayer> raw;
    auto shown=tracker.update({regular,other},now,{},&raw,false);
    assert(shown.size()==2);
    const auto id=shown[0].value.id;
    const std::array<std::array<double,4>,2> masks{{{101,230,241,360},{101,100,241,230}}};
    std::vector<TowerDisplaySample> input{other};
    assert(appendCurrentRgbdPair(input,masks,{{1,1}},{{.009,-.2,1.8}}));
    assert(!appendCurrentRgbdPair(input,masks,{{1,1}},{{.009,-.2,1.8}}));
    shown=tracker.update(input,now+33333333LL,{},&raw,false);
    assert(shown.size()==2);
    auto current=std::find_if(shown.begin(),shown.end(),[&](const auto& r){return r.value.id==id;});
    assert(current!=shown.end()&&current->value.current&&!current->held);
    assert(current->current_source_id==UINT64_MAX&&!current->value.metric_full_observed);
    for(auto slot:current->value.observed_slot_tracks)assert(slot==0);
    assert(towerCurrentAdvisory(*current)=="UNKNOWN");
    shown=tracker.update({other},now+66666666LL,{},&raw,false);
    assert(std::none_of(shown.begin(),shown.end(),[](const auto& r){return r.held;}));
    regular.id=103;regular.observed_slot_tracks={130,131,0};
    shown=tracker.update({regular,other},now+100000000LL,{},&raw,false);
    assert(shown.size()==2&&shown[0].value.id==id&&shown[0].value.current);
    const auto other_id=shown[1].value.id;
    const std::array<std::array<double,4>,2> other_masks{{{500,230,640,360},{500,100,640,230}}};
    input.clear();
    assert(appendCurrentRgbdPair(input,other_masks,{{0,1}},other.anchor));
    assert(appendCurrentRgbdPair(input,masks,{{1,1}},regular.anchor));
    assert(input[0].id!=input[1].id);
    shown=tracker.update(input,now+133333333LL,{},&raw,false);
    assert(shown.size()==2&&shown[0].value.id==other_id&&shown[1].value.id==id);
  }
 // A verified pair must merge into the already-created same-tower partial
 // chain. It must not be discarded as an overlapping duplicate or mint a
 // second semantic identity.
 {
   const std::array<std::array<double,4>,2> pair_boxes{{{101,230,241,360},{101,100,241,230}}};
   TowerDisplaySample owner{77,{95,95,250,370},"PENDING BBT","UNKNOWN",true};
   owner.anchor_valid=true;owner.anchor={.009,-.2,1.8};
   owner.observed_slot_tracks={11,12,13};
   std::vector<TowerDisplaySample> input{owner};
   uint64_t source=0;
   const auto result=appendOrMergeCurrentRgbdPair(input,pair_boxes,{{1,1}},{{.009,-.2,1.8}},&source);
   assert(result==CurrentRgbdPairAppendResult::Merged&&source==77&&input.size()==1);
   const auto& merged=input.front();
   assert(merged.id==77&&merged.current_rgbd_pair&&merged.type=="BB PARTIAL");
   assert((merged.box==std::array<double,4>{{101,100,241,360}}));
   assert(merged.anchor_valid&&merged.anchor[0]==.009&&merged.anchor[1]==-.2&&merged.anchor[2]==1.8);
   assert(merged.missing_slot==2&&merged.missing_slot_state=="SIZE_UNKNOWN");
   assert(merged.observed_slot_tracks[0]==11&&merged.observed_slot_tracks[1]==12&&merged.observed_slot_tracks[2]==0);
   assert(!merged.metric_full_observed&&!merged.partial_supported&&merged.action=="NO_ACT");
   assert(merged.raw_veto_sources.find("TWO_CURRENT_RGBD_BASES")!=std::string::npos);
   auto overlapping_owner=owner;overlapping_owner.id=78;
   input.push_back(overlapping_owner);
   assert(appendOrMergeCurrentRgbdPair(input,pair_boxes,{{1,1}},{{.015,-.2,1.8}},&source)==CurrentRgbdPairAppendResult::Rejected);
   assert(source==0&&input.size()==2&&input[0].id==77&&input[0].anchor[0]==.009);
   assert(input[1].id==78&&!input[1].current_rgbd_pair);
   auto wrong_anchor=owner;wrong_anchor.anchor[0]+=.35;
   input={wrong_anchor};
   assert(appendOrMergeCurrentRgbdPair(input,pair_boxes,{{1,1}},{{.009,-.2,1.8}},&source)==CurrentRgbdPairAppendResult::Rejected);
   auto wrong_color=owner;wrong_color.type="PENDING RRT";
   input={wrong_color};
   assert(appendOrMergeCurrentRgbdPair(input,pair_boxes,{{1,1}},{{.009,-.2,1.8}},&source)==CurrentRgbdPairAppendResult::Rejected);
   auto one_layer=owner;one_layer.box={95,95,250,230};
   input={one_layer};
   assert(appendOrMergeCurrentRgbdPair(input,pair_boxes,{{1,1}},{{.009,-.2,1.8}},&source)==CurrentRgbdPairAppendResult::Rejected);
   auto full=owner;full.metric_full_observed=true;
   input={full};
   assert(appendOrMergeCurrentRgbdPair(input,pair_boxes,{{1,1}},{{.009,-.2,1.8}},&source)==CurrentRgbdPairAppendResult::Rejected);
 }
 // Current two-base measurements may recover an ID after geometry expires.
 {
   TowerSemanticDisplay tracker;
   const std::vector<TowerImageLayer> masks;
   TowerDisplaySample a{101,{100,100,240,360},"BB PARTIAL","NO_ACT",true};
   a.anchor_valid=true;a.anchor={0.,0.,2.5};a.observed_slot_tracks={1,2,0};
   const int64_t start=10000000000LL;
   auto seed=[&](){tracker.reset();return tracker.update({a},start,{},&masks,false).at(0).value.id;};
   const auto id=seed();
   assert(tracker.update({},start+1200000000LL,{},&masks,false).empty());
   auto b=a;b.id=202;b.observed_slot_tracks={3,4,0};b.anchor[0]=.10;
   auto found=tracker.update({b},start+1300000000LL,{},&masks,false).at(0);
   assert(found.value.id==id&&found.value.current&&!found.held);
   assert(std::string(found.identity_recovery)=="DORMANT_RGBD_ID");
   assert(found.value.observed_slot_tracks==b.observed_slot_tracks);
   assert(found.semantic_state=="UNKNOWN"&&found.semantic_action=="UNKNOWN");
   assert(!found.value.remembered_full&&!found.value.projected_history);
   const auto old=seed();
   auto deep=b;deep.anchor[2]+=.2;
   assert(tracker.update({deep},start+1300000000LL,{},&masks,false).at(0).value.id!=old);
   const auto expired=seed();
   assert(tracker.update({b},start+5100000000LL,{},&masks,false).at(0).value.id!=expired);
   const auto ambiguous=seed();
   auto second=b;second.id=303;second.observed_slot_tracks={5,6,0};
   second.box={104,100,244,360};second.anchor[0]=.11;
   auto candidates=tracker.update({b,second},start+1300000000LL,{},&masks,false);
   assert(candidates.size()==2&&candidates[0].value.id!=ambiguous&&candidates[1].value.id!=ambiguous);
   const auto partial=seed();
   b.observed_slot_tracks={3,0,0};
   assert(tracker.update({b},start+1300000000LL,{},&masks,false).at(0).value.id!=partial);
 }
 std::cout<<"PASS tower hysteresis, image-followed partial hold, ambiguity, history and wrong/partial separation\n";
}

