#include <nvwa_common/b132_shared_crop.hpp>
#include <nvwa_common/b132_pair_material.hpp>
#include <nvwa_common/b132_pose_partner.hpp>
#include <nvwa_common/b132_occlusion_seam.hpp>
#include <nvwa_common/b132_slot_top.hpp>
#include <nvwa_common/tower_team_preview.hpp>
#include <nvwa_common/b132_card_stability.hpp>
#include <nvwa_common/b132_observed_preview.hpp>
#include <nvwa_common/b132_native_crop.hpp>
#include <nvwa_common/b132_pair_depth.hpp>
#include <cassert>
#include <iostream>
#include <limits>
using namespace nvwa;
using namespace nvwa::b132;
static ObservedLayer layer(int index,double x,double y,int color=1,double score=.9){
 return {index,color,0,{x,y,x+90,y+90},score,2.5,.95,.99,250,false};
}
static void testNativeCrop(){
 constexpr int width=1280,height=720;
 // Native Seg bounds from frame 614 of the 2026-12-19 13:31 session.
 const PoseBox upper{529.26f,340.24f,651.07f,434.64f,.96f,0};
 const PoseBox lower{528.93f,426.09f,649.63f,528.13f,.95f,0};
 const zoom128::Tile baseline{398,242,384,384};
 const auto tile=tightNativeCrop(upper,&lower,0.,width,height,baseline);
 assert(tile&&tile->w==tile->h&&tile->w<baseline.w);
 assert(upper.y1>=tile->y+5&&lower.y2<=tile->y+tile->h-5);
 assert(lower.x1>=tile->x+5&&upper.x2<=tile->x+tile->w-5);
 const auto orphan=tightNativeCrop(lower,nullptr,100.,width,height,baseline);
 assert(orphan&&orphan->y<=lower.y1-100&&orphan->y+orphan->h>=lower.y2+100);
 auto edge=upper;edge.x1=0.;edge.x2=120.;
 assert(!tightNativeCrop(edge,nullptr,0.,width,height,baseline));
 assert(!tightNativeCrop(upper,&lower,0.,width,height,*tile));

 SegInstance local;
 local.box=lower;
 local.box.x1-=tile->x;local.box.x2-=tile->x;
 local.box.y1-=tile->y;local.box.y2-=tile->y;
 local.mask.resize(size_t(tile->w)*tile->h);
 for(int y=433;y<518;++y)for(int x=535;x<641;++x)
   local.mask[size_t(y-tile->y)*tile->w+(x-tile->x)]=1;
 assert(zoom128::liftMask(local,*tile,width,height));
 assert(std::abs(local.box.x1-lower.x1)<.01&&std::abs(local.box.y2-lower.y2)<.01);
 assert(local.mask[size_t(455)*width+560]==1&&local.mask[size_t(432)*width+560]==0);
 auto other_surface=local;
 std::fill(other_surface.mask.begin(),other_surface.mask.end(),0);
 for(int y=433;y<518;++y)for(int x=598;x<641;++x)
   other_surface.mask[size_t(y)*width+x]=1;
 auto sample=[](int x,int){return x<598?2.50:2.70;};
 assert(cropDepthAgrees(local,local,width,height,632.,sample));
 assert(!cropDepthAgrees(local,other_surface,width,height,632.,sample));
 assert(!cropDepthAgrees(local,local,width,height,632.,[](int,int){return 0.;}));
 std::cout<<"PASS native crop A/B (frame 614 bounds): "<<baseline.w<<" -> "<<tile->w
   <<" px, native mask round trip and aligned depth checks\n";
}

static void testPairTopPreview(){
 // Native capture 372. The current two-base fit was accepted even though
 // the stand-alone bottom CAD was rejected.
 const std::array<std::array<double,4>,2> bases{{
   {429.60,419.0,547.80,516.90},{433.66,337.40,539.0,427.83}}};
 const PoseBox top{469.31f,289.37f,530.61f,341.93f,.96f,2};
 assert(topAboveBase(top,bases[1]));
 assert(!topAboveBase(top,bases[0]));
 auto background=top;
 background.x1+=150.;background.x2+=150.;
 assert(!topAboveBase(background,bases[1]));
 std::vector<TowerDisplaySample> input;
 assert(appendCurrentRgbdPair(input,bases,{{0,0}},{{0.,0.,2.7}}));
 const auto pair=input.front();
 assert(!showCurrentPairTop(input.front(),PairTopEvidence::None));
 assert(input.front().type=="RR PARTIAL");
 auto candidate=pair;
 assert(showCurrentPairTop(candidate,PairTopEvidence::ModelProposal));
 assert(candidate.type=="RRT PARTIAL"&&candidate.missing_slot==2);
 assert(candidate.missing_slot_state=="TOP_DETECTED_UNVERIFIED");
 auto contact=pair;
 assert(showCurrentPairTop(contact,PairTopEvidence::MeasuredContact));
 assert(contact.type=="RRT PARTIAL"&&contact.missing_slot==-1);
 assert(contact.missing_slot_state=="TOP_CONTACT_SUPPORTED");
 for(const auto& s:{candidate,contact}){
   assert(s.id==pair.id&&s.box==pair.box&&!s.metric_full_observed&&s.action=="NO_ACT");
   assert((s.observed_slot_tracks==std::array<uint64_t,3>{}));
 }
 auto stale=pair;stale.current=false;
 assert(!showCurrentPairTop(stale,PairTopEvidence::MeasuredContact));
}
static void testStaticPairDepth(){
 TrackReferencePose reference;reference.valid=true;
 assert(pairDepthCameraStationary(reference,reference));
 auto moving=reference;
 moving.translation[0]=.020;
 assert(!pairDepthCameraStationary(moving,reference));
 moving=reference;
 const double angle=.01;
 moving.rotation={std::cos(angle),0,std::sin(angle),0,1,0,-std::sin(angle),0,std::cos(angle)};
 assert(!pairDepthCameraStationary(moving,reference));
 auto unknown=reference;unknown.valid=false;
 assert(!pairDepthCameraStationary(reference,unknown));
 // A fixed world-frame offset has no effect on relative-motion gating.
 reference.translation={10.,-3.,1.};
 assert(pairDepthCameraStationary(reference,reference));
 const int width=180,height=180;
 std::array<SegInstance,2> pair;
 for(int k=0;k<2;++k){
   auto& seg=pair[k];
   seg.box={30.f,float(80-50*k),100.f,float(130-50*k),.9f,0};
   seg.mask.resize(width*height);
   for(int y=int(seg.box.y1);y<int(seg.box.y2);++y)
     for(int x=int(seg.box.x1);x<int(seg.box.x2);++x)
       seg.mask[y*width+x]=1;
 }
 auto changed=pair;
 assert(sameStaticPairMasks(pair,changed,width,height));
 // A modest boundary/interior change is allowed; the common interior is
 // still checked per pixel by the temporal depth callback.
 for(int y=90;y<110;++y)for(int x=60;x<80;++x)changed[0].mask[y*width+x]=0;
 assert(sameStaticPairMasks(pair,changed,width,height));
 changed=pair;
 for(int y=80;y<120;++y)for(int x=50;x<90;++x)changed[0].mask[y*width+x]=0;
 assert(!sameStaticPairMasks(pair,changed,width,height));
 changed=pair;
 changed[1].box.class_id=1;
 assert(!sameStaticPairMasks(pair,changed,width,height));
 assert(consecutivePairDepthFrames(1100000000,1066666667,1033333333));
 assert(!consecutivePairDepthFrames(1100000000,1020000000,1010000000));
 assert(!consecutivePairDepthFrames(1100000000,1100000000,1060000000));
 assert(staticPairDepthMedian(2.55,2.50,2.51)==2.51);
 assert(staticPairDepthMedian(0.,2.50,2.51)==0.);
 assert(staticPairDepthMedian(2.3,2.50,2.51)==2.3);
 assert(staticPairDepthMedian(2.6,2.50,2.51)==2.6);
}
static void testReferenceRecovery(const std::vector<PairObservation>& pairs){
 const int64_t t=1000000000LL;
 const auto frame=[](ObservationTracker& tracker,int64_t time,const std::vector<PairObservation>& input){
   std::vector<TowerDisplaySample> samples;
   return observedTowerPreview({},samples,input,tracker,time);
 };
 ObservationTracker start;
 assert(frame(start,t,pairs).empty());
 const auto seen=frame(start,t+33000000,pairs);
 assert(seen.size()==3);
 auto live=start;
 const auto now=t+66000000;
 live.resetReference(now);
 assert(live.recoverBottom({}, {pairs[0].layer[1]},1280,720,[](int,int){return 1.;},now).empty());
 auto shuffled=pairs;
 std::reverse(shuffled.begin(),shuffled.end());
 for(auto& p:shuffled){
   for(auto& l:p.layer){l.box[0]+=8.;l.box[2]+=8.;}
   p.box=joined(p.layer[0].box,p.layer[1].box);
 }
 const auto back=frame(live,now,shuffled);
 CardDisplayStability cards;
 assert(back.size()==3&&cards.update(back,now).size()==3);
 for(size_t i=0;i<back.size();++i){
   assert(back[i].value.id==seen[i].value.id&&back[i].value.box[0]==pairs[i].box[0]+8.);
   assert(std::string(back[i].identity_recovery)=="CURRENT_REACQUIRED_PAIR");
   assert(!back[i].held&&!back[i].value.anchor_valid&&!back[i].value.metric_full_observed);
   assert(back[i].value.action=="NO_ACT"&&back[i].current_veto);
 }
 auto refuse=[&](const std::vector<PairObservation>& input,int64_t when){
   auto tracker=start;tracker.resetReference(when);
   assert(frame(tracker,when,input).empty());
 };
 auto p=pairs.front();
 // Rapid pan: both layers move beyond the original IoU gate. Image motion
 // is valid only for the exact acquisition pair and cannot emit a prediction.
 auto shifted_pair=p;
 for(auto& l:shifted_pair.layer){l.box[0]+=96;l.box[2]+=96;}
 shifted_pair.box=joined(shifted_pair.layer[0].box,shifted_pair.layer[1].box);
 const PairMotion pan{t+33000000,now,{1.,0.,96.,0.,1.,0.}};
 const auto moved=[&](const std::vector<PairObservation>& input,const PairMotion& warp,bool restart){
   auto tracker=start;
   if(restart)tracker.resetReference(now);
   std::vector<TowerDisplaySample> samples;
   return observedTowerPreview({},samples,input,tracker,now,{},1280,720,{},{},{},warp);
 };
 for(bool reset:{false,true}){
   auto matched=moved({shifted_pair},pan,reset);
   assert(matched.size()==1&&matched[0].value.id==seen[0].value.id);
   assert(matched[0].value.box==shifted_pair.box&&matched[0].value.action=="NO_ACT");
   assert(std::string(matched[0].identity_recovery)=="CURRENT_MOTION_PAIR");
   assert(moved({},pan,reset).empty());
   assert(moved({shifted_pair},PairMotion{},reset).empty());
   auto stale=pan;stale.from-=1;
   assert(moved({shifted_pair},stale,reset).empty());
   auto partial=shifted_pair;partial.layer[1].box=p.layer[1].box;
   assert(moved({partial},pan,reset).empty());
   auto farther=shifted_pair;farther.layer[0].depth+=.4;
   assert(moved({farther},pan,reset).empty());
   assert(moved({shifted_pair,shifted_pair},pan,reset).empty());
 }
 refuse({},now);refuse({p,p},now);refuse({p},t+200000000);
 auto bad=p;bad.layer[0].box[0]+=50;bad.layer[0].box[2]+=50;refuse({bad},now);
 bad=p;bad.layer[1].depth+=.25;refuse({bad},now);
 bad=p;bad.depth_unavailable=true;refuse({bad},now);
 bad=p;bad.bottom_occluded=true;refuse({bad},now);
 bad=p;bad.score=.49;refuse({bad},now);
 bad=p;bad.code="RR";bad.layer[0].color=bad.layer[1].color=0;refuse({bad},now);
 ObservationTracker uncertain;
 frame(uncertain,t,{p,p});frame(uncertain,t+33000000,{p,p});
 uncertain.resetReference(now);
 assert(frame(uncertain,now,{p}).empty());
 // A blank first observation cannot be bridged by old weak candidates.
 auto gap=start;gap.resetReference(now);assert(frame(gap,now,{}).empty());
 assert(frame(gap,now+33000000,pairs).empty());
 auto hard=start;hard.reset();assert(frame(hard,now,pairs).empty());
 std::cout<<"PASS VO reset: unique two-layer matches, depth/color/age/ambiguity veto and no stale votes\n";
}

static void testOcclusionAndMaskChoice(){
 constexpr int w=400,h=400;
 const auto make=[](int y0,int y1){
   SegInstance m;
   m.box={100.f,float(y0),190.f,float(y1),.95f,0};
   m.mask.resize(size_t(w)*h);
   for(int y=y0;y<y1;++y)for(int x=100;x<190;++x)m.mask[y*w+x]=1;
   return m;
 };
 const auto low=make(190,255),hi=make(100,190);
 auto crop=make(184,256);crop.box.score=.82f;
 const auto depth=[](int,int y){return y>=255?2.0:2.5;};
 assert(preferNativePair(low,hi,crop,hi,w,h,640.,depth));
 assert(retryNativeStructure(true,"PAIR_UNKNOWN_STRUCTURE"));
 assert(!retryNativeStructure(false,"PAIR_UNKNOWN_STRUCTURE"));
 assert(!retryNativeStructure(true,"PAIR_SINGLE"));
 assert(!retryNativeStructure(true,"PAIR_LAYER_MATERIAL"));
 auto clipped=crop;clipped.mask.clear();
 assert(!preferNativePair(low,hi,clipped,hi,w,h,640.,depth));
 auto wrong=crop;wrong.box.class_id=1;
 assert(!preferNativePair(low,hi,wrong,hi,w,h,640.,depth));
 assert(!preferNativePair(low,hi,hi,crop,w,h,640.,depth));
 ObservationAudit audit;
 const auto lo=observeLayer(low,0,0,w,h,640.,depth,audit,true);
 const auto up=observeLayer(hi,1,0,w,h,640.,depth,audit,true);
 assert(lo&&up);
 auto pairs=associateLayers({*lo,*up},640.,audit);assert(pairs.size()==1);
 auto pair=pairs[0];
 const auto rgb=[](int,int y){return std::array<int,3>{y==190?80:160,15,10};};
 const auto flat=[](int,int){return std::array<int,3>{160,15,10};};
 assert(occludedSeam(pair,{low,hi},w,h,640.,depth,rgb));
 assert(!occludedSeam(pair,{low,hi},w,h,640.,depth,flat));
 assert(!occludedSeam(pair,{low,hi},w,h,640.,[](int,int){return 2.5;},rgb));
 assert(!occludedSeam(pair,{low,hi},w,h,640.,[](int,int y){return y>=255?0.:2.5;},rgb));
 assert(!occludedSeam(pair,{low,hi},w,h,640.,[](int x,int y){return y>=255&&x<134?2.0:2.5;},rgb));
 assert(!occludedSeam(pair,{low,hi},w,h,640.,[](int,int y){return y==190?0.:y>=255?2.0:2.5;},rgb));
 assert(!occludedSeam(pair,{clipped,hi},w,h,640.,depth,rgb));
 // A single profile cannot invent a tower. A subsequent current pair and
 // token can be reported, still pending and ineligible for manipulation.
 pair.foreground_seam=true;
 const PoseBox token{117,52,170,100,.95f,2};
 std::vector<TowerDisplaySample> samples;ObservationTracker tracker;CardDisplayStability cards;
 assert(observedTowerPreview({},samples,{pair},tracker,1000000000,{},w,h,depth,{token}).empty());
 auto found=observedTowerPreview({},samples,{pair},tracker,1030000000,{},w,h,depth,{token});
 const auto result=cards.update(found,1030000000);
 assert(result.size()==1&&result[0].value.type=="RRT PARTIAL"&&result[0].current_veto);
 assert(!result[0].value.metric_full_observed&&!result[0].value.anchor_valid&&result[0].value.action=="NO_ACT");
 cards.clearGeometry();
 assert(cards.update({},1060000000).empty());
 const auto unique=[](const PoseBox&){return true;};
 assert(uniqueTopProposal({token,token},up->box,w,h,depth,unique));
 assert(!uniqueTopProposal({token},up->box,w,h,depth,[](const PoseBox&){return false;}));
 assert(!uniqueTopProposal({token},up->box,w,h,[](int,int y){return y<100?1.8:2.5;},unique));
 PoseBox shifted=token;shifted.x1+=25;shifted.x2+=25;
 assert(!uniqueTopProposal({shifted,token},up->box,w,h,depth,unique));
 auto multi=pair;
 for(auto& l:multi.layer){l.box[0]+=40;l.box[2]+=40;}
 multi.box=joined(multi.layer[0].box,multi.layer[1].box);
 assert(topAboveBase(token,multi.layer[1].box));
 ObservationTracker two;
 observedTowerPreview({},samples,{pair,multi},two,1000000000);
 auto disputed=observedTowerPreview({},samples,{pair,multi},two,1030000000,{},w,h,depth,{token});
 assert(disputed.size()==2);
 for(const auto& r:disputed)assert(r.value.type=="RR PARTIAL");
 std::cout<<"PASS current foreground + seam, no shared/depth-conflicting token or false measurement\n";
}

static void testProjectedTop(){
 // Frame 579 dimensions and measured middle. Synthetic flat depth and mask.
 const int w=1280,h=720;
 const auto z=[](int,int y){return y<274?2.86:2.80;};
 auto lo=layer(1,536,355,0),hi=layer(0,535,274,0);
 lo.depth=hi.depth=2.80;
 lo.box={536,355,622,437};hi.box={535,274,616,357};
 PairObservation p{{lo,hi},joined(lo.box,hi.box),"RR",.93,2.80};
 SegInstance m;m.box={548,228,603,277,.945f,2};m.mask.resize(w*h);
 for(int y=228;y<277;++y)for(int x=548;x<603;++x)m.mask[y*w+x]=1;
 const auto tokens=nativeTokens({m},{p},w,h,632.,z);
 assert(tokens.size()==1&&tokens[0].pair==0);
 assert(nativeTokens({m},{p,p},w,h,632.,z).empty());
 auto mixed=p;mixed.layer[0].source=kPoseRgbdSource;mixed.code="BR";mixed.layer[0].color=1;
 assert(nativeTokens({m},{mixed},w,h,632.,z).empty());
 assert(nativeTokens({m},{p,mixed},w,h,632.,z).empty());
 assert(nativeTokens({m},{p},w,h,632.,[](int,int y){return y<274?1.2:2.80;}).empty());
 assert(nativeTokens({m},{p},w,h,632.,[](int,int){return 0.;}).empty());
 TowerDisplaySample s{170,{534,276,625,435},"RR PARTIAL","UNKNOWN",true,{-.22,-.27,2.976},true};
 s.observed_slot_tracks={168,170,0};s.missing_slot=2;s.missing_slot_state="SIZE_UNKNOWN";
 const TopSlotProbe slot{170,{557,234,609,284},9,0,0,4};
 const auto check=[&](std::vector<TowerDisplaySample> scene,std::vector<TopSlotProbe> slots,
                      const std::vector<PoseBox>& props,const std::vector<NativeToken>& measured,bool pass=false){
   const auto before=scene[0];
   const auto ok=bindNativeSlotTop(scene[0],scene,slots,{p},measured,props,w,h,z);
   const auto& after=scene[0];
   assert(ok==pass&&before.observed_slot_tracks==after.observed_slot_tracks&&before.box==after.box);
   assert(after.id==before.id&&!after.metric_full_observed&&!after.current_rgbd_pair);
   if(pass){
     assert(after.type=="RRT PARTIAL"&&after.action=="NO_ACT"&&after.missing_slot==2);
     assert(after.missing_slot_state=="TOP_DETECTED_UNVERIFIED"&&!after.observed_slot_tracks[2]);
     assert(towerDebugState(after.type,after.type,false,false,false,false).structure=="THREE_PENDING");
   }else assert(after.type==before.type&&after.action==before.action&&after.raw_veto_sources==before.raw_veto_sources);
 };
 check({s},{slot},{m.box},tokens,true);
 check({s},{slot},{m.box},{});
 check({s},{slot},{m.box},{tokens[0],tokens[0]});
 check({s},{slot},{},tokens);
 auto competing=m.box;competing.x1+=24;competing.x2+=24;
 check({s},{slot},{m.box,competing},tokens);
 auto other=s;other.id=171;check({s,other},{slot},{m.box},tokens);
 auto bad=slot;bad.owner=171;check({s},{slot,bad},{m.box},tokens);
 bad=slot;bad.free=1;check({s},{bad},{m.box},tokens);
 bad=slot;bad.nearer=1;check({s},{bad},{m.box},tokens);
 bad=slot;bad.material=2;check({s},{bad},{m.box},tokens);
 bad=slot;bad.box={540,158,599,205};check({s},{bad},{m.box},tokens);
 other=s;other.observed_slot_tracks[0]=0;check({other},{slot},{m.box},tokens);
 other=s;other.observed_slot_tracks[2]=44;check({other},{slot},{m.box},tokens);
 other=s;other.projected_history=true;check({other},{slot},{m.box},tokens);
 other=s;other.missing_slot_state="EMPTY_CANDIDATE";check({other},{slot},{m.box},tokens);
 // A detected token does not become part of the semantic or tracking input.
 // Lose the token and get it back, keeping both base tracks and the same ID.
 TowerSemanticDisplay semantic;
 ObservationTracker tracker;
 CardDisplayStability cards;
 uint64_t display_id=0;
 for(int tick=0;tick<6;++tick){
   std::vector<TowerDisplaySample> input{s};
   const auto stamp=1000000000LL+tick*33000000LL;
   const std::vector<TowerImageLayer> images;
   auto raw=semantic.update(input,stamp,{},&images,false,true);
   auto visible=observedTowerPreview(raw,input,{p},tracker,stamp,{},w,h,z);
   assert(visible.size()==1&&visible[0].current_source_id==s.id&&input.size()==1);
   assert(visible[0].value.type==s.type&&!visible[0].held);
   if(tick%2==0){
     assert(bindNativeSlotTop(input[0],input,{slot},{p},tokens,{m.box},w,h,z));
     visible[0].value.type=input[0].type;
   }
   const auto result=cards.update(visible,stamp);
   assert(result.size()==1&&result[0].value.current&&!result[0].held);
   if(!tick)display_id=result[0].value.id;
   assert(display_id&&result[0].value.id==display_id);
   assert(result[0].value.type==(tick%2?"RR PARTIAL":"RRT PARTIAL"));
   assert(result[0].value.observed_slot_tracks==s.observed_slot_tracks);
 }
 std::cout<<"PASS measured middle + native token with unique slot, no stale/empty/conflicting promotion\n";
}

static void testNativeContactAfterCropSuppression(){
 // A higher-scoring crop bleeds into the upper block. Native masks
 // still meet at the seam (20:23 capture, frame 190).
 auto upper=layer(0,370,282,0,.91),lower=layer(1,338,374,0,.81);
 upper.box={372,281,489,396};lower.box={338,375,458,474};
 upper.depth=2.592;lower.depth=2.502;
 upper.first_column=47;lower.first_column=43;
 upper.column_span.assign(15,{282,383});
 lower.column_span.assign(15,{384,472});
 auto crop=lower;crop.source=2;crop.index=0;crop.score=.84;crop.box[1]=360;
 for(auto& span:crop.column_span)span[0]=360;
 auto pair=[](std::vector<ObservedLayer> v){ObservationAudit a;return associateLayers(v,632.,a);};
 assert(pair({crop,upper}).empty());
 assert(pair({lower,upper}).size()==1);
 ObservationAudit audit;
 auto recovered=associateLayers({crop,upper,lower},632.,audit);
 assert(audit.native_contacts==1&&recovered.size()==1&&recovered[0].layer[0].source==0&&
        recovered[0].layer[0].index==1&&recovered[0].score==lower.score);
 assert(pair({lower,crop,upper}).size()==1);
 auto good=crop;good.column_span=lower.column_span;
 assert(pair({upper,lower,good}).at(0).layer[0].source==2);
 auto bad=crop;bad.depth+=.18;
 assert(pair({upper,lower,bad}).empty());
 bad=crop;bad.color=1;
 assert(pair({upper,lower,bad}).empty());
 bad=lower;bad.column_span=crop.column_span;
 assert(pair({upper,bad}).size()==1); // ordinary box check alone would pass
 assert(pair({upper,bad,crop}).empty());
 bad=lower;bad.score=.49;
 assert(pair({upper,bad,crop}).empty());
 bad=lower;bad.index=4;
 assert(pair({upper,lower,crop,bad}).empty());
 auto more=crop;more.index=1;
 assert(pair({upper,lower,crop,more}).empty());
 // A different, already-paired tower must keep its own two layers.
 auto a=layer(2,640,210),b=layer(3,640,300);
 auto both=pair({a,crop,b,lower,upper});
 assert(both.size()==2&&both[0].code=="RR"&&both[1].code=="BB");
 // A third possible partner for the native lower forbids the rescue.
 auto rival=upper;rival.index=5;rival.box={330,253,430,386};
 assert(pair({rival,lower}).size()==1);
 assert(pair({upper,crop,lower,rival}).empty());
 std::cout<<"PASS suppressed native seam: unique two-source recovery, veto conflicts and leave neighbors alone\n";
}

static void testVisibleFaceMatch(){
 constexpr int64_t t=1000000000,step=33333333;
 auto base=layer(0,200,200,0),upper=layer(1,251,110,0);
 base.box[2]=300;upper.box[2]=300;
 PairObservation full{{base,upper},joined(base.box,upper.box),"RR",.9,2.5};
 full.native_contact=full.contact_supported=true;
 auto narrow=full;
 narrow.layer[0].box={331,200,380,290};
 narrow.layer[1].box={331,110,380,200};
 narrow.box=joined(narrow.layer[0].box,narrow.layer[1].box);
 narrow.score=narrow.layer[0].score=.57;
 narrow.contact_supported=false;
 const PairMotion motion{t+step,t+2*step,{1.,0.,80.,0.,1.,0.},true};
 auto view=[](const PairObservation& p){return ViewObservation{p.box,p.code,p.score,p.depth,false,0,p};};
 ObservationTracker track;
 assert(track.update({view(full)},t).empty());
 const auto id=track.update({view(full)},t+step).at(0).id;
 auto attempt=[&](PairObservation sample,PairMotion warp,bool restart=false,bool twice=false){
   auto copy=track;
   if(restart)copy.resetReference(t+2*step);
   std::vector<ViewObservation> input{view(sample)};
   if(twice)input.push_back(input[0]);
   return copy.update(input,t+2*step,warp);
 };
 auto kept=attempt(narrow,motion);
 assert(kept.size()==1&&kept[0].motion_matched&&kept[0].id==id&&!kept[0].consecutive_contact);
 auto disabled=motion;disabled.allow_face_match=false;
 assert(attempt(narrow,disabled).empty());
 auto stale=motion;--stale.from;
 assert(attempt(narrow,stale).empty()&&attempt(narrow,motion,true).empty());
 assert(attempt(narrow,motion,false,true).empty());
 ObservationTracker cold;
 assert(cold.update({view(narrow)},t+2*step,motion).empty());
 auto gap=track;assert(gap.update({},t+step+1).empty());
 assert(gap.update({view(narrow)},t+2*step,motion).empty());
 for(int i=0;i<10;++i){
   auto wrong=narrow;
   if(i==0)wrong.native_contact=false;
   if(i==1)wrong.layer[1].score=.76;
   if(i==2)wrong.layer[0].depth+=.14;
   if(i==3)wrong.layer[1].box={316,110,365,200};
   if(i==4)wrong.layer[0].box={311,200,360,290};
   if(i==5)wrong.layer[0].box={331,213,380,290};
   if(i==6)wrong.layer[0].source=2;
   if(i==7)wrong.material_checked=true;
   if(i==8)wrong.layer[0].vertical_clipped=true;
   if(i==9){wrong.layer[0].color=1;wrong.code="BR";}
   wrong.box=joined(wrong.layer[0].box,wrong.layer[1].box);
   assert(attempt(wrong,motion).empty());
 }
 std::cout<<"PASS measured upper + contained side face, ambiguity and stale motion vetoes\n";
}

static void testPairMaterial(){
 constexpr int w=240,h=300;
 const auto make=[](int top,int cls){
   SegInstance m{{60,float(top),150,float(top+90),.93f,cls},std::vector<uint8_t>(w*h)};
   for(int i=top;i<top+90;++i)for(int j=60;j<150;++j)m.mask[i*w+j]=1;
   return m;
 };
 std::vector<SegInstance> raw{make(140,0),make(50,1)};
 auto depth=[](int,int){return 2.5;};
 ObservationAudit a;
 auto lo=observeLayer(raw[0],0,0,w,h,640,depth,a).value();
 auto hi=observeLayer(raw[1],1,0,w,h,640,depth,a).value();
 auto original=associateLayers({lo,hi},640,a).at(0);
 assert(original.code=="RB"&&original.contact_supported);
 using Pixel=std::array<int,3>;
 const Pixel red{152,29,31},blue{20,51,127},gray{58,48,52};
 auto mono=[&](int,int){return red;};
 auto check=[&](PairObservation p,auto sample,auto z,bool expected){
   const auto saved=p;
   const bool changed=checkPairMaterial(p,raw,w,h,640,z,sample);
   assert(changed==expected&&p.material_checked==expected&&p.score==saved.score&&
          p.box==saved.box&&p.contact_supported==saved.contact_supported);
   if(!expected)assert(p.code==saved.code&&p.layer[0].color==saved.layer[0].color&&p.layer[1].color==saved.layer[1].color);
   return p;
 };
 auto corrected=check(original,mono,depth,true);
 assert(corrected.code=="RR"&&corrected.layer[1].color==0&&raw[1].box.class_id==1);
 assert(!checkPairMaterial(corrected,raw,w,h,640,depth,mono));
 auto bb=check(original,[&](int,int){return blue;},depth,true);
 assert(bb.code=="BB"&&bb.layer[0].color==1&&raw[0].box.class_id==0);
 check(original,[&](int,int y){return y<140?blue:red;},depth,false);
 check(original,[&](int,int y){return y<140?red:blue;},depth,false);
 check(original,[&](int x,int){return x<=105?red:blue;},depth,false);
 check(original,[&](int x,int y){return x<=87&&y<80?gray:red;},depth,false);
 check(original,[&](int x,int y){return x<=87&&y<80?blue:red;},depth,false);
 check(original,[&](int,int){return gray;},depth,false);
 check(original,mono,[](int,int y){return y<140?1.6:2.5;},false);
 check(original,mono,[](int,int){return std::numeric_limits<double>::quiet_NaN();},false);
 for(int i=0;i<8;++i){
   auto p=original;
   if(i==0)p.layer[0].source=kPoseRgbdSource;
   if(i==1)p.layer[1].source=2;
   if(i==2)p.layer[0].score=.65;
   if(i==3)p.layer[0].vertical_clipped=true;
   if(i==4)p.layer[1].index=0;
   if(i==5)p.layer[1].column_span.clear();
   if(i==6)p.layer[0].box[0]=-1.;
   if(i==7)p.bottom_occluded=true;
   check(p,mono,depth,false);
 }
 // Real pair evidence may persist across different raw class scores.
 ObservationTracker tracker;std::vector<TowerDisplaySample> samples;
 assert(observedTowerPreview({},samples,{corrected},tracker,1000000000).empty());
 const auto shown=observedTowerPreview({},samples,{corrected},tracker,1033000000);
 assert(shown.size()==1&&shown[0].value.type=="RR PARTIAL"&&shown[0].value.action=="NO_ACT"&&
        !shown[0].value.metric_full_observed&&shown[0].veto_sources.find("CURRENT_PAIR_RGBD_CONSENSUS")!=std::string::npos);
 assert(observedTowerPreview({},samples,{},tracker,1066000000).empty());
 raw[1].mask=raw[0].mask;
 check(original,mono,depth,false);
 raw[1].mask.pop_back();
 check(original,mono,depth,false);
 std::cout<<"PASS dual native mask material consensus and vetoes\n";
}

static void testPosePartner(){
 constexpr int w=320,h=380;constexpr double fy=480.;
 PoseBox upper{100,45,196,141,.94f,0},lower{100,141,196,237,.92f,1};
 const auto mask=[](PoseBox box){
   SegInstance m{box,std::vector<uint8_t>(w*h)};
   for(int y=int(box.y1);y<box.y2;++y)for(int x=int(box.x1);x<box.x2;++x)m.mask[y*w+x]=1;
   return m;
 };
 std::vector<SegInstance> raw{mask(upper)};
 int mode=0;
 auto depth=[&](int x,int y){
   assert(x>=0&&x<w&&y>=0&&y<h);
   if(mode==1&&y>=141)return 2.2;
   if(mode==2&&y>=141)return std::numeric_limits<double>::quiet_NaN();
   if(mode==3&&y>=141&&y<155)return 1.1;
   return 1.75;
 };
 auto color=[&](int x,int y){
   assert(x>=0&&x<w&&y>=0&&y<h);
   int id=y<141?upper.class_id:lower.class_id;
   if(mode==4)id=upper.class_id;
   if(mode==5&&y>=141&&y<155&&x<148)id=upper.class_id;
   if(y>=237&&mode!=6)return std::array<int,3>{55,55,55};
   return id?std::array<int,3>{7,44,81}:std::array<int,3>{131,18,30};
 };
 ObservationAudit audit;
 auto observe=[&](int i){return observeLayer(raw.at(i),i,0,w,h,fy,depth,audit).value();};
 std::vector<ObservedLayer> layers{observe(0)};
 PosePartnerAudit stats;
 auto run=[&](std::vector<PoseBox> poses,int count=-1){
   auto pairs=associateLayers(layers,fy,audit);stats={};
   appendPosePartners(pairs,layers,raw,poses,count<0?poses.size():size_t(count),w,h,fy,depth,color,stats);
   return pairs;
 };
 const auto br=run({upper,lower});
 assert(br.size()==1&&stats.accepted==1&&br[0].code=="BR");
 assert(br[0].layer[0].source==kPoseRgbdSource&&br[0].layer[0].index==1&&br[0].contact_supported);
 assert(run({upper}).empty()&&run({upper,lower},1).empty()&&run({lower},2).empty());
 for(mode=1;mode<=6;++mode)assert(run({lower}).empty());
 mode=0;
 auto bad=lower;bad.score=.6f;assert(run({bad}).empty());
 bad=lower;bad.class_id=0;assert(run({bad}).empty());
 bad=lower;bad.y1=std::numeric_limits<float>::quiet_NaN();assert(run({bad}).empty());
 bad=lower;bad.y2=h-1;assert(run({bad}).empty());
 bad=lower;bad.x1+=5;assert(run({bad,lower}).empty()&&run({lower,bad}).empty());
 // A real colour boundary inside a longer 350 stack cannot create a tower.
 PoseBox third{100,237,196,333,.91f,0};
 assert(run({lower,third}).empty()&&stats.conflicts==1);
 raw.push_back(mask(third));assert(run({lower}).empty());raw.pop_back();
 raw.push_back(mask(lower));assert(run({lower}).empty());raw.pop_back();
 auto saved=layers.front();layers[0].column_span.clear();assert(run({lower}).empty());
 layers[0]=saved;layers[0].source=2;assert(run({lower}).empty());layers[0]=saved;
 std::swap(upper.class_id,lower.class_id);
 raw[0]=mask(upper);layers[0]=observe(0);
 auto rb=run({lower});assert(rb.size()==1&&rb[0].code=="RB");
 std::swap(upper.class_id,lower.class_id);
 raw[0]=mask(upper);layers[0]=observe(0);
 auto weak=lower;weak.score=.55f;raw.push_back(mask(weak));layers.push_back(observe(1));
 const auto native=run({});assert(native.size()==1&&!native[0].contact_supported);
 const auto cross=run({lower});
 assert(cross.size()==1&&stats.accepted==0&&stats.corroborated==1&&cross[0].contact_supported);
 assert(cross[0].layer[0].source==0&&cross[0].score==native[0].score&&cross[0].box==native[0].box);
 mode=3;assert(!run({lower})[0].contact_supported);mode=0;

 // A single sighting, an intervening miss, an ambiguous match or an
 // unsupported mask cannot supply both votes. Check the actual card filter.
 ObservationTracker tracker;CardDisplayStability cards;
 auto tick=[&](const std::vector<PairObservation>& pairs,int ms){
   std::vector<TowerDisplaySample> input;
   const int64_t stamp=1000000000LL+ms*1000000LL;
   const auto current=observedTowerPreview({},input,pairs,tracker,stamp);
   auto shown=cards.update(current,stamp);
   for(const auto& c:shown)assert(!c.value.metric_full_observed&&c.value.action=="NO_ACT");
   return shown;
 };
 assert(tick(cross,0).empty());
 const auto two=tick(br,34);
 assert(two.size()==1&&!two[0].held&&two[0].value.current&&two[0].value.observed_pair_only);
 assert(std::string(two[0].identity_recovery)=="CURRENT_CONSECUTIVE_CONTACT"&&two[0].current_veto);
 assert(two[0].value.raw_veto_sources.find("CURRENT_LOWER_POSE_RGBD")!=std::string::npos);
 const auto again=tick(native,66);assert(again.size()==1&&again[0].value.id==two[0].value.id);
 for(const auto& c:tick({},99))assert(c.held&&!c.value.current);
 tracker.reset();cards.reset();assert(tick(br,0).empty()&&tick({},33).empty()&&tick(br,66).empty());
 tracker.reset();cards.reset();assert(tick(br,0).empty()&&tick(br,120).empty());
 tracker.reset();cards.reset();assert(tick(native,0).empty()&&tick(br,33).empty());
 tracker.reset();cards.reset();assert(tick(br,0).empty()&&tick({br[0],br[0]},33).empty());
 tracker.reset();cards.reset();assert(tick({br[0],br[0]},0).empty()&&tick(br,33).empty());
 tracker.reset();cards.reset();assert(tick(br,0).empty()&&tick(br,33).size()==1);
 tracker.resetReference(1066000000LL);cards.reset();assert(tick(br,66).empty());
 std::cout<<"PASS current Pose partner, mixed-colour seam, longer-stack veto, unique two-frame contacts\n";
}

static void testSharedPoseCrop(){
 // Frame 31 geometry. These uniform surfaces are synthetic. This checks
 // crop coverage, never the presence of another object after inference.
 constexpr int w=1280,h=720;
 const PoseBox hi{846.06f,378.22f,991.87f,518.53f,.94f,0};
 const PoseBox lo{816.84f,482.67f,960.85f,621.08f,.93f,0};
 const PoseBox orphan{972.22f,530.48f,1178.12f,714.17f,.70f,1};
 const std::vector<SegInstance> masks{{lo,{}},{hi,{}}};
 const auto old=topAwareNativeCrop(lo,hi,w,h);
 assert(old&&old->x+old->w<orphan.x2&&old->y+old->h<orphan.y2);
 for(int phase=0;phase<4;++phase)assert(sharedCropSlot(phase)==(phase>=2));
 int mode=0;
 auto depth=[&](int x,int y){
   assert(x>=0&&y>=0&&x<w&&y<h);
   if(mode==1)return 0.;
   if(mode==2&&y<545)return 2.55;
   return 1.802;
 };
 auto color=[&](int x,int y){
   assert(x>=0&&y>=0&&x<w&&y<h);
   if(mode==3&&y<545)return std::array<int,3>{150,10,10};
   return std::array<int,3>{2,56,121};
 };
 auto share=[&](const auto& seg,const std::vector<PoseBox>& poses){
   return sharedPoseCrop(*old,lo,hi,seg,poses,w,h,631.57,depth,color);
 };
 const auto t=share(masks,{lo,hi,orphan});
 assert(t&&t->w==t->h&&t->w*8<=old->w*9&&t->x+t->w<=w&&t->y+t->h<=h);
 for(const auto& b:{lo,hi,orphan}){
   assert(b.x1>=t->x+5&&b.x2<=t->x+t->w-5&&b.y1>=t->y+5&&b.y2<=t->y+t->h-5);
 }
 assert(t->y+5<=hi.y1-.75*(hi.y2-hi.y1));
 for(mode=1;mode<=3;++mode)assert(!share(masks,{orphan}));
 mode=0;
 assert(!share(masks,{})&&!share(masks,{lo,hi})&&!share(masks,{orphan,orphan}));
 auto more=masks;more.push_back({orphan,{}});assert(!share(more,{orphan}));
 auto bad=orphan;bad.class_id=2;assert(!share(masks,{bad}));
 bad=orphan;bad.score=.49f;assert(!share(masks,{bad}));
 bad=orphan;bad.x1=std::numeric_limits<float>::quiet_NaN();assert(!share(masks,{bad}));
 bad=orphan;bad.x1-=765;bad.x2-=765;assert(!share(masks,{bad}));
 assert(!sharedPoseCrop(*old,hi,lo,masks,{orphan},w,h,631.57,depth,color));
 std::cout<<"PASS shared native crop: retain primary pair and top, require one unmasked RGB-D proposal\n";
}

int main(){
 testSharedPoseCrop();
 testVisibleFaceMatch();
 testPairMaterial();
 testPosePartner();
 testNativeContactAfterCropSuppression();
 testProjectedTop();
 testOcclusionAndMaskChoice();
 testStaticPairDepth();
 testNativeCrop();
 testPairTopPreview();
 // Sloping seam: 25% bounding-box overlap, but the two masks touch in every column.
 {
   SegInstance hi,lo;
   hi.box={40,20,200,180,.96,0};lo.box={40,140,200,300,.96,0};
   hi.mask.resize(240*320);lo.mask.resize(240*320);
   for(int x=40;x<200;++x){
     int seam=140+(x-40)/4;
     for(int y=seam-120;y<seam;++y)hi.mask[y*240+x]=1;
     for(int y=seam;y<seam+120;++y)lo.mask[y*240+x]=1;
   }
   ObservationAudit audit;
   auto sample=[](int,int){return 1.2;};
   auto a=observeLayer(hi,0,0,240,320,480,sample,audit);
   auto b=observeLayer(lo,1,0,240,320,480,sample,audit);
   assert(a&&b&&associateLayers({*a,*b},480,audit).size()==1);
   for(auto& col:b->column_span)col[0]-=32;
   assert(associateLayers({*a,*b},480,audit).empty());
 }
 ObservationAudit audit;
 std::vector<ObservedLayer> six;
 for(int t=0;t<3;++t){six.push_back(layer(2*t,100+200*t,210));six.push_back(layer(2*t+1,100+200*t,300,t==1?0:1));}
 auto pairs=associateLayers(six,640,audit);assert(pairs.size()==3);
 testReferenceRecovery(pairs);
 std::array<bool,6> used{};for(const auto& p:pairs)for(const auto& l:p.layer){assert(!used[l.index]);used[l.index]=true;}
 // Counts follow observations, not a configured target of three.
 auto eight=six;eight.push_back(layer(6,700,210));eight.push_back(layer(7,700,300));
 ObservationAudit four_audit;assert(associateLayers(eight,640,four_audit).size()==4);
 // Duplicate detections cannot turn three physical towers into more towers.
 six.push_back(six.front());six.push_back(six[1]);
 audit={};assert(associateLayers(six,640,audit).size()==3);
 auto bad=six;for(auto& l:bad)if(l.index%2)l.depth+=.8;
 audit={};assert(associateLayers(bad,640,audit).empty());
 audit={};assert(associateLayers({layer(0,100,210),layer(1,400,300)},640,audit).empty());
 // Three equally plausible vertical neighbors are ambiguous, not a forced pair.
 audit={};assert(associateLayers({layer(0,100,120),layer(1,100,210),layer(2,100,300)},640,audit).empty());
 ObservationTracker tracker;std::vector<ViewObservation> view;
 for(const auto& p:pairs)view.push_back({p.box,p.code,p.score,p.depth,false});
 assert(tracker.update(view,1000000000).empty());
 const auto first=tracker.update(view,1030000000);assert(first.size()==3);
 auto moved=view;std::reverse(moved.begin(),moved.end());
 const auto next=tracker.update(moved,1060000000);assert(next.size()==3);
 for(const auto& a:next)for(const auto& b:first)if(moved[a.observation].box==view[b.observation].box)assert(a.id==b.id);
 // Real weak observations may recover identities; absent observations output none.
 for(auto& o:view)o.score=.35;
 const auto weak=tracker.update(view,1090000000);assert(weak.size()==3);for(auto a:weak)assert(a.weak);
 assert(tracker.update({},1120000000).empty());
 const auto recovered=tracker.update(view,1150000000);assert(recovered.size()==3);
 for(const auto& a:recovered)for(const auto& b:first)if(a.observation==b.observation)assert(a.id==b.id);
 ObservationTracker cold;assert(cold.update(view,1000000000).empty());assert(cold.update(view,1030000000).empty());
 // Confirm detection candidates without claiming geometric certification or actions.
 ObservationTracker fusion;std::vector<TowerDisplaySample> input;
 assert(observedTowerPreview({},input,pairs,fusion,1000000000).empty());
 const auto observed=observedTowerPreview({},input,pairs,fusion,1030000000);assert(observed.size()==3&&input.size()==3);
 for(const auto& o:observed){assert(o.value.observed_pair_only&&!o.value.metric_full_observed&&!o.value.anchor_valid);
  assert((!o.value.current_rgbd_pair&&o.value.observed_slot_tracks==std::array<uint64_t,3>{}));
  assert(o.semantic_action=="UNKNOWN"&&!o.held&&o.value.current&&o.value.action=="NO_ACT");}
 input.clear();assert(observedTowerPreview({},input,{},fusion,1060000000).empty());
 // A geometric result upgrades the existing ID, and a subsequent depth-CAD
 // dropout returns to a current detection candidate with the SAME identity.
 TowerDisplayResult g;g.value.id=91;g.current_source_id=91;g.value.type="BB PARTIAL";
 g.value.current=true;g.value.box=pairs[0].box;g.value.anchor={0,0,2.65};g.value.anchor_valid=true;
 g.visual_category="PENDING";g.value.current_rgbd_pair=true;
 input={g.value};const auto upgrade=observedTowerPreview({g},input,pairs,fusion,1090000000);assert(upgrade.size()==3);
 assert(std::count_if(upgrade.begin(),upgrade.end(),[](auto& x){return !x.value.observed_pair_only;})==1);
 uint64_t id=0;for(const auto& x:upgrade)if(!x.value.observed_pair_only)id=x.value.id;
 input.clear();const auto downgrade=observedTowerPreview({},input,pairs,fusion,1120000000);assert(downgrade.size()==3);
 bool same=false;for(const auto& x:downgrade)if(x.value.box==g.value.box)same=x.value.id==id;
 assert(same);
 // A three-layer pending geometry still owns the current pair's identity.
 // It is kept even when there is no current two-base proposal.
 {
   ObservationTracker pending_tracker;
   auto pending=g;pending.value.type="PENDING BBT";pending.value.current_rgbd_pair=false;
   input={pending.value};
   const auto current=observedTowerPreview({pending},input,{},pending_tracker,1000000000);
   assert(current.size()==1&&current[0].value.type=="PENDING BBT");
   assert(!current[0].value.metric_full_observed);
 }
 // Frame 800: an RT partial geometric hypothesis overlaps a real RR pair.
 // Its next-frame disappearance must not reset the established pair identity.
 TowerDisplayResult partial=g;
 partial.value.type="RT PARTIAL";
 partial.value.box=pairs[0].box;
 input={partial.value};
 const auto partial_frame=observedTowerPreview({partial},input,pairs,fusion,1150000000);
 assert(partial_frame.size()==3);
 for(const auto& x:partial_frame)if(x.value.box==partial.value.box){
   assert(x.value.observed_pair_only&&x.value.id==id);
 }
 input.clear();
 const auto after_partial=observedTowerPreview({},input,pairs,fusion,1180000000);
 assert(after_partial.size()==3);
 for(const auto& x:after_partial)if(x.value.box==partial.value.box)assert(x.value.id==id);
 // A stationary camera sequence with shuffled detections and actual short
 // dropouts must keep identity, while reporting only that frame's observations.
 ObservationTracker static_tracker;auto steady=view;
 for(auto& o:steady)o.score=.9;
 static_tracker.update(steady,1000000000);
 const auto reference=static_tracker.update(steady,1030000000);
 assert(reference.size()==3);
 for(int frame=2;frame<90;++frame){
   auto noisy=steady;const double dx=(frame%5)-2.;
   for(auto& o:noisy){o.box[0]+=dx;o.box[2]+=dx;}
   if(frame%7==0)noisy.erase(noisy.begin()+1);
   std::reverse(noisy.begin(),noisy.end());
   const auto active=static_tracker.update(noisy,1000000000LL+30000000LL*frame);
   assert(active.size()==noisy.size());
   for(const auto& a:active){int count=0;
     for(const auto& r:reference)if(iou(noisy[a.observation].box,steady[r.observation].box)>.8){assert(a.id==r.id);++count;}
     assert(count==1);
   }
 }
 // Sensor-sized screen fragments and depth holes cannot start raw groups.
 SegInstance mask;mask.box={100,100,140,130,.9,1};mask.mask.assign(640*480,1);
 audit={};assert(!observeLayer(mask,0,0,640,480,640,[](int,int){return 1.;},audit));
 audit={};assert(!observeLayer(mask,0,0,640,480,640,[](int,int){return 0.;},audit));
 // A physically tall, unpaired native mask requests inference, without
 // consuming the independently separated towers or fabricating two layers.
 SegInstance tall;tall.box={100,50,220,250,.9,1};tall.mask.assign(640*480,1);
 auto roi=unpairedRoi(std::vector<SegInstance>{tall},{},640,480,640,[](int,int){return 2.3;});
 assert(roi&&roi->parent==0&&roi->side>=384&&roi->height>.7);
 assert(!unpairedRoi(std::vector<SegInstance>{tall},{0},640,480,640,[](int,int){return 2.3;}));
 assert(!unpairedRoi(std::vector<SegInstance>{tall},{},640,480,640,[](int,int){return 0.;}));
 // One orphan layer also requests a wider real crop to find its partner;
 // a sparse depth proposal alone never passes observeLayer admission.
 SegInstance orphan=tall;orphan.box={100,150,200,250,.9,1};
 auto sparse=[](int x,int){return x%3==0?2.3:0.;};
 assert(unpairedRoi(std::vector<SegInstance>{orphan},{},640,480,640,sparse));
 audit={};assert(!observeLayer(orphan,0,0,640,480,640,sparse,audit));
 // Sparse current depth may recover a known ID, but cannot start a track.
 audit={};
 const auto recovered_layer=observeLayer(orphan,0,0,640,480,640,sparse,audit,true);
 assert(recovered_layer&&recovered_layer->score<.50&&audit.recovery_layers==1);
 assert(!observeLayer(orphan,0,0,640,480,640,[](int,int){return 0.;},audit,true));
 ObservationTracker recovery_tracker;
 ViewObservation strong{{100,100,200,300},"RR",.9,2.3,false};
 recovery_tracker.update({strong},1000000000);
 const auto established=recovery_tracker.update({strong},1030000000);
 assert(established.size()==1);
 auto weak_depth=strong;weak_depth.score=recovered_layer->score;
 assert(recovery_tracker.update({},1060000000).empty());
 const auto resumed=recovery_tracker.update({weak_depth},1090000000);
 assert(resumed.size()==1&&resumed[0].id==established[0].id&&resumed[0].weak);
 ObservationTracker weak_start;
 assert(weak_start.update({weak_depth},1000000000).empty());
 assert(weak_start.update({weak_depth},1030000000).empty());
 // Partial projection close to the .23m cutoff remains a weak observation.
 SegInstance short_mask=orphan;short_mask.box={100,150,200,210,.9,0};
 audit={};
 assert(!observeLayer(short_mask,0,0,640,480,640,[](int,int){return 2.3;},audit));
 const auto partial_layer=observeLayer(short_mask,0,0,640,480,640,[](int,int){return 2.3;},audit,true);
 assert(partial_layer&&partial_layer->score<.50);
 // Current visible upper layer plus a nearer blocker can continue an
 // established full pair. Without either current evidence, output is empty.
 ObservationTracker occlusion_tracker;
 auto known=pairs.front();
 std::vector<TowerDisplaySample> occ_input;
 observedTowerPreview({},occ_input,{known},occlusion_tracker,1000000000);
 occ_input.clear();
 const auto known_view=observedTowerPreview({},occ_input,{known},occlusion_tracker,1030000000);
 assert(known_view.size()==1);
 const auto known_id=known_view[0].value.id;
 const auto blocker=[](int,int){return 1.0;};
 assert(occlusion_tracker.recoverBottom({}, {known.layer[1]},1280,720,
   [](int,int){return 0.;},1060000000).empty());
 assert(occlusion_tracker.recoverBottom({}, {known.layer[1]},1280,720,
   [](int,int){return 3.0;},1060000000).empty());
 auto wrong_upper=known.layer[1];wrong_upper.color=1-wrong_upper.color;
 assert(occlusion_tracker.recoverBottom({}, {wrong_upper},1280,720,blocker,1060000000).empty());
 assert(occlusion_tracker.recoverBottom({}, {known.layer[1],known.layer[1]},1280,720,blocker,1060000000).empty());
 assert(occlusion_tracker.recoverBottom({}, {known.layer[1]},1280,720,blocker,3030000000LL).empty());
 assert(occlusion_tracker.recoverBottom({}, {},1280,720,blocker,1060000000).empty());
 assert(occlusion_tracker.recoverBottom({known}, {known.layer[1]},1280,720,blocker,1060000000).empty());
 auto same_crop=known.layer[1];same_crop.source=2;
 assert(occlusion_tracker.recoverBottom({}, {known.layer[1],same_crop},1280,720,blocker,1060000000).size()==1);
 // The strongest crop must not hide multiple matches from one detector.
 auto weaker=known.layer[1];weaker.score=.55;same_crop.score=.99;
 assert(occlusion_tracker.recoverBottom({}, {weaker,same_crop,weaker},1280,720,blocker,1060000000).empty());
 assert(occlusion_tracker.recoverBottom({}, {same_crop,weaker,weaker},1280,720,blocker,1060000000).empty());
 same_crop.box[0]+=23;same_crop.box[2]+=23;
 assert(occlusion_tracker.recoverBottom({}, {known.layer[1],same_crop},1280,720,blocker,1060000000).empty());
 ObservationTracker unseen;
 assert(unseen.recoverBottom({}, {known.layer[1]},1280,720,blocker,1060000000).empty());
 for(int frame=2;frame<75;++frame){
   auto visible=known.layer[1];visible.box[0]+=frame;visible.box[2]+=frame;
   occ_input.clear();
   const auto active=observedTowerPreview({},occ_input,{},occlusion_tracker,
     1000000000LL+30000000LL*frame,{visible},1280,720,blocker);
   assert(active.size()==1&&active[0].value.id==known_id);
   assert(active[0].value.missing_slot==0&&active[0].value.missing_slot_state=="OCCLUDED");
   assert(active[0].value.observed_pair_only&&!active[0].value.anchor_valid&&!active[0].held);
 }
 occ_input.clear();
 assert(observedTowerPreview({},occ_input,{},occlusion_tracker,3250000000LL,
   {},1280,720,blocker).empty());
 occ_input.clear();
 known.box[0]+=74;known.box[2]+=74;
 for(auto& l:known.layer){l.box[0]+=74;l.box[2]+=74;}
 const auto uncovered=observedTowerPreview({},occ_input,{known},occlusion_tracker,3280000000LL);
 assert(uncovered.size()==1&&uncovered[0].value.id==known_id&&uncovered[0].value.missing_slot==2);
 // Two real current model masks can continue identity during a depth hole.
 ObservationTracker pixel_tracker;auto pixel_pair=pairs.front();
 std::vector<TowerDisplaySample> pixel_input;
 observedTowerPreview({},pixel_input,{pixel_pair},pixel_tracker,1000000000);
 pixel_input.clear();
 const auto pixel_start=observedTowerPreview({},pixel_input,{pixel_pair},pixel_tracker,1030000000);
 assert(pixel_start.size()==1);
 std::vector<PoseBox> pixel_boxes;
 for(const auto& l:pixel_pair.layer)
   pixel_boxes.push_back({float(l.box[0]),float(l.box[1]),float(l.box[2]),float(l.box[3]),.97f,l.color});
 ObservationTracker pixel_cold;
 assert(pixel_cold.recoverPixelPair({},pixel_boxes,1280,720,[](int,int){return 0.;},1060000000).empty());
 assert(pixel_tracker.recoverPixelPair({},pixel_boxes,1280,720,[](int,int){return .6;},1060000000).empty());
 assert(pixel_tracker.recoverPixelPair({},pixel_boxes,1280,720,[](int,int){return 2.5;},1060000000).empty());
 for(int frame=2;frame<20;++frame){
   pixel_input.clear();
   const auto active=observedTowerPreview({},pixel_input,{},pixel_tracker,1000000000LL+30000000LL*frame,
     {},1280,720,[](int,int){return 0.;},{},pixel_boxes);
   assert(active.size()==1&&active[0].value.id==pixel_start[0].value.id);
   assert(active[0].value.missing_slot_state=="DEPTH_UNAVAILABLE"&&active[0].value.current);
   assert(!active[0].held&&!active[0].value.anchor_valid&&active[0].value.action=="NO_ACT");
 }
 pixel_boxes.pop_back();
 pixel_input.clear();
 assert(observedTowerPreview({},pixel_input,{},pixel_tracker,1630000000,
   {},1280,720,[](int,int){return 0.;},{},pixel_boxes).empty());
 // A supported current top changes the candidate type while preserving ID.
 ObservationTracker candidate_tracker;std::vector<TowerDisplaySample> candidate_input;
 observedTowerPreview({},candidate_input,{pixel_pair},candidate_tracker,1000000000);
 candidate_input.clear();
 const auto base_candidate=observedTowerPreview({},candidate_input,{pixel_pair},candidate_tracker,1030000000);
 const auto& upper_box=pixel_pair.layer[1].box;
 PoseBox top_box{float(upper_box[0]+10),float(upper_box[1]-50),float(upper_box[2]-10),float(upper_box[1]),.95,2};
 candidate_input.clear();
 const auto with_top=observedTowerPreview({},candidate_input,{pixel_pair},candidate_tracker,1060000000,
   {},0,0,{}, {top_box});
 assert(with_top.size()==1&&with_top[0].value.id==base_candidate[0].value.id);
 assert(with_top[0].value.type=="BBT PARTIAL"&&with_top[0].value.missing_slot_state=="TOP_DETECTED_UNVERIFIED");
 assert(!with_top[0].value.metric_full_observed&&!with_top[0].value.anchor_valid&&with_top[0].semantic_action=="UNKNOWN");
 // Top certification updates preserve the independently established identity.
 ObservationTracker top_tracker;
 ViewObservation top{{100,100,200,300},"BB",1.,2.3,true,99};
 const auto top_first=top_tracker.update({top},1000000000);assert(top_first.size()==1);
 top.code="BBT";
 const auto top_next=top_tracker.update({top},1030000000);assert(top_next.size()==1&&top_next[0].id==top_first[0].id);
 top.depth=std::numeric_limits<double>::quiet_NaN();
 assert(top_tracker.update({top},1060000000).empty());
 // Temporal pair depth accepts one dropped 30 Hz acquisition only when
 // both native layer masks still share a large, class-consistent interior.
 {
   constexpr int w=640,h=480;
   auto make_layer=[&](int x,int y,int cls){
     SegInstance s;s.box={float(x),float(y),float(x+100),float(y+100),.95f,cls};
     s.mask.assign(size_t(w)*h,0);
     for(int yy=y;yy<y+100;++yy)for(int xx=x;xx<x+100;++xx)s.mask[size_t(yy)*w+xx]=255;
     return s;
   };
   std::array<SegInstance,2> current{{make_layer(100,220,0),make_layer(100,110,0)}};
   std::array<SegInstance,2> shifted{{make_layer(105,225,0),make_layer(105,115,0)}};
   std::array<SegInstance,2> too_far{{make_layer(125,245,0),make_layer(125,135,0)}};
   assert(sameStaticPairMasks(current,shifted,w,h));
   assert(!sameStaticPairMasks(current,too_far,w,h));
   auto swapped=shifted;std::swap(swapped[0],swapped[1]);
   assert(!sameStaticPairMasks(current,swapped,w,h));
   auto wrong_class=shifted;wrong_class[0].box.class_id=1;
   assert(!sameStaticPairMasks(current,wrong_class,w,h));
   assert(pairDepthSequenceGapsAllowed(104,102,100));
   assert(pairDepthSequenceGapsAllowed(103,102,100));
   assert(!pairDepthSequenceGapsAllowed(105,102,100));
   assert(consecutivePairDepthFrames(166000000LL,100000000LL,34000000LL));
   assert(!consecutivePairDepthFrames(200000000LL,100000000LL,0LL));
   assert(std::abs(staticPairDepthMedian(2.50,2.52,2.49)-2.50)<1e-6);
   assert(std::abs(staticPairDepthMedian(2.50,2.80,2.51)-2.50)<1e-6);
   TrackReferencePose capture,previous;
   capture.valid=previous.valid=true;
   capture.translation={.04,0.,.03};
   const PairDepthProjection camera{600.,600.,320.,240.,{}};
   assert(pairDepthMotionBounded(capture,previous));
   assert(!pairDepthCameraStationary(capture,previous));
   assert(compatiblePairDepthLayers(current,shifted,w,h));
   assert(!compatiblePairDepthLayers(current,wrong_class,w,h));
   const std::array<double,3> point{-.65,.1,3.};
   const auto measure=[&](double z,const std::array<SegInstance,2>& source){
     return reprojectPairDepth(point,190,260,0,source,w,h,camera,capture,previous,
       [=](int x,int y){return x>=196&&x<=201&&y==260?z:0.;});
   };
   assert(std::abs(measure(3.06,shifted)-3.03)<1e-9);
   assert(measure(2.85,shifted)==0.);
   assert(measure(3.06,swapped)==0.);
   capture.translation[0]=.2;
   assert(!pairDepthMotionBounded(capture,previous));
 }
 std::cout<<"PASS three independent groups, ambiguity, weak recovery, no hold, identity and certification separation\n";
}
