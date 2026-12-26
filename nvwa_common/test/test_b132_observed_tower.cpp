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
int main(){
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
