#include <nvwa_common/b132_observed_preview.hpp>
#include <cassert>
#include <iostream>
#include <limits>
using namespace nvwa;
using namespace nvwa::b132;
static ObservedLayer layer(int index,double x,double y,int color=1,double score=.9){
 return {index,color,0,{x,y,x+90,y+90},score,2.5,.95,.99,250,false};
}
int main(){
 ObservationAudit audit;
 std::vector<ObservedLayer> six;
 for(int t=0;t<3;++t){six.push_back(layer(2*t,100+200*t,210));six.push_back(layer(2*t+1,100+200*t,300,t==1?0:1));}
 auto pairs=associateLayers(six,640,audit);assert(pairs.size()==3);
 std::array<bool,6> used{};for(const auto& p:pairs)for(const auto& l:p.layer){assert(!used[l.index]);used[l.index]=true;}
 // Counts follow observations, not a configured target of three.
 auto eight=six;eight.push_back(layer(6,700,210));eight.push_back(layer(7,700,300));
 ObservationAudit four_audit;assert(associateLayers(eight,640,four_audit).size()==4);
 // A long connected component used to be rejected wholesale above ten nodes.
 // An 80-layer vertical chain must still produce forty independent groups.
 std::vector<ObservedLayer> many_layers;
 for(int i=0;i<80;++i)many_layers.push_back(layer(i,100,30+90*i));
 ObservationAudit many_audit;
 const auto many_pairs=associateLayers(many_layers,640,many_audit);
 assert(many_pairs.size()==40&&many_audit.max_component_size==80&&many_audit.ambiguous==0);
 ObservationTracker many_tracker;std::vector<ViewObservation> many_view;
 for(const auto& p:many_pairs)many_view.push_back({p.box,p.code,p.score,p.depth,false});
 assert(many_tracker.update(many_view,2000000000LL).empty());
 assert(many_tracker.update(many_view,2030000000LL).size()==40);
 ObservationTracker many_fusion;std::vector<TowerDisplaySample> many_input;
 assert(observedTowerPreview({},many_input,many_pairs,many_fusion,3000000000LL).empty());
 many_input.clear();
 const auto many_display=observedTowerPreview({},many_input,many_pairs,many_fusion,3030000000LL);
 assert(many_display.size()==40&&many_input.size()==40);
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
 assert(!unpairedRoiMayRun(true,false));
 assert(!unpairedRoiMayRun(false,true));
 assert(unpairedRoiMayRun(false,false));
 // A partially overlapping neighbor is not a duplicate of a geometric card.
 // The second real pair must remain visible even when it overlaps the first
 // pair's bounding box by more than the old 40% suppression threshold.
 ObservationAudit close_audit;
 const auto close_pairs=associateLayers({layer(0,100,210),layer(1,100,120),
   layer(2,150,210),layer(3,150,120)},640,close_audit);
 assert(close_pairs.size()==2);
 TowerDisplayResult close_geometry;close_geometry.value.id=77;close_geometry.current_source_id=77;
 close_geometry.value.type="BB PARTIAL";close_geometry.value.current=true;
 close_geometry.value.box=close_pairs[0].box;close_geometry.value.anchor={0,0,2.5};
 close_geometry.value.anchor_valid=true;
 ObservationTracker close_tracker;std::vector<TowerDisplaySample> close_input{close_geometry.value};
 assert(observedTowerPreview({close_geometry},close_input,close_pairs,close_tracker,4000000000LL).size()==1);
 close_input={close_geometry.value};
 const auto close_output=observedTowerPreview({close_geometry},close_input,close_pairs,close_tracker,4030000000LL);
 assert(close_output.size()==2);
 assert(std::count_if(close_output.begin(),close_output.end(),[](const auto& x){return x.value.observed_pair_only;})==1);
 // Geometry and an observed pair may describe the same tower while
 // their semantic code differs only because the top-marker slot appeared.
 // They must merge into one card, not count as two towers.
 ObservationAudit same_audit;
 const auto same_pairs=associateLayers({layer(0,100,210),layer(1,100,300)},640,same_audit);
 assert(same_pairs.size()==1);
 TowerDisplayResult same_geometry;
 same_geometry.value.id=88;same_geometry.current_source_id=88;
 same_geometry.value.type="RRT PARTIAL";same_geometry.value.current=true;
 same_geometry.value.box=same_pairs[0].box;
 same_geometry.value.anchor={0,0,2.5};same_geometry.value.anchor_valid=true;
 same_geometry.visual_category="PENDING";
 ObservationTracker same_tracker;std::vector<TowerDisplaySample> same_input{same_geometry.value};
 const auto same_output=observedTowerPreview({same_geometry},same_input,same_pairs,same_tracker,3500000000LL);
 assert(same_output.size()==1&&same_input.size()==1);
 assert(!same_output.front().value.observed_pair_only);
 // A contradictory second measured color is not merged merely because boxes overlap.
 TowerDisplayResult conflict_geometry=same_geometry;
 conflict_geometry.value.type="RBT PARTIAL";
 ObservationTracker conflict_tracker;std::vector<TowerDisplaySample> conflict_input{conflict_geometry.value};
 assert(observedTowerPreview({conflict_geometry},conflict_input,same_pairs,conflict_tracker,3600000000LL).size()==1);
 assert(conflict_input.size()==1);
 const auto conflict_next=observedTowerPreview({conflict_geometry},conflict_input,same_pairs,conflict_tracker,3630000000LL);
 assert(conflict_next.size()==2&&conflict_input.size()==2);
 // The same physical tower retains identity when its code gains a T marker.
 ObservationTracker code_tracker;
 ViewObservation rr{{100,100,190,300},"RR",.9,2.5,false};
 code_tracker.update({rr},3700000000LL);
 const auto rr_confirmed=code_tracker.update({rr},3730000000LL);assert(rr_confirmed.size()==1);
 ViewObservation rrt{{100,100,190,300},"RRT",1.,2.5,true,123};
 const auto rrt_confirmed=code_tracker.update({rrt},3760000000LL);
 assert(rrt_confirmed.size()==1&&rrt_confirmed[0].id==rr_confirmed[0].id);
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
 // Multiple eligible orphans rotate fairly instead of selecting the same
 // highest-score parent on every frame.
 std::vector<SegInstance> orphans;
 for(int i=0;i<4;++i){
   SegInstance m;m.box={double(10+150*i),100,double(110+150*i),300,.9,0};
   m.mask.assign(640*480,0);
   for(int y=100;y<300;++y)for(int x=10+150*i;x<110+150*i;++x)m.mask[size_t(y)*640+x]=1;
   orphans.push_back(m);
 }
 std::array<bool,4> roi_seen{};
 for(uint64_t sequence=1;sequence<=4;++sequence){
   const auto selected=unpairedRoi(orphans,{},640,480,640,[](int,int){return 2.3;},sequence);
   assert(selected&&selected->eligible_count==4&&selected->schedule_rank==int(sequence-1));
   assert(selected->parent>=0&&selected->parent<4&&!roi_seen[size_t(selected->parent)]);
   roi_seen[size_t(selected->parent)]=true;
 }
 assert(std::all_of(roi_seen.begin(),roi_seen.end(),[](bool seen){return seen;}));
 // Top certification updates preserve the independently established identity.
 ObservationTracker top_tracker;
 ViewObservation top{{100,100,200,300},"BB",1.,2.3,true,99};
 const auto top_first=top_tracker.update({top},1000000000);assert(top_first.size()==1);
 top.code="BBT";
 const auto top_next=top_tracker.update({top},1030000000);assert(top_next.size()==1&&top_next[0].id==top_first[0].id);
 top.depth=std::numeric_limits<double>::quiet_NaN();
 assert(top_tracker.update({top},1060000000).empty());
 std::cout<<"PASS N-target matching, ROI fairness, neighbor visibility, identity and certification separation\n";
}
