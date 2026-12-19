#pragma once
#include <nvwa_common/b132_observed_tower.hpp>
#include <nvwa_common/preview_tower_semantics.hpp>
namespace nvwa::b132 {
inline std::string baseCode(const std::string& type){
 const size_t start=type.rfind("STANDARD ",0)==0?9:0;
 std::string code;
 for(size_t i=start;i<type.size()&&code.size()<3;++i){
   if(type[i]!='R'&&type[i]!='B'&&type[i]!='T')break;
   code+=type[i];
 }
 if(code.size()>=2&&code[0]!='T'&&code[1]!='T')return code.substr(0,2);
 return code;
}
// A geometry card can describe RR while the same current pair is labelled
// RRT/RT after top-marker evidence changes. Spatial/depth agreement decides
// whether they are the same tower; code compatibility only rejects conflicts.
inline bool sameTowerCandidate(const TowerDisplaySample& g,const PairObservation& p){
 const auto code=baseCode(g.type);
 if(!compatibleTowerCode(code,p.code)||!g.anchor_valid||!(g.anchor[2]>.15))return false;
 const double ag=area(g.box),ap=area(p.box);
 if(!(ag>0.)||!(ap>0.))return false;
 const double cover=intersection(g.box,p.box)/std::max(1.,std::min(ag,ap));
 const double overlap=iou(g.box,p.box);
 const double wg=g.box[2]-g.box[0],wp=p.box[2]-p.box[0];
 const double center_dx=std::abs(.5*(g.box[0]+g.box[2]-p.box[0]-p.box[2]))/
   std::max(1.,std::max(wg,wp));
 if(center_dx>.45||overlap<.18||cover<.35)return false;
 if(g.anchor_valid&&std::abs(g.anchor[2]-p.depth)>.35)return false;
 return true;
}
// Fuse current detector groups with existing geometric results, without sending
// detection-only groups through the geometric/ownership/task evidence pipeline.
inline std::vector<TowerDisplayResult> observedTowerPreview(
    const std::vector<TowerDisplayResult>& geometry,std::vector<TowerDisplaySample>& frame_input,
    const std::vector<PairObservation>& pairs,ObservationTracker& tracker,int64_t now){
 std::vector<ViewObservation> obs;std::vector<int> geometric,pair_index;
 std::vector<bool> consumed(pairs.size());
 std::vector<std::vector<double>> cost(geometry.size(),std::vector<double>(pairs.size(),1e6));
 for(size_t i=0;i<geometry.size();++i)for(size_t j=0;j<pairs.size();++j){
   if(geometry[i].held||!geometry[i].value.current||
      !sameTowerCandidate(geometry[i].value,pairs[j]))continue;
   const auto& b=geometry[i].value.box;
   const double overlap=iou(b,pairs[j].box);
   const double center_dx=std::abs(.5*(b[0]+b[2]-pairs[j].box[0]-pairs[j].box[2]))/
     std::max(1.,std::max(b[2]-b[0],pairs[j].box[2]-pairs[j].box[0]));
   const double depth_delta=geometry[i].value.anchor_valid?
     std::abs(geometry[i].value.anchor[2]-pairs[j].depth):0.;
   cost[i][j]=1.-overlap+.20*center_dx+.30*depth_delta;
 }
 const auto matched=previewAssignment(cost,1.0);
 for(size_t i=0;i<geometry.size();++i){
   const auto& g=geometry[i];if(g.held||!g.value.current)continue;
   const int pair=matched[i];double z=g.value.anchor_valid?g.value.anchor[2]:0.;
   if(pair>=0){consumed[pair]=true;z=pairs[pair].depth;}
   const auto code=baseCode(g.value.type);
   if(code.empty()||!(z>0.))continue;
   obs.push_back({g.value.box,code,1.,z,true,g.value.id});geometric.push_back(int(i));pair_index.push_back(pair);
 }
 for(size_t j=0;j<pairs.size();++j)if(!consumed[j]){
   bool blocked=false;
   for(const auto& g:geometry)if(!g.held&&g.value.current&&
       sameTowerCandidate(g.value,pairs[j])){blocked=true;break;}
   if(blocked)continue;
   const auto& p=pairs[j];obs.push_back({p.box,p.code,p.score,p.depth,false});geometric.push_back(-1);pair_index.push_back(int(j));
 }
 const auto active=tracker.update(obs,now);std::vector<TowerDisplayResult> out;
 for(const auto& t:active){
   if(geometric[t.observation]>=0){
     auto g=geometry[geometric[t.observation]];g.value.id=t.id;
     g.identity_recovery=t.weak?"CURRENT_WEAK_OBSERVATION":"CURRENT_OBSERVATION";
     out.push_back(std::move(g));continue;
   }
   if(frame_input.size()>=kMaxObservedGroups)continue;
   const auto& p=pairs[pair_index[t.observation]];
   TowerDisplaySample s;s.id=UINT64_MAX/2-t.id;s.box=p.box;s.type=p.code+" PARTIAL";
   s.action="NO_ACT";s.current=true;s.observed_pair_only=true;
   s.missing_slot=2;s.missing_slot_state="GEOMETRY_UNVERIFIED";
   s.raw_veto_sources="CURRENT_SEG_DEPTH_PAIR,GEOMETRY_UNVERIFIED,TOP_EVIDENCE_MISSING";
   frame_input.push_back(s);
   TowerDisplayResult result;result.current_source_id=s.id;result.value=s;result.value.id=t.id;
   result.visual_category="PENDING";result.current_veto=true;
   result.semantic_action="UNKNOWN";result.semantic_state="UNKNOWN";
   result.veto_sources=s.raw_veto_sources;
   result.identity_recovery=t.weak?"CURRENT_WEAK_OBSERVATION":"CURRENT_OBSERVATION";
   out.push_back(std::move(result));
 }
 std::sort(out.begin(),out.end(),[](const auto& a,const auto& b){return a.value.id<b.value.id;});
 return out;
}
} // namespace nvwa::b132
