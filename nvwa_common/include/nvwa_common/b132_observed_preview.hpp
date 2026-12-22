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
inline bool topAboveBase(const PoseBox& top,const std::array<double,4>& upper){
  const double width=upper[2]-upper[0],height=upper[3]-upper[1];
  const double bw=top.x2-top.x1,bh=top.y2-top.y1;
  const double overlap=std::max(0.,std::min(double(top.x2),upper[2])-std::max(double(top.x1),upper[0]));
  return top.class_id==2&&top.score>=.50&&width>0.&&height>0.&&
    bw>=.25*width&&bw<=1.10*width&&bh>=.20*height&&bh<=.85*height&&
    overlap>=.55*std::min(bw,width)&&(top.y1+top.y2)*.5<upper[1]&&
    top.y2<=upper[1]+.20*height&&top.y2>=upper[1]-.35*height;
}
enum class PairTopEvidence { None, ModelProposal, MeasuredContact };

// Decorate only the current preview. The semantic tracker still receives the
// original measured pair, so model proposals and depth dropout share its ID.
inline bool showCurrentPairTop(TowerDisplaySample& sample,PairTopEvidence evidence){
  if(evidence==PairTopEvidence::None||!sample.current||!sample.current_rgbd_pair||
     sample.missing_slot!=2||sample.metric_full_observed)return false;
  const auto code=baseCode(sample.type);
  if(code.size()!=2||code[1]=='T')return false;
  sample.type=code+"T PARTIAL";
  sample.action="NO_ACT";
  if(evidence==PairTopEvidence::MeasuredContact){
    sample.missing_slot=-1;
    sample.missing_slot_state="TOP_CONTACT_SUPPORTED";
    sample.raw_veto_sources="TWO_CURRENT_RGBD_BASES,CURRENT_TOP_CONTACT,GEOMETRY_UNVERIFIED";
  }else{
    sample.missing_slot_state="TOP_DETECTED_UNVERIFIED";
    sample.raw_veto_sources="TWO_CURRENT_RGBD_BASES,CURRENT_TOP_MODEL_PROPOSAL,TOP_GEOMETRY_UNVERIFIED";
  }
  return true;
}
// Fuse current detector groups with existing geometric results, without sending
// detection-only groups through the geometric/ownership/task evidence pipeline.
inline std::vector<TowerDisplayResult> observedTowerPreview(
    const std::vector<TowerDisplayResult>& geometry,std::vector<TowerDisplaySample>& frame_input,
    const std::vector<PairObservation>& current_pairs,ObservationTracker& tracker,int64_t now,
    const std::vector<ObservedLayer>& layers={},int width=0,int height=0,
    std::function<double(int,int)> depth={},const std::vector<PoseBox>& tops={},const std::vector<PoseBox>& pixels={}){
 auto pairs=current_pairs;
 if(depth){
   auto pixel_pairs=tracker.recoverPixelPair(current_pairs,pixels,width,height,depth,now);
   for(auto& pair:pixel_pairs)if(pairs.size()<32)pairs.push_back(std::move(pair));
   auto recovered=tracker.recoverBottom(current_pairs,layers,width,height,depth,now);
   for(auto& pair:recovered){
     if(pairs.size()>=32)break;
     pairs.push_back(std::move(pair));
   }
 }
 std::vector<ViewObservation> obs;std::vector<int> geometric,pair_index;
 std::vector<bool> consumed(pairs.size());
 std::vector<bool> incomplete_geometry(geometry.size());
 // A partial base+top hypothesis must not hide two independently observed bases.
 for(size_t i=0;i<geometry.size();++i){
   const auto& g=geometry[i];const auto code=baseCode(g.value.type);
   if(g.held||!g.value.current||code.size()!=2||code[1]!='T')continue;
   for(const auto& p:pairs){
     const double cover=intersection(g.value.box,p.box)/
       std::max(1.,std::min(area(g.value.box),area(p.box)));
     if((p.score>=.50||p.bottom_occluded||p.depth_unavailable)&&iou(g.value.box,p.box)>=.30&&cover>=.55){
       incomplete_geometry[i]=true;break;
     }
   }
 }
 std::vector<std::vector<double>> cost(geometry.size(),std::vector<double>(pairs.size(),1e6));
 for(size_t i=0;i<geometry.size();++i)for(size_t j=0;j<pairs.size();++j){
   if(incomplete_geometry[i]||geometry[i].held||!geometry[i].value.current||baseCode(geometry[i].value.type)!=pairs[j].code)continue;
   const auto& b=geometry[i].value.box;const double overlap=iou(b,pairs[j].box);
   const double cover=intersection(b,pairs[j].box)/std::max(1.,std::min(area(b),area(pairs[j].box)));
   if(overlap>=.30&&cover>=.55)cost[i][j]=1.-overlap;
 }
 const auto matched=previewAssignment(cost,1.0);
 for(size_t i=0;i<geometry.size();++i){
   const auto& g=geometry[i];if(incomplete_geometry[i]||g.held||!g.value.current)continue;
   const int pair=matched[i];double z=g.value.anchor_valid?g.value.anchor[2]:0.;
   if(pair>=0){consumed[pair]=true;z=pairs[pair].depth;}
   const auto code=baseCode(g.value.type);
   if(code.empty()||!(z>0.))continue;
   obs.push_back({g.value.box,code,1.,z,true,g.value.id,pair>=0?std::optional<PairObservation>(pairs[pair]):std::nullopt});geometric.push_back(int(i));pair_index.push_back(pair);
 }
 for(size_t j=0;j<pairs.size();++j)if(!consumed[j]){
   bool blocked=false;
   for(size_t i=0;i<geometry.size();++i){
     const auto& g=geometry[i];
     if(!incomplete_geometry[i]&&!g.held&&g.value.current&&
        intersection(g.value.box,pairs[j].box)>.40*std::min(area(g.value.box),area(pairs[j].box))){blocked=true;break;}
   }
   if(blocked)continue;
   const auto& p=pairs[j];obs.push_back({p.box,p.code,p.score,p.depth,false,0,p});geometric.push_back(-1);pair_index.push_back(int(j));
 }
 const auto active=tracker.update(obs,now);std::vector<TowerDisplayResult> out;
 for(const auto& t:active){
   if(geometric[t.observation]>=0){
     auto g=geometry[geometric[t.observation]];g.value.id=t.id;
     g.identity_recovery=t.weak?"CURRENT_WEAK_OBSERVATION":"CURRENT_OBSERVATION";
     out.push_back(std::move(g));continue;
   }
   if(frame_input.size()>=32)continue;
   const auto& p=pairs[pair_index[t.observation]];
   TowerDisplaySample s;s.id=UINT64_MAX/2-t.id;s.box=p.box;s.type=p.code+" PARTIAL";
   s.action="NO_ACT";s.current=true;s.observed_pair_only=true;
   const auto& upper=p.layer[1].box;
   const bool top_detected=std::any_of(tops.begin(),tops.end(),[&](const auto& top){
     return topAboveBase(top,upper);
   });
   if(top_detected)s.type=p.code+"T PARTIAL";
   s.missing_slot=p.bottom_occluded?0:2;s.missing_slot_state=p.bottom_occluded?"OCCLUDED":p.depth_unavailable?"DEPTH_UNAVAILABLE":top_detected?"TOP_DETECTED_UNVERIFIED":"GEOMETRY_UNVERIFIED";
   s.raw_veto_sources=p.depth_unavailable?"CURRENT_YOLO_PAIR,DEPTH_UNAVAILABLE,GEOMETRY_UNVERIFIED":p.bottom_occluded?
     "CURRENT_UPPER_SEG_DEPTH,BOTTOM_OCCLUDED,REFERENCE_BOTTOM,GEOMETRY_UNVERIFIED":
     "CURRENT_SEG_DEPTH_PAIR,GEOMETRY_UNVERIFIED,TOP_EVIDENCE_MISSING";
   if(top_detected)s.raw_veto_sources+=",CURRENT_TOP_MODEL_PROPOSAL,TOP_GEOMETRY_UNVERIFIED";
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
