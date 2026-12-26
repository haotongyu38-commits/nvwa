#pragma once
#include <nvwa_common/preview_display_kalman.hpp>
#include <nvwa_common/preview_categorical_filter.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>
#include <deque>
namespace nvwa {
struct TowerDisplaySample {
 uint64_t id=0; std::array<double,4> box{};
 std::string type,action; bool current=false;
 std::array<double,3> anchor{}; bool anchor_valid=false;
 bool rigid_box=false; // exact extent of the current filtered CAD vertices
 bool partial_supported=false; // current visible lower-layer evidence, not full certification
 bool metric_full_observed=false,bottom_out_of_frame=false;
 bool cropped_extent_valid=false;std::array<double,4> cropped_extent{};
 bool remembered_full=false; // output only; not new structure evidence
 int missing_slot=-1; // bottom=0, top=2; middle is currently measured
 std::string missing_slot_state;
 bool missing_extent_valid=false,missing_depth_support=false;
 std::array<double,4> missing_extent{};
 bool projected_history=false; // display only, never current measurement
 bool common_model=false;
 std::string projection_reason;
 std::array<uint64_t,3> measured_slot_tracks{};
 bool single_slot_history=false;
 bool projected_unconfirmed=false; // current nominal outline only; NOT structure evidence
 std::array<uint64_t,3> observed_slot_tracks{}; // current independent CADs only
 std::string raw_veto_sources;
 std::string measured_top_action="UNKNOWN"; // current independent top observation; never a whole-tower advisory
 bool current_rgbd_pair=false; // two independently verified bases, without synthetic slot IDs
 bool observed_pair_only=false; // current YOLO+depth group, geometry is UNKNOWN
};
enum class CurrentRgbdPairAppendResult { Rejected, Added, Merged };

inline std::string towerLayerCode(const std::string& type){
  std::string_view code=type;
  if(code.rfind("STANDARD ",0)==0)code.remove_prefix(9);
  else if(code.rfind("PENDING ",0)==0)code.remove_prefix(8);
  size_t n=0;
  while(n<3&&n<code.size()&&(code[n]=='R'||code[n]=='B'||code[n]=='T'))++n;
  return std::string(code.substr(0,n));
}

inline std::string currentPairBaseCode(const std::string& type){
  const auto code=towerLayerCode(type);
  return code.size()>=2&&code[0]!='T'&&code[1]!='T'?code.substr(0,2):std::string{};
}

inline double currentPairBoxCoverage(const std::array<double,4>& outer,
    const std::array<double,4>& inner){
  const double area=(inner[2]-inner[0])*(inner[3]-inner[1]);
  if(!(area>0.))return 0.;
  const double w=std::max(0.,std::min(outer[2],inner[2])-std::max(outer[0],inner[0]));
  const double h=std::max(0.,std::min(outer[3],inner[3])-std::max(outer[1],inner[1]));
  return w*h/area;
}

// Geometry assembly creates a partial chain before the independent B131
// pair result. Merge only when both measured boxes, the upper 3-D anchor and
// the two-base color code identify that exact same current chain.
inline CurrentRgbdPairAppendResult appendOrMergeCurrentRgbdPair(
    std::vector<TowerDisplaySample>& current,
    const std::array<std::array<double,4>,2>& boxes,const std::array<int,2>& colors,
    const std::array<double,3>& upper_center,uint64_t* source_id=nullptr){
  if(source_id)*source_id=0;
  if(!(upper_center[2]>0.)||
     !std::all_of(upper_center.begin(),upper_center.end(),[](double x){return std::isfinite(x);}))
    return CurrentRgbdPairAppendResult::Rejected;
  for(size_t k=0;k<2;++k){
    const auto& b=boxes[k];
    if((colors[k]!=0&&colors[k]!=1)||!(b[2]>b[0]&&b[3]>b[1])||
       !std::all_of(b.begin(),b.end(),[](double x){return std::isfinite(x);}))
      return CurrentRgbdPairAppendResult::Rejected;
  }
  const std::string pair_code{colors[0]?'B':'R',colors[1]?'B':'R'};
  const std::array<double,4> pair_box{{
    std::min(boxes[0][0],boxes[1][0]),std::min(boxes[0][1],boxes[1][1]),
    std::max(boxes[0][2],boxes[1][2]),std::max(boxes[0][3],boxes[1][3])}};
  std::vector<size_t> owners;
  for(size_t i=0;i<current.size();++i){
    const auto& s=current[i];
    // This acquisition already assigned the observed layer to a pair.
    // Reject duplicates before they can mutate even a different owner.
    if(s.current_rgbd_pair){
      if(currentPairBoxCoverage(s.box,boxes[0])>=.50||
         currentPairBoxCoverage(s.box,boxes[1])>=.50)return CurrentRgbdPairAppendResult::Rejected;
      continue;
    }
    if(!s.id||!s.current||!s.anchor_valid||s.metric_full_observed||s.partial_supported||
       s.projected_history||s.remembered_full||s.observed_pair_only||
       s.type.find("WRONG")!=std::string::npos||currentPairBaseCode(s.type)!=pair_code)continue;
    double d2=0.;
    for(size_t k=0;k<3;++k){
      const double d=s.anchor[k]-upper_center[k];
      d2+=d*d;
    }
    if(!std::isfinite(d2)||d2>.0100)continue;
    if(currentPairBoxCoverage(s.box,boxes[0])<.50||
       currentPairBoxCoverage(s.box,boxes[1])<.50)continue;
    owners.push_back(i);
  }
  if(owners.size()>1)return CurrentRgbdPairAppendResult::Rejected;
  if(owners.size()==1){
    auto& s=current[owners.front()];
    s.box=pair_box;
    s.type=pair_code+" PARTIAL";
    s.action="NO_ACT";
    s.current=true;
    s.anchor=upper_center;
    s.anchor_valid=true;
    s.rigid_box=false;
    s.partial_supported=false;
    s.metric_full_observed=false;
    s.measured_slot_tracks={};
    s.observed_slot_tracks[2]=0;
    s.current_rgbd_pair=true;
    s.missing_slot=2;
    s.missing_slot_state="SIZE_UNKNOWN";
    s.missing_extent_valid=false;
    s.missing_depth_support=false;
    s.projected_history=false;
    s.projected_unconfirmed=false;
    s.remembered_full=false;
    s.common_model=false;
    s.projection_reason.clear();
    s.single_slot_history=false;
    s.measured_top_action="UNKNOWN";
    s.raw_veto_sources="TWO_CURRENT_RGBD_BASES,TOP_EVIDENCE_MISSING";
    if(source_id)*source_id=s.id;
    return CurrentRgbdPairAppendResult::Merged;
  }
  for(const auto& existing:current)for(const auto& b:boxes){
    const double area=(b[2]-b[0])*(b[3]-b[1]);
    const double w=std::max(0.,std::min(existing.box[2],b[2])-std::max(existing.box[0],b[0]));
    const double h=std::max(0.,std::min(existing.box[3],b[3])-std::max(existing.box[1],b[1]));
    if(w*h>=.50*area)return CurrentRgbdPairAppendResult::Rejected;
  }
  if(current.size()>=32)return CurrentRgbdPairAppendResult::Rejected;
  uint64_t id=UINT64_MAX;
  while(std::any_of(current.begin(),current.end(),[&](const auto& sample){return sample.id==id;}))--id;
  TowerDisplaySample pair{id,pair_box,pair_code+" PARTIAL","NO_ACT",true,upper_center,true,true};
  pair.current_rgbd_pair=true;
  pair.missing_slot=2;
  pair.missing_slot_state="SIZE_UNKNOWN";
  pair.raw_veto_sources="TWO_CURRENT_RGBD_BASES,TOP_EVIDENCE_MISSING";
  current.push_back(std::move(pair));
  if(source_id)*source_id=id;
  return CurrentRgbdPairAppendResult::Added;
}

inline bool appendCurrentRgbdPair(std::vector<TowerDisplaySample>& current,
    const std::array<std::array<double,4>,2>& boxes,const std::array<int,2>& colors,
    const std::array<double,3>& upper_center){
  return appendOrMergeCurrentRgbdPair(current,boxes,colors,upper_center)!=
    CurrentRgbdPairAppendResult::Rejected;
}
// Current independently measured base; only a prior complete measurement
// with the same slot identity may select this hypothesis.
struct TowerSingleSlotCandidate {
 uint64_t track=0;
 int slot=-1;
 char color='?';
 std::array<double,4> box{};
 std::array<double,3> middle{};
};
struct TowerDisplayResult {TowerDisplaySample value;bool held=false,confirming=false,action_held=false,current_veto=false;std::string visual_category;std::array<double,3> direction_p{};std::array<double,2> structure_p{};
 std::string semantic_action="UNKNOWN",semantic_state="UNKNOWN",veto_sources;
 int64_t semantic_age_ns=-1;
 uint64_t current_source_id=0; // current input namespace, not display ID
 const char* identity_recovery="NONE";
 std::string top_action_raw="UNKNOWN",top_action_visual="UNKNOWN",top_action_pending="UNKNOWN";
 int top_action_streak=0;bool top_action_current=false,base_identity_reused=false;
 bool image_supported=false; // current image-only support for a held outline; never physical evidence
 // B132 display-state hysteresis evidence. Diagnostic only: never a measurement,
 // never a promotion. CURRENT means this frame carried the evidence; HELD means
 // the card is a bounded, labelled hold with no current evidence at all.
 std::string card_hysteresis;
 int card_hold_age_ms=-1; // ms since the last fresh observation; 0 when CURRENT, -1 when not audited
 int card_votes_fresh=0,card_votes_missing=0;
 bool current_pair_corroborated=false; // B132 appearance vote only, never a pose
};
// Semantic state belongs to the associated object, not the current rectangle.
 // Evidence timestamps describe freshness; they never erase an associated model.
 struct TowerModel {
   std::deque<std::string> types;
   PreviewCategoricalFilter<2> structure;
   PreviewCategoricalFilter<3> direction;
   std::string visual_category;
   std::string measured_full_type;
   int64_t type_seen=0,action_seen=0,visual_seen=0,measured_full_at=0;
   int empty_slot=-1,empty_streak=0;
   std::array<uint64_t,3> full_slot_tracks{};
    std::string evidence_action="UNKNOWN",evidence_type;
    std::array<uint64_t,3> evidence_slots{};
    int64_t evidence_at=0;
 };
struct TowerImageLayer {int color;std::array<double,4> box;};
class TowerSemanticDisplay {
 struct Entry : TowerModel {
   TowerDisplaySample stable,raw;
   int64_t seen=0,box_seen=0;
   // Association only. A mask can move the search window, never the
   // measured pose, evidence time, output rectangle or semantic state.
   int64_t image_stamp=0;
   bool image_reconnectable=false,image_ambiguous=false;
   double vx=0.,vy=0.;
   std::array<double,4> image_box{};
   std::array<DisplayKalmanAxis,4> filter;
   // Constant-velocity anchor prediction used for association only. It never
   // replaces a measurement and never creates evidence: it only lets a moving
   // camera keep associating the current observation with the same tower
   // instead of minting a new identity, which would reset every accumulated
   // semantic verdict.
   std::array<double,3> anchor_velocity{};
   int64_t anchor_stamp=0;
   // Visual top direction is separate from tower identity and action gates.
   std::string top_visual="UNKNOWN",top_pending="UNKNOWN",action_pending="UNKNOWN";
   int top_streak=0,action_streak=0;
   int64_t top_seen=0;
 };
 struct IdentityMemory {
   uint64_t id;
   std::array<double,4> box;
   std::array<double,3> anchor;
   std::string type;
   int64_t stamp;
 };
 std::vector<IdentityMemory> identities_;
 std::vector<Entry> tracks_;int64_t last_=0;uint64_t serial_=0;
 static bool valid(const TowerDisplaySample& s){
   return s.id&&s.current&&std::all_of(s.box.begin(),s.box.end(),[](double x){return std::isfinite(x);})&&s.box[2]>s.box[0]&&s.box[3]>s.box[1];
 }
 static int actionIndex(const std::string& s){return s=="KEEP"?0:s=="QUARTER_TURN"?1:s=="HALF_TURN"?2:-1;}
 static bool knownAction(const std::string& s){return actionIndex(s)>=0;}
 static int kind(const std::string& s){
   if(s.rfind("STANDARD ",0)==0)return 3;
   if(s.find(" WRONG")!=std::string::npos)return 2;
   return 1;
 }
 static double overlap(const std::array<double,4>& a,const std::array<double,4>& b){
   const double inter=std::max(0.,std::min(a[2],b[2])-std::max(a[0],b[0]))*
     std::max(0.,std::min(a[3],b[3])-std::max(a[1],b[1]));
   const double den=(a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-inter;
   return den>0.?inter/den:0.;
 }
 // Fraction of the SMALLER box covered by the intersection. When a tower loses
 // its bottom layer the drawn box keeps its top edge and only rises from
 // below, so the surviving box sits almost entirely inside the previous one
 // while IoU stays low because the areas differ a lot. Judging identity by IoU
 // alone therefore rejects exactly the transition that is the same tower.
 static double containment(const std::array<double,4>& a,const std::array<double,4>& b){
   const double inter=std::max(0.,std::min(a[2],b[2])-std::max(a[0],b[0]))*
     std::max(0.,std::min(a[3],b[3])-std::max(a[1],b[1]));
   const double smaller=std::min((a[2]-a[0])*(a[3]-a[1]),(b[2]-b[0])*(b[3]-b[1]));
   return smaller>0.?inter/smaller:0.;
 }
 static bool measuredPair(const TowerDisplaySample& s){
   const auto& ids=s.observed_slot_tracks;
   return valid(s)&&s.anchor_valid&&
     (s.current_rgbd_pair||(ids[0]&&ids[1]&&ids[0]!=ids[1]))&&!ids[2]&&
     !s.metric_full_observed&&!s.projected_history&&!s.partial_supported&&
     (s.type=="BB PARTIAL"||s.type=="RR PARTIAL"||s.type=="BR PARTIAL"||s.type=="RB PARTIAL");
 }
 static bool follows(const std::array<double,4>& a,const std::array<double,4>& b,int64_t dt){
   if(dt<0||dt>240000000LL)return false;
   const double w=a[2]-a[0],h=a[3]-a[1],u=b[2]-b[0],v=b[3]-b[1];
   if(!(w>0&&h>0&&u>.55*w&&u<1.8*w&&v>.72*h&&v<1.4*h))return false;
   const double dx=(a[0]+a[2]-b[0]-b[2])/(w+u),dy=(a[1]+a[3]-b[1]-b[3])/(h+v);
   return std::hypot(dx,dy)<=std::min(.83,.18+dt*1.e-8)&&overlap(a,b)>.08;
 }
 static bool inSearch(const Entry& e,const std::array<double,4>& box,int64_t now){
   const auto dt=now-e.image_stamp;
   if(follows(e.image_box,box,dt))return true;
   if(dt<50000000LL||dt>180000000LL)return false;
   auto predicted=e.image_box;
   const double w=predicted[2]-predicted[0],h=predicted[3]-predicted[1];
   const double dx=std::clamp(e.vx*dt,-.65*w,.65*w);
   const double dy=std::clamp(e.vy*dt,-.30*h,.30*h);
   for(int k=0;k<4;++k)predicted[k]+=k%2?dy:dx;
   return overlap(predicted,box)>.22&&follows(predicted,box,dt);
 }
 static void followMasks(Entry& e,const std::vector<TowerImageLayer>& masks,int64_t now){
   if(!measuredPair(e.raw)||now-e.seen>750000000LL||masks.size()>32)return;
   // Raw segmentation is an image-only identity cue. It may follow a prior
   // measured pair through CAD/PnP dropouts, but can never add a layer or
   // refresh depth, CAD, structure, pose, or action evidence.
   const auto& old=e.image_box;
   const double w=old[2]-old[0],h=old[3]-old[1];
   if(!(w>1.&&h>1.))return;
   double dx=0.,dy=0.;int count=0,presence=0;
   for(const auto& layer:masks){
     const auto& b=layer.box;
     const double width=b[2]-b[0],height=b[3]-b[1];
     if(!(width>1.&&height>1.))continue;
     if(layer.color==2){
       // A TOP/merged-class box may keep an old partial outline visible only
       // when it still covers that measured pair. It is presence-only unless
       // its extent is close enough to safely follow the image translation.
       if(containment(old,b)<.72&&overlap(old,b)<.20)continue;
       if(width>.60*w&&width<1.55*w&&height>.32*h&&height<1.30*h){
         const double x=(b[0]+b[2]-old[0]-old[2])*.5;
         const double y=(b[1]+b[3]-old[1]-old[3])*.5;
         const std::array<double,4> moved{old[0]+x,old[1]+y,old[2]+x,old[3]+y};
         if(inSearch(e,moved,now)||(containment(old,b)>.72&&overlap(old,b)>.20)){
           if(count&&(std::abs(x-dx/count)>.24*std::max(w,width)||
                      std::abs(y-dy/count)>.14*h)){
             e.image_ambiguous=true;return;
           }
           dx+=x;dy+=y;++count;continue;
         }
       }
       ++presence;continue;
     }
     if(layer.color<0||layer.color>1||
        !(width>.60*w&&width<1.55*w&&height>.32*h&&height<1.30*h))continue;
     double y=(b[1]+b[3]-old[1]-old[3])*.5;
     if(height>.78*h){
       if(e.raw.type[0]!=e.raw.type[1]||layer.color!=int(e.raw.type[0]=='B'))continue;
     }else{
       const auto elapsed=now-e.image_stamp;
       const double relative=y-(elapsed<=180000000LL?std::clamp(e.vy*elapsed,-.30*h,.30*h):0.);
       if(height>.68*h||std::abs(relative)<.07*h||
          layer.color!=int(e.raw.type[relative>0?0:1]=='B'))continue;
       y-=std::copysign(.25*h,relative);
     }
     const double x=(b[0]+b[2]-old[0]-old[2])*.5;
     const std::array<double,4> moved{old[0]+x,old[1]+y,old[2]+x,old[3]+y};
     // After a longer detector dropout, a layer still contained by the
     // prior extent is sufficient for image-only following. Comparing the
     // box after shifting it to this mask makes a distant same-color tower
     // match itself and marks both identities as ambiguous.
     if(!inSearch(e,moved,now)&&containment(old,b)<.65)continue;
     if(count&&(std::abs(x-dx/count)>.24*std::max(w,width)||std::abs(y-dy/count)>.14*h)){
       e.image_ambiguous=true;return;
     }
     dx+=x;dy+=y;++count;
   }
   if(presence>1){e.image_ambiguous=true;return;}
   if(count&&now>e.image_stamp){
     e.vx=dx/count/(now-e.image_stamp);e.vy=dy/count/(now-e.image_stamp);
     for(int k=0;k<4;++k)e.image_box[k]+=(k%2?dy:dx)/count;
     e.image_stamp=now;
   }else if(presence==1&&now>e.image_stamp){
     // A compatible merged/TOP mask proves only that the old image region
     // remains occupied. Keep the previous box, but refresh no geometry.
     e.vx=e.vy=0.;e.image_stamp=now;
   }
 }
 static bool reconnect(const Entry& e,const TowerDisplaySample& s,int64_t now){
   if(e.image_ambiguous||!measuredPair(s)||!measuredPair(e.raw)||s.type!=e.raw.type||
      now-e.seen>750000000LL||!inSearch(e,s.box,now))return false;
   // A pan changes optical XYZ rapidly but preserves radial distance.
   const auto& a=e.raw.anchor;const auto& b=s.anchor;
   const double range=std::hypot(a[0],a[1],a[2]),other=std::hypot(b[0],b[1],b[2]);
   const double move=std::hypot(b[0]-a[0],b[1]-a[1],b[2]-a[2]);
   return a[2]>0&&b[2]>0&&std::abs(range-other)<.09&&move<.07+3.8e-9*(now-e.seen);
 }
 static bool spatial(const TowerDisplaySample& a,const TowerDisplaySample& b){
   if(!a.anchor_valid||!b.anchor_valid||overlap(a.box,b.box)<.40)return false;
   double d=0.;for(int i=0;i<3;++i){const double v=a.anchor[i]-b.anchor[i];d+=v*v;}
   return std::isfinite(d)&&d<.065*.065;
 }
 static void push(std::deque<std::string>& q,const std::string& s,size_t max){
   q.push_back(s);if(q.size()>max)q.pop_front();
 }
 static int count(const std::deque<std::string>& q,const std::string& s){return int(std::count(q.begin(),q.end(),s));}
 static void updateBox(Entry& e,const TowerDisplaySample& s,int64_t now,bool reset){
   const auto& b=s.box;
   if(s.rigid_box){
     // Already filtered in 3D. A second independent 2D filter would
     // produce an envelope that no longer encloses the rendered CAD.
     e.stable.box=b;e.stable.rigid_box=true;e.box_seen=now;e.filter={};return;
   }
   // Current fallback geometry must not inherit obsolete image pixels.
   if(e.stable.rigid_box){e.stable.box=b;e.filter={};e.stable.rigid_box=false;e.box_seen=now;return;}
   e.stable.rigid_box=false;
   const std::array<double,4> z{{(b[0]+b[2])*.5,(b[1]+b[3])*.5,b[2]-b[0],b[3]-b[1]}};
   const double dt=e.box_seen>0?std::min(.10,(now-e.box_seen)*1e-9):0.;
   if(reset||dt<=0.)e.filter={};
   const double jump=std::clamp(.12*std::max(z[2],z[3]),20.,100.);
   std::array<double,4> q{};
   for(int k=0;k<4;++k)q[k]=e.filter[k].update(z[k],dt,k<2?6.:11.,k<2?75.:30.,k<2?90.:50.,jump);
   q[2]=std::max(4.,q[2]);q[3]=std::max(4.,q[3]);
   e.stable.box={q[0]-q[2]*.5,q[1]-q[3]*.5,q[0]+q[2]*.5,q[1]+q[3]*.5};
   e.box_seen=now;
 }
public:
 void reset(){tracks_.clear();identities_.clear();last_=0;}
 // Loss of reference revokes physical evidence without resetting identity.
 void invalidateGravityEvidence(){identities_.clear();for(auto& e:tracks_){
   e.direction=PreviewCategoricalFilter<3>{};e.structure=PreviewCategoricalFilter<2>{};
   e.top_visual=e.top_pending=e.action_pending="UNKNOWN";
   e.top_streak=e.action_streak=0;e.top_seen=0;
   e.types.clear();e.stable.action="UNKNOWN";e.action_seen=0;e.type_seen=0;
   e.measured_full_at=0;e.measured_full_type.clear();e.full_slot_tracks={};
   e.evidence_action="UNKNOWN";e.evidence_type.clear();e.evidence_slots={};e.evidence_at=0;
   e.empty_slot=-1;e.empty_streak=0;
 }}
 std::vector<TowerDisplayResult> update(const std::vector<TowerDisplaySample>& input,int64_t now,
     const std::vector<TowerSingleSlotCandidate>& single_slots={},
     const std::vector<TowerImageLayer>* image_layers=nullptr,bool allow_display_hold=true,
     bool show_current_measurement=false){
   if(now<=0||input.size()>32){reset();return {};}
   if(now<=last_)reset();
   // Physical evidence expires on the original schedule. Keep only a bounded
   // identity record through a processing or detection gap.
   if(now-last_>1000000000LL)tracks_.clear();
   identities_.erase(std::remove_if(identities_.begin(),identities_.end(),
     [&](const auto& x){return now-x.stamp>5000000000LL;}),identities_.end());
   last_=now;
   std::vector<bool> used(tracks_.size(),false);
   const bool multi_scene=input.size()>1||tracks_.size()>1;
   const auto slotCount=[](const auto& ids){
     return std::count_if(ids.begin(),ids.end(),[](uint64_t x){return x!=0;});
   };
   auto unique=[&](size_t i){
     if(!valid(input[i])||std::count_if(input.begin(),input.end(),[&](const auto& x){return x.id==input[i].id;})!=1)return false;
     if(multi_scene)for(size_t j=0;j<input.size();++j)if(j!=i&&valid(input[j]))
       for(uint64_t k:input[i].observed_slot_tracks)if(k&&
         std::find(input[j].observed_slot_tracks.begin(),input[j].observed_slot_tracks.end(),k)!=input[j].observed_slot_tracks.end())
         return false; // competing claims on one physical layer are not two towers
     return true;
   };
   std::vector<bool> eligible(input.size(),false);
   for(size_t i=0;i<input.size();++i)eligible[i]=unique(i);
   // Source IDs are hints only: CAD and fallback IDs live in different
   // namespaces and must not become the object's permanent identity.
   std::vector<std::vector<double>> costs(input.size(),std::vector<double>(tracks_.size(),1e6));
   for(size_t i=0;i<input.size();++i)if(eligible[i])for(size_t j=0;j<tracks_.size();++j){
     const auto& s=input[i];const auto& e=tracks_[j];const auto& t=e.raw;
     const auto age=now-e.seen;if(age>1000000000LL)continue;
     const double iou=overlap(s.box,t.box);
     const bool same=s.id==t.id,metric=s.anchor_valid&&t.anchor_valid;
     int shared=0,conflicting=0,base_shared=0,base_conflicts=0;
     bool top_conflict=false;
     for(size_t k=0;k<3;++k)if(s.observed_slot_tracks[k]&&t.observed_slot_tracks[k]){
       if(s.observed_slot_tracks[k]==t.observed_slot_tracks[k]){++shared;if(k<2)++base_shared;}
       else {++conflicting;if(k<2)++base_conflicts;else top_conflict=true;}
     }
     // TOP detector identity may change with its appearance. Preserve the
     // tower ID only when independently measured base identity corroborates it.
     const bool base_pair=base_shared==2&&!base_conflicts;
     const bool top_remap=top_conflict&&!base_conflicts&&
       (base_pair||(base_shared==1&&same&&metric));
     const bool rgbd_bridge=(image_layers||s.current_rgbd_pair||t.current_rgbd_pair)&&
       measuredPair(s)&&measuredPair(t)&&s.type==t.type&&metric&&iou>=.50;
     if(multi_scene&&!rgbd_bridge){
       // Physical IDs, not appearance or a nominal layer-height translation,
       // distinguish adjacent full/partial towers. Do not inherit a different
       // observed stack's history even when the 2-D rectangles overlap.
       if(slotCount(s.observed_slot_tracks)&&slotCount(t.observed_slot_tracks)){
         if(!shared||base_conflicts||(conflicting&&!top_remap))continue;
       }else if(!same||!metric)continue;
     }
     double distance=0.;
     if((s.current_rgbd_pair||t.current_rgbd_pair)&&!rgbd_bridge)continue;
     if(metric){
       // Predict the track anchor to the current acquisition. While the
       // camera moves, the raw inter-frame displacement alone exceeds this
       // gate and the tower is re-created under a new identity, which resets
       // every accumulated semantic verdict. The step is bounded so a stale
       // or implausible velocity cannot capture a different object.
       std::array<double,3> predicted=t.anchor;
       if(e.anchor_stamp>0&&now>e.anchor_stamp&&now-e.anchor_stamp<=200000000LL){
         const double pdt=(now-e.anchor_stamp)*1e-9;
         for(int k=0;k<3;++k){
           const double step=std::clamp(e.anchor_velocity[k],-2.5,2.5)*pdt;
           if(std::isfinite(step))predicted[k]+=std::clamp(step,-.12,.12);
         }
       }
       for(int k=0;k<3;++k){const double d=s.anchor[k]-predicted[k];distance+=d*d;}
       distance=std::sqrt(distance);
       // A one-base TOP remap needs tight actual spatial evidence; do not
       // let the nominal-height exception justify a different tower.
       if(top_remap&&!base_pair&&(!std::isfinite(distance)||distance>.065||iou<.45))continue;
       // The identity anchor is the centre of the LOWEST visible block, so a
       // chain that gains or loses a layer moves it by exactly that layer
       // height (350 mm for a base or middle, 200 mm for the top). When the
       // camera advances and the bottom block leaves the frame, the anchor
       // therefore jumps one layer and the association used to fail, minting
       // a new identity and discarding the measured-full history that bridges
       // the partial view. Forgive only a displacement that matches a known
       // layer step along the dominant axis; every other offset still counts
       // as a different object.
       if(multi_scene&&!shared&&(!std::isfinite(distance)||distance>.065||iou<.45))continue;
       if(std::isfinite(distance)&&distance>.040&&(!multi_scene||shared>0)){
         int axis=0;double mag=0.;
         for(int k=0;k<3;++k){const double a=std::abs(s.anchor[k]-predicted[k]);if(a>mag){mag=a;axis=k;}}
         for(int l=0;l<2;++l){
           const double layer=l==0?.20:.35;
           for(int sgn=-1;sgn<=1;sgn+=2){
             std::array<double,3> q=predicted;q[size_t(axis)]+=sgn*layer;
             double d2=0.;for(int k=0;k<3;++k){const double d=s.anchor[k]-q[k];d2+=d*d;}
             d2=std::sqrt(d2);
             if(std::isfinite(d2)&&d2<distance)distance=d2;
           }
         }
       }
       if(!std::isfinite(distance)||distance>.18)continue;
     }
     // A high-overlap current observation can bridge an upstream ID or
     // namespace change. Weak-overlap candidates require metric support.
     // No association from class strings alone.
     // A near-identical 3D anchor is stronger identity evidence than a 2D box
     // overlap: the drawn box legitimately changes shape when the same
     // physical tower switches between a full and a partial chain. Without
     // this, every full<->partial transition can mint a new identity and
     // reset the accumulated verdict. Only evidence already present is used.
     const bool anchor_match=metric&&distance<=.040;
     // A tower that loses its bottom layer keeps its top edge and rises from
     // below, so the smaller box is almost fully inside the larger one even
     // when IoU is low. Accept that containment as identity evidence, also
     // when no metric anchor exists because the cropped block has no CAD.
     const bool nested=containment(s.box,t.box)>=.80;
     if((!anchor_match&&iou<.15&&!nested)||
        (!same&&iou<.45&&(!metric||distance>.065)&&!nested))continue;
     if(!metric&&!same&&iou<.60&&!nested)continue;
     if(metric&&distance>.10&&iou<.60)continue;
     costs[i][j]=.75*(1.-iou)+.22*(metric?std::min(1.,distance/.18):.65)+
       .12*double(age)/1e9+(same?0.:.06);
     if(multi_scene)costs[i][j]-=.40*shared+(base_pair?.20:0.);
   }
   if(multi_scene){
     // With incomplete identities two observations may still compete for
     // the same old history. A near tie must start fresh, not transfer a
     // direction/complete-state posterior by input iteration order.
     for(auto& row:costs){
       double best=1e6,second=1e6;
       for(double x:row){if(x<best){second=best;best=x;}else if(x<second)second=x;}
       if(best<1.25&&second-best<.10)std::fill(row.begin(),row.end(),1e6);
     }
     for(size_t j=0;j<tracks_.size();++j){
       double best=1e6,second=1e6;
       for(const auto& row:costs){const double x=row[j];if(x<best){second=best;best=x;}else if(x<second)second=x;}
       if(best<1.25&&second-best<.10)for(auto& row:costs)row[j]=1e6;
     }
   }
   const auto assoc=previewAssignment(costs);
   for(int j:assoc)if(j>=0)used[size_t(j)]=true;
   // B131: re-identify every eligible partial tower, not only tracks_[0]
   // in a one-observation scene. Mask following is association-only; a
   // reconnected entry starts with fresh semantic evidence and no old action.
   std::vector<uint64_t> recovered_ids(input.size(),0);
   if(image_layers&&!tracks_.empty()){
     for(size_t j=0;j<tracks_.size();++j){
       if(used[j]||!tracks_[j].image_reconnectable||now-tracks_[j].seen>750000000LL)continue;
       followMasks(tracks_[j],*image_layers,now);
     }
     std::vector<std::vector<bool>> reconnects(input.size(),std::vector<bool>(tracks_.size(),false));
     std::vector<size_t> row_count(input.size(),0),column_count(tracks_.size(),0);
     for(size_t i=0;i<input.size();++i)if(eligible[i]&&assoc[i]<0){
       for(size_t j=0;j<tracks_.size();++j){
         if(used[j]||!tracks_[j].image_reconnectable||!reconnect(tracks_[j],input[i],now))continue;
         reconnects[i][j]=true;++row_count[i];++column_count[j];
       }
     }
     // Only mutual one-to-one candidates may reuse a display serial. A tie
     // remains a fresh identity; never transfer history by input order.
     for(size_t i=0;i<input.size();++i)if(row_count[i]==1){
       for(size_t j=0;j<tracks_.size();++j)if(reconnects[i][j]&&column_count[j]==1){
         recovered_ids[i]=tracks_[j].stable.id;used[j]=true;break;
       }
     }
   }
   std::vector<std::vector<bool>> memory_matches(input.size(),
     std::vector<bool>(identities_.size(),false));
   std::vector<int> memory_rows(input.size()),memory_columns(identities_.size());
   std::vector<bool> dormant_recovered(input.size(),false);
   for(size_t i=0;i<input.size();++i)if(image_layers&&eligible[i]&&assoc[i]<0&&!recovered_ids[i]&&measuredPair(input[i])){
     for(size_t j=0;j<identities_.size();++j){
       const auto& memory=identities_[j];
       bool claimed=std::find(recovered_ids.begin(),recovered_ids.end(),memory.id)!=recovered_ids.end();
       for(size_t k=0;k<used.size();++k)if((used[k]||tracks_[k].image_ambiguous)&&tracks_[k].stable.id==memory.id)claimed=true;
       const auto& a=input[i].anchor;const auto& b=memory.anchor;
       const double distance=std::hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2]);
       const double radial=std::abs(std::hypot(a[0],a[1],a[2])-std::hypot(b[0],b[1],b[2]));
       if(claimed||input[i].type!=memory.type||
          overlap(input[i].box,memory.box)<.60||
          !std::isfinite(distance)||distance>.18||radial>.065)continue;
       memory_matches[i][j]=true;++memory_rows[i];++memory_columns[j];
     }
   }
   for(size_t i=0;i<input.size();++i)if(memory_rows[i]==1){
     for(size_t j=0;j<identities_.size();++j)if(memory_matches[i][j]&&memory_columns[j]==1){
       recovered_ids[i]=identities_[j].id;dormant_recovered[i]=true;
       for(size_t k=0;k<used.size();++k)if(tracks_[k].stable.id==recovered_ids[i])used[k]=true;
     }
   }
   std::vector<Entry> next;std::vector<TowerDisplayResult> out;
   for(size_t i=0;i<input.size();++i){
     if(!eligible[i])continue;auto s=input[i];Entry e;
     const bool fresh=assoc[i]<0;
     if(!fresh)e=tracks_[size_t(assoc[i])];
     else {e.stable=s;e.stable.id=recovered_ids[i]?recovered_ids[i]:++serial_;e.stable.action="UNKNOWN";e.type_seen=now;}
     const bool base_reused=!fresh&&(
       (s.observed_slot_tracks[0]&&s.observed_slot_tracks[0]==e.raw.observed_slot_tracks[0])||
       (s.observed_slot_tracks[1]&&s.observed_slot_tracks[1]==e.raw.observed_slot_tracks[1]));
     const bool consecutive=!fresh&&now-e.seen<=100000000LL;
     // Independent current top color is preferred; if the two current
     // sources disagree, neither is a reliable vote. This visual-only
     // filter is allowed on partial towers, never used to authorize action.
     std::string top_raw=s.observed_slot_tracks[2]?s.measured_top_action:"UNKNOWN";
     if(s.observed_slot_tracks[2]&&s.metric_full_observed&&knownAction(s.action)){
       if(!knownAction(top_raw))top_raw=s.action;
       else if(top_raw!=s.action)top_raw="UNKNOWN";
     }
     if(knownAction(top_raw)){
       if(consecutive&&e.top_pending==top_raw)++e.top_streak;
       else {e.top_pending=top_raw;e.top_streak=1;}
       e.top_streak=std::min(3,e.top_streak);
       if(e.top_streak>=3){e.top_visual=top_raw;e.top_seen=now;}
       else if(top_raw==e.top_visual)e.top_seen=now;
     }else{e.top_pending="UNKNOWN";e.top_streak=0;}
     if(!s.observed_slot_tracks[2]||!e.top_seen||now-e.top_seen>750000000LL)e.top_visual="UNKNOWN";
     // Update the association-only anchor velocity from the PREVIOUS raw
     // sample still carried in e.raw. Nothing here becomes a measurement.
     if(s.anchor_valid){
       if(!fresh&&e.raw.anchor_valid&&e.anchor_stamp>0&&now>e.anchor_stamp&&
          now-e.anchor_stamp<=200000000LL){
         const double vdt=(now-e.anchor_stamp)*1e-9;
         if(vdt>0.)for(int k=0;k<3;++k){
           const double v=(s.anchor[k]-e.raw.anchor[k])/vdt;
           if(std::isfinite(v))e.anchor_velocity[k]=
             .5*e.anchor_velocity[k]+.5*std::clamp(v,-2.5,2.5);
         }
       }else if(fresh){
         e.anchor_velocity={};
       }
       e.anchor_stamp=now;
     }
     // A projected nominal volume is not a measured cube. Require three
     // consecutive corroborating free-space samples before the display
     // promotes empty evidence. Veto historical green immediately.
     if(s.missing_slot_state=="EMPTY_CANDIDATE"&&(s.missing_slot==0||s.missing_slot==2)){
       if(!fresh&&e.empty_slot==s.missing_slot&&now-e.seen<=100000000LL)++e.empty_streak;
       else e.empty_streak=1;
       e.empty_slot=s.missing_slot;
       if(e.empty_streak>=3){
         const auto sep=s.type.find(' ');
         if(sep!=std::string::npos&&kind(s.type)==1){
           s.type=s.type.substr(0,sep)+" WRONG";s.action="NO_ACT";
           s.missing_slot_state="CONFIRMED_EMPTY";
         }
       }
     }else{e.empty_streak=0;e.empty_slot=-1;}
     if(s.metric_full_observed||s.partial_supported||kind(s.type)==2)push(e.types,s.type,7);
     const int old_kind=kind(e.stable.type),new_kind=kind(s.type);
     // A partial view is missing evidence, not an independent full/absent vote.
     if(new_kind==2||s.metric_full_observed||(new_kind==3&&s.partial_supported))e.structure.observe(new_kind==3?0:1,.78);
     bool changed=false;
     if(s.type==e.stable.type)e.type_seen=now;
     else if(new_kind!=1&&(
       (old_kind!=new_kind&&e.structure.supports(new_kind==3?0:1,.93,2))||
       (old_kind==new_kind&&count(e.types,s.type)>=4&&count(e.types,s.type)*2>int(e.types.size())))){
       e.stable.type=s.type;e.type_seen=now;changed=true;
     }
     // Physical full-chain evidence is independent of categorical debounce.
     if(new_kind==3&&s.metric_full_observed){
       e.measured_full_type=s.type;e.measured_full_at=now;e.full_slot_tracks=s.measured_slot_tracks;
     }
     // Positive contradiction invalidates remembered geometry immediately.
     if(new_kind==2){e.measured_full_type.clear();e.measured_full_at=0;e.full_slot_tracks={};}
     const bool structure_change=changed&&old_kind!=kind(e.stable.type);
     if(structure_change){e.direction.reset();e.stable.action="UNKNOWN";e.action_seen=0;if(new_kind==2){e.measured_full_type.clear();e.measured_full_at=0;e.full_slot_tracks={};}}
     // Hold the whole extent during a short missing-layer observation.
     // Color-only changes do not reset the geometric state.
     // Every rendered rectangle must follow the current acquisition, even
     // when the semantic state is historical. Never hold old image pixels.
     if(s.rigid_box||fresh||kind(e.stable.type)==new_kind)updateBox(e,s,now,structure_change);
     else {e.stable.box=s.box;e.stable.rigid_box=false;e.filter={};}
     e.stable.partial_supported=s.partial_supported;
     const bool current_structure=kind(e.stable.type)==new_kind&&new_kind!=1;
     const bool action_vote=current_structure&&new_kind==3&&s.metric_full_observed&&knownAction(s.action)&&
       (!knownAction(s.measured_top_action)||s.measured_top_action==s.action);
     if(!action_vote||structure_change){e.action_pending="UNKNOWN";e.action_streak=0;}
     if(new_kind==2&&kind(e.stable.type)==2){e.direction.reset();e.stable.action="NO_ACT";e.action_seen=0;}
     else if(action_vote){
       const int candidate=actionIndex(s.action);
       if(consecutive&&e.action_pending==s.action)++e.action_streak;
       else {e.action_pending=s.action;e.action_streak=1;}
       e.action_streak=std::min(3,e.action_streak);
       e.direction.observe(candidate);
       if(s.action==e.stable.action)e.action_seen=now;
       if(e.action_streak>=3&&e.direction.supports(candidate,knownAction(e.stable.action)?.95:.92,3)){
         e.stable.action=s.action;e.action_seen=now;
       }
     }
     const bool stale_action=knownAction(e.stable.action)&&now-e.action_seen>1000000000LL;
     auto shown=e.stable;shown.current=true;
     // Slot IDs are acquisition-local evidence, not debounced semantic state.
     // Copy the actual current observations (including zero for missing slots).
     shown.observed_slot_tracks=s.observed_slot_tracks;
     shown.missing_slot=s.missing_slot;shown.missing_slot_state=s.missing_slot_state;
     shown.projected_history=false;shown.projected_unconfirmed=false;shown.common_model=s.common_model;
     shown.projection_reason="NOT_PARTIAL";
     // A current confirmed missing layer always vetoes the suggestion,
     // regardless of the smoothed category. A mere partial view is history.
     if(kind(shown.type)==2||kind(shown.type)==1)shown.action="NO_ACT";
     const bool action_held=knownAction(shown.action)&&(stale_action||!current_structure||s.action!=shown.action||s.type!=shown.type||
       (knownAction(s.measured_top_action)&&s.measured_top_action!=shown.action));
     const bool confirming=s.type!=shown.type||!current_structure;
     // Structure certainty is independent of flip direction. Only a current
     // measured full chain (or explicitly marked history) earns green.
     shown.metric_full_observed=new_kind==3&&s.metric_full_observed&&s.type==shown.type;
     const auto& slots=s.measured_slot_tracks;
     const bool current_measured_display=show_current_measurement&&new_kind==3&&s.metric_full_observed&&
       !s.partial_supported&&s.missing_slot<0&&s.anchor_valid&&slots==s.observed_slot_tracks&&
       slots[0]&&slots[1]&&slots[2]&&slots[0]!=slots[1]&&slots[0]!=slots[2]&&slots[1]!=slots[2];
     if(current_measured_display&&confirming){
       shown.type=s.type;shown.metric_full_observed=true;shown.action="UNKNOWN";
     }
     if(kind(shown.type)==2)e.visual_category="WRONG";
     else if(kind(shown.type)!=3)e.visual_category="PENDING";
     else if(shown.metric_full_observed||e.measured_full_at>0)e.visual_category="COMPLETE";
     else e.visual_category="THREE_LAYER";
     e.visual_seen=now;
     // Recover a previously measured sequence only for an associated,
     // currently observed top+middle chain with the same visible suffix.
     // The associated object's structure is not erased by lack of evidence.
     const auto suffix=s.type.substr(0,s.type.find(' '));
     const bool matching_suffix=suffix.size()==2&&suffix.back()=='T'&&
       e.measured_full_type.size()>=suffix.size()&&
       e.measured_full_type.compare(e.measured_full_type.size()-suffix.size(),suffix.size(),suffix)==0;
     const bool crop_memory=s.bottom_out_of_frame&&new_kind==1&&matching_suffix&&
       e.measured_full_at>0;
     auto hue=e.visual_category;
     // Positive contradictory evidence is not a mere out-of-view observation.
     if((new_kind==2&&kind(shown.type)!=2)||s.missing_slot_state=="EMPTY_CANDIDATE")hue="PENDING";
     const auto seq=e.measured_full_type.rfind("STANDARD ",0)==0?e.measured_full_type.substr(9):std::string{};
     const auto& ext=s.missing_extent;
     const bool matching=seq.size()==3&&suffix.size()==2&&
       ((s.missing_slot==0&&seq.substr(1)==suffix)||(s.missing_slot==2&&seq.substr(0,2)==suffix));
     const bool extent_ok=s.missing_extent_valid&&std::all_of(ext.begin(),ext.end(),[](double x){return std::isfinite(x);})&&
       ext[2]>ext[0]&&ext[3]>ext[1]&&ext[0]<=s.box[0]+1.&&ext[1]<=s.box[1]+1.&&
       ext[2]>=s.box[2]-1.&&ext[3]>=s.box[3]-1.;
     const bool supported=s.missing_depth_support||s.missing_slot_state=="OUT_OF_FRAME"||
       s.missing_slot_state=="CLIPPED"||s.missing_slot_state=="OCCLUDED";
     const bool empty_evidence=s.missing_slot_state=="CONFIRMED_EMPTY"||s.missing_slot_state=="EMPTY_CANDIDATE";
     const bool fresh_history=supported||(e.measured_full_at>0&&now-e.measured_full_at<=1000000000LL);
     const bool slot_memory=new_kind==1&&matching&&extent_ok&&s.anchor_valid&&e.measured_full_at>0&&
       !empty_evidence&&fresh_history;
     if(new_kind==1)shown.projection_reason=empty_evidence?"EMPTY_VETO":
       s.missing_slot<0?"NO_SLOT":!s.anchor_valid?"NO_ANCHOR":
       e.measured_full_at<=0?"NO_MEASURED_HISTORY":!matching?"SEQUENCE_MISMATCH":
       !extent_ok?"INVALID_EXTENT":!fresh_history?"HISTORY_EXPIRED":"OK";
     if(slot_memory){
       shown.type=e.measured_full_type;shown.projected_history=true;
       shown.box=ext;shown.rigid_box=true;shown.action="NO_ACT";hue="COMPLETE";
     }else if(new_kind==1&&matching&&extent_ok&&s.anchor_valid&&e.measured_full_at>0&&
              !empty_evidence&&!fresh_history){
       // Keep the CURRENT nominal geometry outline when the slot probe
       // flickers after full evidence expires. Never keep its green certainty
       // or recommend an action. The observed per-layer boxes remain visible.
       shown.type=s.type;shown.box=ext;shown.rigid_box=true;
       shown.projected_unconfirmed=true;shown.action="NO_ACT";hue="PENDING";
     }else if(crop_memory&&!empty_evidence){
       shown.type=e.measured_full_type;shown.remembered_full=true;
       if(s.cropped_extent_valid){shown.box=s.cropped_extent;shown.rigid_box=true;}
       shown.action="NO_ACT";
     }else if(s.bottom_out_of_frame&&new_kind==1){
       shown.type=s.type;shown.action="NO_ACT";hue="PENDING";
     }else if(s.partial_supported||(new_kind==3&&!s.metric_full_observed)){shown.action="NO_ACT";}
     const bool limited=slot_memory||crop_memory||s.partial_supported||(new_kind==3&&!s.metric_full_observed)||(s.bottom_out_of_frame&&new_kind==1);
     out.push_back({shown,false,confirming||limited,action_held&&!limited,
       new_kind!=3||action_held||limited||!s.metric_full_observed,hue,e.direction.p,e.structure.p});
     auto& result=out.back();result.current_source_id=s.id;
     result.identity_recovery=dormant_recovered[i]?"DORMANT_RGBD_ID":
       recovered_ids[i]?"IMAGE_RECONNECT":!fresh?"ASSOCIATED":"NEW";
     result.base_identity_reused=base_reused;
     result.top_action_raw=top_raw;result.top_action_visual=e.top_visual;
     result.top_action_pending=e.top_pending;result.top_action_streak=e.top_streak;
     result.top_action_current=knownAction(top_raw)&&top_raw==e.top_visual&&e.top_streak>=3;
     auto reason=[&](bool active,const char* why){
       if(active){if(!result.veto_sources.empty())result.veto_sources+=",";result.veto_sources+=why;}
     };
     reason(new_kind!=3,"NOT_STANDARD_CURRENT");reason(!s.metric_full_observed,"NOT_FULL_MEASURED");
     reason(action_held,"ACTION_HELD");
     reason(stale_action,"ACTION_EXPIRED");
     reason(!current_structure,"STRUCTURE_NOT_CURRENT");
     reason(s.action!=shown.action,"ACTION_DISAGREEMENT");
     reason(s.type!=shown.type,"TYPE_DISAGREEMENT");
     reason(limited,"LIMITED_STRUCTURE");
     reason(slot_memory,"PROJECTED_SLOT_HISTORY");reason(crop_memory,"CROPPED_HISTORY");
     reason(s.partial_supported,"PARTIAL_BOTTOM_SUPPORTED");
     reason(new_kind==3&&!s.metric_full_observed,"STANDARD_NOT_FULL_METRIC");
     reason(s.bottom_out_of_frame&&new_kind==1,"BOTTOM_OUT_OF_FRAME");
     reason(confirming,"TYPE_UNCONFIRMED");reason(empty_evidence,"EMPTY_SLOT");
     reason(!knownAction(s.action),"RAW_DIRECTION_UNKNOWN");
     if(!s.raw_veto_sources.empty()){
       if(!result.veto_sources.empty())result.veto_sources+=",";
       result.veto_sources+=s.raw_veto_sources;
     }
     // Separate time-consistent physical hypothesis from strict current
     // advisory. Never promote a missing measurement or extend its lifetime.
     const bool current_known=!result.current_veto&&!result.confirming&&!result.action_held&&
       shown.metric_full_observed&&knownAction(shown.action)&&s.action==shown.action;
     int observed=0;bool same_slots=true;
     for(size_t k=0;k<3;++k)if(s.observed_slot_tracks[k]){
       ++observed;if(s.observed_slot_tracks[k]!=e.evidence_slots[k])same_slots=false;
     }
     const bool same_structure=(new_kind==3&&s.type==e.evidence_type)||
       (new_kind==1&&e.evidence_type==e.measured_full_type&&matching&&extent_ok&&supported);
     const bool contradiction=new_kind==2||empty_evidence||
       (new_kind==3&&s.type!=e.evidence_type)||
       (knownAction(s.action)&&s.action!=e.evidence_action)||
       (knownAction(s.measured_top_action)&&s.measured_top_action!=e.evidence_action)||
       (observed>0&&!same_slots);
     reason(knownAction(s.measured_top_action)&&knownAction(e.evidence_action)&&
       s.measured_top_action!=e.evidence_action,"CURRENT_TOP_CONTRADICTS_HISTORY");
     if(contradiction||!s.anchor_valid){
       e.evidence_action="UNKNOWN";e.evidence_type.clear();e.evidence_slots={};e.evidence_at=0;
     }
     if(current_known&&s.anchor_valid&&observed==3&&
        (!knownAction(s.measured_top_action)||s.measured_top_action==shown.action)){
       e.evidence_action=shown.action;e.evidence_type=s.type;
       e.evidence_slots=s.observed_slot_tracks;e.evidence_at=now;
       result.semantic_action=shown.action;result.semantic_state="CURRENT";result.semantic_age_ns=0;
     }else if(e.evidence_at>0&&now>=e.evidence_at&&now-e.evidence_at<=1000000000LL&&
              s.anchor_valid&&observed>=2&&same_slots&&same_structure&&!contradiction){
       result.semantic_action=e.evidence_action;result.semantic_state="HELD";
       result.semantic_age_ns=now-e.evidence_at;
     }else{
       // A lost or expired evidence chain must be re-established by a
       // current confirmed observation, not resurrected by later probes.
       e.evidence_action="UNKNOWN";e.evidence_type.clear();e.evidence_slots={};e.evidence_at=0;
     }
     e.image_reconnectable=image_layers!=nullptr;e.image_ambiguous=false;
     e.image_box=s.box;e.image_stamp=now;e.vx=e.vy=0.;
     e.raw=s;e.seen=now;next.push_back(std::move(e));
   }
   for(const auto& entry:next)if(image_layers&&measuredPair(entry.raw)){
     auto remembered=std::find_if(identities_.begin(),identities_.end(),
       [&](const auto& x){return x.id==entry.stable.id;});
     IdentityMemory memory{entry.stable.id,entry.raw.box,entry.raw.anchor,entry.raw.type,now};
     if(remembered!=identities_.end())*remembered=std::move(memory);
     else identities_.push_back(std::move(memory));
   }
   if(identities_.size()>64){
     std::stable_sort(identities_.begin(),identities_.end(),
       [](const auto& a,const auto& b){return a.stamp>b.stamp;});
     identities_.resize(64);
   }
   for(size_t j=0;j<tracks_.size();++j){
     auto e=tracks_[j];if(used[j]||now-e.seen>1000000000LL||next.size()>=32)continue;
     // Keep a just-measured two-base tower's grey "top unverified" outline
     // while a compatible current raw mask still supports its image region.
     // This is strictly display-only: no stale slot IDs, anchor, CAD, pose,
     // history, or action is exported. Without current image support the old
     // 120ms coast remains the hard fallback; with support, cap the hold at
     // 650ms (SIZE_UNKNOWN) / 450ms (CLIPPED).
     const bool top_unknown=e.raw.missing_slot_state=="SIZE_UNKNOWN";
     const bool top_clipped=e.raw.missing_slot_state=="CLIPPED";
     const bool partial_pair=measuredPair(e.raw)&&e.raw.missing_slot==2&&(top_unknown||top_clipped);
     const bool image_supported=partial_pair&&!e.image_ambiguous&&e.image_stamp>e.seen&&
       now>=e.image_stamp&&now-e.image_stamp<=100000000LL;
     const int64_t hold_limit=image_supported?(top_clipped?450000000LL:650000000LL):120000000LL;
     const bool short_top_pending=allow_display_hold&&partial_pair&&now>=e.seen&&now-e.seen<=hold_limit;
     bool current_conflict=false;
     if(short_top_pending)for(const auto& s:input)if(valid(s)){
       bool shared=false;
       for(size_t k=0;k<3;++k)if(s.observed_slot_tracks[k]&&e.raw.observed_slot_tracks[k]&&
           s.observed_slot_tracks[k]==e.raw.observed_slot_tracks[k])shared=true;
       double distance=1e9;
       if(s.anchor_valid&&e.raw.anchor_valid){
         distance=0.;for(int k=0;k<3;++k){const double d=s.anchor[k]-e.raw.anchor[k];distance+=d*d;}
         distance=std::sqrt(distance);
       }
       if(shared||overlap(s.box,e.raw.box)>.25||containment(s.box,e.raw.box)>.72||distance<.11){
         current_conflict=true;break;
       }
     }
     if(short_top_pending&&!current_conflict){
       auto shown=e.raw;
       auto held_box=e.stable.box;
       if(image_supported){
         const double raw_cx=(e.raw.box[0]+e.raw.box[2])*.5;
         const double raw_cy=(e.raw.box[1]+e.raw.box[3])*.5;
         const double image_cx=(e.image_box[0]+e.image_box[2])*.5;
         const double image_cy=(e.image_box[1]+e.image_box[3])*.5;
         const double w=e.image_box[2]-e.image_box[0],h=e.image_box[3]-e.image_box[1];
         const double dt=double(now-e.image_stamp);
         const double dx=image_cx-raw_cx+std::clamp(e.vx*dt,-.65*w,.65*w);
         const double dy=image_cy-raw_cy+std::clamp(e.vy*dt,-.30*h,.30*h);
         for(size_t k=0;k<4;++k)held_box[k]+=k%2?dy:dx;
       }
       shown.id=e.stable.id;shown.box=held_box;shown.type=e.raw.type;
       shown.action="NO_ACT";shown.current=false;shown.anchor={};shown.anchor_valid=false;
       shown.rigid_box=false;shown.partial_supported=false;shown.metric_full_observed=false;
       shown.bottom_out_of_frame=false;shown.cropped_extent_valid=false;shown.cropped_extent={};
       shown.remembered_full=false;shown.missing_slot=2;shown.missing_slot_state="SHORT_DISPLAY_HOLD";
       shown.missing_depth_support=false;shown.missing_extent_valid=false;shown.missing_extent={};
       shown.projected_history=false;shown.common_model=false;
       shown.projection_reason="SHORT_DISPLAY_HOLD";shown.measured_slot_tracks={};
       shown.observed_slot_tracks={};shown.single_slot_history=false;shown.projected_unconfirmed=false;
       shown.raw_veto_sources="DISPLAY_ONLY_IMAGE_HOLD,NOT_CURRENT,NOT_FULL_MEASURED";
       TowerDisplayResult held;held.value=std::move(shown);held.held=true;held.confirming=true;
       held.current_veto=true;held.visual_category="PENDING";held.direction_p=e.direction.p;
       held.structure_p=e.structure.p;held.image_supported=image_supported;
       held.veto_sources="DISPLAY_ONLY_IMAGE_HOLD,NOT_CURRENT,NOT_FULL_MEASURED";
       out.push_back(std::move(held));
     }
     // No stale pixels. One current base may bridge a SHORT chain loss,
     // only by a unique historical slot identity and compatible geometry.
     // Do not refresh full evidence or last assembled-chain timestamp.
     if(input.empty()&&tracks_.size()==1&&e.measured_full_at>0&&
        now-e.measured_full_at<=1000000000LL&&now-e.seen<=250000000LL&&
        e.measured_full_type.rfind("STANDARD ",0)==0&&e.measured_full_type.size()==12&&
        e.raw.anchor_valid&&e.empty_streak==0&&kind(e.raw.type)!=2&&
        e.raw.missing_slot_state!="EMPTY_CANDIDATE"&&e.raw.missing_slot_state!="CONFIRMED_EMPTY"){
       const TowerSingleSlotCandidate* match=nullptr;bool ambiguous=false;
       for(const auto& q:single_slots){
         if(q.slot<0||q.slot>1||!q.track||q.track!=e.full_slot_tracks[size_t(q.slot)]||
            q.color!=e.measured_full_type[9+q.slot]||
            !std::all_of(q.box.begin(),q.box.end(),[](double x){return std::isfinite(x);})||
            q.box[2]<=q.box[0]||q.box[3]<=q.box[1]||overlap(q.box,e.stable.box)<.40)continue;
         double dist=0.;for(int k=0;k<3;++k){const double v=q.middle[k]-e.raw.anchor[k];dist+=v*v;}
         if(!std::isfinite(dist)||dist>.18*.18)continue;
         if(match){ambiguous=true;break;}match=&q;
       }
       if(match&&!ambiguous){
         auto shown=e.stable;
         shown.type=e.measured_full_type;shown.box=match->box;shown.rigid_box=true;
         shown.anchor=match->middle;shown.anchor_valid=true;
         shown.action="UNKNOWN";shown.current=false;shown.metric_full_observed=false;
         shown.partial_supported=false;shown.remembered_full=false;shown.projected_history=true;
         // A single-slot bridge has exactly one current measured layer.
         // Do not leak the previously complete chain's three observed IDs.
         shown.observed_slot_tracks={};
         shown.observed_slot_tracks[size_t(match->slot)]=match->track;
         shown.measured_slot_tracks={};
         shown.single_slot_history=true;shown.common_model=false;shown.missing_slot=-1;
         shown.missing_slot_state="SINGLE_BASE_ANCHOR";shown.projection_reason="SINGLE_SLOT_HISTORY";
         out.push_back({shown,true,true,false,true,"COMPLETE",e.direction.p,e.structure.p});
         out.back().veto_sources="SINGLE_SLOT_HISTORY,NOT_FULL_MEASURED";
         e.evidence_action="UNKNOWN";e.evidence_type.clear();e.evidence_slots={};e.evidence_at=0;
       }
     }
     e.evidence_action="UNKNOWN";e.evidence_type.clear();e.evidence_slots={};e.evidence_at=0;
     next.push_back(std::move(e));
   }
   tracks_=std::move(next);return out;
 }
};
// Historical orientation is useful for review, but it is not a current
// recommendation. Keep the posterior and the legacy action unchanged for
// diagnostics; every user-visible current decision uses this gate.
inline std::string towerCurrentAdvisory(const TowerDisplayResult& t){
 if(t.held||t.confirming||t.action_held||t.current_veto||
    t.value.remembered_full||t.value.projected_history||t.value.projected_unconfirmed||t.value.partial_supported)return "UNKNOWN";
 return t.value.action;
}
// A green history rectangle must be visibly distinct from a measured full chain.
inline bool towerStructureHistory(const TowerDisplayResult& t){
 return t.visual_category=="COMPLETE"&&(t.held||t.value.remembered_full||!t.value.metric_full_observed);
}
// Legacy fallback has no measured-chain bit. A confirming STANDARD is not
// a current complete measurement; direction does not affect either category.
inline std::string towerDisplayCategory(const std::string& type,const std::string& /*action*/,bool held,bool confirming){
 if(held)return "HISTORY";
 if(type.find(" WRONG")!=std::string::npos)return "WRONG";
 if(type.rfind("STANDARD ",0)==0)return confirming?"THREE_LAYER":"COMPLETE";
 return "PENDING";
}
inline std::string towerDisplayActionFromFront(bool full,int direction,int front_color,bool red_team){
 if(!full)return "NO_ACT";
 if(front_color==0||front_color==1){
  if(direction<0||direction==1)return "QUARTER_TURN";
  return "UNKNOWN";
 }
 if(direction<0||direction>2)return "UNKNOWN";
 if(direction==1)return "QUARTER_TURN";
 return direction==(red_team?0:2)?"KEEP":"HALF_TURN";
}
inline std::string towerDisplayAction(bool full,int direction,bool pure_red_front,bool red_team){
 return towerDisplayActionFromFront(full,direction,pure_red_front?0:-1,red_team);
}
}

