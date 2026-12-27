#pragma once
// B132 tower-card display hysteresis.
//
// Measured problem (session 2026-12-21 22:37, 5644 geometry frames, see
// docs/b132_card_display_flicker.md): in preview mode the displayed tower card
// set was a pure per-frame mirror of the acquisition. Every frame whose
// segmentation produced no mask, whose depth/size audit rejected the block, or
// whose CAD fit failed removed the card for exactly that frame and the next
// frame put it back: 170 on/off transitions of `tower_display_count` /
// `tower_card_current_*`, 86 off-runs of which 38 were a single frame long.
//
// This header adds an explicit display-state hysteresis on top of the cards
// that the semantic tracker and the observed-pair preview already produced. It
// never creates, promotes, or refreshes evidence: a card with no current
// observation is emitted as a labelled HOLD whose age is bounded and reported,
// and it is dropped the moment fresh contradictory evidence arrives.
//
// Rule (frame period measured at p50 = 33.35 ms, p99 = 33.35 ms -> 30 Hz):
//   appear    : an observed-only card (no CAD fit, YOLO+depth pair only) needs
//               `appear_frames` = 2 consecutive fresh frames before it is
//               shown, unless it continues a card displayed in the previous
//               frame or takes over a held outline. A single-frame observed
//               blip therefore cannot flash a card. Cards backed by a current
//               CAD fit / measured chain are shown immediately: they are a real
//               measurement, not a pairing hypothesis.
//   disappear : a displayed card is kept as a HOLD while fewer than
//               `disappear_frames` = 4 consecutive frames lack a fresh
//               observation (the 4th consecutive miss hides it), and never
//               longer than `max_hold_ns` = 150 ms (~4.5 frames at 30 Hz). Both
//               limits are evaluated on the acquisition stamp, so a stalled
//               pipeline expires the hold instead of freezing it.
//   stale     : if the gap since the previous update exceeds
//               `stale_gap_ns` = 250 ms, the vote memory is discarded. Old
//               observations are never reused as fresh votes (STALE -> UNKNOWN).
//   cancel    : a hold is dropped in the same frame that (a) the same ID is
//               observed fresh again, (b) a fresh card with another ID overlaps
//               the held box (the object is under new measurement, so there is
//               no double card), or (c) a fresh observation of that ID changed
//               its layer code (structure contradiction).
//
// A held card is never "current": `observed_slot_tracks` and
// `measured_slot_tracks` are cleared, `anchor_valid` is false,
// `metric_full_observed` is false, the action becomes NO_ACT and the visual
// category becomes HISTORY (grey, dashed). It can therefore not enter a strict
// pose, a team verdict, or any "verified" path.
#include <nvwa_common/b132_observed_tower.hpp>
#include <nvwa_common/preview_tower_semantics.hpp>
#include <algorithm>
#include <array>
#include <cstdint>
#include <string>
#include <vector>
namespace nvwa::b132 {
struct CardStabilityRule {
  int appear_frames=2;
  int disappear_frames=4;
  int64_t max_hold_ns=150000000LL;
  int64_t stale_gap_ns=250000000LL;
};
class CardDisplayStability {
  struct Entry {
    uint64_t id=0;
    std::array<double,4> box{};
    std::string code;
    TowerDisplayResult last;
    int fresh_streak=0;   // consecutive processed frames with a fresh observation
    int missing_streak=0; // consecutive processed frames without one
    bool displayed=false; // displayed in the previous processed frame
    bool observed=false;  // fresh in the current frame
    int64_t last_fresh_stamp=0;
  };
  CardStabilityRule rule_;
  std::vector<Entry> entries_;
  int64_t last_=0;
  static bool usable(const TowerDisplayResult& t){
    return area(t.value.box)>0.&&
      std::all_of(t.value.box.begin(),t.value.box.end(),[](double v){return std::isfinite(v);});
  }
  // The drawn layer code (e.g. "RR", "RB", "RT") of a display type string.
  // Public: the node records the pre-hysteresis card list with the same
  // extraction, so the recorder and the rule cannot drift apart.
  public:
  static std::string layerCode(const std::string& type){
    return towerLayerCode(type);
  }
  private:
  static std::string codeOf(const TowerDisplayResult& t){
    return layerCode(t.value.type);
  }
  static double cover(const std::array<double,4>& a,const std::array<double,4>& b){
    const double n=intersection(a,b),small=std::min(area(a),area(b));
    return small>0.?n/small:0.;
  }
  static bool sameObject(const std::array<double,4>& a,const std::array<double,4>& b){
    return iou(a,b)>=.30||cover(a,b)>=.55;
  }
  // Boxes that intersect at all. Used ONLY to DEFER an unverified pairing card
  // while a held outline is on screen, never to cancel a hold: getting the
  // deferral wrong costs at most one bounded hold (<= max_hold_ns) of a
  // hypothesis card, while drawing it would put two cards on one object.
  static bool intersects(const std::array<double,4>& a,const std::array<double,4>& b){
    return intersection(a,b)>0.;
  }
  // Display-only hold: no current slot identity, no anchor, no measurement, no
  // action. Mirrors the existing SHORT_DISPLAY_HOLD contract.
  static void downgrade(TowerDisplayResult& t){
    t.held=true;t.confirming=true;t.action_held=false;t.current_veto=true;
    t.current_source_id=0;
    t.value.current=false;
    t.value.anchor={};t.value.anchor_valid=false;
    t.value.rigid_box=false;t.value.partial_supported=false;
    t.value.metric_full_observed=false;t.value.bottom_out_of_frame=false;
    t.value.cropped_extent_valid=false;t.value.cropped_extent={};
    t.value.remembered_full=false;t.value.projected_history=false;
    t.value.projected_unconfirmed=false;t.value.common_model=false;
    t.value.single_slot_history=false;t.value.current_rgbd_pair=false;
    t.value.observed_slot_tracks={};t.value.measured_slot_tracks={};
    t.value.action="NO_ACT";t.value.measured_top_action="UNKNOWN";
    t.value.missing_slot=-1;t.value.missing_slot_state="CARD_DISPLAY_HOLD";
    t.value.missing_extent_valid=false;t.value.missing_depth_support=false;
    t.value.missing_extent={};t.value.projection_reason="CARD_DISPLAY_HOLD";
    t.value.raw_veto_sources="CARD_DISPLAY_HOLD,NOT_CURRENT,NOT_FULL_MEASURED";
    t.visual_category="HISTORY";
    t.semantic_action="UNKNOWN";t.semantic_state="UNKNOWN";t.semantic_age_ns=-1;
    t.direction_p={};t.structure_p={};
    t.top_action_raw="UNKNOWN";t.top_action_visual="UNKNOWN";
    t.top_action_pending="UNKNOWN";t.top_action_streak=0;
    t.top_action_current=false;t.base_identity_reused=false;
    t.image_supported=false;t.current_pair_corroborated=false;
    if(t.veto_sources.find("CARD_DISPLAY_HOLD")==std::string::npos)
      t.veto_sources+=(t.veto_sources.empty()?"":",")+std::string("CARD_DISPLAY_HOLD");
  }
  public:
  const CardStabilityRule& rule()const{return rule_;}
  void setRule(const CardStabilityRule& r){rule_=r;}
  // Remembered identities; bounded CPU and bounded memory (<= 32).
  size_t size()const{return entries_.size();}
  void reset(){entries_.clear();last_=0;}
  // Continuous image stream, new VO origin: keep only fresh vote counts.
  // A missing observation on the next frame cannot emit an old-world hold.
  void clearGeometry(){
    entries_.erase(std::remove_if(entries_.begin(),entries_.end(),
      [](const Entry& e){return !e.observed;}),entries_.end());
    for(auto& e:entries_){
      e.last={};e.displayed=false;e.box={};e.code.clear();
    }
  }
  std::vector<TowerDisplayResult> update(const std::vector<TowerDisplayResult>& shown,int64_t now){
    std::vector<TowerDisplayResult> out;
    if(now<=0||shown.size()>32){reset();return {};}
    if(last_&&now<=last_)reset();                         // clock not monotonic
    if(last_&&now-last_>rule_.stale_gap_ns)entries_.clear(); // votes are STALE
    const int64_t previous_frame=last_;
    last_=now;
    for(auto& e:entries_)e.observed=false;
    // 1. Fresh observations extend or create an identity. Only a card that is
    //    backed by this frame's evidence counts; a hold from an earlier stage
    //    is passed through untouched below.
    std::vector<TowerDisplayResult> passthrough;
    std::vector<uint64_t> carried;
    for(const auto& t:shown){
      if(t.held||!t.value.current){passthrough.push_back(t);carried.push_back(t.value.id);continue;}
      if(!usable(t))continue;
      auto e=std::find_if(entries_.begin(),entries_.end(),
        [&](const Entry& x){return x.id==t.value.id;});
      if(e==entries_.end()){
        if(entries_.size()>=32)continue;
        entries_.push_back(Entry{});
        e=entries_.end()-1;
        e->id=t.value.id;
      }
      e->fresh_streak=(previous_frame>0&&e->last_fresh_stamp==previous_frame)
        ?e->fresh_streak+1:1;
      e->missing_streak=0;e->observed=true;
      e->last_fresh_stamp=now;e->last=t;e->box=t.value.box;e->code=codeOf(t);
    }
    // A hold already carried by an earlier stage is that stage's to release;
    // this rule never re-times it and never emits a second copy.
    const auto carried_id=[&](uint64_t id){
      return std::find(carried.begin(),carried.end(),id)!=carried.end();
    };
    // 2. A card displayed in the previous frame but not observed now may be
    //    held, within both the consecutive-miss and the age limit.
    std::vector<bool> hold(entries_.size(),false);
    for(size_t j=0;j<entries_.size();++j){
      auto& e=entries_[j];
      if(e.observed||carried_id(e.id))continue;
      e.fresh_streak=0;
      e.missing_streak=(previous_frame>0&&e.last_fresh_stamp==previous_frame)
        ?1:e.missing_streak+1;
      if(!e.displayed)continue;
      if(e.missing_streak>=rule_.disappear_frames)continue;
      if(now-e.last_fresh_stamp>rule_.max_hold_ns)continue;
      hold[j]=true;
    }
    // 3. Which observed identities are drawn this frame (the appear vote)?
    //    A measured card (CAD fit / measured chain, i.e. not observed_pair_only)
    //    is a measurement and is drawn at once. A pairing-only card (YOLO+box
    //    pairing, no CAD fit) is a hypothesis: it needs `appear_frames`
    //    consecutive fresh frames unless it already continues a card that was
    //    displayed in the previous frame.
    //
    //    Measured over the two sessions of 2026-12-22 (1035 + 1150 frames):
    //    34 consecutive-frame identity swaps, every one of them a measured
    //    (CAD, "RT") card replaced for one frame by a pairing-only (YOLO+depth,
    //    "RR") card of the SAME object — the drawn box jumped ~190 px and the
    //    layer label flipped for a single frame while the card count stayed 1
    //    (docs/b132_card_display_flicker.md §7). The cause was here: taking
    //    over a held outline bypassed the appear vote, so the hypothesis took
    //    the frame from the measurement.
    std::vector<bool> keep(entries_.size(),false);
    for(size_t i=0;i<entries_.size();++i){
      const auto& e=entries_[i];
      if(!e.observed)continue;
      // Two consecutive unique, strong seam observations also supply two
      // votes, even though the tracker emits nothing on the first frame.
      // A mutual two-layer re-match already includes a confirmed identity
      // and two current independent masks. Old votes and holds were cleared.
      // For a confirmed pair, an independent current RGB seam, foreground
      // boundary and token can supply the appearance vote. Keep it partial.
      if(!e.last.value.observed_pair_only||e.displayed||
         (rule_.appear_frames==2&&e.last.current_pair_corroborated)||
         e.fresh_streak>=rule_.appear_frames){keep[i]=true;continue;}
    }
    //    A pairing-only card that is NOT already on screen is also withheld
    //    while a held outline stands on screen next to it (boxes intersect):
    //    the held card has recent measured evidence, the incoming card is a
    //    hypothesis, and drawing both would put two cards on one object. This
    //    only defers the hypothesis — it is drawn as soon as the hold expires
    //    (<= max_hold_ns) or the held identity is refreshed. A measured card is
    //    never withheld this way.
    for(size_t i=0;i<entries_.size();++i){
      if(!keep[i])continue;
      const auto& e=entries_[i];
      if(!e.last.value.observed_pair_only||e.displayed)continue;
      for(size_t j=0;j<entries_.size();++j)
        if(j!=i&&hold[j]&&entries_[j].id!=e.id&&intersects(entries_[j].box,e.box)){
          keep[i]=false;break;
        }
    }
    // 4. A hold is cancelled only by a fresh card that is actually drawn in
    //    this frame and overlaps it (strict same-object test): the object is
    //    under new measurement, so the stale outline must not be drawn beside
    //    it and must not survive as a second identity. A fresh card that is
    //    withheld leaves the held outline on screen (labelled, bounded, grey)
    //    instead of blanking the card for one frame.
    for(size_t j=0;j<entries_.size();++j)if(hold[j])for(size_t i=0;i<entries_.size();++i)
      if(keep[i]&&entries_[i].id!=entries_[j].id&&sameObject(entries_[i].box,entries_[j].box)){
        hold[j]=false;break;
      }
    for(size_t j=0;j<entries_.size();++j)if(hold[j])keep[j]=true;
    // 5. Emit in identity order with the hysteresis evidence attached.
    std::vector<size_t> order(entries_.size());
    for(size_t i=0;i<order.size();++i)order[i]=i;
    std::sort(order.begin(),order.end(),[&](size_t a,size_t b){return entries_[a].id<entries_[b].id;});
    for(size_t index:order){
      const auto& e=entries_[index];
      if(!keep[index])continue;
      TowerDisplayResult t=e.last;
      t.card_hysteresis=e.observed?std::string("CURRENT"):std::string("HELD");
      t.card_votes_fresh=e.fresh_streak;
      t.card_votes_missing=e.missing_streak;
      if(e.observed){t.card_hold_age_ms=0;}
      else{
        if(now<e.last_fresh_stamp)continue;
        downgrade(t);
        t.card_hold_age_ms=(now-e.last_fresh_stamp)/1000000LL;
      }
      out.push_back(std::move(t));
    }
    for(const auto& t:passthrough)out.push_back(t);
    // 6. Forget every identity that is neither observed now nor displayed now.
    for(size_t i=0;i<entries_.size();++i)entries_[i].displayed=keep[i];
    entries_.erase(std::remove_if(entries_.begin(),entries_.end(),
      [&](const Entry& e){return carried_id(e.id)||(!e.observed&&!e.displayed);}),entries_.end());
    return out;
  }
};
} // namespace nvwa::b132
