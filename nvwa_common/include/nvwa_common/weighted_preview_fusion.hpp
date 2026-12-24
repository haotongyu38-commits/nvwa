#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>
#include <utility>

namespace nvwa {
using FusionScores=std::array<double,3>;
struct WeightedClass {
  FusionScores scores{};
  int id=-1;
  double support=0.;
};
inline double evidenceQuality(double x){return std::isfinite(x)?std::clamp(x,0.,1.):0.;}
inline int evidenceWinner(const FusionScores& s){
  int best=int(std::max_element(s.begin(),s.end())-s.begin());
  double second=0.;
  for(int i=0;i<3;++i)if(i!=best)second=std::max(second,s[i]);
  return s[best]>=.58&&s[best]-second>=.12?best:-1;
}
// Class-only recovery from a supported long span, not a full CAD pose.
// V3 has only two nominal material sizes. A single colored region with
// a supported 260--400 mm span is incompatible with TOP200. Do not use
// this fallback for oversized or ambiguous-color merged regions.
inline double baseSpanQuality(double span,double outline,int planes,bool veto,int color){
  if(!veto||(color!=0&&color!=1)||!std::isfinite(span)||!std::isfinite(outline)||
     span>.40||outline>.40)return 0.;
  const double s=std::max(span,planes>=2?outline:0.);
  if(s<=.26||s>.40)return 0.;
  return s>=.30?.75:.60;
}
// Compatibility scores, not calibrated probabilities. Depth base evidence
// supports both base colors equally; pure color alone never proves size.
inline WeightedClass weightedMaterial(int pose,double ps,int seg,double ss,
    double base_quality,double top_quality,int color,bool mixed,bool veto_top){
  WeightedClass out;
  double total=0.;
  auto vote=[&](double w,const FusionScores& v){
    total+=w;for(int i=0;i<3;++i)out.scores[i]+=w*v[i];
  };
  const double base=evidenceQuality(base_quality),top=evidenceQuality(top_quality);
  // With positive base-scale support, reliable pure RGB color resolves
  // the remaining two V3 classes even if both network votes disagree.
  if(veto_top&&base>=.60&&(color==0||color==1)&&!mixed){
    out.id=color;out.scores[color]=1.;out.scores[1-color]=.45*base/(.45*base+.15);
    out.support=.45*base+.15;return out;
  }
  // A current independently supported 200 mm face and coherent red/blue
  // split identify TOP irrespective of the raw network's red/blue label.
  // No exception to the physical veto, and never promote color alone.
  if(!veto_top&&base<=0.&&top>=.78&&mixed){
    out.id=2;out.scores[2]=1.;out.support=.45*top+.15;return out;
  }
  auto net=[&](int cls,double confidence,double weight){
    if(cls<0||cls>2)return;
    // A physically contradicted TOP vote cannot dilute valid BASE evidence.
    // Keep raw network output unchanged; this is compatibility fusion only.
    if(cls==2&&veto_top)return;
    if(cls!=2&&mixed&&top>=.75&&!veto_top)weight*=.35;
    FusionScores v{};v[cls]=1.;vote(weight*evidenceQuality(confidence),v);
  };
  net(pose,ps,.15);net(seg,ss,.25);
  if(base>0.||top>0.){
    const double q=std::max(base,top);
    vote(.45*q,{base/q,base/q,top/q});
  }
  if(mixed&&top>0.&&!veto_top)vote(.15,{0.,0.,1.});
  else if(base>0.&&(color==0||color==1)){
    FusionScores v{};v[color]=1.;vote(.15,v);
  }
  if(total<=0.)return out;
  for(auto& s:out.scores)s/=total;
  // A square visible subset of a 350 mm box may measure 200 mm.
  // For V3, require independent split-face evidence before confirming TOP.
  // A pure visible TOP face remains an unresolved candidate, not a BASE.
  if(veto_top||top<=0.||!mixed)out.scores[2]=0.;
  if(base<=0.)out.scores[0]=out.scores[1]=0.;
  out.support=total;
  // No measured size support: leave as a raw model candidate.
  if(base>0.||top>0.)out.id=evidenceWinner(out.scores);
  return out;
}
// Presentation-only mode hysteresis. Raw geometry and certification always
// use the current acquisition; no historical face is invented.
class PreviewFaceModeFilter {
  uint64_t track_=0;int64_t stamp_=0;size_t stable_=0,pending_=0;int count_=0;
public:
  void reset(){track_=0;stamp_=0;stable_=pending_=0;count_=0;}
  size_t update(uint64_t track,size_t raw,int64_t stamp){
    if(!track||raw<1||raw>3||stamp<=0){reset();return 0;}
    if(track!=track_||stamp<=stamp_||stamp-stamp_>150000000LL){
      reset();track_=track;stamp_=stamp;stable_=raw;return stable_;
    }
    stamp_=stamp;
    if(raw==stable_){pending_=0;count_=0;return stable_;}
    if(raw!=pending_){pending_=raw;count_=1;}
    else ++count_;
    if(count_>=3){stable_=pending_;pending_=0;count_=0;}
    return stable_;
  }
};
struct FusionObservation {
  std::array<double,4> box{};
  double depth=0.;
  WeightedClass cls;
  bool veto_top=false;
  std::array<double,3> center{};
  bool has_center=false;
  double edge=0.;
  int observed_color=-1;bool mixed=false;
  std::array<std::array<double,3>,8> recovery_vertices{};
  bool recovery_vertices_valid=false;
};
// B56: two independently fitted TOP candidates occupying the same
// metric volume and almost identical current image extent are duplicates,
// not two touching cubes. This deliberately does not match partial masks
// or merely nearby centers. No existing classification gate is changed.
inline bool duplicateMeasuredTop(const FusionObservation& a,const FusionObservation& b){
  const auto top=[](const FusionObservation& o){
    return o.has_center&&o.cls.id==2&&o.mixed&&!o.veto_top&&
      std::isfinite(o.edge)&&std::abs(o.edge-.20)<=.001&&
      std::all_of(o.center.begin(),o.center.end(),[](double v){return std::isfinite(v);})&&
      std::all_of(o.box.begin(),o.box.end(),[](double v){return std::isfinite(v);})&&
      o.box[2]>o.box[0]&&o.box[3]>o.box[1];
  };
  if(!top(a)||!top(b))return false;
  double d2=0.;for(int k=0;k<3;++k){const double d=a.center[k]-b.center[k];d2+=d*d;}
  if(d2>.001*.001)return false;
  const auto& x=a.box;const auto& y=b.box;
  const double inter=std::max(0.,std::min(x[2],y[2])-std::max(x[0],y[0]))*
    std::max(0.,std::min(x[3],y[3])-std::max(x[1],y[1]));
  const double uni=(x[2]-x[0])*(x[3]-x[1])+(y[2]-y[0])*(y[3]-y[1])-inter;
  return uni>0.&&inter/uni>=.90;
}
// New upper-preview tiers never enter the material or tower algorithms.
// Partial candidates need the existing independently supported span or
// inferred CAD plus current pure material; a raw network box cannot pass.
inline int upperPartialEvidence(const FusionObservation& o,bool has_cube,bool inferred,
    double span_quality,bool current_mask){
  if(!current_mask||o.mixed||(o.observed_color!=0&&o.observed_color!=1)||
     o.cls.id!=o.observed_color||!o.veto_top)return 0;
  // A single supported edge on a thin screen strip is not a block.
  const double width=o.box[2]-o.box[0],height=o.box[3]-o.box[1];
  if(!(width>0&&height>0&&width<=2.4*height&&height<=2.4*width))return 0;
  if(has_cube&&inferred&&o.edge>=.30&&o.edge<=.40)return 1;
  if(!has_cube&&span_quality>=.60)return 2;
  return 0;
}
struct StableMaterial {int id=-1;uint64_t track=0;int count=0;int display_id=-1;bool motion_compensated=false;int motion_source=0;};
struct TrackBoxPrediction {
  uint64_t track=0;std::array<double,4> box{};double quality=0.;int inliers=0;double rms=0.;
  int source=1;bool has_center=false;std::array<double,3> center{};
};
class WeightedMaterialTracker {
  struct Track {FusionObservation obs;FusionScores ema{};int id=-1,count=0;uint64_t track=0;int display_id=-1,miss=0,absent=0;int64_t seen=0;};
  std::vector<Track> prev_;
  int64_t last_=0;
  uint64_t next_=0;
  bool world_=false;
  static double boxOverlap(const std::array<double,4>& x,const std::array<double,4>& y){
    const double aa=(x[2]-x[0])*(x[3]-x[1]),bb=(y[2]-y[0])*(y[3]-y[1]);
    const double both=std::max(0.,std::min(x[2],y[2])-std::max(x[0],y[0]))*
      std::max(0.,std::min(x[3],y[3])-std::max(x[1],y[1]));
    return aa>0.&&bb>0.&&aa+bb>both?both/(aa+bb-both):0.;
  }
  static double boxOverlap(const FusionObservation& a,const FusionObservation& b){
    return boxOverlap(a.box,b.box);
  }
  double similarity(const FusionObservation& a,const FusionObservation& b,
      const TrackBoxPrediction* prediction=nullptr)const{
    if(a.has_center&&b.has_center){
      if(a.edge>0.&&b.edge>0.&&std::abs(a.edge-b.edge)>.06)return 0.;
      double sq=0.;for(int i=0;i<3;++i){const double d=a.center[i]-b.center[i];sq+=d*d;}
      if(world_&&contradicts(a,b))return 0.;
      const double quality=std::min(evidenceQuality(a.cls.support),evidenceQuality(b.cls.support));
      const double gate=world_?.085-.025*quality:.085;
      double score=std::isfinite(sq)&&sq<=gate*gate?1.-.45*std::sqrt(sq)/gate:0.;
      // Per-object LK is association-only when no odometry reference exists.
      // Current class, size, depth and mutual-uniqueness gates remain mandatory.
      if(prediction&&evidenceQuality(prediction->quality)>=.65&&(!world_||prediction->source>=2)&&
         !contradicts(a,b)&&a.edge>0.&&b.edge>0.&&std::abs(a.edge-b.edge)<=.03&&
         a.depth>0.&&b.depth>0.){
        const double overlap=boxOverlap(a.box,prediction->box);
        const double depth_gate=std::max(.18,.10*std::min(a.depth,b.depth));
        const double depth_delta=std::abs(a.depth-b.depth);
        const auto ratio=[](double x,double y){
          if(!(x>0.&&y>0.))return 1e9;
          return std::max(x,y)/std::min(x,y);
        };
        const double wr=ratio(a.box[2]-a.box[0],prediction->box[2]-prediction->box[0]);
        const double hr=ratio(a.box[3]-a.box[1],prediction->box[3]-prediction->box[1]);
        if(overlap>=.25&&depth_delta<=depth_gate&&wr<=1.50&&hr<=1.50)
          score=std::max(score,.77+.23*evidenceQuality(prediction->quality)*overlap);
      }
      return score;
    }
    if(world_)return 0.; // never mix pixel/depth fallback with world coordinates
    if(!(a.depth>0.&&b.depth>0.)||std::abs(a.depth-b.depth)>.12)return 0.;
    return boxOverlap(a,b);
  }
  static bool contradicts(const FusionObservation& a,const FusionObservation& b){
    return (a.edge>0.&&b.edge>0.&&std::abs(a.edge-b.edge)>.03)||
      (a.cls.id>=0&&b.cls.id>=0&&a.cls.id!=b.cls.id)||
      (a.veto_top&&b.cls.id==2)||(b.veto_top&&a.cls.id==2)||
      (a.edge>.30&&b.edge>.30&&a.observed_color>=0&&b.observed_color>=0&&
       a.observed_color!=b.observed_color);
  }
  bool imageSupport(const FusionObservation& a,const FusionObservation& b,
      const TrackBoxPrediction* prediction=nullptr)const{
    if(world_){
      if(a.has_center&&b.has_center&&similarity(a,b,prediction)>=.80)return true;
      return prediction&&prediction->source>=2&&evidenceQuality(prediction->quality)>=.65&&boxOverlap(a.box,prediction->box)>=.25;
    }
    const double overlap=prediction&&evidenceQuality(prediction->quality)>=.65?boxOverlap(a.box,prediction->box):boxOverlap(a,b);
    return overlap>=(prediction ? .25 : .40);
  }
public:
  void reset(){prev_.clear();last_=0;}
  // ROI hints only: never publish these as current observations. Optical frame
  // coordinates are short-lived and not a world-frame motion prediction.
  std::vector<std::array<double,4>> recoveryBoxes(int64_t now)const{
    std::vector<std::array<double,4>> out;
    if(world_||last_<=0||now<last_||now-last_>120000000LL)return out;
    for(const auto& t:prev_)if(t.obs.has_center&&t.obs.edge>0.&&t.seen>0&&now-t.seen<=150000000LL&&t.obs.cls.id>=0&&out.size()<8)out.push_back(t.obs.box);
    return out;
  }
  // Current optical-frame boxes seed LK only; they are never observations.
  // Do not use stale, absent or world-referenced tracks as flow sources.
  std::vector<TrackBoxPrediction> associationHints(int64_t now)const{
    std::vector<TrackBoxPrediction> out;
    if(last_<=0||now<=last_||now-last_>120000000LL)return out;
    for(const auto& t:prev_){
      const auto& b=t.obs.box;
      if(t.absent||!t.track||!t.obs.has_center||t.obs.edge<=0.||t.seen<=0||
         now<t.seen||now-t.seen>120000000LL||!(b[2]>b[0]&&b[3]>b[1])||
         !std::all_of(b.begin(),b.end(),[](double v){return std::isfinite(v);}))continue;
      TrackBoxPrediction hint;hint.track=t.track;hint.box=b;out.push_back(hint);
      if(out.size()>=16)break;
    }
    return out;
  }
  // Historical measured CAD vertices, for current-image search only.
  // Do not carry any previous class, mask or pose into new evidence.
  std::vector<std::array<std::array<double,3>,8>> recoveryWorldVertices(int64_t now)const{
    std::vector<std::array<std::array<double,3>,8>> out;
    if(!world_||last_<=0||now<=last_||now-last_>120000000LL)return out;
    for(const auto& t:prev_)if(t.obs.recovery_vertices_valid&&t.obs.cls.id>=0&&
      t.seen>0&&now-t.seen<=150000000LL&&out.size()<8)out.push_back(t.obs.recovery_vertices);
    return out;
  }
  std::vector<StableMaterial> update(const std::vector<FusionObservation>& obs,int64_t now,
      bool world=false,const std::vector<TrackBoxPrediction>& predictions={}){
    if(world!=world_||last_<=0||now<=last_||now-last_>120000000LL)reset();
    world_=world;
    last_=now;
    std::vector<StableMaterial> out(obs.size());
    if(obs.size()>32){reset();return out;}
    struct Best {
      int i=-1;double a=0.,b=0.;
      void offer(int j,double s){if(s>a){b=a;a=s;i=j;}else b=std::max(b,s);}
      bool unique()const{return i>=0&&a>=.5&&a-b>=.10;}
    };
    std::vector<Best> f(obs.size()),r(prev_.size());
    std::vector<double> affinities(obs.size()*prev_.size(),0.);
    std::vector<Best> strong_f(obs.size()),strong_r(prev_.size());
    std::vector<bool> contradiction(prev_.size(),false);
    std::vector<double> competing(prev_.size(),0.);
    std::vector<const TrackBoxPrediction*> prediction_by_prev(prev_.size(),nullptr);
    for(size_t j=0;j<prev_.size();++j){
      const auto it=std::find_if(predictions.begin(),predictions.end(),[&](const auto& p){
        return p.track==prev_[j].track&&evidenceQuality(p.quality)>=.65&&(!world_||p.source>=2);
      });
      if(it!=predictions.end())prediction_by_prev[j]=&*it;
    }
    for(size_t i=0;i<obs.size();++i)for(size_t j=0;j<prev_.size();++j){
      const auto& old=prev_[j];const auto& cur=obs[i];
      const auto* prediction=prediction_by_prev[j];
      double s=similarity(cur,old.obs,prediction);
      // A contradictory nearby object must retire the dormant identity, even
      // if the size/class gate makes its association score zero.
      const double overlap=prediction?boxOverlap(cur.box,prediction->box):boxOverlap(cur,old.obs);
      const bool spatially_near=world_?([&]{
        if(prediction&&prediction->source>=2&&overlap>=.25)return true;
        if(!cur.has_center||!old.obs.has_center)return false;
        double sq=0.;for(int k=0;k<3;++k){const auto d=cur.center[k]-old.obs.center[k];sq+=d*d;}
        return std::isfinite(sq)&&sq<=.085*.085;
      })():overlap>=.40&&std::abs(cur.depth-old.obs.depth)<=.12;
      if(spatially_near&&
         ((cur.edge>0.&&old.obs.edge>0.&&std::abs(cur.edge-old.obs.edge)>.03)||
          (cur.cls.id>=0&&old.obs.cls.id>=0&&cur.cls.id!=old.obs.cls.id)||
          (cur.veto_top&&old.obs.cls.id==2)||(world_&&contradicts(cur,old.obs))))contradiction[j]=true;
      if(old.absent){
        // Reacquire an identity only with strong same-size 3D and image support.
        // No predicted observation, class or manipulation evidence is emitted.
        if(now-old.seen>150000000LL||!cur.has_center||!old.obs.has_center||
           cur.edge<=0.||old.obs.edge<=0.||std::abs(cur.edge-old.obs.edge)>.03||
           s<.80||!imageSupport(cur,old.obs,prediction)||
           (cur.cls.id>=0&&old.obs.cls.id>=0&&cur.cls.id!=old.obs.cls.id)||
           (cur.veto_top&&old.obs.cls.id==2))s=0.;
      }
      affinities[i*prev_.size()+j]=s;
      competing[j]=std::max(competing[j],s);
      const int prior=old.display_id>=0?old.display_id:old.obs.cls.id;
      const int cls=cur.cls.id;
      const bool physical=cls>=0&&cls<=2&&cur.has_center&&old.obs.has_center&&
        cur.edge>0.&&old.obs.edge>0.&&std::abs(cur.edge-old.obs.edge)<=.03&&
        cls==prior&&evidenceWinner(cur.cls.scores)==cls&&
        (cls==2?cur.mixed&&!cur.veto_top:cur.observed_color==cls&&!cur.mixed);
      if(physical&&s>=.80&&imageSupport(cur,old.obs,prediction)){
        strong_f[i].offer(int(j),s);strong_r[j].offer(int(i),s);
      }
    }
    // ByteTrack-inspired cascade: reliable physical observations first,
    // weak or ambiguous ones only compete for remaining identities.
    // Preserve mutual uniqueness in each pass; no forced assignment.
    std::vector<int> assigned(obs.size(),-1);
    std::vector<bool> reserved(prev_.size(),false);
    for(size_t i=0;i<obs.size();++i)if(strong_f[i].unique()){
      const size_t j=size_t(strong_f[i].i);
      if(strong_r[j].unique()&&strong_r[j].i==int(i)){
        assigned[i]=int(j);reserved[j]=true;
      }
    }
    for(size_t i=0;i<obs.size();++i)for(size_t j=0;j<prev_.size();++j){
      if(assigned[i]>=0||reserved[j])continue;
      const double s=affinities[i*prev_.size()+j];
      f[i].offer(int(j),s);r[j].offer(int(i),s);
    }
    std::vector<Track> next;next.reserve(obs.size()+prev_.size());
    std::vector<bool> consumed(prev_.size(),false);
    for(size_t i=0;i<obs.size();++i){
      const auto& v=obs[i];Track t;
      const bool match=assigned[i]>=0||(f[i].unique()&&r[size_t(f[i].i)].unique()&&r[size_t(f[i].i)].i==int(i));
      const TrackBoxPrediction* matched_prediction=nullptr;
      if(match){
        const size_t j=size_t(assigned[i]>=0?assigned[i]:f[i].i);
        t=prev_[j];consumed[j]=true;matched_prediction=prediction_by_prev[j];
      }else {t.track=++next_;t.ema=v.cls.scores;}
      const bool flow_match=match&&matched_prediction&&
        evidenceQuality(matched_prediction->quality)>=.65&&boxOverlap(v.box,matched_prediction->box)>=.25;
      const int prior=t.display_id;
      const bool compatible=match&&!t.absent&&prior>=0&&v.has_center&&t.obs.has_center&&
        v.edge>0.&&t.obs.edge>0.&&std::abs(v.edge-t.obs.edge)<=.03&&
        std::abs(v.edge-(prior==2?.20:.35))<=.03&&
        similarity(v,t.obs,matched_prediction)>=.80&&imageSupport(v,t.obs,matched_prediction)&&
        !(prior==2&&v.veto_top)&&
        !(prior<2&&(v.mixed||(v.observed_color>=0&&v.observed_color!=prior)))&&
        (v.cls.id<0||v.cls.id==prior);
      t.obs=v;t.seen=now;t.absent=0;
      for(int k=0;k<3;++k)t.ema[k]=.55*v.cls.scores[k]+.45*t.ema[k];
      if(v.veto_top)t.ema[2]=0.;
      const int current=v.cls.id;
      // Keep a previously confirmed identity through at most two ambiguous
      // observations with CURRENT compatible CAD. Never confirm an ambiguous
      // acquisition, accumulate its score, or coast a missing observation.
      if(current<0||(v.veto_top&&current==2)){
        if(current<0&&compatible&&t.miss<2){++t.miss;t.ema=v.cls.scores;}
        else {t.id=-1;t.count=0;t.ema=v.cls.scores;t.display_id=-1;t.miss=0;}
      }else if(current!=t.id){
        t.id=current;t.count=1;t.ema=v.cls.scores;t.display_id=-1;t.miss=0;
      }else {
        if(t.miss>0){
          if(!compatible)t.count=0;
          t.ema=v.cls.scores;
        }
        t.count=std::min(t.count+1,1000);
      }
      const int confirmed=current>=0&&!(v.veto_top&&current==2)&&t.count>=3&&
        evidenceWinner(t.ema)==current?current:-1;
      if(confirmed>=0){t.display_id=confirmed;t.miss=0;}
      else if(current>=0){t.display_id=-1;t.miss=0;}
      // Held identity is only a structure/display hint, not current class evidence.
      out[i]={confirmed,t.track,t.count,t.display_id,flow_match,flow_match?matched_prediction->source:0};
      next.push_back(t);
    }
    // Retain dormant identities only if no current observation competes.
    // Missing evidence resets confirmation and display immediately.
    for(size_t j=0;j<prev_.size()&&next.size()<32;++j){
      auto t=prev_[j];
      if(consumed[j]||contradiction[j]||competing[j]>=.5||!t.obs.has_center||t.obs.edge<=0.||
         now-t.seen>150000000LL||++t.absent>2)continue;
      t.id=-1;t.count=0;t.display_id=-1;t.miss=0;t.ema={};
      next.push_back(t);
    }
    prev_=std::move(next);return out;
  }
};
// Structure previews may use a fresh compatible CAD and a bounded held
// class. They must mark the layer inferred; manipulation still uses id.
inline int towerPreviewClass(const FusionObservation& o,const StableMaterial& s){
  if(!o.has_center||!std::isfinite(o.edge)||o.edge<=0.)return -1;
  int id=s.id>=0?s.id:s.display_id;
  // A fresh CAD with positive independent material evidence may enter a
  // structural hypothesis before the temporal class reaches three hits.
  // Callers must mark this provisional layer inferred, never confirmed.
  if(id<0&&o.cls.id>=0&&o.cls.id<=2&&evidenceWinner(o.cls.scores)==o.cls.id&&
     (o.cls.id==2?o.mixed&&!o.veto_top:o.observed_color==o.cls.id&&!o.mixed))
    id=o.cls.id;
  if(id<0||id>2||std::abs(o.edge-(id==2?.20:.35))>.03||
    (id==2&&o.veto_top)||(id<2&&(o.mixed||(o.observed_color>=0&&o.observed_color!=id)))||
    (o.cls.id>=0&&o.cls.id!=id))return -1;
  return id;
}
struct StableFlip {bool ready=false;int count=0;double red=-1.,blue=-1.;};
class FlipStabilizer {
  uint64_t track_=0;int direction_=-1;
  int64_t start_=0,last_=0;
  std::vector<double> angles_;
public:
  void reset(){track_=0;direction_=-1;start_=last_=0;angles_.clear();}
  StableFlip update(uint64_t track,int direction,double red,int64_t now){
    if(!track||direction<0||direction>2||!std::isfinite(red)||red<0||red>180||
      std::abs(red-90.*direction)>15.1){reset();return {};}
    if(track!=track_||direction!=direction_||now<=last_||now-last_>120000000LL||
       (!angles_.empty()&&std::abs(red-angles_.back())>10.)){reset();start_=now;}
    track_=track;direction_=direction;last_=now;angles_.push_back(red);
    if(angles_.size()>5)angles_.erase(angles_.begin());
    auto a=angles_;std::sort(a.begin(),a.end());
    if(a.back()-a.front()>12.){reset();return {};}
    const double median=a[a.size()/2];
    return {a.size()>=5&&now-start_>=120000000LL,int(a.size()),median,180.-median};
  }
};
// Per-acquisition, per-identity diagnostic consensus. Missing or ambiguous
// observations are not carried forward, and duplicate IDs invalidate both.
// This does not select a target or authorize motion.
struct FlipObservation {uint64_t track=0;int direction=-1;double red=-1.;};
class TrackFlipConsensus {
  struct Entry {uint64_t track=0;FlipStabilizer filter;};
  std::vector<Entry> previous_;
public:
  void reset(){previous_.clear();}
  std::vector<StableFlip> update(const std::vector<FlipObservation>& obs,int64_t now){
    std::vector<StableFlip> out(obs.size());
    if(obs.size()>32){reset();return out;}
    std::vector<Entry> next;next.reserve(obs.size());
    for(size_t i=0;i<obs.size();++i){
      const auto& v=obs[i];
      if(!v.track||v.direction<0||v.direction>2||!std::isfinite(v.red)||
         v.red<0.||v.red>180.||std::abs(v.red-90.*v.direction)>15.1)continue;
      if(std::count_if(obs.begin(),obs.end(),[&](const auto& q){return q.track==v.track;})!=1)continue;
      Entry e;e.track=v.track;
      const auto old=std::find_if(previous_.begin(),previous_.end(),[&](const auto& q){return q.track==v.track;});
      if(old!=previous_.end())e=*old;
      out[i]=e.filter.update(v.track,v.direction,v.red,now);
      next.push_back(std::move(e));
    }
    previous_=std::move(next);return out;
  }
};
} // namespace nvwa
