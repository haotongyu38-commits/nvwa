// B129 temporal stabiliser: persistent object identity + short-horizon coasting.
//
// Purpose. Repeated replay showed that geometry decisions are individually
// defensible but not frame-to-frame consistent: a block with a valid CAD in
// one frame loses it in the next, then regains it. The render therefore
// flickers and any consumer that keys on object identity sees a new object
// every frame. This header fixes identity and display continuity without
// touching a single geometric threshold.
//
// Contract.
//  * Association is 3-D first (centre distance with a size-relative gate),
//    falling back to 2-D box overlap so a block that loses its CAD is still
//    matched to its own track instead of being renumbered.
//  * A track keeps one monotonic id for its whole life. Ids are never reused.
//  * Coasting is strictly bounded: at most `hold` missed frames, the held
//    cube is the last accepted one, and callers must mark it as inferred.
//    A coasted cube is never promoted to a measured size.
//  * Class is a majority vote over the track's recent observations, so a
//    single misclassified frame cannot flip a block's colour.
//
// This header is deliberately free of ROS, TensorRT and OpenCV.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>
#include <Eigen/Core>

#include "nvwa_common/physical_cad.hpp"

namespace nvwa {

struct TrackObservation {
  int class_id=-1;                 // detector class, -1 when unknown
  bool has_cube=false;             // false: 2-D box only
  Eigen::Vector3d center=Eigen::Vector3d::Zero();
  double edge=0.;
  double score=0.;
  float x1=0.f,y1=0.f,x2=0.f,y2=0.f;
  nvwa::LocalCube cube;           // used only when has_cube is true
};

struct TrackState {
  int id=0;                        // 0 means "no identity this frame"
  int class_id=-1;
  int hits=0,misses=0;
  bool confirmed=false;
  bool coasted=false;              // cube was held, not observed, this frame
  bool is_new=false;
  Eigen::Vector3d center=Eigen::Vector3d::Zero();
  double edge=0.;
  nvwa::LocalCube cube;            // last accepted cube (coasting source)
  bool has_cube=false;
};

class TowerTracker {
 public:
  void configure(int confirm_hits,int hold_frames,double smoothing){
    confirm_hits_=std::max(1,confirm_hits);
    hold_=std::max(0,hold_frames);
    alpha_=std::clamp(smoothing,0.05,1.0);
  }
  void reset(){
    tracks_.clear();next_id_=1;stamp_=0;started_=false;last_frame_=0;
  }

  // Match one observation. Returns the track state for this observation.
  // Call once per detection per frame; the first call with a new stamp_ns
  // closes the previous frame (ageing unmatched tracks).
  TrackState observe(uint64_t stamp_ns,const TrackObservation& o){
    roll(stamp_ns);
    TrackState out;
    const int best=match(o);
    if(best<0){
      Track t;
      t.id=next_id_++;
      t.class_id=o.class_id;
      t.center=o.center;t.edge=o.edge;
      t.x1=o.x1;t.y1=o.y1;t.x2=o.x2;t.y2=o.y2;
      t.hits=1;t.misses=0;t.coasts=0;t.vx=0;t.vy=0;t.matched_this_frame=true;
      t.last_stamp=stamp_ns;
      if(o.has_cube&&o.cube.edge>0.05){t.cube=o.cube;t.has_cube=true;}
      if(o.class_id>=0)t.votes[size_t(std::clamp(o.class_id,0,3))]+=1;
      out.id=t.id;out.is_new=true;out.hits=1;
      out.center=t.center;out.edge=t.edge;out.class_id=t.class_id;
      out.has_cube=t.has_cube;out.cube=t.cube;
      tracks_.push_back(t);
      out.confirmed=t.hits>=confirm_hits_;
      tracks_.back().confirmed=out.confirmed;
      return out;
    }
    auto& t=tracks_[size_t(best)];
    t.matched_this_frame=true;
    t.last_stamp=stamp_ns;
    t.misses=0;
    t.coasts=0;
    ++t.hits;
    t.vx=0.5f*t.vx+0.5f*((0.5f*(o.x1+o.x2))-(0.5f*(t.x1+t.x2)));
    t.vy=0.5f*t.vy+0.5f*((0.5f*(o.y1+o.y2))-(0.5f*(t.y1+t.y2)));
    t.x1=o.x1;t.y1=o.y1;t.x2=o.x2;t.y2=o.y2;
    if(o.class_id>=0){
      t.votes[size_t(std::clamp(o.class_id,0,3))]+=1;
      t.class_id=majority(t.votes,t.class_id);
    }
    if(o.has_cube&&o.cube.edge>0.05){
      // Smooth position only; never grow the edge on a smoothed basis.
      t.center=alpha_*o.center+(1.-alpha_)*t.center;
      t.edge=o.edge;
      t.cube=o.cube;t.has_cube=true;
      t.cube.center=t.center;
      t.score=o.score;
    }
    t.confirmed=t.hits>=confirm_hits_;
    out.id=t.id;out.is_new=false;out.hits=t.hits;
    out.class_id=t.class_id;out.center=t.center;out.edge=t.edge;
    out.has_cube=o.has_cube;out.cube=t.cube;
    out.confirmed=t.confirmed;
    return out;
  }

  // Look up the track covering a detection that produced no cube. Returns a
  // confirmed, unexpired track so the caller may hold the last cube.
  bool coast(uint64_t stamp_ns,const TrackObservation& o,TrackState& out){
    ++coast_stats_.calls;
    if(!started_){++coast_stats_.no_start;return false;}
    if(stamp_ns>stamp_)roll(stamp_ns);
    const int best=match(o);
    if(best<0){
      ++coast_stats_.no_track;
      // An empty track set is irreducible: the object is new and has no
      // history to hold onto. A populated set that still failed is a real
      // association loss and is worth chasing.
      if(tracks_.empty())++coast_stats_.no_track_empty;else ++coast_stats_.no_track_busy;
      return false;
    }
    auto& t=tracks_[size_t(best)];
    if(!t.confirmed){++coast_stats_.unconfirmed;return false;}
    if(!t.has_cube){++coast_stats_.no_cube;return false;}
    // Never coast on a degenerate cube: an unset edge would poison every
    // downstream size and projection computation.
    if(!(t.cube.edge>0.05)||!t.cube.center.allFinite()){++coast_stats_.degenerate;return false;}
    if(t.misses>hold_){++coast_stats_.expired;return false;}
    // Bounded hold: at most `hold_` consecutive coasted frames per track.
    if(t.coasts>=hold_){++coast_stats_.capped;return false;}
    ++coast_stats_.ok;
    out.id=t.id;out.class_id=t.class_id;out.hits=t.hits;out.misses=t.misses;
    out.confirmed=true;out.coasted=true;out.is_new=false;
    // Deliberately do NOT mark the track as matched. A coasted frame must
    // still age the track, otherwise a single stale box keeps re-triggering
    // the hold and the outline stays on screen after the object left.
    ++t.coasts;t.x1=o.x1;t.y1=o.y1;t.x2=o.x2;t.y2=o.y2;
    out.center=t.center;out.edge=t.edge;out.has_cube=true;out.cube=t.cube;
    return true;
  }

  size_t live()const{
    return size_t(std::count_if(tracks_.begin(),tracks_.end(),
      [](const Track& t){return t.misses<=0;}));
  }
  size_t confirmed()const{
    return size_t(std::count_if(tracks_.begin(),tracks_.end(),
      [](const Track& t){return t.confirmed&&t.misses<=0;}));
  }
  size_t size()const{return tracks_.size();}
  struct CoastStats {
    size_t calls=0,no_start=0,no_track=0,no_track_empty=0,no_track_busy=0,
           unconfirmed=0,no_cube=0,degenerate=0,expired=0,capped=0,ok=0;
  };
  const CoastStats& coast_stats()const{return coast_stats_;}

 private:
  struct Track {
    int id=0,class_id=-1;
    Eigen::Vector3d center=Eigen::Vector3d::Zero();
    double edge=0.,score=0.;
    float x1=0.f,y1=0.f,x2=0.f,y2=0.f;
    // Image-space velocity of the box centre, in pixels per frame. A camera
    // sweep moves every box by roughly this much, so predicting with it is
    // how association survives motion without widening any gate.
    float vx=0.f,vy=0.f;
    int hits=0,misses=0,coasts=0;
    bool confirmed=false,has_cube=false,matched_this_frame=false;
    uint64_t last_stamp=0;
    nvwa::LocalCube cube;
    std::array<int,4> votes{{0,0,0,0}};
  };

  void roll(uint64_t stamp_ns){
    if(!started_){
      started_=true;stamp_=stamp_ns;last_frame_=stamp_ns;
      for(auto& t:tracks_)t.matched_this_frame=false;
      return;
    }
    if(stamp_ns==stamp_)return;
    // New frame: age every track that was not matched in the frame just ended.
    for(auto& t:tracks_){
      if(!t.matched_this_frame){++t.misses;t.has_cube=t.has_cube;}
      t.matched_this_frame=false;
    }
    tracks_.erase(std::remove_if(tracks_.begin(),tracks_.end(),
      [&](const Track& t){return t.misses>hold_;}),tracks_.end());
    stamp_=stamp_ns;last_frame_=stamp_ns;
  }

  // Greedy nearest match; the per-frame match budget is small (a handful of
  // blocks), so an O(n^2) scan is cheaper than any assignment solver.
  int match(const TrackObservation& o)const{
    int best=-1;
    double best_cost=std::numeric_limits<double>::max();
    for(size_t i=0;i<tracks_.size();++i){
      const auto& t=tracks_[i];
      if(t.matched_this_frame)continue;
      if(t.misses>hold_)continue;
      // A class flip on a single frame must not mint a new identity: the
      // detector's class is less stable than the object's position. Class is
      // therefore a cost penalty, never a hard gate, and an unknown class on
      // either side is free.
      double penalty=0.;
      if(o.class_id>=0&&t.class_id>=0&&o.class_id!=t.class_id)penalty=0.25;
      double cost=std::numeric_limits<double>::max();
      if(o.has_cube&&t.has_cube){
        const double gate=std::max(0.25,0.75*std::max(o.edge,t.edge));
        const double d=(o.center-t.center).norm();
        if(d<=gate)cost=d+penalty;
      }
      // 3-D missed or unavailable: the 2-D box is still the same object.
      if(cost==std::numeric_limits<double>::max()){
        const double iou=boxIoU(t,o);
        if(iou>=0.20){cost=(1.0-iou)*0.5+penalty;}
        else{
          // A cube-less instance is usually the same block after its geometry
          // failed, and its box drifts because the mask and the fit changed.
          // Accept it by size-normalised centre distance so the hold can act
          // on it; the cost offset keeps a real overlap match ahead of this.
          const double w=std::max(1.0f,std::max(t.x2-t.x1,o.x2-o.x1));
          const double h=std::max(1.0f,std::max(t.y2-t.y1,o.y2-o.y1));
          const double dx=(.5*(t.x1+t.x2)+t.vx)-(.5*(o.x1+o.x2));
          const double dy=(.5*(t.y1+t.y2)+t.vy)-(.5*(o.y1+o.y2));
          const double rel=std::hypot(dx,dy)/std::hypot(w,h);
          if(rel<=0.60)cost=0.5+rel+penalty;
        }
      }
      if(cost<best_cost){best_cost=cost;best=int(i);}
    }
    return best;
  }

  static double boxIoU(const Track& t,const TrackObservation& o){
    const double ix=std::max(0.f,std::min(t.x2,o.x2)-std::max(t.x1,o.x1));
    const double iy=std::max(0.f,std::min(t.y2,o.y2)-std::max(t.y1,o.y1));
    const double inter=ix*iy;
    const double a=double(t.x2-t.x1)*double(t.y2-t.y1);
    const double b=double(o.x2-o.x1)*double(o.y2-o.y1);
    const double uni=a+b-inter;
    return uni>0.?(inter/uni):0.;
  }

  static int majority(const std::array<int,4>& votes,int fallback){
    int best=fallback,bestn=-1;
    for(int k=0;k<4;++k)if(votes[size_t(k)]>bestn){bestn=votes[size_t(k)];best=k;}
    return bestn>0?best:fallback;
  }

  std::vector<Track> tracks_;
  // confirm_hits_=1 on purpose. A block whose geometry drops every other
  // frame never reaches two consecutive hits, so a confirm-2 gate would make
  // coasting unreachable for exactly the blink it is meant to remove.
  // hold_=5 is about 250 ms at 20 FPS: long enough to bridge a real
  // geometry dropout, short enough that a removed block cannot leave an
  // outline behind for long. The cap counts consecutive coasted frames, so
  // a track can never sustain itself on its own hold.
  int next_id_=1,confirm_hits_=1,hold_=5;
  double alpha_=0.35;
  uint64_t stamp_=0,last_frame_=0;
  bool started_=false;
  CoastStats coast_stats_;
};

}  // namespace nvwa
