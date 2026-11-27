#pragma once
#include <nvwa_common/yolo_pose_decode.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace nvwa {

// Preview-only temporal class consensus for mutually associated Pose+Seg
// detections. It never changes inference messages or task authorization.
// A class is displayed as stable only after two matching paired observations
// in a three-frame window. Missing/disagreeing pairs vote UNKNOWN.
class PreviewClassStabilizer {
public:
  static constexpr int64_t kMaxGapNs=250000000LL;

  std::vector<int> update(const std::vector<PoseBox>& boxes,
      const std::vector<int>& paired_classes,int64_t stamp_ns) {
    std::vector<int> result(boxes.size(),-1);
    if(stamp_ns<=0||boxes.size()>100||paired_classes.size()!=boxes.size()){
      reset();return result;
    }
    if(last_stamp_ns_>0&&stamp_ns<=last_stamp_ns_)reset();
    last_stamp_ns_=stamp_ns;
    tracks_.erase(std::remove_if(tracks_.begin(),tracks_.end(),[&](const Track& t){
      return stamp_ns<t.stamp_ns||stamp_ns-t.stamp_ns>kMaxGapNs;
    }),tracks_.end());

    struct Best {
      int index=-1;
      float first=0.f,second=0.f;
      void offer(int i,float score){
        if(score>first){second=first;first=score;index=i;}
        else if(score>second)second=score;
      }
      bool unique()const{return index>=0&&first>=.30f&&first-second>=.08f;}
    };
    const size_t track_count=tracks_.size();
    std::vector<Best> box_best(boxes.size()),track_best(track_count);
    for(size_t i=0;i<boxes.size();++i){
      if(!valid(boxes[i]))continue;
      for(size_t j=0;j<track_count;++j){
        const float overlap=bboxIoU(boxes[i],tracks_[j].box);
        if(overlap<.30f)continue;
        box_best[i].offer(int(j),overlap);
        track_best[j].offer(int(i),overlap);
      }
    }
    std::vector<bool> used(track_count,false);
    for(size_t i=0;i<boxes.size();++i){
      int track=-1;
      if(box_best[i].unique()){
        const int candidate=box_best[i].index;
        if(size_t(candidate)<track_count&&!used[size_t(candidate)]&&
           track_best[size_t(candidate)].unique()&&track_best[size_t(candidate)].index==int(i))
          track=candidate;
      }
      if(track<0){
        tracks_.push_back(Track{});
        track=int(tracks_.size()-1);
      }else used[size_t(track)]=true;
      auto& t=tracks_[size_t(track)];
      t.box=boxes[i];t.stamp_ns=stamp_ns;
      t.push(paired_classes[i]);
      result[i]=t.consensus();
    }
    if(tracks_.size()>128){
      std::stable_sort(tracks_.begin(),tracks_.end(),[](const Track& a,const Track& b){
        return a.stamp_ns>b.stamp_ns;
      });
      tracks_.resize(128);
    }
    return result;
  }

  void reset(){tracks_.clear();last_stamp_ns_=0;}

private:
  struct Track {
    PoseBox box;
    int64_t stamp_ns=0;
    std::array<int,3> votes{{-1,-1,-1}};
    size_t next=0,count=0;
    void push(int value){
      votes[next]=(value>=0&&value<=2)?value:-1;
      next=(next+1)%votes.size();
      count=std::min(votes.size(),count+1);
    }
    int consensus()const{
      int counts[3]{0,0,0};
      for(size_t i=0;i<count;++i)if(votes[i]>=0&&votes[i]<=2)++counts[votes[i]];
      for(int c=0;c<3;++c)if(counts[c]>=2)return c;
      return -1;
    }
  };
  static bool valid(const PoseBox& b){
    return std::isfinite(b.x1)&&std::isfinite(b.y1)&&
      std::isfinite(b.x2)&&std::isfinite(b.y2)&&
      b.x2>b.x1&&b.y2>b.y1;
  }
  std::vector<Track> tracks_;
  int64_t last_stamp_ns_=0;
};

} // namespace nvwa
