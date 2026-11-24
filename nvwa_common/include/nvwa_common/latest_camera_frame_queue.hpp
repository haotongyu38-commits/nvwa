#pragma once
#include <nvwa_common/fair_camera_scheduler.hpp>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace nvwa {
template<class T> class LatestCameraFrameQueue {
public:
  struct Stats {
    uint64_t received=0;
    uint64_t superseded=0;
    uint64_t stale_rejected=0;
    uint64_t selected=0;
  };
  struct Selection {
    std::string camera_id;
    int64_t stamp_ns=0;
    T payload;
  };
private:
  struct Frame {int64_t stamp_ns=0;T payload;};
public:
  explicit LatestCameraFrameQueue(std::size_t max_cameras=16):max_cameras_(max_cameras?max_cameras:1){}
  bool push(const std::string& camera_id,int64_t stamp_ns,T payload){
    if(camera_id.empty()||stamp_ns<=0)return false;
    auto it=slots_.find(camera_id);
    if(it==slots_.end()&&slots_.size()>=max_cameras_)return false;
    auto& stats=stats_[camera_id];++stats.received;
    if(it==slots_.end()){
      order_.push_back(camera_id);
      it=slots_.emplace(camera_id,std::nullopt).first;
    }
    auto last=last_processed_.find(camera_id);
    if(last!=last_processed_.end()&&stamp_ns<=last->second){++stats.stale_rejected;return false;}
    if(it->second&&stamp_ns<=it->second->stamp_ns){++stats.stale_rejected;return false;}
    if(it->second)++stats.superseded;
    it->second=Frame{stamp_ns,std::move(payload)};
    return true;
  }
  std::optional<Selection> take(){
    std::optional<Selection> selected;
    const bool dispatched=scheduler_.dispatch(order_.size(),[&](std::size_t index){
      const auto& camera=order_[index];
      auto it=slots_.find(camera);
      if(it==slots_.end()||!it->second)return false;
      auto frame=std::move(*it->second);
      it->second.reset();
      last_processed_[camera]=frame.stamp_ns;
      ++stats_[camera].selected;
      selected.emplace(Selection{camera,frame.stamp_ns,std::move(frame.payload)});
      return true;
    });
    if(!dispatched)return std::nullopt;
    return selected;
  }
  bool empty()const{
    for(const auto& slot:slots_)if(slot.second)return false;
    return true;
  }
  std::size_t cameraCount()const{return slots_.size();}
  const std::map<std::string,Stats>& stats()const{return stats_;}
private:
  std::size_t max_cameras_;
  FairCameraScheduler scheduler_;
  std::vector<std::string> order_;
  std::map<std::string,std::optional<Frame>> slots_;
  std::map<std::string,int64_t> last_processed_;
  std::map<std::string,Stats> stats_;
};
}
