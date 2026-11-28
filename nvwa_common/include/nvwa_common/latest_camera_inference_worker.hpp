#pragma once
#include <nvwa_common/latest_camera_frame_queue.hpp>
#include <condition_variable>
#include <map>
#include <stdexcept>
#include <utility>
#include <functional>
#include <mutex>
#include <thread>

namespace nvwa {
// One model owns one worker/Engine and one latest-only slot per camera.
// The callback is invoked serially, so a TensorRT execution context is never
// entered concurrently. Camera selection is round-robin among ready slots.
template<class Payload> class LatestCameraInferenceWorker {
public:
  using Queue=LatestCameraFrameQueue<Payload>;
  using Selection=typename Queue::Selection;
  using Callback=std::function<void(const Selection&)>;
  explicit LatestCameraInferenceWorker(Callback callback,std::size_t max_cameras=16)
      :queue_(max_cameras),callback_(std::move(callback)){
    if(!callback_)throw std::invalid_argument("Inference callback is required");
    thread_=std::thread([this]{run();});
  }
  ~LatestCameraInferenceWorker(){stop();}
  LatestCameraInferenceWorker(const LatestCameraInferenceWorker&)=delete;
  LatestCameraInferenceWorker& operator=(const LatestCameraInferenceWorker&)=delete;
  bool push(const std::string& camera_id,int64_t stamp_ns,Payload payload){
    std::lock_guard<std::mutex> lock(mutex_);
    if(stopping_)return false;
    const bool accepted=queue_.push(camera_id,stamp_ns,std::move(payload));
    if(accepted)ready_.notify_one();
    return accepted;
  }
  std::map<std::string,typename Queue::Stats> stats()const{
    std::lock_guard<std::mutex> lock(mutex_);return queue_.stats();
  }
  void stop(){
    {std::lock_guard<std::mutex> lock(mutex_);stopping_=true;}
    ready_.notify_all();
    if(thread_.joinable())thread_.join();
  }
private:
  void run(){
    for(;;){
      std::optional<Selection> selected;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock,[this]{return stopping_||!queue_.empty();});
        if(stopping_)return;
        selected=queue_.take();
      }
      if(selected){try{callback_(*selected);}catch(...){/* callback owns error reporting */}}
    }
  }
  mutable std::mutex mutex_;
  std::condition_variable ready_;
  bool stopping_=false;
  Queue queue_;
  Callback callback_;
  std::thread thread_;
};
} // namespace nvwa
