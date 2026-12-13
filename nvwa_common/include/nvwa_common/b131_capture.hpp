#pragma once
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <thread>
#include <utility>

namespace nvwa::b131 {
// One geometry producer. Only immutable snapshots cross the writer boundary.
// Retain at most two earlier frames, six waiting writes and one active write.
// Only the writer saves image bytes. Drain before launcher packaging.
class Capture {
  using Save=std::function<void()>;
  std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<Save> history_,queue_;
  bool stop_=false;
  int post_=0;
  int64_t next_=0;
  size_t total_=0,dropped_=0,automatic_=0;
  bool manual_burst_=false;
  std::thread writer_;
  void run(){
    for(;;){
      Save save;
      {
        std::unique_lock<std::mutex> l(mutex_);
        cv_.wait(l,[&]{return stop_||!queue_.empty();});
        if(queue_.empty())return;
        save=std::move(queue_.front());queue_.pop_front();
      }
      save(); // callback handles and reports file errors
    }
  }
  void submit(Save f,bool manual){
    if(total_>=48||(!manual&&automatic_>=40))return;
    std::lock_guard<std::mutex> l(mutex_);
    if(queue_.size()>=6){++dropped_;return;}
    queue_.push_back(std::move(f));++total_;
    if(!manual)++automatic_;
    cv_.notify_one();
  }
 public:
  explicit Capture(bool enabled){if(enabled)writer_=std::thread([this]{run();});}
  ~Capture(){
    if(!writer_.joinable())return;
    {std::lock_guard<std::mutex> l(mutex_);stop_=true;}
    cv_.notify_one();writer_.join();
  }
  size_t count()const{return total_;}
  size_t dropped()const{return dropped_;}
  // Manual marks need pre-roll even during the automatic cooldown.
  bool wants()const{
    return writer_.joinable()&&total_<48;
  }
  void offer(int64_t now,bool trigger,bool manual,Save save){
    if(!wants())return;
    if(post_&&!manual){--post_;submit(std::move(save),manual_burst_);return;}
    if(manual||(trigger&&automatic_<40&&now>=next_)){
      manual_burst_=manual;
      for(auto& prev:history_)submit(std::move(prev),manual);
      history_.clear();submit(std::move(save),manual);post_=2;
      next_=now+12000000000LL;
    }else{
      if(history_.size()==2)history_.pop_front();
      history_.push_back(std::move(save));
    }
  }
};
}
