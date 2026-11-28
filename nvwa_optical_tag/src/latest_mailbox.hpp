#pragma once
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <utility>

namespace nvwa::optical {
// Single-slot immutable mailbox. No FIFO, no producer waiting for consumer.
template<class T> class LatestMailbox {
public:
 struct Snapshot {std::uint64_t version=0;std::shared_ptr<const T> value;};
 void publish(T value){
  auto next=std::make_shared<const T>(std::move(value));
  {std::lock_guard<std::mutex> lock(mutex_);current_.value.swap(next);++current_.version;}
  cv_.notify_all(); // Release superseded payload outside the lock.
 }
 Snapshot latest()const{
  std::lock_guard<std::mutex> lock(mutex_);return current_;
 }
 template<class Rep,class Period> Snapshot wait_after(std::uint64_t version,std::chrono::duration<Rep,Period> timeout){
  std::unique_lock<std::mutex> lock(mutex_);
  cv_.wait_for(lock,timeout,[&]{return current_.version!=version;});
  return current_;
 }
private:
 mutable std::mutex mutex_;
 std::condition_variable cv_;
 Snapshot current_;
};
}
