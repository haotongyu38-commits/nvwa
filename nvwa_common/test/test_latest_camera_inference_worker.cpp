#include <nvwa_common/latest_camera_inference_worker.hpp>
#include <cassert>
#include <chrono>
#include <condition_variable>
#include <iostream>
#include <mutex>
#include <string>
#include <vector>
int main(){
  using Worker=nvwa::LatestCameraInferenceWorker<int>;
  struct State{
    std::mutex mutex;
    std::condition_variable cv;
    bool entered=false,release=false;
    std::vector<std::pair<std::string,int64_t>> seen;
  } state;
  {
    Worker worker([&](const Worker::Selection& item){
      std::unique_lock<std::mutex> lock(state.mutex);
      state.seen.emplace_back(item.camera_id,item.stamp_ns);
      if(state.seen.size()==1){
        state.entered=true;state.cv.notify_all();
        state.cv.wait(lock,[&]{return state.release;});
      }
      state.cv.notify_all();
    },2);
    assert(worker.push("head",100,1));
    {
      std::unique_lock<std::mutex> lock(state.mutex);
      assert(state.cv.wait_for(lock,std::chrono::seconds(2),[&]{return state.entered;}));
    }
    // The running frame cannot be pre-empted; each pending camera has one slot.
    assert(worker.push("head",200,2));
    assert(worker.push("head",300,3)); // replaces 200
    assert(worker.push("wrist",150,4));
    {
      std::lock_guard<std::mutex> lock(state.mutex);state.release=true;
    }
    state.cv.notify_all();
    {
      std::unique_lock<std::mutex> lock(state.mutex);
      assert(state.cv.wait_for(lock,std::chrono::seconds(2),[&]{return state.seen.size()==3;}));
      assert(state.seen[0]==std::make_pair(std::string("head"),int64_t(100)));
      assert(state.seen[1]==std::make_pair(std::string("head"),int64_t(300)));
      assert(state.seen[2]==std::make_pair(std::string("wrist"),int64_t(150)));
    }
    const auto stats=worker.stats();
    assert(stats.at("head").received==3&&stats.at("head").superseded==1&&stats.at("head").selected==2);
    assert(stats.at("wrist").received==1&&stats.at("wrist").selected==1);
  }
  std::cout<<"PASS one worker/one model: latest-only replacement, independent camera slots, serial callback and fair rejoin\n";
}
