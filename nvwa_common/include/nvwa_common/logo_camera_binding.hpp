#pragma once
#include <cstdint>
#include <string>
#include <utility>
namespace nvwa {
enum class LogoCameraInfoUpdate {Ignored,Invalid,Ready,ResolutionChanged};

// A logo alignment stream is pinned to one measured optical frame. CameraHub
// may interleave CameraInfo from several cameras on one topic; other cameras
// must never switch the active logo calibration.
class LogoCameraBinding {
 public:
  void setExpectedFrame(std::string frame){expected_frame_=std::move(frame);ready_=false;width_=height_=0;resolution_stamp_ns_=0;}
  LogoCameraInfoUpdate update(const std::string& frame,uint32_t width,uint32_t height,int64_t stamp_ns){
    if(expected_frame_.empty()||frame!=expected_frame_)return LogoCameraInfoUpdate::Ignored;
    if(stamp_ns<=0||!width||!height||width>4096||height>4096){
      ready_=false;width_=height_=0;resolution_stamp_ns_=0;return LogoCameraInfoUpdate::Invalid;
    }
    const bool was_ready=ready_;
    const bool changed=was_ready&&(width_!=width||height_!=height);
    width_=width;height_=height;ready_=true;
    if(!was_ready||changed)resolution_stamp_ns_=stamp_ns;
    return changed?LogoCameraInfoUpdate::ResolutionChanged:LogoCameraInfoUpdate::Ready;
  }
  void invalidate(){ready_=false;width_=height_=0;resolution_stamp_ns_=0;}
  bool ready()const{return ready_;}
  bool acceptsFrame(const std::string& frame)const{return ready_&&!expected_frame_.empty()&&frame==expected_frame_;}
  bool acceptsObservation(const std::string& frame,int64_t stamp_ns)const{
    return acceptsFrame(frame)&&stamp_ns>0&&stamp_ns>=resolution_stamp_ns_;
  }
  bool matches(const std::string& frame,uint32_t width,uint32_t height)const{
    return acceptsFrame(frame)&&width==width_&&height==height_;
  }
  uint32_t width()const{return width_;}
  uint32_t height()const{return height_;}
  const std::string& expectedFrame()const{return expected_frame_;}
 private:
  std::string expected_frame_;
  uint32_t width_=0,height_=0;
  int64_t resolution_stamp_ns_=0;
  bool ready_=false;
};
}
