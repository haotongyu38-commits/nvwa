#pragma once
#include <array>
#include <cstdint>
#include <string>

namespace nvwa {
enum class VisionMode {Idle,Survey,Build,Repair,Transfer,Mustika,Logo,All};
enum class CameraRole {Head,Wrist};
constexpr uint8_t PoseModel=1,SegModel=2,LedModel=4,LogoModel=8,MustikaModel=16;
inline VisionMode parseVisionMode(const std::string& s){
  if(s=="ALL")return VisionMode::All;
  if(s=="SURVEY")return VisionMode::Survey;
  if(s=="BUILD_TOWER")return VisionMode::Build;
  if(s=="REPAIR_TOWER")return VisionMode::Repair;
  if(s=="TRANSFER")return VisionMode::Transfer;
  if(s=="COLLECT_MUSTIKA")return VisionMode::Mustika;
  if(s=="LOGO_ALIGN")return VisionMode::Logo;
  return VisionMode::Idle;
}
inline uint8_t modelsFor(VisionMode m,CameraRole camera){
  const bool head=camera==CameraRole::Head;
  switch(m){
    case VisionMode::All:return PoseModel|SegModel|LedModel|LogoModel|MustikaModel;
    case VisionMode::Survey:return head?PoseModel:0;
    case VisionMode::Build:
    case VisionMode::Repair:return PoseModel|SegModel;
    case VisionMode::Transfer:return PoseModel|SegModel|(head?LedModel:LogoModel);
    case VisionMode::Mustika:return MustikaModel;
    case VisionMode::Logo:return LogoModel;
    default:return 0;
  }
}
struct RouteDecision {uint8_t models=0;const char* reason="IDLE";};
// Caller serializes access. Acquisition timestamps use ROS clock; period is
// per camera, shared by active models so Pose/Seg receive the same acquisition.
class ModelModeRouter {
public:
  explicit ModelModeRouter(int64_t period_ns=66666667,int64_t max_age_ns=150000000)
      :period_(period_ns),age_(max_age_ns){}
  // Called on an accepted local mode change, even if no image arrives then.
  bool setMode(VisionMode mode,int64_t now){
    if(now<=0)return false;
    if(clock_fault_||now<last_now_){clock_fault_=true;return false;}
    last_now_=now;
    if(mode!=mode_){mode_=mode;epoch_=now;sent_={};}
    return true;
  }
  RouteDecision route(VisionMode mode,CameraRole role,int64_t stamp,int64_t now){
    if(period_<=0||age_<=0||now<=0)return {0,"INVALID_CONFIG_OR_CLOCK"};
    if(!setMode(mode,now))return {0,"CLOCK_REVERSED_RESTART"};
    const auto i=static_cast<unsigned>(role);
    if(i>=seen_.size())return {0,"INVALID_CAMERA"};
    if(stamp<=0||stamp>now||now-stamp>age_)return {0,"INVALID_OR_STALE_FRAME"};
    if(stamp<=seen_[i])return {0,"REPLAY_OR_REORDERED_FRAME"};
    seen_[i]=stamp;
    const auto mask=modelsFor(mode,role);
    if(!mask)return {0,"MODE_DISABLED"};
    if(stamp<epoch_)return {0,"BEFORE_MODE_EPOCH"};
    if(sent_[i]&&stamp-sent_[i]<period_)return {0,"RATE_LIMIT"};
    sent_[i]=stamp;
    return {mask,"ROUTE"};
  }
private:
  VisionMode mode_=VisionMode::Idle;
  int64_t period_,age_,last_now_=0,epoch_=0;
  bool clock_fault_=false;
  std::array<int64_t,2> seen_{},sent_{};
};
} // namespace nvwa
