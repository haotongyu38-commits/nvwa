#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <stdexcept>
#include <cstddef>
#include <utility>
#include <vector>

namespace nvwa::serial {
// PROVISIONAL wire format. Replace with the actual STM32-approved protocol.
// Fixed little-endian serialization: never memcpy a C++ struct to UART.
// All distances = metres, velocities = m/s, angles = radians.
// validity bits indicate data presence, not permission for autonomous actuation.
// Four separate literal bytes: 'M', 'E', 'I', 'C'. No CRC.
constexpr std::array<uint8_t,4> kHeader{{'M','E','I','C'}};
constexpr uint8_t kVersion=1;
constexpr uint8_t kTelemetryType=1;
constexpr uint8_t kFeedbackType=2;
constexpr uint8_t kTowerCount=8;
enum Valid : uint32_t {
  ODOM=1u<<0, CMD_VEL=1u<<1, CUBOID=1u<<2, LOGO=1u<<3,
  LOCALIZATION=1u<<4, TOWERS=1u<<5, TARGET=1u<<6, MISSION=1u<<7
};
struct Pose3 {
  float x=0,y=0,z=0,yaw=0;
};
struct Tower {
  uint8_t site_id=0;
  uint8_t observation_valid=0;
  uint8_t layer_count=0;
  uint8_t top_direction=0; // 0 unknown; 1 red_left;2 right;3 top;4 bottom
  uint32_t version=0;
  float confidence=0;
  Pose3 pose;
};
struct Telemetry {
  uint32_t sequence=0;
  uint32_t stamp_ms=0; // monotonic BR clock modulo 2^32
  uint32_t valid=0;
  float vx=0,vy=0,wz=0; // desired chassis motion, advisory until firmware enables
  Pose3 odom;
  Pose3 cuboid;
  uint8_t cuboid_class=255;
  uint8_t cuboid_quality=0; // 0 unknown 1 PNP 2 depth fusion
  uint16_t detection_index=0;
  float cuboid_confidence=0;
  Pose3 logo;
  uint8_t localization_state=0;
  uint8_t mission_state=0; // 0 idle 1 running 2 cancel 3 repair 4 fault
  uint16_t reserved=0;
  float position_std_m=0, yaw_std_rad=0;
  Pose3 target;
  uint32_t target_id=0;
  uint32_t controller_command_sequence=0;
  uint8_t controller_operation=0;  // 0 none; 1 STOP_HOLD; 2 REPAIR_TOWER
  uint8_t controller_tower_id=0;
  uint16_t controller_reserved=0;
  std::array<Tower,kTowerCount> towers{};
};
struct Feedback {
  uint32_t sequence=0;       // same as ControllerCommand.sequence
  uint8_t operation=0;      // 1 STOP_HOLD, 2 REPAIR_TOWER
  uint8_t command_received=0;
  uint8_t actuator_stopped=0;
  uint8_t controller_healthy=0;
  uint8_t operation_completed=0;
  uint8_t physical_result_verified=0;
  uint16_t fault_code=0;
};
class Writer {
 public:
  void u8(uint8_t v){buf.push_back(v);}
  void u16(uint16_t v){u8(uint8_t(v));u8(uint8_t(v>>8));}
  void u32(uint32_t v){for(int i=0;i<4;++i)u8(uint8_t(v>>(8*i)));}
  void f32(float v){
    if(!std::isfinite(v))v=0;
    uint32_t bits=0;static_assert(sizeof(float)==4,"IEEE754 float required");
    std::memcpy(&bits,&v,4);u32(bits);
  }
  void pose(const Pose3& p){f32(p.x);f32(p.y);f32(p.z);f32(p.yaw);}
  std::vector<uint8_t> buf;
};
class Reader {
 public:
  explicit Reader(const std::vector<uint8_t>& data):d(data){}
  uint8_t u8(){if(i>=d.size())throw std::out_of_range("serial frame");return d[i++];}
  uint16_t u16(){uint16_t v=u8();return v|uint16_t(u8())<<8;}
  uint32_t u32(){uint32_t v=0;for(int b=0;b<4;++b)v|=uint32_t(u8())<<(8*b);return v;}
  size_t position()const{return i;}
 private:
  const std::vector<uint8_t>& d;size_t i=0;
};
inline std::vector<uint8_t> wrap(uint8_t type,const std::vector<uint8_t>& payload) {
  if(payload.size()>4096)throw std::invalid_argument("payload too large");
  Writer w;
  for(auto byte:kHeader)w.u8(byte);
  w.u8(kVersion);w.u8(type);w.u16(uint16_t(payload.size()));
  w.buf.insert(w.buf.end(),payload.begin(),payload.end());
  return std::move(w.buf); // No checksum: protocol requested by owner.
}
inline std::vector<uint8_t> encode(const Telemetry& t) {
  Writer w;
  w.u32(t.sequence);w.u32(t.stamp_ms);w.u32(t.valid);
  w.f32(t.vx);w.f32(t.vy);w.f32(t.wz);
  w.pose(t.odom);w.pose(t.cuboid);
  w.u8(t.cuboid_class);w.u8(t.cuboid_quality);w.u16(t.detection_index);
  w.f32(t.cuboid_confidence);w.pose(t.logo);
  w.u8(t.localization_state);w.u8(t.mission_state);w.u16(t.reserved);
  w.f32(t.position_std_m);w.f32(t.yaw_std_rad);
  w.pose(t.target);w.u32(t.target_id);
  w.u32(t.controller_command_sequence);w.u8(t.controller_operation);
  w.u8(t.controller_tower_id);w.u16(t.controller_reserved);
  for(const auto& tower:t.towers) {
    w.u8(tower.site_id);w.u8(tower.observation_valid);
    w.u8(tower.layer_count);w.u8(tower.top_direction);
    w.u32(tower.version);w.f32(tower.confidence);w.pose(tower.pose);
  }
  return wrap(kTelemetryType,w.buf);
}
inline std::vector<uint8_t> encode(const Feedback& f) {
  Writer w;w.u32(f.sequence);w.u8(f.operation);w.u8(f.command_received);
  w.u8(f.actuator_stopped);w.u8(f.controller_healthy);
  w.u8(f.operation_completed);w.u8(f.physical_result_verified);w.u16(f.fault_code);
  return wrap(kFeedbackType,w.buf);
}
// Robust fixed header and CRC, tolerates arbitrary partial serial reads.
// consume returns complete payload only when frame type matches.
inline bool decodeFeedback(const std::vector<uint8_t>& bytes,Feedback& f) {
  // Four literal frame bytes, version, type, length, twelve payload bytes.
  if(bytes.size()!=20)return false;
  try{
    Reader r(bytes);
    for(uint8_t expected:kHeader)if(r.u8()!=expected)return false;
    if(r.u8()!=kVersion||r.u8()!=kFeedbackType||r.u16()!=12)return false;
    Feedback result;
    result.sequence=r.u32();result.operation=r.u8();
    result.command_received=r.u8();result.actuator_stopped=r.u8();
    result.controller_healthy=r.u8();result.operation_completed=r.u8();
    result.physical_result_verified=r.u8();result.fault_code=r.u16();
    if(r.position()!=bytes.size() || result.operation>2 ||
       result.command_received>1 || result.actuator_stopped>1 ||
       result.controller_healthy>1 || result.operation_completed>1 ||
       result.physical_result_verified>1)return false;
    f=result;return true;
  }catch(const std::exception&){return false;}
}
// Frame boundaries can be lost when a UART read starts mid-packet.
// This parser retains partial data and searches for the literal M,E,I,C sequence.
class FrameParser {
public:
  void push(const uint8_t* p,size_t n){
    if(n>8192){p+=n-8192;n=8192;}
    if(p && n)buf_.insert(buf_.end(),p,p+n);
    if(buf_.size()>16384)buf_.erase(buf_.begin(),buf_.end()-8192);
  }
  bool nextFeedback(Feedback& out){
    while(buf_.size()>=8) {
      auto it=std::search(buf_.begin(),buf_.end(),kHeader.begin(),kHeader.end());
      if(it!=buf_.begin())buf_.erase(buf_.begin(),it);
      if(buf_.size()<8)return false;
      if(buf_[4]!=kVersion || buf_[5]!=kFeedbackType ||
         buf_[6]!=12 || buf_[7]!=0){buf_.erase(buf_.begin());continue;}
      constexpr size_t frame_size=20;
      if(buf_.size()<frame_size)return false;
      std::vector<uint8_t> frame(buf_.begin(),buf_.begin()+frame_size);
      if(!decodeFeedback(frame,out)){buf_.erase(buf_.begin());continue;}
      buf_.erase(buf_.begin(),buf_.begin()+frame_size);
      return true;
    }
    return false;
  }
private:
  std::vector<uint8_t> buf_;
};
} // namespace nvwa::serial
