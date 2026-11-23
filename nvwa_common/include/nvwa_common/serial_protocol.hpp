#pragma once
#include <array>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace nvwa::serial {
// PROVISIONAL wire format. Replace with the actual STM32-approved protocol.
// Fixed little-endian serialization: never memcpy a C++ struct to UART.
// All distances = metres, velocities = m/s, angles = radians.
// validity bits indicate data presence, not permission for autonomous actuation.
constexpr uint16_t kMagic=0xA55A;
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
inline uint16_t crc16(const uint8_t* data,size_t n) {
  uint16_t crc=0xFFFF;
  for(size_t i=0;i<n;++i) {
    crc^=uint16_t(data[i]);
    for(int b=0;b<8;++b)crc=(crc&1)?uint16_t((crc>>1)^0xA001):uint16_t(crc>>1);
  }
  return crc;
}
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
  Writer w;w.u16(kMagic);w.u8(kVersion);w.u8(type);w.u16(uint16_t(payload.size()));
  w.buf.insert(w.buf.end(),payload.begin(),payload.end());
  const uint16_t crc=crc16(w.buf.data(),w.buf.size());
  w.u16(crc);return std::move(w.buf);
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
  if(bytes.size()!=20)return false; // 6-byte header + 12-byte payload + 2-byte CRC
  try{
    Reader r(bytes);
    if(r.u16()!=kMagic || r.u8()!=kVersion || r.u8()!=kFeedbackType ||
       r.u16()!=12)return false;
    const auto got=uint16_t(bytes[bytes.size()-2])|
                   (uint16_t(bytes.back())<<8);
    if(crc16(bytes.data(),bytes.size()-2)!=got)return false;
    f.sequence=r.u32();f.operation=r.u8();f.command_received=r.u8();
    f.actuator_stopped=r.u8();f.controller_healthy=r.u8();
    f.operation_completed=r.u8();f.physical_result_verified=r.u8();
    f.fault_code=r.u16();
    return r.position()==bytes.size()-2;
  }catch(const std::exception&){return false;}
}
} // namespace nvwa::serial
