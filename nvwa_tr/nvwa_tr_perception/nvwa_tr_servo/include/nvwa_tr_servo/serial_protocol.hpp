// 串口帧编解码 + CRC16。**这是上下位机之间的对外协议**，改动等于破坏兼容。
//
// 帧格式（与 docs/serial_protocol.md 逐字节一致）：
//
//   偏移  长度  字段      说明
//   0     2     帧头      0xAA 0x55（固定，用于重同步）
//   2     1     LEN       payload 字节数（0–64）
//   3     1     CMD       命令字（见 Cmd）
//   4     1     SEQ       发送序号，0–255 回绕；下位机 ACK 原样回带
//   5     LEN   PAYLOAD   负载
//   5+LEN 2     CRC16     **小端**，覆盖 LEN/CMD/SEQ/PAYLOAD（不含帧头）
//
// 设计取舍（写在这里，省得以后有人"优化"掉）：
//   * 不用浮点上线：mm/s、mrad/s 都是整数，避免大小端/对齐/NaN 这三类经典事故；
//   * 不用变长编码（protobuf/JSON）：下位机是裸 MCU，解析代码越简单越好；
//   * CRC 覆盖 LEN 与 CMD 而不只是 PAYLOAD：长度字段被干扰时也要能发现；
//   * 帧头两字节而非一字节：单字节 0xAA 在噪声下误同步概率过高。
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace nvwa::servo
{
namespace serial
{
inline constexpr uint8_t kHead0 = 0xAA;
inline constexpr uint8_t kHead1 = 0x55;
//: payload 上限。64 字节足够，且让最大帧长 71 字节，MCU 一侧单个缓冲区就能收下。
inline constexpr size_t kMaxPayload = 64;

enum class Cmd : uint8_t
{
  kVelocity = 0x20,
  kLogoOffset = 0x21,
  kAck = 0x30,
};

struct VelocityPayload
{
  int16_t vx_mmps = 0;
  int16_t vy_mmps = 0;
  int16_t wz_mradps = 0;
  uint16_t flags = 0;
};

struct OffsetPayload
{
  int16_t dx_px = 0;
  int16_t dy_px = 0;
  uint16_t width_px = 0;
  uint8_t score_255 = 0;
  uint8_t state = 0;
};

uint16_t crc16_ccitt(const uint8_t * data, size_t length);

std::vector<uint8_t> encode(Cmd cmd, uint8_t seq, const uint8_t * payload, size_t length);
std::vector<uint8_t> encode_velocity(uint8_t seq, const VelocityPayload & payload);
std::vector<uint8_t> encode_offset(uint8_t seq, const OffsetPayload & payload);

struct Frame
{
  Cmd cmd = Cmd::kAck;
  uint8_t seq = 0;
  std::vector<uint8_t> payload;
};

bool decode(const std::vector<uint8_t> & buffer, Frame & frame);

bool decode_from_stream(const std::vector<uint8_t> & buffer, Frame & frame, size_t & consumed);
}  // namespace serial
}  // namespace nvwa::servo
