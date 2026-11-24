#include "nvwa_tr_servo/serial_protocol.hpp"

#include <cstring>

namespace nvwa::servo
{
namespace serial
{
namespace
{
void put_u16(std::vector<uint8_t> & buffer, uint16_t value)
{
  // 显式小端：不依赖主机字节序（x86 是小端，但协议文档说的是"线上顺序"）
  buffer.push_back(static_cast<uint8_t>(value & 0xFF));
  buffer.push_back(static_cast<uint8_t>((value >> 8) & 0xFF));
}

void put_i16(std::vector<uint8_t> & buffer, int16_t value)
{
  put_u16(buffer, static_cast<uint16_t>(value));
}

uint16_t read_u16(const uint8_t * data)
{
  return static_cast<uint16_t>(data[0] | (static_cast<uint16_t>(data[1]) << 8));
}
}  // namespace

uint16_t crc16_ccitt(const uint8_t * data, size_t length)
{
  uint16_t crc = 0xFFFF;  // CCITT-FALSE 的 init
  for (size_t index = 0; index < length; ++index) {
    crc ^= static_cast<uint16_t>(data[index]) << 8;
    for (int bit = 0; bit < 8; ++bit) {
      if ((crc & 0x8000U) != 0U) {
        crc = static_cast<uint16_t>((crc << 1) ^ 0x1021U);
      } else {
        crc = static_cast<uint16_t>(crc << 1);
      }
    }
  }
  return crc;
}

std::vector<uint8_t> encode(Cmd cmd, uint8_t seq, const uint8_t * payload, size_t length)
{
  const size_t body = length > kMaxPayload ? kMaxPayload : length;
  std::vector<uint8_t> frame;
  frame.reserve(5 + body + 2);
  frame.push_back(kHead0);
  frame.push_back(kHead1);
  frame.push_back(static_cast<uint8_t>(body));  // LEN
  frame.push_back(static_cast<uint8_t>(cmd));
  frame.push_back(seq);
  for (size_t index = 0; index < body; ++index) {
    frame.push_back(payload != nullptr ? payload[index] : 0);
  }
  // CRC 覆盖 LEN..PAYLOAD（即从下标 2 起的 body + 3 字节）
  const uint16_t crc = crc16_ccitt(frame.data() + 2, 3 + body);
  put_u16(frame, crc);
  return frame;
}

std::vector<uint8_t> encode_velocity(uint8_t seq, const VelocityPayload & payload)
{
  std::vector<uint8_t> buffer;
  buffer.reserve(8);
  put_i16(buffer, payload.vx_mmps);
  put_i16(buffer, payload.vy_mmps);
  put_i16(buffer, payload.wz_mradps);
  put_u16(buffer, payload.flags);
  return encode(Cmd::kVelocity, seq, buffer.data(), buffer.size());
}

std::vector<uint8_t> encode_offset(uint8_t seq, const OffsetPayload & payload)
{
  std::vector<uint8_t> buffer;
  buffer.reserve(8);
  put_i16(buffer, payload.dx_px);
  put_i16(buffer, payload.dy_px);
  put_u16(buffer, payload.width_px);
  buffer.push_back(payload.score_255);
  buffer.push_back(payload.state);
  return encode(Cmd::kLogoOffset, seq, buffer.data(), buffer.size());
}

bool decode_from_stream(const std::vector<uint8_t> & buffer, Frame & frame, size_t & consumed)
{
  consumed = 0;
  // 找帧头：逐字节滑动重同步。噪声里出现 0xAA 的概率是 1/256，两字节帧头把
  // 误同步概率降到 1/65536，这也是"帧头两字节"的唯一理由。
  size_t start = 0;
  while (start + 1 < buffer.size() &&
    !(buffer[start] == kHead0 && buffer[start + 1] == kHead1))
  {
    ++start;
  }
  if (start + 1 >= buffer.size()) {
    consumed = buffer.size();
    return false;
  }
  if (start + 5 > buffer.size()) {
    consumed = start;  // 半包：保留，等下一批数据
    return false;
  }

  const size_t length = buffer[start + 2];
  if (length > kMaxPayload) {
    consumed = start + 1;  // 长度非法 -> 当作噪声，跳过这个帧头重新同步
    return false;
  }
  const size_t total = start + 5 + length + 2;
  if (total > buffer.size()) {
    consumed = start;  // 还没收全
    return false;
  }

  const uint16_t expected = crc16_ccitt(buffer.data() + start + 2, 3 + length);
  const uint16_t actual = read_u16(buffer.data() + start + 5 + length);
  if (expected != actual) {
    consumed = start + 1;  // CRC 错 -> 丢弃一个字节后重找帧头
    return false;
  }

  frame.cmd = static_cast<Cmd>(buffer[start + 3]);
  frame.seq = buffer[start + 4];
  frame.payload.assign(buffer.begin() + static_cast<long>(start + 5),
                       buffer.begin() + static_cast<long>(start + 5 + length));
  consumed = total;
  return true;
}

bool decode(const std::vector<uint8_t> & buffer, Frame & frame)
{
  if (buffer.size() < 7) {
    return false;
  }
  if (buffer[0] != kHead0 || buffer[1] != kHead1) {
    return false;
  }
  const size_t length = buffer[2];
  if (length > kMaxPayload || buffer.size() != 5 + length + 2) {
    return false;
  }
  const uint16_t expected = crc16_ccitt(buffer.data() + 2, 3 + length);
  const uint16_t actual = read_u16(buffer.data() + 5 + length);
  if (expected != actual) {
    return false;
  }
  frame.cmd = static_cast<Cmd>(buffer[3]);
  frame.seq = buffer[4];
  frame.payload.assign(buffer.begin() + 5, buffer.begin() + static_cast<long>(5 + length));
  return true;
}
}  // namespace serial
}  // namespace nvwa::servo
