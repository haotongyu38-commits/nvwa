// 串口协议单测：CRC 已知向量、帧布局逐字节、往返、坏帧重同步。
//
// 这一组用例的作用是"把协议钉进代码"：下位机按 docs/serial_protocol.md 实现后，
// 只要这些用例还绿，就说明两边说的是同一件事。
#include <gtest/gtest.h>

#include <vector>

#include "nvwa_tr_servo/serial_protocol.hpp"

using nvwa::servo::serial::Cmd;
using nvwa::servo::serial::Frame;
using nvwa::servo::serial::OffsetPayload;
using nvwa::servo::serial::VelocityPayload;
using nvwa::servo::serial::crc16_ccitt;
using nvwa::servo::serial::decode;
using nvwa::servo::serial::decode_from_stream;
using nvwa::servo::serial::encode;
using nvwa::servo::serial::encode_offset;
using nvwa::servo::serial::encode_velocity;

TEST(SerialProtocolTest, CrcKnownAnswer)
{
  // CRC-16/CCITT-FALSE 的标准检查值：字符串 "123456789" -> 0x29B1
  const std::vector<uint8_t> data{'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  EXPECT_EQ(crc16_ccitt(data.data(), data.size()), 0x29B1U);
  // 空输入 -> init 值
  EXPECT_EQ(crc16_ccitt(nullptr, 0), 0xFFFFU);
}

TEST(SerialProtocolTest, VelocityFrameLayoutIsExact)
{
  VelocityPayload payload;
  payload.vx_mmps = 150;      // 0x0096
  payload.vy_mmps = -20;      // 0xFFEC
  payload.wz_mradps = 300;    // 0x012C
  payload.flags = 0x0005;     // bit0 + bit2

  const std::vector<uint8_t> frame = encode_velocity(0x07, payload);
  ASSERT_EQ(frame.size(), 5U + 8U + 2U);
  EXPECT_EQ(frame[0], 0xAA);
  EXPECT_EQ(frame[1], 0x55);
  EXPECT_EQ(frame[2], 8);              // LEN = payload 长度
  EXPECT_EQ(frame[3], 0x20);           // CMD = VELOCITY
  EXPECT_EQ(frame[4], 0x07);           // SEQ
  // 小端 int16
  EXPECT_EQ(frame[5], 0x96);
  EXPECT_EQ(frame[6], 0x00);
  EXPECT_EQ(frame[7], 0xEC);
  EXPECT_EQ(frame[8], 0xFF);
  EXPECT_EQ(frame[9], 0x2C);
  EXPECT_EQ(frame[10], 0x01);
  EXPECT_EQ(frame[11], 0x05);
  EXPECT_EQ(frame[12], 0x00);
  // 末尾两字节 = 对 LEN..PAYLOAD 的 CRC16（小端）
  const uint16_t crc = crc16_ccitt(frame.data() + 2, 3 + 8);
  EXPECT_EQ(frame[13], static_cast<uint8_t>(crc & 0xFF));
  EXPECT_EQ(frame[14], static_cast<uint8_t>((crc >> 8) & 0xFF));
}

TEST(SerialProtocolTest, OffsetFrameCarriesPixelDifference)
{
  OffsetPayload payload;
  payload.dx_px = -137;
  payload.dy_px = 42;
  payload.width_px = 260;
  payload.score_255 = 217;
  payload.state = 2;  // TRACKING

  const std::vector<uint8_t> frame = encode_offset(1, payload);
  ASSERT_EQ(frame.size(), 5U + 8U + 2U);
  EXPECT_EQ(frame[3], 0x21);  // CMD = LOGO_OFFSET

  Frame decoded;
  ASSERT_TRUE(decode(frame, decoded));
  ASSERT_EQ(decoded.payload.size(), 8U);
  const int16_t dx = static_cast<int16_t>(decoded.payload[0] | (decoded.payload[1] << 8));
  const int16_t dy = static_cast<int16_t>(decoded.payload[2] | (decoded.payload[3] << 8));
  const uint16_t width = static_cast<uint16_t>(decoded.payload[4] | (decoded.payload[5] << 8));
  EXPECT_EQ(dx, -137);
  EXPECT_EQ(dy, 42);
  EXPECT_EQ(width, 260);
  EXPECT_EQ(decoded.payload[6], 217);
  EXPECT_EQ(decoded.payload[7], 2);
}

TEST(SerialProtocolTest, RoundTripPreservesPayload)
{
  VelocityPayload payload;
  payload.vx_mmps = 1234;
  payload.vy_mmps = -4321;
  payload.wz_mradps = 999;
  payload.flags = 0xABCD;
  const std::vector<uint8_t> frame = encode_velocity(200, payload);

  Frame decoded;
  ASSERT_TRUE(decode(frame, decoded));
  EXPECT_EQ(decoded.cmd, Cmd::kVelocity);
  EXPECT_EQ(decoded.seq, 200);
  ASSERT_EQ(decoded.payload.size(), 8U);
  const int16_t vx = static_cast<int16_t>(decoded.payload[0] | (decoded.payload[1] << 8));
  EXPECT_EQ(vx, 1234);
}

TEST(SerialProtocolTest, BadFramesAreRejected)
{
  VelocityPayload payload;
  const std::vector<uint8_t> good = encode_velocity(1, payload);

  // 坏帧头
  std::vector<uint8_t> wrong_head = good;
  wrong_head[0] = 0x00;
  Frame frame;
  EXPECT_FALSE(decode(wrong_head, frame));

  // 坏 CRC
  std::vector<uint8_t> wrong_crc = good;
  wrong_crc.back() ^= 0xFF;
  EXPECT_FALSE(decode(wrong_crc, frame));

  // 长度字段与实际字节数不符
  std::vector<uint8_t> wrong_length = good;
  wrong_length[2] = 20;
  EXPECT_FALSE(decode(wrong_length, frame));

  // 太短
  const std::vector<uint8_t> tiny{0xAA, 0x55, 0x00};
  EXPECT_FALSE(decode(tiny, frame));
}

TEST(SerialProtocolTest, StreamResyncSkipsNoise)
{
  OffsetPayload payload;
  payload.dx_px = 5;
  payload.state = 3;
  const std::vector<uint8_t> frame = encode_offset(9, payload);

  // 前面塞噪声 + 一个伪造的半帧头，解析器必须能重同步到真帧
  std::vector<uint8_t> stream{0x11, 0x22, 0xAA, 0x33, 0x44};
  stream.insert(stream.end(), frame.begin(), frame.end());

  Frame decoded;
  size_t consumed = 0;
  ASSERT_TRUE(decode_from_stream(stream, decoded, consumed));
  EXPECT_EQ(decoded.seq, 9);
  EXPECT_EQ(consumed, stream.size());
}

TEST(SerialProtocolTest, PartialFrameIsNotConsumed)
{
  VelocityPayload payload;
  const std::vector<uint8_t> frame = encode_velocity(2, payload);
  std::vector<uint8_t> partial(frame.begin(), frame.begin() + 6);

  Frame decoded;
  size_t consumed = 0;
  EXPECT_FALSE(decode_from_stream(partial, decoded, consumed));
  EXPECT_EQ(consumed, 0U) << "半包必须保留，等下一批字节";
}

TEST(SerialProtocolTest, OversizePayloadIsClipped)
{
  std::vector<uint8_t> big(nvwa::servo::serial::kMaxPayload + 10, 0x5A);
  const std::vector<uint8_t> frame = encode(Cmd::kAck, 0, big.data(), big.size());
  EXPECT_EQ(frame[2], nvwa::servo::serial::kMaxPayload);
  EXPECT_EQ(frame.size(), 5U + nvwa::servo::serial::kMaxPayload + 2U);
}
