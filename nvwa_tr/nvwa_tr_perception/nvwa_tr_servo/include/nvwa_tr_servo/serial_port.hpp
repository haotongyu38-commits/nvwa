// 串口输出：把成帧字节写到下位机（termios，无第三方依赖）。
//
// 为什么不用 rclcpp 的 serial 插件/rosserial：
//   * rosserial 是"把 ROS 协议搬到 MCU"的另一套东西，帧格式与本协议不一致；
//   * 我们只需要 write() 一个已经组好帧的字节数组，自己 open/configure 更可控：
//     波特率、8N1、无流控、写超时，四行 termios 就够。
//
// 行为约定（每一条都对应一类现场故障）：
//   * open 失败不抛异常，返回 false 并把 errno 文本交给调用方（节点据此降级为"只发 ROS"）；
//   * write 用非阻塞 + 短超时：串口写满时宁可丢一帧也不要卡住 20 Hz 的控制环；
//   * 写失败自动 close，下次调用重新 open（USB 转串口热插拔后能自愈）。
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace nvwa::servo
{
class SerialPort
{
public:
  SerialPort() = default;
  ~SerialPort();

  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;

  bool open(const std::string & device, int baud, std::string & error);

  bool write(const std::vector<uint8_t> & frame, std::string & error);

  bool is_open() const { return fd_ >= 0; }
  void close();

  uint64_t bytes_written() const { return bytes_written_; }
  uint32_t write_errors() const { return write_errors_; }

private:
  int fd_ = -1;
  uint64_t bytes_written_ = 0;
  uint32_t write_errors_ = 0;
};
}  // namespace nvwa::servo
