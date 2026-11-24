#include "nvwa_tr_servo/serial_port.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace nvwa::servo
{
namespace
{
bool baud_to_speed(int baud, speed_t & speed)
{
  switch (baud) {
    case 9600: speed = B9600; return true;
    case 19200: speed = B19200; return true;
    case 38400: speed = B38400; return true;
    case 57600: speed = B57600; return true;
    case 115200: speed = B115200; return true;
    case 230400: speed = B230400; return true;
    case 460800: speed = B460800; return true;
    case 921600: speed = B921600; return true;
    default: return false;
  }
}
}  // namespace

SerialPort::~SerialPort()
{
  close();
}

void SerialPort::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool SerialPort::open(const std::string & device, int baud, std::string & error)
{
  speed_t speed{};
  if (!baud_to_speed(baud, speed)) {
    error = "不支持的串口波特率：" + std::to_string(baud);
    return false;
  }
  close();
  // O_NOCTTY：不要把这个串口变成控制终端（否则后台运行时会被 SIGHUP 打断）
  // O_NONBLOCK：打开阶段不阻塞；写阶段配合 select 做超时
  const int fd = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) {
    error = "打开串口失败 " + device + "：" + std::strerror(errno);
    return false;
  }

  struct termios tty
  {
  };
  if (::tcgetattr(fd, &tty) != 0) {
    error = "读取串口属性失败：" + std::string(std::strerror(errno));
    ::close(fd);
    return false;
  }
  // raw 模式：不做任何行缓冲/字符转换（下位机发的是二进制帧）
  ::cfmakeraw(&tty);
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~CRTSCTS;      // 无硬件流控
  tty.c_cflag &= ~CSTOPB;       // 1 位停止位
  tty.c_cflag &= ~PARENB;       // 无校验
  tty.c_cflag &= ~CSIZE;
  tty.c_cflag |= CS8;           // 8 数据位
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 1;          // 读超时 100 ms
  ::cfsetispeed(&tty, speed);
  ::cfsetospeed(&tty, speed);
  if (::tcsetattr(fd, TCSANOW, &tty) != 0) {
    error = "配置串口失败：" + std::string(std::strerror(errno));
    ::close(fd);
    return false;
  }
  ::tcflush(fd, TCIOFLUSH);
  fd_ = fd;
  error.clear();
  return true;
}

bool SerialPort::write(const std::vector<uint8_t> & frame, std::string & error)
{
  if (fd_ < 0) {
    error = "串口未打开";
    return false;
  }
  if (frame.empty()) {
    return true;
  }
  // 非阻塞写：控制环里绝不能因为串口阻塞而停摆。丢帧由下位机的看门狗兜底。
  const ssize_t written = ::write(fd_, frame.data(), frame.size());
  if (written < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK) {
      error = "串口发送缓冲区满，丢弃本帧";
    } else {
      error = "串口写失败：" + std::string(std::strerror(errno)) + "（将尝试重连）";
      close();  // USB 掉线后自愈：下一次调用重新 open
    }
    ++write_errors_;
    return false;
  }
  if (static_cast<size_t>(written) != frame.size()) {
    error = "串口只写入部分字节：" + std::to_string(written) + "/" + std::to_string(frame.size());
    ++write_errors_;
    return false;
  }
  bytes_written_ += static_cast<uint64_t>(written);
  return true;
}
}  // namespace nvwa::servo
