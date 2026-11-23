#include "nvwa_tr_servo/usart.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>
#include <thread>
#include <vector>

namespace nvwa::servo
{
namespace
{
speed_t baud_to_speed(int baud)
{
  switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: return B115200;
  }
}

//: 缓冲满时最多重试几次、每次等多久。20 Hz 发送下 3 次 × 1 ms 完全不影响节拍，
//: 但能吃掉"下位机刚重启、缓冲还没排空"这类瞬时拥塞。
constexpr int kSendRetries = 3;
constexpr auto kSendRetryDelay = std::chrono::milliseconds(1);
//: 接收时一次最多读多少字节（够装几个 ReceiveData，又不至于占用太多栈）
constexpr size_t kReadChunk = 64;
}  // namespace

Usart::~Usart()
{
  close();
}

void Usart::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool Usart::init(const std::string & device, int baud, std::string & error)
{
  close();
  device_ = device;
  baud_ = baud;
  return ensure_open(error);
}

bool Usart::ensure_open(std::string & error)
{
  if (fd_ >= 0) {
    return true;
  }
  if (device_.empty()) {
    error = "未配置串口设备（serial.device）";
    return false;
  }
  // O_NOCTTY：不要变成控制终端（否则后台运行时可能收到 SIGHUP）
  // O_NONBLOCK：打开与读写都不阻塞控制环
  const int fd = ::open(device_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) {
    error = "打开串口失败 " + device_ + "：" + std::strerror(errno);
    return false;
  }

  // 关键：**先 tcgetattr 再改**。把 struct termios 直接当"空白结构体"填值
  // （常见写法 `struct termios tio; tio.c_cflag |= ...`）是在用未初始化的栈内存，
  // 表现为"波特率/校验位随机"，而且换编译器或加个局部变量就变。
  struct termios tio
  {
  };
  if (::tcgetattr(fd, &tio) != 0) {
    error = "读取串口属性失败：" + std::string(std::strerror(errno));
    ::close(fd);
    return false;
  }
  ::cfmakeraw(&tio);                 // 原始模式：不做行缓冲/字符转换/回显
  tio.c_cflag |= (CLOCAL | CREAD);   // 忽略调制解调器线、允许接收
  tio.c_cflag &= ~CRTSCTS;           // 无硬件流控（下位机一般不接 RTS/CTS）
  tio.c_cflag &= ~CSTOPB;            // 1 位停止位
  tio.c_cflag &= ~PARENB;            // 无校验
  tio.c_cflag &= ~CSIZE;
  tio.c_cflag |= CS8;                // 8 数据位
  tio.c_cc[VMIN] = 0;                // 非阻塞读：有就返回，没有立刻返回 0
  tio.c_cc[VTIME] = 0;
  const speed_t speed = baud_to_speed(baud_);
  ::cfsetispeed(&tio, speed);
  ::cfsetospeed(&tio, speed);
  if (::tcsetattr(fd, TCSANOW, &tio) != 0) {
    error = "配置串口失败：" + std::string(std::strerror(errno));
    ::close(fd);
    return false;
  }
  ::tcflush(fd, TCIOFLUSH);          // 丢掉上电/重连前的陈旧字节，避免第一帧从半截开始
  fd_ = fd;
  error.clear();
  return true;
}

bool Usart::send(const SendData & data, std::string & error)
{
  if (!ensure_open(error)) {
    ++send_errors_;
    return false;
  }

  const uint8_t * bytes = reinterpret_cast<const uint8_t *>(&data);
  size_t written = 0;
  for (int attempt = 0; attempt < kSendRetries; ++attempt) {
    const ssize_t result = ::write(fd_, bytes + written, sizeof(SendData) - written);
    if (result > 0) {
      written += static_cast<size_t>(result);
      if (written == sizeof(SendData)) {
        ++sent_frames_;
        error.clear();
        return true;
      }
      continue;  // 部分写入：继续把剩下的写完（结构体帧被截断比丢帧更危险）
    }
    if (result < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      // 缓冲满：短等再试，不阻塞控制环
      std::this_thread::sleep_for(kSendRetryDelay);
      continue;
    }
    error = "串口写失败：" + std::string(std::strerror(errno)) + "（下次发送会尝试重连）";
    ++send_errors_;
    close();
    return false;
  }

  error = "串口缓冲持续满，丢弃本帧";
  ++send_errors_;
  return false;
}

bool Usart::receive(ReceiveData & out, std::string & error)
{
  if (!ensure_open(error)) {
    return false;
  }

  uint8_t chunk[kReadChunk];
  const ssize_t got = ::read(fd_, chunk, sizeof(chunk));
  if (got < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK) {
      error.clear();
      return false;  // 没有数据属正常
    }
    error = "串口读失败：" + std::string(std::strerror(errno)) + "（下次会尝试重连）";
    close();
    return false;
  }
  if (got == 0) {
    error.clear();
    return false;
  }

  // 把新字节接进缓冲，然后按 magic 滑动找帧。
  // 这一层是"无 CRC 协议"的补偿：只要 magic 对不上就丢弃一个字节继续找，
  // 于是丢一个字节最多损失一帧，不会永久错位。
  pending_.insert(pending_.end(), chunk, chunk + got);
  while (pending_.size() >= sizeof(ReceiveData)) {
    if (pending_.front() != kRecvMagic) {
      pending_.erase(pending_.begin());
      ++dropped_frames_;
      continue;
    }
    std::memcpy(&out, pending_.data(), sizeof(ReceiveData));
    pending_.erase(pending_.begin(), pending_.begin() + static_cast<long>(sizeof(ReceiveData)));
    ++recv_frames_;
    error.clear();
    return true;
  }

  // 缓冲上限保护：一直收不到合法帧时（例如波特率配错）不能让缓冲无限增长
  if (pending_.size() > 4 * sizeof(ReceiveData)) {
    pending_.erase(pending_.begin(), pending_.end() - static_cast<long>(sizeof(ReceiveData)));
  }
  error.clear();
  return false;
}
}  // namespace nvwa::servo
