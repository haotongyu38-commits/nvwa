// 结构体直发串口的测试：布局、发送、接收、噪声重同步、断线重连。
//
// 用 **pty（伪终端）** 做真实 I/O 测试，而不是 mock：串口配置（termios）、非阻塞读写、
// 部分写入、噪声字节这些行为只有真过一遍内核路径才算验证。CI 里 Linux 一定有 pty。
#include <gtest/gtest.h>

#include <fcntl.h>
#include <stdlib.h>
#include <unistd.h>

#include <cstring>
#include <string>

#include "nvwa_tr_servo/usart.hpp"

namespace
{
class PtyPair
{
public:
  bool open()
  {
    master_ = ::posix_openpt(O_RDWR | O_NOCTTY);
    if (master_ < 0) {
      return false;
    }
    if (::grantpt(master_) != 0 || ::unlockpt(master_) != 0) {
      return false;
    }
    const char * name = ::ptsname(master_);
    if (name == nullptr) {
      return false;
    }
    slave_path_ = name;
    return true;
  }

  ~PtyPair()
  {
    if (master_ >= 0) {
      ::close(master_);
    }
  }

  int master() const { return master_; }
  const std::string & slave_path() const { return slave_path_; }

private:
  int master_ = -1;
  std::string slave_path_;
};
}  // namespace

TEST(UsartLayout, StructSizesArePinned)
{
  // 编译期已有 static_assert；这里再在运行期钉一次，便于失败时看到真值
  EXPECT_EQ(sizeof(nvwa::servo::SendData), 16U);
  EXPECT_EQ(sizeof(nvwa::servo::ReceiveData), 8U);
  EXPECT_EQ(offsetof(nvwa::servo::SendData, magic), 0U);
  EXPECT_EQ(offsetof(nvwa::servo::SendData, seq), 1U);
  EXPECT_EQ(offsetof(nvwa::servo::SendData, flags), 2U);
  EXPECT_EQ(offsetof(nvwa::servo::SendData, vx_mmps), 4U);
  EXPECT_EQ(offsetof(nvwa::servo::SendData, wz_mradps), 6U);
  EXPECT_EQ(offsetof(nvwa::servo::SendData, dx_px), 8U);
  EXPECT_EQ(offsetof(nvwa::servo::SendData, dy_px), 10U);
  EXPECT_EQ(offsetof(nvwa::servo::SendData, width_px), 12U);
  EXPECT_EQ(offsetof(nvwa::servo::SendData, score_255), 14U);
  EXPECT_EQ(offsetof(nvwa::servo::SendData, state), 15U);
}

TEST(UsartIo, SendWritesExactlyOneStructFrame)
{
  PtyPair pty;
  ASSERT_TRUE(pty.open()) << "无法创建 pty（Linux 上应当永远可用）";

  nvwa::servo::Usart usart;
  std::string error;
  ASSERT_TRUE(usart.init(pty.slave_path(), 115200, error)) << error;
  ASSERT_TRUE(usart.connected());

  nvwa::servo::SendData frame{};
  frame.magic = nvwa::servo::kSendMagic;
  frame.seq = 7;
  frame.flags = 0x0001;
  frame.vx_mmps = 120;
  frame.wz_mradps = -180;
  frame.dx_px = -137;
  frame.dy_px = 42;
  frame.width_px = 210;
  frame.score_255 = 219;
  frame.state = 2;
  ASSERT_TRUE(usart.send(frame, error)) << error;
  EXPECT_EQ(usart.sent_frames(), 1U);

  // 从 master 端读回，逐字节比对——这同时验证了"结构体直接上线"的字节序假设
  unsigned char buffer[32] = {0};
  const ssize_t got = ::read(pty.master(), buffer, sizeof(buffer));
  ASSERT_EQ(got, static_cast<ssize_t>(sizeof(frame)));
  nvwa::servo::SendData received{};
  std::memcpy(&received, buffer, sizeof(received));
  EXPECT_EQ(received.magic, 0x5A);
  EXPECT_EQ(received.seq, 7);
  EXPECT_EQ(received.flags, 0x0001);
  EXPECT_EQ(received.vx_mmps, 120);
  EXPECT_EQ(received.wz_mradps, -180);
  EXPECT_EQ(received.dx_px, -137);
  EXPECT_EQ(received.dy_px, 42);
  EXPECT_EQ(received.width_px, 210);
  EXPECT_EQ(received.score_255, 219);
  EXPECT_EQ(received.state, 2);
  // 小端：vx=120 -> 0x78 0x00
  EXPECT_EQ(buffer[4], 0x78);
  EXPECT_EQ(buffer[5], 0x00);
  // dx=-137 -> 0xFF77
  EXPECT_EQ(buffer[8], 0x77);
  EXPECT_EQ(buffer[9], 0xFF);
}

TEST(UsartIo, ReceiveResyncsAfterNoise)
{
  PtyPair pty;
  ASSERT_TRUE(pty.open());

  nvwa::servo::Usart usart;
  std::string error;
  ASSERT_TRUE(usart.init(pty.slave_path(), 115200, error)) << error;

  // 先灌 5 个噪声字节，再灌一帧合法数据：接收侧必须跳过噪声并找到 magic
  const unsigned char noise[5] = {0x11, 0x22, 0x33, 0x44, 0x55};
  ASSERT_EQ(::write(pty.master(), noise, sizeof(noise)), static_cast<ssize_t>(sizeof(noise)));

  nvwa::servo::ReceiveData frame{};
  frame.magic = nvwa::servo::kRecvMagic;
  frame.acked_seq = 9;
  frame.status = 0;
  frame.mcu_state = 1;
  frame.yaw_mrad = -1234;
  frame.reserved = 0;
  ASSERT_EQ(::write(pty.master(), &frame, sizeof(frame)), static_cast<ssize_t>(sizeof(frame)));

  // 非阻塞读：第一次可能只拿到一部分，循环几次直到出帧
  nvwa::servo::ReceiveData out{};
  bool ok = false;
  for (int attempt = 0; attempt < 20 && !ok; ++attempt) {
    ok = usart.receive(out, error);
    if (!ok) {
      ::usleep(2000);
    }
  }
  ASSERT_TRUE(ok) << "在噪声之后应当仍能重同步出帧";
  EXPECT_EQ(out.magic, 0x5B);
  EXPECT_EQ(out.acked_seq, 9);
  EXPECT_EQ(out.mcu_state, 1);
  EXPECT_EQ(out.yaw_mrad, -1234);
  EXPECT_GT(usart.dropped_frames(), 0U) << "噪声字节应当被计为丢弃";
}

TEST(UsartIo, ReceiveWithoutDataIsNotAnError)
{
  PtyPair pty;
  ASSERT_TRUE(pty.open());
  nvwa::servo::Usart usart;
  std::string error;
  ASSERT_TRUE(usart.init(pty.slave_path(), 115200, error)) << error;

  nvwa::servo::ReceiveData out{};
  EXPECT_FALSE(usart.receive(out, error));
  EXPECT_TRUE(error.empty()) << "没有数据不是错误，不应该往日志里刷失败";
}

TEST(UsartIo, SendFailsWhenDeviceMissing)
{
  nvwa::servo::Usart usart;
  std::string error;
  EXPECT_FALSE(usart.init("/dev/definitely-not-a-tty", 115200, error));
  EXPECT_FALSE(error.empty());

  nvwa::servo::SendData frame{};
  frame.magic = nvwa::servo::kSendMagic;
  EXPECT_FALSE(usart.send(frame, error));
  EXPECT_GT(usart.send_errors(), 0U);
}

TEST(UsartIo, ReconnectAfterClose)
{
  PtyPair pty;
  ASSERT_TRUE(pty.open());
  nvwa::servo::Usart usart;
  std::string error;
  ASSERT_TRUE(usart.init(pty.slave_path(), 115200, error)) << error;

  nvwa::servo::SendData frame{};
  frame.magic = nvwa::servo::kSendMagic;
  ASSERT_TRUE(usart.send(frame, error)) << error;

  // 模拟 USB 串口掉线：外部 close 后，下一次 send 必须能自己重开
  usart.close();
  EXPECT_FALSE(usart.connected());
  EXPECT_TRUE(usart.send(frame, error)) << "关闭后应自动重连：" << error;
  EXPECT_EQ(usart.sent_frames(), 2U);
}
