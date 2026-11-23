// 结构体直发式串口（与下位机约定的二进制结构体帧）。
//
// 与 serial_protocol.hpp（0xAA55 + LEN + CMD + CRC）的区别
// -------------------------------------------------------
// 这一路是"下位机怎么方便怎么来"的最简形式：**一次 write 就是一个结构体**，
// 没有长度字段、没有 CRC、没有转义。上下位机只要把结构体定义对齐，就能互通。
//
// 代价与对策（本文件用三条措施把风险压到可接受）：
//   1. 没有 CRC，任何一位翻转都会当成合法数据 → 靠 `magic` 首字节 + `seq` 连续性
//      在**接收侧**判断"这帧是不是错帧/丢帧"，错就丢弃并计数，不参与控制；
//   2. 没有长度字段，单字节丢失会让接收方永久错位 → 接收侧按 magic 滑动重同步；
//   3. 结构体直发依赖内存布局 → 用 `#pragma pack(1)` + `static_assert` 把
//      sizeof/offsetof **在编译期钉死**，并把所有多字节字段固定为小端语义
//      （用定宽整型；x86/ARM 都小端，MCU 侧也按小端解析）。
//
// 明确不做的事（以及为什么）
// -------------------------
// * 不调用 `system("sudo chown ...")`：设备权限应在部署期用 udev 规则或把用户加进
//   `dialout` 组解决；在 ROS 节点启动时提权会卡在密码输入上，且在 systemd 下必然失败。
// * 不用 `volatile`/信号处理函数维护连接状态：多线程下语义不可靠；
//   连接状态由"最近一次 write/read 是否成功"直接推导。
// * 不在信号处理函数里打印日志（`std::cerr` 不是 async-signal-safe）。
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace nvwa::servo
{
/// 上位机 -> 下位机：一帧 16 字节（见 docs/serial_protocol.md §"结构体直发模式"）
#pragma pack(push, 1)
struct SendData
{
  //: 帧头。接收侧靠它滑动重同步；取值与 CRC 版不同（0x5A vs 0xAA），便于两者共存排障
  uint8_t magic;
  //: 发送序号 0–255 回绕。下位机用"不连续"判断丢帧
  uint8_t seq;
  //: bit0 engaged / bit1 range_loop / bit2 model_ok / bit3 aligned
  uint16_t flags;
  //: 前进为正（mm/s）
  int16_t vx_mmps;
  //: 逆时针为正（mrad/s）
  int16_t wz_mradps;
  //: 像素差横向：右为正（px）
  int16_t dx_px;
  //: 像素差纵向：下为正（px）
  int16_t dy_px;
  //: logo 检测框像素宽（下位机可据此判断"是不是离太远/太糊"）
  uint16_t width_px;
  //: 置信度 × 255
  uint8_t score_255;
  //: 状态码 0 IDLE / 1 ACQUIRING / 2 TRACKING / 3 ALIGNED / 4 LOST
  uint8_t state;
};

/// 下位机 -> 上位机：一帧 8 字节
struct ReceiveData
{
  //: 帧头 0x5B
  uint8_t magic;
  //: 回带上一帧 SendData.seq
  uint8_t acked_seq;
  //: 0 OK / 1 值越界已钳位 / 2 未使能 / 3 内部故障
  uint8_t status;
  //: 下位机自己的运动状态（0 空闲 / 1 执行中 / 2 急停）
  uint8_t mcu_state;
  //: 下位机回报的当前朝向（mrad，逆时针为正）。上位机可用于校验闭环方向
  int16_t yaw_mrad;
  //: 保留（必须发 0，接收方忽略）
  int16_t reserved;
};
#pragma pack(pop)

// 编译期钉死布局：任何一个字段被改动导致尺寸/偏移变化，这里立刻编译失败。
// 这样"改了结构体忘了通知下位机"这种事故不会留到装机现场。
static_assert(sizeof(SendData) == 16, "SendData 必须是 16 字节（与下位机结构体一致）");
static_assert(sizeof(ReceiveData) == 8, "ReceiveData 必须是 8 字节");
static_assert(offsetof(SendData, vx_mmps) == 4, "vx_mmps 偏移变了，下位机解析会错位");
static_assert(offsetof(SendData, dx_px) == 8, "dx_px 偏移变了");
static_assert(offsetof(SendData, width_px) == 12, "width_px 偏移变了");
static_assert(offsetof(SendData, state) == 15, "state 偏移变了");

//: SendData 的 magic 取值
inline constexpr uint8_t kSendMagic = 0x5A;
//: ReceiveData 的 magic 取值
inline constexpr uint8_t kRecvMagic = 0x5B;

/// 结构体直发串口。非阻塞、断线自动重开、无全局状态（可安全地放在节点成员里）。
class Usart
{
public:
  Usart() = default;
  ~Usart();
  Usart(const Usart &) = delete;
  Usart & operator=(const Usart &) = delete;

  /// 打开并配置串口（8N1、raw、无流控、非阻塞）。成功返回 true，失败写 error 并返回 false
  bool init(const std::string & device, int baud, std::string & error);
  void close();
  bool connected() const { return fd_ >= 0; }

  /// 发一帧。EAGAIN 会短暂重试（串口缓冲满时宁可等 1 ms 也不丢帧）；
  /// 出现硬错误（EIO/ENODEV/EBADF）时自动 close，下次调用会重开
  bool send(const SendData & data, std::string & error);

  /// 收一帧（非阻塞）。有完整帧返回 true；没有数据返回 false 且 error 为空；
  /// 读到噪声会按 magic 滑动重同步，不会因此永久错位
  bool receive(ReceiveData & out, std::string & error);

  uint64_t sent_frames() const { return sent_frames_; }
  uint32_t send_errors() const { return send_errors_; }
  uint32_t recv_frames() const { return recv_frames_; }
  uint32_t dropped_frames() const { return dropped_frames_; }
  const std::string & device() const { return device_; }

private:
  bool ensure_open(std::string & error);

  int fd_ = -1;
  std::string device_;
  int baud_ = 115200;
  uint64_t sent_frames_ = 0;
  uint32_t send_errors_ = 0;
  uint32_t recv_frames_ = 0;
  uint32_t dropped_frames_ = 0;
  //: 接收侧的重同步缓冲（无 CRC 协议靠 magic 滑动找帧）
  std::vector<uint8_t> pending_;
};
}  // namespace nvwa::servo
