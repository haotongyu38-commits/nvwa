// 单轴 PID：增量限幅 + 抗积分饱和 + 死区 + 输出斜率限制。
//
// 为什么不用 ROS 的 control_toolbox：这里的被控对象是"底盘转/进给"，被控量是
// **图像里的角度误差**，采样来自相机帧（15–30 Hz，且**不均匀**）。control_toolbox
// 的时间步长由外部传入、默认对设定值求导，用在这里会在"目标跳变"时打出微分尖峰，
// 直接顶到速度上限。本类把 dt 当成一等输入，并对丢帧、死区、饱和各有明确语义。
//
// 设定值是常数 0（目标是让误差归零），所以这里对误差求导与对测量求导等价；
// 但**换目标时必须 reset()**，否则当帧的误差跳变会被当成一次巨大的测量跳变。
//
// 约定（每一条都对应一类现场故障）：
//   * dt <= 0 或 dt 超过 max_dt_s 时**只更新比例项**，不动积分/微分：相机丢帧后
//     用一个大 dt 去积分，会把积分项瞬间打满，表现为"恢复后猛冲一下"。
//   * 死区内不积分：否则机器人会在中线上来回"蹭"。
//   * 输出饱和且误差方向与输出同号时不积分（条件积分）：防止积分把恢复时间拖长。
//   * 斜率限制按 dt 折算，保证速度指令不会阶跃（下位机/电机受不了阶跃）。
#pragma once

namespace nvwa::servo
{
struct PidConfig
{
  double kp = 0.0;
  double ki = 0.0;
  double kd = 0.0;
  //: 输出绝对值上限（>0）。0 视为无上限，仅用于单测，实机必须给值。
  double out_limit = 0.0;
  //: 误差死区：|e| <= deadband 时输出 0（单位与误差相同）
  double deadband = 0.0;
  //: 积分项绝对值上限（防饱和）
  double i_limit = 0.0;
  //: 微分低通截止频率（Hz）。<=0 表示不滤波
  double d_filter_hz = 10.0;
  //: 输出变化率上限（单位/秒）。<=0 表示不限
  double slew_limit_per_s = 0.0;
  //: 单个周期允许的最大 dt（秒）。超过则视为丢帧，只保留比例项
  double max_dt_s = 0.20;
};

class Pid
{
public:
  explicit Pid(const PidConfig & config = PidConfig{});

  double update(double error, double dt);

  void reset();

  void set_config(const PidConfig & config);
  const PidConfig & config() const { return config_; }

  double p_term() const { return p_term_; }
  double i_term() const { return integral_; }
  double d_term() const { return d_term_; }
  double last_error() const { return last_error_; }

private:
  double clamp(double value, double limit) const;
  PidConfig config_;
  double integral_ = 0.0;
  double d_state_ = 0.0;
  double last_error_ = 0.0;
  double last_output_ = 0.0;
  double p_term_ = 0.0;
  double d_term_ = 0.0;
  bool has_last_error_ = false;
};
}  // namespace nvwa::servo
