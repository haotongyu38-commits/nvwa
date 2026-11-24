#pragma once
// W1-R7.8: 单目标显示状态机（纯 C++，不依赖 ROS / OpenCV / 全局时钟）。
//
// 背景：叠图在 OK 与 STALE_OVERLAY 之间周期性闪烁。根因不是刷新率，而是
// **一个布尔量同时承担了两件事**：
//   prod_matches 既表示"诊断与显示帧严格同帧"，又被用作"能不能画框"。
// 于是：
//   pin_age <= 0.10  ->  prod_matches=false  ->  不画框
// 而检测只有 1.5~2 Hz、画面是实时的，当前帧永远比诊断新约 67 ms > 60 ms 容差，
// 绝大部分时间 prod_matches 为假 —— 框只能在诊断到达后的 100 ms 内出现。
//
// 这个模块把四件事彻底分开：
//   1. 传感器同步      （60 ms，仍由 sync.sync_tolerance_s 管，本模块不碰）
//   2. 正式事实时效    （250 ms，仍由生产链管，本模块不碰）
//   3. 二维目标显示保有（本模块，1.0 s，**仅显示层**）
//   4. 正式机器人事实  （本模块完全不参与）
//
// 关键不变量：
//   - 保有窗口从"最后一次**可信目标**观测"开始计时，不是每收到一条诊断就续命。
//     否则只要节点还在发诊断，即使一个目标都检测不到，旧框也能永久存在。
//   - HOLD 状态下画的是**历史二维位置**，尺寸必须标注为历史实测，
//     不得拿当前深度图去重算旧框的距离冒充实时三维测量。
//   - 无法确认历史目标在当前帧的位置时进入 HOLD_UNLOCATED：只显示状态文字，
//     绝不把旧 bbox 画到新画面上冒充当前位置。
//   - 相机 ID、图像尺寸或数据来源改变时，不兼容的历史目标立即失效。

namespace nvwa::detector
{
namespace target_display
{

enum class State {
  NO_TARGET,       // 从未得到可信候选
  FRESH_EXACT,     // 目标、诊断与显示图像来自同一采集帧
  HOLD_2D,         // 保有窗口内且二维位置可确认：画虚线框，标检测龄
  HOLD_UNLOCATED,  // 保有窗口内但位置无法确认：只显示状态文字，不画框
  EXPIRED,         // 超过保有窗口：清除目标显示
};

const char * to_string(State state);

struct Input {
  // 是否存在"上一次可信目标"。没有任何可信观测时为 false。
  bool has_target = false;
  // 距最后一次**可信目标观测**的秒数（单调时钟）。has_target=false 时忽略。
  double target_age_s = -1.0;
  // 诊断、候选与显示图像是否严格同帧（由 60 ms 判据得出，本模块不重算）。
  bool exact_frame = false;
  // 相机 ID、图像尺寸、数据来源是否与历史目标一致。
  bool camera_compatible = true;
  // 历史目标的二维位置能否可靠关联到**当前**帧。
  // 由调用方用当前帧的颜色支持度等证据判定，本模块只消费结论。
  bool location_trusted = false;
  // 显示保有上限（秒）。仅用于 GUI 显示，绝不作为正式事实有效期。
  double hold_max_s = 1.0;
};

struct Decision {
  State state = State::NO_TARGET;
  // 是否绘制目标框。
  bool draw_bbox = false;
  // 是否用虚线（HOLD 状态一律虚线，与"当前同帧"区分开）。
  bool dashed = false;
  // 是否允许用**当前**深度图计算距离。只有严格同帧才允许。
  bool allow_current_3d = false;
  // 尺寸是否只能标注为"历史实测"。
  bool size_is_historical = false;
  double target_age_s = -1.0;
};

// 纯函数：相同输入必得相同输出，不读时钟、不读环境。
Decision decide(const Input & input);

}  // namespace target_display
}  // namespace nvwa::detector
