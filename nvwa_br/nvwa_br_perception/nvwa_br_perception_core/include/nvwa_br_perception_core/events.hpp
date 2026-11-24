// 事件派生：把状态**变化**变成离散事件。
//
// 三条设计规则
// -----------
// 1. **边沿触发，不是电平触发**。只在状态发生变化时发一次；5 Hz 下每帧重发 LAYER_OK
//    会让行为树误以为"层数在反复跳变"，进而重复触发动作 —— 赛场上表现为
//    "搭好一层又去抓一件"。这类 bug 不会让任何单测失败，只会在联调时空转。
// 2. **去抖**。LOW_CONFIDENCE / PREDICTION_MISMATCH 这类事件带最小重复间隔，
//    避免"看不清"这件事每 200 ms 炒一次。
// 3. **只报事实**。事件码里不允许出现 PICK / PLACE / MOVE / START 之类意图词
//    （由单测守着：视觉只发事实，动作是行为树的事）。
//
// 与 R2 相关的两条重要事件
// ------------------------
// * TOP_NEEDS_FLIP：传递区收到的塔顶"朝上是半红半蓝" —— 这是**开赛时的默认状态**
//   （4.1.4），不是异常。它告诉行为树"这件得先翻转才能封顶"，而不是"这件坏了"。
// * NO_TOP_AVAILABLE 只看**传递区**，并且要求传递区已被完整观测过（所有槽位都不是
//   UNKNOWN）；用棋盘判据会在 t=0 误报（开赛 12 个全是侧面向上）。
#pragma once

#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "nvwa_facts/config.hpp"
#include "nvwa_facts/types.hpp"
#include "nvwa_facts/world_state.hpp"

namespace nvwa::perception
{
namespace common = nvwa::facts;

class EventDeriver
{
public:
  explicit EventDeriver(const common::config::EventConfig & config = common::config::EventConfig{});

  const common::config::EventConfig & config() const;

  std::vector<common::VisionEvent> derive(
    double now_s, const std::vector<common::TowerObservation> & towers,
    const std::vector<common::PieceObservation> & transfers, common::TeamColor team,
    const common::WorldStateTable & world);

  void reset();
  void reset_slot(const std::string & slot_id);

private:
  std::vector<common::VisionEvent> tower_events(
    double now_s, const std::vector<common::TowerObservation> & towers, common::TeamColor team);

  std::vector<common::VisionEvent> transfer_events(
    double now_s, const std::vector<common::PieceObservation> & transfers, common::TeamColor team,
    const common::WorldStateTable & world);

  std::vector<common::VisionEvent> pedestal_events(double now_s, const common::WorldStateTable & world);

  std::vector<common::VisionEvent> low_confidence_events(
    double now_s, const std::vector<common::TowerObservation> & towers,
    const std::vector<common::PieceObservation> & transfers, const common::WorldStateTable & world);

  common::config::EventConfig config_;
  std::map<std::string, common::TowerState> last_tower_state_;
  std::map<std::string, common::UpFace> last_up_face_;
  std::map<std::pair<std::string, std::string>, double> last_emit_;
  std::optional<bool> last_transfer_top_available_;
  std::optional<bool> last_transfer_empty_;
  std::map<std::string, bool> last_pedestal_present_;
};
}  // namespace nvwa::perception
