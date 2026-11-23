// 视觉消息 -> 任务层纯结构体的翻译。
//
// 为什么单独一层
// -------------
// 转换函数依赖 `nvwa_interfaces`（消息类型），但**不依赖 rclcpp**。
// 这意味着"消息字段搬错/枚举映射错/时间戳取错"这类问题可以用普通 gtest
// 覆盖 —— 直接构造一条消息对象即可，不需要起节点、不需要中间件、不需要等待。
//
// 这一层只做**搬运**，不允许做语义加工。特别是：
// * 不把 `structurally_complete` / `alignment_verified` / `alignment_precise`
//   合并成"一个合格标记" —— S0 建立的三者区分是刻意保留的；
// * 不把未知枚举编码猜成某个具体值（未知就是未知）；
// * 不在这一层做新鲜度判断（那是 fact.cpp 的职责）。
#pragma once

#include <cstdint>
#include <optional>

#include "nvwa_interfaces/msg/layer_alignment.hpp"
#include "nvwa_interfaces/msg/slot_record.hpp"
#include "nvwa_interfaces/msg/slot_record_array.hpp"
#include "nvwa_interfaces/msg/tower.hpp"
#include "nvwa_interfaces/msg/tower_array.hpp"
#include "nvwa_br_mission_runner/fact.hpp"

namespace nvwa::mission
{
double stamp_to_seconds(std::int32_t sec, std::uint32_t nanosec);

FactStamp stamp_from_header(std::int32_t sec, std::uint32_t nanosec, double received_s);

SlotFact to_slot_fact(const nvwa_interfaces::msg::SlotRecord & message, double received_s);

std::vector<SlotFact> to_slot_facts(const nvwa_interfaces::msg::SlotRecordArray & message,
                                    double received_s);

TowerFact to_tower_fact(const nvwa_interfaces::msg::Tower & message, double received_s);

std::vector<TowerFact> to_tower_facts(const nvwa_interfaces::msg::TowerArray & message,
                                      double received_s);

AlignmentFact to_alignment_fact(const nvwa_interfaces::msg::LayerAlignment & message,
                                double received_s);

SourceLevel source_level_from_code(std::uint8_t code);

float clamp_confidence(float value);

nvwa::facts::SourceLevel alignment_source_level(
  bool valid, bool edge_alignment_valid, bool edge_evidence_conflict,
  double center_uncertainty_m);
}  // namespace nvwa::mission
