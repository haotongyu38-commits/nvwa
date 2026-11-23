// 性能门禁的实现：合成场景 -> 分阶段计时 -> 20 Hz 预算判定。
//
// 三条纪律（与 docs/performance.md 一一对应，代码里靠这份门禁守着）：
// 1. 热路径里不做"每点一次堆分配"：点集一律 std::vector<Vec3> 预留后 emplace，
//    绝不在循环里 push 临时 vector；
// 2. 热路径里不写逐像素/逐点的解释型代码：2D 连通域只走 cv::connectedComponentsWithStats；
// 3. 不对全幅点云做处理：先有 2D 候选框，再按 ROI 反投影。
#include "nvwa_devtools/profile.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "nvwa_facts/config.hpp"
#include "nvwa_facts/rules.hpp"
#include "nvwa_facts/types.hpp"
#include "nvwa_br_perception_core/pipeline.hpp"
#include "nvwa_br_perception_core/preprocess.hpp"
#include "nvwa_br_perception_core/transfer.hpp"
#include "nvwa_devtools/demo.hpp"
#include "nvwa_devtools/scene_json.hpp"

namespace nvwa::devtools
{
namespace
{
constexpr const char * kStage2d = "2D 色度 + 连通域（全幅 848×480）";
constexpr const char * kStageDepth = "深度图 -> ROI 点云（100×100 窗口）";
constexpr const char * kStageTransfer = "O_transfer：350 件";
constexpr const char * kStageTop = "O_top：六面分类 + 翻转方案";
constexpr const char * kStageSlot = "O_slot：三层塔判读";
constexpr const char * kStageSnapshot = "快照 + JSON 序列化（4 话题）";

constexpr int kFrameWidth = 848;
constexpr int kFrameHeight = 480;

std::size_t codepoint_length(const std::string & text)
{
  std::size_t count = 0;
  for (unsigned char byte : text) {
    if ((byte & 0xC0U) != 0x80U) {
      ++count;
    }
  }
  return count;
}

std::string pad_right(const std::string & text, std::size_t width)
{
  const std::size_t length = codepoint_length(text);
  if (length >= width) {
    return text;
  }
  return text + std::string(width - length, ' ');
}

std::string pad_left(const std::string & text, std::size_t width)
{
  const std::size_t length = codepoint_length(text);
  if (length >= width) {
    return text;
  }
  return std::string(width - length, ' ') + text;
}

std::string fixed_text(double value, int precision)
{
  char buffer[64];
  std::snprintf(buffer, sizeof(buffer), "%.*f", precision, value);
  return std::string(buffer);
}

double median_of(std::vector<double> values)
{
  if (values.empty()) {
    return 0.0;
  }
  std::sort(values.begin(), values.end());
  const std::size_t middle = values.size() / 2U;
  if (values.size() % 2U == 1U) {
    return values[middle];
  }
  return 0.5 * (values[middle - 1U] + values[middle]);
}

std::size_t round_half_to_even(double value)
{
  const double floor_value = std::floor(value);
  const double fraction = value - floor_value;
  if (std::fabs(fraction - 0.5) < 1e-12) {
    const bool floor_is_even = std::fmod(floor_value, 2.0) == 0.0;
    return static_cast<std::size_t>(floor_is_even ? floor_value : floor_value + 1.0);
  }
  return static_cast<std::size_t>(std::nearbyint(value));
}

double percentile_95(const std::vector<double> & ordered)
{
  if (ordered.empty()) {
    return 0.0;
  }
  const double raw = 0.95 * static_cast<double>(ordered.size() - 1U);
  const std::size_t index = std::min(ordered.size() - 1U, round_half_to_even(raw));
  return ordered[index];
}
}  // namespace

// ---------------------------------------------------------------------------
// StageProfiler
// ---------------------------------------------------------------------------
StageProfiler::Scope::Scope(StageProfiler * owner, const std::string & name)
: owner_(owner), name_(name), start_(std::chrono::steady_clock::now()) {}

StageProfiler::Scope::~Scope()
{
  if (owner_ == nullptr) {
    return;
  }
  const auto elapsed = std::chrono::steady_clock::now() - start_;
  const double milliseconds =
    std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(elapsed).count();
  owner_->record(name_, milliseconds);
}

StageProfiler::Scope::Scope(Scope && other) noexcept
: owner_(other.owner_), name_(std::move(other.name_)), start_(other.start_)
{
  // 移动之后源对象不再记录：否则一次移动会记两条样本（一半的耗时）。
  other.owner_ = nullptr;
}

StageProfiler::Scope StageProfiler::measure(const std::string & name)
{
  return Scope(this, name);
}

void StageProfiler::record(const std::string & name, double milliseconds)
{
  if (samples_.find(name) == samples_.end()) {
    names_.push_back(name);
  }
  samples_[name].push_back(milliseconds);
}

std::size_t StageProfiler::sample_count(const std::string & name) const
{
  const auto found = samples_.find(name);
  return found == samples_.end() ? 0U : found->second.size();
}

std::vector<StageStats> StageProfiler::summary() const
{
  std::vector<StageStats> report;
  report.reserve(names_.size());
  for (const auto & name : names_) {
    const auto found = samples_.find(name);
    if (found == samples_.end() || found->second.empty()) {
      continue;
    }
    std::vector<double> values = found->second;
    std::sort(values.begin(), values.end());
    StageStats stats;
    stats.name = name;
    stats.median_ms = median_of(values);
    stats.min_ms = values.front();
    stats.p95_ms = percentile_95(values);
    stats.n = static_cast<int>(values.size());
    report.push_back(std::move(stats));
  }
  return report;
}

// ---------------------------------------------------------------------------
// BudgetVerdict
// ---------------------------------------------------------------------------
bool BudgetVerdict::ok() const
{
  return worst_path_ms <= budget_ms;
}

const StageStats * BudgetVerdict::stage(const std::string & name) const
{
  for (const auto & item : stages) {
    if (item.name == name) {
      return &item;
    }
  }
  return nullptr;
}

std::string BudgetVerdict::report() const
{
  constexpr std::size_t kNameWidth = 34U;
  constexpr std::size_t kValueWidth = 10U;
  const std::string rule(74U, '=');
  std::string text;
  text += rule + "\n";
  text += "  每帧耗时（合成场景，非目标平台实测；仅用于发现代码退化）\n";
  text += rule + "\n";

  // 2D 后端必须显式报告：本移植没有纯 Python 回退，后端不可用时 components() 返回空，
  // 上面那些毫秒数测的就是"什么都没做"——那种"通过"没有意义。
  text += "  2D 后端：" + backend;
  if (backend == "cv2") {
    text += "（cv2 向量化）";
  } else {
    text += "（**退化：OpenCV 连通域不可用，本移植不保留纯 Python 回退，候选件将为空**）";
  }
  text += "\n";
  text += "  " + pad_right("阶段", kNameWidth) + pad_left("中位", kValueWidth) +
    pad_left("p95", kValueWidth) + pad_left("min", kValueWidth) + "\n";
  text += "  " + std::string(70U, '-') + "\n";
  for (const auto & stats : stages) {
    text += "  " + pad_right(stats.name, kNameWidth) + pad_left(fixed_text(stats.median_ms, 2) + "ms", kValueWidth) +
      pad_left(fixed_text(stats.p95_ms, 2) + "ms", kValueWidth) +
      pad_left(fixed_text(stats.min_ms, 2) + "ms", kValueWidth) + "\n";
  }
  text += "  " + std::string(70U, '-') + "\n";
  text += "  最坏路径合计 " + fixed_text(worst_path_ms, 2) + " ms / 预算 " +
    fixed_text(budget_ms, 0) + " ms -> " + (ok() ? "通过" : "**超预算**") + "\n";
  if (!ok()) {
    text += "\n  排查顺序：\n";
    text += "    1) 是否在循环里逐点构造容器/std::string（每 1000 点约 1 ms，40 万点约 400 ms）\n";
    text += "    2) 是否有逐像素 / 逐点的标量循环（应换成 cv2 / 向量化批处理）\n";
    text += "    3) 是否对全幅点云做了处理（应只算 2D 模板给出的 ROI）\n";
  }
  return text;
}

// ---------------------------------------------------------------------------
// 合成场景
// ---------------------------------------------------------------------------
BudgetVerdict profile_pipeline(const std::optional<std::string> & config_path, int frames)
{
  namespace rules = common::rules;

  const common::config::VisionConfig config =
    common::config::VisionConfig::from_yaml(config_path, common::TeamColor::RED);
  core::VisionPipeline pipeline(config, common::TeamColor::RED);
  // ImagePreprocessor 收 std::vector<double>（Python 版传的是 list），配置里是定长 array，
  // 所以在这里做一次显式转换：类型不同就让编译期拦住，而不是靠"恰好 4 个元素"的默契。
  const std::vector<double> roi_normalized(
    config.cameras.roi_normalized.begin(), config.cameras.roi_normalized.end());
  const core::ImagePreprocessor image_processor(
    pipeline.color(), roi_normalized, config.cameras.min_component_pixels);

  const double heavy_edge = rules::FOUNDATION.max_edge_m();
  const double top_edge = rules::TOP.max_edge_m();
  const std::vector<common::Vec3> heavy =
    cube_surface(common::Vec3(0.90, -0.26, heavy_edge / 2.0), heavy_edge);
  const std::vector<common::Vec3> top =
    visible_surfaces(common::Vec3(0.90, 0.28, top_edge / 2.0), top_edge);
  const std::vector<common::Vec3> tower =
    stacked_tower_points(common::Vec3(1.30, 0.35, 0.0), rules::FIELD.l1_build_floor_z_m());

  // 合成一帧 RGB（场地绿底 + 一块 120x120 的红）。
  //
  // 先用"两行模板"构造，再按行整块拷贝铺满整帧：这段代码在计时之外，但它演示了
  // 本包要求的那条写法 —— **同样的字节量按行/按块处理，而不是逐像素分支**。
  // 帧内容本身要与 Python 版一致（绿底 30/70/30，红块 223/34/34 覆盖 x∈[200,320)、y∈[180,300)）。
  const std::size_t row_bytes = static_cast<std::size_t>(kFrameWidth) * 3U;
  std::vector<std::uint8_t> background_row(row_bytes);
  std::vector<std::uint8_t> red_row(row_bytes);
  for (std::size_t column = 0U; column < static_cast<std::size_t>(kFrameWidth); ++column) {
    const bool in_red_block = column >= 200U && column < 320U;
    background_row[column * 3U + 0U] = 30U;
    background_row[column * 3U + 1U] = 70U;
    background_row[column * 3U + 2U] = 30U;
    red_row[column * 3U + 0U] = in_red_block ? 223U : 30U;
    red_row[column * 3U + 1U] = in_red_block ? 34U : 70U;
    red_row[column * 3U + 2U] = in_red_block ? 34U : 30U;
  }

  common::ImageFrame frame;
  frame.width = kFrameWidth;
  frame.height = kFrameHeight;
  frame.stamp_s = 0.0;
  frame.rgb.resize(row_bytes * static_cast<std::size_t>(kFrameHeight));
  for (int y = 0; y < kFrameHeight; ++y) {
    const std::vector<std::uint8_t> & source = (y >= 180 && y < 300) ? red_row : background_row;
    std::copy(
      source.begin(), source.end(),
      frame.rgb.begin() + static_cast<std::ptrdiff_t>(static_cast<std::size_t>(y) * row_bytes));
  }

  // 合成一张深度图（1 m 平面），用来测 ROI 反投影。
  core::DepthImage depth;
  depth.width = kFrameWidth;
  depth.height = kFrameHeight;
  depth.values.assign(
    static_cast<std::size_t>(kFrameWidth) * static_cast<std::size_t>(kFrameHeight), 1.0F);

  StageProfiler profiler;
  // 预热：OpenCV / 算子内部的首次调用有一次性开销（线程池、内存池），不能算进预算。
  image_processor.components(frame);
  pipeline.update_base_pose(pose_at(0.0, 0.0, 0.0), 0.0);
  const double now = 0.60;

  const int frame_count = std::max(1, frames);
  for (int index = 0; index < frame_count; ++index) {
    const double stamp = now + static_cast<double>(index) * 0.01;

    {
      auto scope = profiler.measure(kStage2d);
      image_processor.components(frame);
    }
    {
      auto scope = profiler.measure(kStageDepth);
      core::depth_to_points(
        depth, config.cameras.head.intrinsics,
        std::optional<std::array<int, 4>>{{200, 180, 299, 279}});
    }
    {
      auto scope = profiler.measure(kStageTransfer);
      core::PieceCandidate candidate;
      candidate.slot_id = "transfer_01";
      candidate.points = heavy;
      candidate.color = common::TeamColor::RED;
      candidate.view_angle_deg = 38.0;
      candidate.top_pixels = 4200;
      candidate.stamp_s = stamp;
      candidate.image_bbox = std::array<int, 4>{{240, 300, 400, 460}};
      pipeline.transfer().analyze(candidate, common::TeamColor::RED);
    }
    {
      auto scope = profiler.measure(kStageTop);
      core::PieceCandidate candidate;
      candidate.slot_id = "transfer_02";
      candidate.points = top;
      candidate.color = common::TeamColor::RED;
      candidate.view_angle_deg = 30.0;
      candidate.top_pixels = 1500;
      candidate.stamp_s = stamp;
      candidate.image_bbox = std::array<int, 4>{{430, 300, 520, 390}};
      candidate.color_probe = mixed_top_color_probe();
      pipeline.transfer().analyze(candidate, common::TeamColor::RED);
    }
    {
      auto scope = profiler.measure(kStageSlot);
      pipeline.slot().inspect_cloud(tower, rules::FIELD.l1_build_floor_z_m(), std::optional<double>(30.0));
    }
    {
      auto scope = profiler.measure(kStageSnapshot);
      const common::PerceptionSnapshot snapshot = pipeline.snapshot(stamp);
      // 4 个话题（blocks/towers/world_state/events）全部序列化：这是消费者真正收到的字节量。
      // Python 版只 dumps 了件 id 列表（更便宜），本移植按"真实负载"计时 —— 报告里因此
      // 这一档的数字会比 Python 版略高，那是**更诚实**而不是退化。
      JsonValue payload = JsonValue::object();
      {
        JsonValue blocks = JsonValue::array();
        for (const auto & item : snapshot.pieces) {
          blocks.push(piece_to_json(item));
        }
        payload.set("blocks", std::move(blocks));
      }
      {
        JsonValue towers = JsonValue::array();
        for (const auto & item : snapshot.towers) {
          towers.push(tower_to_json(item));
        }
        payload.set("towers", std::move(towers));
      }
      {
        JsonValue world = JsonValue::array();
        for (const auto & record : snapshot.world) {
          world.push(slot_to_json(record));
        }
        payload.set("world_state", std::move(world));
      }
      {
        JsonValue events = JsonValue::array();
        for (const auto & event : snapshot.events) {
          events.push(event_to_json(event));
        }
        payload.set("events", std::move(events));
      }
      const std::string text = dump_json(payload, -1);
      // 防"被优化掉"：算子有副作用（世界状态表、事件去抖），但序列化结果是纯数据，
      // 编译器有权把它整个删掉 —— 那样这一档就会测出一个虚假的 0.00 ms。
      if (text.empty()) {
        std::cerr << "序列化结果为空，性能门禁的最后一档无效\n";
      }
    }
  }

  BudgetVerdict verdict;
  verdict.stages = profiler.summary();
  verdict.budget_ms = DEFAULT_BUDGET_MS;
  verdict.backend = image_processor.backend();
  // 最坏路径 = 一帧里同时要做的三件事（真实工况：请求一次传递区扫描）。
  double worst = 0.0;
  for (const char * name : {kStage2d, kStageDepth, kStageTransfer, kStageSnapshot}) {
    const StageStats * stats = verdict.stage(name);
    worst += stats == nullptr ? 0.0 : stats->median_ms;
  }
  verdict.worst_path_ms = worst;
  return verdict;
}

int profile_main(int argc, char ** argv)
{
  std::optional<std::string> config_path = std::nullopt;
  int frames = 15;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index] == nullptr ? "" : argv[index];
    if (argument == "--help" || argument == "-h") {
      std::cout <<
        "用法: meic_vision_profile [--config PATH] [--frames N]\n\n"
        "每帧各阶段耗时 + 20 Hz（50 ms）预算门禁；超预算退出码 1。\n"
        "默认 15 帧。最后一行必须是\"通过\"，否则说明代码写法退化了。\n";
      return 0;
    }
    if (argument == "--config") {
      if (index + 1 >= argc) {
        std::cerr << "--config 需要一个路径参数\n";
        return 2;
      }
      config_path = std::string(argv[++index]);
      continue;
    }
    if (argument == "--frames") {
      if (index + 1 >= argc) {
        std::cerr << "--frames 需要一个整数参数\n";
        return 2;
      }
      frames = std::atoi(argv[++index]);
      if (frames <= 0) {
        std::cerr << "--frames 必须是正整数\n";
        return 2;
      }
      continue;
    }
    std::cerr << "未知参数: " << argument << "\n";
    return 2;
  }

  try {
    const BudgetVerdict verdict = profile_pipeline(config_path, frames);
    std::cout << verdict.report();
    std::cout.flush();
    // 退出码就是门禁结论：CI 与赛前检查只看退出码，不看人读文本。
    return verdict.ok() ? 0 : 1;
  } catch (const std::exception & error) {
    std::cerr << "性能门禁失败: " << error.what() << "\n";
    return 1;
  }
}
}  // namespace nvwa::devtools

#if defined(MEIC_VISION_DEVTOOLS_WITH_MAIN_PROFILE)
int main(int argc, char ** argv) { return nvwa::devtools::profile_main(argc, argv); }
#endif
