// devtools 包的单测：与 Python 版的 test_nvwa_devtools.py 一条对一条，
// 外加两条"移植后必须存在"的用例（消息编码对照、自检通过）。
//
// 每个用例的注释写清"这条防的是什么事故"，而不是复述断言内容。
#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "nvwa_facts/config.hpp"
#include "nvwa_facts/rules.hpp"
#include "nvwa_facts/types.hpp"
#include "nvwa_br_perception_core/pipeline.hpp"
#include "nvwa_devtools/cli.hpp"
#include "nvwa_devtools/demo.hpp"
#include "nvwa_devtools/profile.hpp"
#include "nvwa_devtools/scene_json.hpp"

namespace devtools = nvwa::devtools;
namespace common = nvwa::facts;

namespace
{
const devtools::JsonValue * find_mixed_block(const devtools::JsonValue & blocks)
{
  for (const auto & item : blocks.elements()) {
    if (item.at("up_face").as_int(-1) == 3) {
      return &item;
    }
  }
  return nullptr;
}
}  // namespace

// ---------------------------------------------------------------------------
// 1) 性能门禁
// ---------------------------------------------------------------------------
// 防的事故：2D 连通域退回逐像素循环（399 ms/帧）、点云退回逐点构造（417 ms）。
// 这两次事故都不是算法问题而是写法问题，所以门禁只看"最坏路径有没有超过 50 ms"。
TEST(DevtoolsPerformance, WorstPathStaysWithinBudget)
{
  const devtools::BudgetVerdict verdict = devtools::profile_pipeline(std::nullopt, 6);
  // 超预算时把整份报告打进失败信息：只报一个数值，排查的人还得再跑一次。
  EXPECT_TRUE(verdict.ok()) << verdict.report();
  EXPECT_LT(verdict.worst_path_ms, devtools::DEFAULT_BUDGET_MS);
  EXPECT_EQ(verdict.budget_ms, devtools::DEFAULT_BUDGET_MS);
  // 2D 后端只有两条取值：cv2（正常）与 unavailable（运行期自检失败）。
  EXPECT_TRUE(verdict.backend == "cv2" || verdict.backend == "unavailable");

  // 上面那条断言在"后端不可用"时也会通过（components() 返回空 -> 门禁看起来很快）。
  // 真正守住"测的是真活"的是这一条：本移植没有纯 Python 回退，后端不可用等于没有候选件。
  EXPECT_EQ(verdict.backend, "cv2");

  // 六个阶段必须都被测到：少一个阶段就等于悄悄跳过了某个算子。
  ASSERT_EQ(verdict.stages.size(), 6U);
  for (const auto & stage : verdict.stages) {
    EXPECT_EQ(stage.n, 6);
    EXPECT_GE(stage.min_ms, 0.0);
    EXPECT_LE(stage.min_ms, stage.median_ms);
    EXPECT_LE(stage.median_ms, stage.p95_ms) << stage.name;
  }
  // 单算子预算（ROI 级算法各自 <=15 ms）。
  for (const char * name : {"O_transfer：350 件", "O_top：六面分类 + 翻转方案", "O_slot：三层塔判读"}) {
    const devtools::StageStats * stats = verdict.stage(name);
    ASSERT_NE(stats, nullptr) << name;
    EXPECT_LT(stats->median_ms, devtools::OPERATOR_BUDGET_MS) << name;
  }
  // 最坏路径必须是"三件事之和"而不是某一档：分开测会漏掉"每件都略超"的组合。
  const devtools::StageStats * two_d = verdict.stage("2D 色度 + 连通域（全幅 848×480）");
  ASSERT_NE(two_d, nullptr);
  EXPECT_GT(verdict.worst_path_ms, two_d->median_ms);
}

// ---------------------------------------------------------------------------
// 2) scene_json：字段集合 + "需翻转塔顶"的判定
// ---------------------------------------------------------------------------
// 防的事故：消费者按 docs/ros_interfaces.md 写解析，而导出样本少了字段 / 枚举码漂移。
// 这条用例同时盯住三件事：顶层字段集合、塔状态编码（4=COMPLETE）、翻转方案可用性。
TEST(DevtoolsSceneJson, ExportsMessageFields)
{
  const common::config::VisionConfig config = devtools::scene_config();
  const devtools::JsonValue single = devtools::build_scene(config, 1);

  ASSERT_TRUE(single.is_object());
  EXPECT_EQ(
    single.keys(),
    (std::vector<std::string>{"stamp_s", "blocks", "towers", "world_state", "events", "diagnostics"}));

  // 传递区两件：一件 350、一件 200（开赛时侧面向上）。
  ASSERT_EQ(single.at("blocks").size(), 2U);
  // 一座三层塔，状态必须是 COMPLETE(4)。写成别的码位等于告诉消费者"塔没搭好"。
  ASSERT_EQ(single.at("towers").size(), 1U);
  EXPECT_EQ(single.at("towers").elements().front().at("state").as_int(), 4);
  // top_edge_m 在消息里是 float32，JSON 里落成 0.20000000298...，必须按容差比。
  EXPECT_NEAR(single.at("towers").elements().front().at("top_edge_m").as_double(0.0), 0.2, 1e-5);

  // 需翻转的那件：up_face=3(MIXED) 且给了可直接执行的旋转轴（90°、单位、水平）。
  const devtools::JsonValue * flipping = find_mixed_block(single.at("blocks"));
  ASSERT_NE(flipping, nullptr) << "传递区里没有 up_face=MIXED 的塔顶";
  EXPECT_EQ(flipping->at("kind").as_int(), 2);  // TOP_200
  const devtools::JsonValue & flip = flipping->at("flip");
  EXPECT_TRUE(flip.at("needed").as_bool(false));
  EXPECT_EQ(flip.at("angle_deg").as_double(0.0), 90.0);
  EXPECT_EQ(flip.at("target_color").as_int(), 1);  // RED
  ASSERT_EQ(flip.at("axis").size(), 3U);
  double axis_abs_sum = 0.0;
  for (const auto & component : flip.at("axis").elements()) {
    axis_abs_sum += std::fabs(component.as_double(0.0));
  }
  // 单位向量：轴长度错了会让行为树把件转到错误角度（90° 的旋转轴必须归一）。
  EXPECT_LT(std::fabs(axis_abs_sum - 1.0), 1e-6);
  // 旋转轴必须**水平**：竖直轴会把纯色面转成仍然朝上的面，翻完还是 MIXED。
  EXPECT_LT(std::fabs(flip.at("axis").elements()[2].as_double(1.0)), 1e-9);

  // 世界状态表与事件：组名/状态字符串是消费者的 join 键，必须是字符串而不是编码。
  EXPECT_FALSE(single.at("world_state").elements().empty());
  for (const auto & record : single.at("world_state").elements()) {
    EXPECT_TRUE(record.at("state").is_string());
    EXPECT_TRUE(record.at("group").is_string());
    EXPECT_TRUE(record.has("observed_at_s"));
    EXPECT_TRUE(record.has("ttl_s"));
  }
}

// ---------------------------------------------------------------------------
// 3) 多帧：事件只在第一帧出现（边沿触发）
// ---------------------------------------------------------------------------
// 防的事故：每帧重发 TOWER_OK / TOP_NEEDS_FLIP，行为树误以为状态在反复跳变，
// 于是反复重新规划 —— 赛场上表现为"原地空转"。这类 bug 不会让任何算术断言失败，
// 只能靠"第二帧必须静默"这条盯住。
TEST(DevtoolsSceneJson, EventsOnlyOnFirstFrame)
{
  const common::config::VisionConfig config = devtools::scene_config();
  const devtools::JsonValue payload = devtools::build_scene(config, 3);
  ASSERT_TRUE(payload.has("frames"));
  const auto & frames = payload.at("frames").elements();
  ASSERT_EQ(frames.size(), 3U);

  EXPECT_FALSE(frames[0].at("events").elements().empty());
  EXPECT_TRUE(frames[1].at("events").elements().empty());
  EXPECT_TRUE(frames[2].at("events").elements().empty());

  // 事实本身必须逐帧持续（事件是"变化"，事实是"现状"）。
  for (const auto & frame : frames) {
    EXPECT_EQ(frame.at("blocks").size(), 2U);
    EXPECT_EQ(frame.at("towers").size(), 1U);
  }
  // 首帧必须同时报出"塔已完整"与"塔顶需翻转"这两条事实变化。
  bool has_tower_ok = false;
  bool has_flip = false;
  for (const auto & event : frames[0].at("events").elements()) {
    const long long code = event.at("code").as_int(-1);
    has_tower_ok = has_tower_ok || code == devtools::event_code(common::EventCode::TOWER_OK);
    has_flip = has_flip || code == devtools::event_code(common::EventCode::TOP_NEEDS_FLIP);
  }
  EXPECT_TRUE(has_tower_ok);
  EXPECT_TRUE(has_flip);
}

// ---------------------------------------------------------------------------
// 4) 演示脚本的结论（不解析打印文本，直接断言结构化结果）
// ---------------------------------------------------------------------------
// 防的事故：合成数据/调用顺序被改坏之后，--demo 仍然"能跑完、退出码 0"，
// 但结论变成 O_top UNKNOWN 或塔不是 COMPLETE —— 演示就此失去回归价值。
TEST(DevtoolsDemo, ReportsExpectedConclusions)
{
  const devtools::DemoReport report = devtools::build_demo(common::TeamColor::RED);
  ASSERT_EQ(report.transfer_results.size(), 2U);
  ASSERT_EQ(report.pieces.size(), 2U);

  // 传递区：350 件走 O_box、200 件走 O_top，两者都必须 TRUE。
  EXPECT_EQ(report.transfer_results[0].operator_name, "O_box");
  EXPECT_EQ(report.transfer_results[0].truth, common::TruthValue::TRUE);
  EXPECT_EQ(report.transfer_results[1].operator_name, "O_top");
  EXPECT_EQ(report.transfer_results[1].truth, common::TruthValue::TRUE);

  EXPECT_EQ(report.pieces[0].kind, common::PieceKind::HEAVY_350);
  EXPECT_EQ(report.pieces[0].color, common::TeamColor::RED);
  EXPECT_FALSE(report.pieces[0].flip.has_value());  // 350 件不参与翻转

  EXPECT_EQ(report.pieces[1].kind, common::PieceKind::TOP_200);
  EXPECT_EQ(report.pieces[1].up_face, common::UpFace::MIXED);
  ASSERT_TRUE(report.pieces[1].flip.has_value());
  EXPECT_TRUE(report.pieces[1].flip->needed);
  EXPECT_NEAR(report.pieces[1].flip->angle_deg, 90.0, 1e-9);
  EXPECT_EQ(report.pieces[1].flip->target_color, common::TeamColor::RED);

  // 三层塔：COMPLETE + 总高 0.900 + 顶层宽 0.200 + 垂直度可测。
  EXPECT_EQ(report.tower_result.truth, common::TruthValue::TRUE);
  ASSERT_TRUE(report.tower_result.payload.state.has_value());
  EXPECT_EQ(*report.tower_result.payload.state, common::TowerState::COMPLETE);
  ASSERT_TRUE(report.tower_result.payload.height_m.has_value());
  EXPECT_NEAR(*report.tower_result.payload.height_m, common::rules::TOWER.total_height_m(), 0.015);
  ASSERT_TRUE(report.tower_result.payload.top_edge_m.has_value());
  EXPECT_NEAR(*report.tower_result.payload.top_edge_m, common::rules::TOP.max_edge_m(), 0.025);
  EXPECT_TRUE(report.tower_result.payload.verticality_valid);

  // 视角规划器：塔顶 1.5 m 高于头部相机 1.28 m -> 必须腕部且举到目标之上。
  ASSERT_FALSE(report.top_goals.empty());
  const common::Vec3 target_top(
    1.30, 0.35, common::rules::FIELD.l1_build_floor_z_m() + common::rules::TOWER.total_height_m());
  EXPECT_EQ(report.top_goals.front().camera, "wrist");
  EXPECT_GT(report.top_goals.front().camera_height_m, target_top.z);
  // 塔轮廓（看侧面）头部相机可行：这一条防的是"把头部相机一律判不可行"。
  ASSERT_FALSE(report.slot_goals.empty());
  // 中央基座座孔 1.70 m：臂展不足 -> 空列表是**正确结论**，不是失败。
  EXPECT_TRUE(report.hole_goals.empty());
  EXPECT_FALSE(report.hole_diagnosis.empty());

  // 保护法则 3.6.1：只有 1 座本队全塔 -> 不满足（需要 2 座且公共 >=1 座）。
  EXPECT_FALSE(report.protection_satisfied);
  EXPECT_EQ(report.own_towers, 1);
  EXPECT_EQ(report.public_towers, 1);

  // 打印文本必须保留"只发事实不决策"的收尾说明（删掉它，读输出的人会把
  // "需翻转->RED" 当成视觉在下指令）。
  EXPECT_NE(report.text.find("本包不选目标、不排顺序、不发动作命令"), std::string::npos);
  EXPECT_NE(report.text.find("COMPLETE"), std::string::npos);
  // 输出不使用 emoji：只允许 ASCII 与 CJK（含全角标点、℃/°、²、≥、→ 之类）。
  for (const char * emoji : {"\xF0\x9F", "\xE2\x9C\x85", "\xE2\x9D\x8C", "\xE2\x9A\xA0"}) {
    EXPECT_EQ(report.text.find(emoji), std::string::npos) << "输出里出现了 emoji";
  }
}

// ---------------------------------------------------------------------------
// 5) 枚举编码与消息契约一致
// ---------------------------------------------------------------------------
// 防的事故：TowerState 的 C++ 声明顺序（LEANING 在 OCCUPIED_OR_INVALID 之前）与
// Tower.msg 的编码（6=OCCUPIED_OR_INVALID、7=LEANING）**不同**。用 static_cast 转换会让
// "倾斜超限"被消费者读成"塔位被占用"，行为树于是换塔位而不是报警。
TEST(DevtoolsSceneJson, EnumCodesMatchMessageContract)
{
  using common::PieceKind;
  using common::SourceLevel;
  using common::TeamColor;
  using common::TowerState;
  using common::UpFace;

  EXPECT_EQ(devtools::kind_code(PieceKind::UNKNOWN), 0);
  EXPECT_EQ(devtools::kind_code(PieceKind::HEAVY_350), 1);
  EXPECT_EQ(devtools::kind_code(PieceKind::TOP_200), 2);

  EXPECT_EQ(devtools::team_code(TeamColor::UNKNOWN), 0);
  EXPECT_EQ(devtools::team_code(TeamColor::RED), 1);
  EXPECT_EQ(devtools::team_code(TeamColor::BLUE), 2);

  EXPECT_EQ(devtools::up_face_code(UpFace::UNKNOWN), 0);
  EXPECT_EQ(devtools::up_face_code(UpFace::PURE_RED), 1);
  EXPECT_EQ(devtools::up_face_code(UpFace::PURE_BLUE), 2);
  // MIXED 必须单独占一个码位：它是开赛时 12 个塔顶的默认状态（4.1.4），
  // 合并进 UNKNOWN 就把"必须翻转"这条信息丢了。
  EXPECT_EQ(devtools::up_face_code(UpFace::MIXED), 3);

  EXPECT_EQ(devtools::tower_state_code(TowerState::UNKNOWN), 0);
  EXPECT_EQ(devtools::tower_state_code(TowerState::EMPTY), 1);
  EXPECT_EQ(devtools::tower_state_code(TowerState::FOUNDATION_PLACED), 2);
  EXPECT_EQ(devtools::tower_state_code(TowerState::STACK_READY), 3);
  EXPECT_EQ(devtools::tower_state_code(TowerState::COMPLETE), 4);
  EXPECT_EQ(devtools::tower_state_code(TowerState::WRONG_ORDER), 5);
  EXPECT_EQ(devtools::tower_state_code(TowerState::OCCUPIED_OR_INVALID), 6);
  EXPECT_EQ(devtools::tower_state_code(TowerState::LEANING), 7);

  EXPECT_EQ(devtools::source_level_code(SourceLevel::L0_ROI_3D), 0);
  EXPECT_EQ(devtools::source_level_code(SourceLevel::L1_2D_DEPTH), 1);
  EXPECT_EQ(devtools::source_level_code(SourceLevel::L2_SINGLE_3D), 2);
  EXPECT_EQ(devtools::source_level_code(SourceLevel::L3_PRIOR), 3);
}

// ---------------------------------------------------------------------------
// 6) 赛前自检必须全绿
// ---------------------------------------------------------------------------
// 防的事故：自检本身失效（永远通过）。这条用例要求它返回 0，而下面几项一旦真出问题
// （层心距写错、面级判据顺序反了、2D 后端不可用），它会返回 1 让这条用例变红。
TEST(DevtoolsCli, SelftestPasses)
{
  EXPECT_EQ(devtools::run_selftest(std::nullopt), 0);
}
