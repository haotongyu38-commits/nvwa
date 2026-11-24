// 任务层的领域对象：**不依赖 ROS**。
//
// 为什么先在纯 C++ 里把规则跑通
// ----------------------------
// 建塔合法性、层序、保护法则、时间预算这些判定如果和 ROS 揉在一起，就只能靠
// "起节点、连话题、喂消息"来测。那种测试又慢又脆，而它们保护的恰恰是最不能错的
// 逻辑（放错一层就是把分送给对方）。所以这一层与 nvwa_facts 一样做成
// 纯计算库：可以在没有 rclcpp 的机器上编译、单测、跑几千次。
//
// 与参考项目（nuwa_mission/domain.py）的关系
// -----------------------------------------
// 复用**语义**，不复用**实现方式**：
// * 复用：`Zone` / `ItemKind` / 层序 / `Tower.complete` 与 `complete_for(team)` 的分离；
// * 不复用：`Inventory` 那种"任务层自己创建 Item 对象并持有"的模型。实机上
//   "手上有什么"只能来自视觉与夹爪反馈，任务层凭空 new 一个 Item 就等于伪造事实。
//   所以这里只有 `CarriedCount`（计数）+ `CarriedKind`（型号），不是对象容器。
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace nvwa::mission
{
// ---------------------------------------------------------------------------
// 区域（术语见规则 V2 第 2 节）
// ---------------------------------------------------------------------------
enum class Zone {
  START,
  GROUND,
  STORAGE,
  GROUND_PUBLIC_1,
  STONE_BASE,
  RAMP,
  TRANSFER,
  L1_PRIVATE,
  L1_PUBLIC,
  L2,
  CENTRAL_BASE,
};

const char * to_string(Zone zone);

std::optional<Zone> zone_from_slot(const std::string & slot_id, const std::string & level,
                                   bool is_public);

// ---------------------------------------------------------------------------
// 用品
// ---------------------------------------------------------------------------
enum class ItemKind {
  BASE,
  MIDDLE,
  TOP,
  STONE,
};

const char * to_string(ItemKind kind);

inline constexpr std::array<ItemKind, 3> LAYER_ORDER{
  ItemKind::BASE, ItemKind::MIDDLE, ItemKind::TOP};

std::optional<ItemKind> expected_layer_kind(int layer_index);

inline constexpr int TOWER_LAYERS = 3;

// ---------------------------------------------------------------------------
// 阶段与健康（两轴分离 —— P0 §8.1 已定）
// ---------------------------------------------------------------------------
enum class MissionPhase {
  SETUP,
  ACQUIRE,
  TRANSFER,
  BUILD,
  PROTECTION_QUALIFIED,
  ACQUIRE_STONE,
  TRANSFER_STONE,
  PLACE_STONE,
  CONTINUE_BUILD,
  FINAL_SCORE,
  STOPPED,
};

const char * to_string(MissionPhase phase);

enum class HealthState {
  OK,
  ESTOP,
  TIME_UP,
  RECOVERING,
};

const char * to_string(HealthState state);

// ---------------------------------------------------------------------------
// 三值：禁止压成 bool
// ---------------------------------------------------------------------------
enum class Truth {
  TRUE,
  FALSE,
  UNKNOWN,
};

const char * to_string(Truth truth);

bool to_bool(Truth value) = delete;

// ---------------------------------------------------------------------------
// 守卫结果
// ---------------------------------------------------------------------------
class GuardDecision
{
public:
  static GuardDecision allow();
  static GuardDecision deny(std::string code, std::string detail);

  bool allowed() const { return allowed_; }
  const std::string & code() const { return code_; }
  const std::string & detail() const { return detail_; }
  explicit operator bool() const { return allowed_; }

private:
  GuardDecision(bool allowed, std::string code, std::string detail)
  : allowed_(allowed), code_(std::move(code)), detail_(std::move(detail))
  {
  }

  bool allowed_ = false;
  std::string code_;
  std::string detail_;
};

// ---------------------------------------------------------------------------
// 队伍与顶面朝向
// ---------------------------------------------------------------------------
enum class Team { RED, BLUE };

const char * to_string(Team team);

std::optional<Team> team_from_string(const std::string & text);

enum class TopFace {
  RED,
  BLUE,
  MIXED,
  UNKNOWN,
};

const char * to_string(TopFace face);

std::optional<Team> scoring_team(TopFace face);

// ---------------------------------------------------------------------------
// 塔位
// ---------------------------------------------------------------------------
struct TowerSite {
  std::string slot_id;
  Zone zone = Zone::L1_PRIVATE;
  bool is_public = false;
  int layers = 0;
  bool structurally_complete = false;
  bool alignment_verified = false;
  bool alignment_precise = false;
  TopFace top_face = TopFace::UNKNOWN;
};

bool is_team_tower(const TowerSite & site, Team team);

struct TowerLayerTeams {
  std::optional<Team> foundation;
  std::optional<Team> middle;
};
bool is_own_color_tower(const TowerSite & site, const TowerLayerTeams & teams, Team team);

// ---------------------------------------------------------------------------
// 机器人视图
// ---------------------------------------------------------------------------
enum class RobotRole { TR, BR };

const char * to_string(RobotRole role);

struct RobotView {
  RobotRole role = RobotRole::BR;
  Zone zone = Zone::START;
  int carried = 0;
  std::optional<ItemKind> carried_kind;
  bool has_entered_l1 = false;
  bool active = true;

  int max_items() const;
};

// ---------------------------------------------------------------------------
// 时间窗
// ---------------------------------------------------------------------------
struct ActionBudget {
  double timeout_s = 0.0;
  double post_check_window_s = 0.0;
  double end_reserve_s = 0.0;

  double total_s() const { return timeout_s + post_check_window_s + end_reserve_s; }
};
}  // namespace nvwa::mission
