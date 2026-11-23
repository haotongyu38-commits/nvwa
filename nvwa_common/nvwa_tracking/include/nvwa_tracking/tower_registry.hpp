// 塔身份注册表：三种身份，一个站点，谁也不许冒用谁。
//
// 为什么必须有这个表
// ------------------
// 现场最容易出的事故是"用哪个坐标系的塔位姿"没人说得清：
//   * `tower_site_03` 是**规则/场地**给的固定塔位（静态，不随观测变）；
//   * `tower_03_reference` 是"这座塔已经完成"时的快照（正常情况不该变）；
//   * `tower_03_observed` 是当前观测（每帧都可能变）。
// 三者混用一个名字，下游就会把"塔动了"（观测变化）当成"塔位改了"（场地变化），
// 于是行为树开始重排建塔顺序 —— 这是本项目明确要防的一类缺陷。
//
// 本模块只做三件事：
//   1. 按站点号生成/校验三套名字，并提供反查（名字 -> 身份），防止冒用；
//   2. 维护"当前观测"与"完成态参考"两份数据，参考只在显式冻结/清除时变；
//   3. 审计时间戳纪律：观测时间戳必须单调前进，连续相同即判定为"冻结时间戳"。
//
// 它**不做**：判断塔是否真的变了（那是 `nvwa_br_world/tower_change_detector` 的事，
// 必须分别在结构/位置/塔顶朝向三项上验证），也不做 ROS 适配。
#pragma once

#include <array>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace nvwa::tracking
{
/// 三身份。枚举顺序即"稳定性顺序"：场地 < 参考 < 观测（越靠后越容易变）。
enum class TowerIdentity
{
  kSite = 0,       // tower_site_NN     静态塔位
  kReference = 1,  // tower_NN_reference 完成态快照
  kObserved = 2,   // tower_NN_observed  当前观测
};

const char * to_string(TowerIdentity identity);

/// 名字解析结果：从坐标系名反查"这是哪个站点的哪种身份"。
struct FrameNameInfo
{
  int site_id = -1;
  TowerIdentity identity = TowerIdentity::kSite;
};

/// 站点的三套名字。构造后不再改变。
struct FrameNameSet
{
  int site_id = -1;
  std::string site;
  std::string reference;
  std::string observed;
};

/// 位姿：只用数组，不引 Eigen / ROS，保证本包能在没有 ROS 的机器上编译。
struct Pose3d
{
  std::array<double, 3> translation_m{{0.0, 0.0, 0.0}};
  std::array<double, 4> rotation_xyzw{{0.0, 0.0, 0.0, 1.0}};
  double yaw_rad = std::numeric_limits<double>::quiet_NaN();
};

/// 一条塔观测。`valid=false` 时其余字段无意义（等价于 UNKNOWN，不是"零位姿"）。
struct TowerObservation
{
  bool valid = false;
  Pose3d pose;
  double observed_at_s = std::numeric_limits<double>::quiet_NaN();
  double confidence = 0.0;
  int source_level = 0;  // 0=L0_ROI_3D 1=L1_2D_DEPTH 2=L2_SINGLE_3D 3=L3_PRIOR
  int n_layers = 0;      // 0 表示"层数未知"
  std::string color_order;  // 自下而上，例如 "RB"
  std::string top_face;     // "R" / "B" / "MIXED_RED_POS_X" / ""（未知）
};

/// 一个站点的完整记录。
struct TowerRecord
{
  FrameNameSet names;
  TowerObservation observed;
  TowerObservation reference;
  bool has_reference = false;
  double reference_frozen_at_s = std::numeric_limits<double>::quiet_NaN();
};

/// 审计发现。`code` 是稳定的机器可读标识，便于事件/日志/测试断言。
struct AuditFinding
{
  std::string code;    // FROZEN_TIMESTAMP / REFERENCE_REWRITTEN / ...
  int site_id = -1;
  std::string detail;
};

class TowerRegistry
{
public:
  /// `max_site_id` 决定合法站点号上界（默认 99，与 `tower_%02d` 命名宽度一致）。
  explicit TowerRegistry(int max_site_id = 99);

  /// 登记站点并生成三套名字。重复登记返回 false（幂等，不覆盖已有名字）。
  bool register_site(int site_id);

  bool is_registered(int site_id) const;
  std::optional<TowerRecord> find(int site_id) const;
  std::vector<TowerRecord> snapshot() const;

  /// 名字反查：返回该坐标系属于哪个站点的哪种身份；不认识的名字返回 nullopt。
  std::optional<FrameNameInfo> parse_frame_name(const std::string & frame_name) const;

  /// 更新当前观测。
  ///
  /// 拒绝条件（返回 false，且不改变任何状态）：
  ///   * 站点未登记；
  ///   * 时间戳非有限；
  ///   * 时间戳**不大于**上一次（倒灌/冻结）；
  ///   * `valid=true` 但 confidence 不在 [0,1]。
  /// 注意：`valid=false` 的观测是合法输入（UNKNOWN 是一等输出），只要时间戳前进就接受。
  bool update_observed(int site_id, const TowerObservation & observation);

  /// 用**当前有效观测**冻结成"完成态参考"。当前观测无效时拒绝冻结。
  bool freeze_reference(int site_id);

  /// 显式清除参考（例如塔被拆了之后重新开始）。
  bool clear_reference(int site_id);

  /// 审计：返回所有违反纪律的项（时间戳冻结、参考被改写、名字冲突等）。
  std::vector<AuditFinding> audit() const;

  int site_count() const { return static_cast<int>(records_.size()); }

  /// 连续多少次相同时间戳判定为"冻结"。默认 3 次（两帧抖动不算冻结）。
  int frozen_streak_threshold = 3;

private:
  static FrameNameSet make_names(int site_id);

  int max_site_id_;
  std::map<int, TowerRecord> records_;
  std::map<int, int> same_stamp_streak_;      // site -> 连续相同时间戳次数
  std::map<int, double> last_stamp_s_;
  std::map<int, double> reference_signature_;  // site -> 冻结时的观测时间戳（检测改写）
  std::map<std::string, FrameNameInfo> name_index_;
};
}  // namespace nvwa::tracking
