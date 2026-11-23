#include "nvwa_br_perception_core/budget.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <sstream>

#include "nvwa_facts/rules.hpp"

namespace nvwa::perception
{
  namespace
  {
    std::string format_fixed(double value, int decimals)
    {
      char buffer[64];
      std::snprintf(buffer, sizeof(buffer), "%.*f", decimals, value);
      return std::string(buffer);
    }

    std::size_t display_width(const std::string &text)
    {
      std::size_t width = 0;
      std::size_t index = 0;
      while (index < text.size())
      {
        const unsigned char lead = static_cast<unsigned char>(text[index]);
        std::uint32_t code_point = lead;
        std::size_t length = 1;
        if ((lead & 0xE0U) == 0xC0U)
        {
          length = 2;
          code_point = lead & 0x1FU;
        }
        else if ((lead & 0xF0U) == 0xE0U)
        {
          length = 3;
          code_point = lead & 0x0FU;
        }
        else if ((lead & 0xF8U) == 0xF0U)
        {
          length = 4;
          code_point = lead & 0x07U;
        }
        for (std::size_t offset = 1; offset < length && index + offset < text.size(); ++offset)
        {
          code_point = (code_point << 6) | (static_cast<unsigned char>(text[index + offset]) & 0x3FU);
        }
        // CJK 部首块（U+2E80）之后基本都是全角字符：汉字、假名、全角标点、中文括号。
        width += code_point >= 0x2E80U ? 2U : 1U;
        index += length;
      }
      return width;
    }

    std::string pad_right(const std::string &text, std::size_t column_width)
    {
      const std::size_t width = display_width(text);
      std::string padded = text;
      if (width < column_width)
      {
        padded.append(column_width - width, ' ');
      }
      return padded;
    }

    std::string upper_ascii(const std::string &text)
    {
      std::string result = text;
      for (char &character : result)
      {
        if (character >= 'a' && character <= 'z')
        {
          character = static_cast<char>(character - 'a' + 'A');
        }
      }
      return result;
    }

  } // namespace

  // ---------------------------------------------------------------------------
  // Leg
  // ---------------------------------------------------------------------------
  const std::string &Leg::clause() const
  {
    return note;
  }

  // ---------------------------------------------------------------------------
  // TowerCycle
  // ---------------------------------------------------------------------------
  double TowerCycle::total_s() const
  {
    double total = 0.0;
    for (const Leg &leg : legs)
    {
      total += leg.seconds;
    }
    return total;
  }

  double TowerCycle::scalable_s() const
  {
    double total = 0.0;
    for (const Leg &leg : legs)
    {
      if (leg.scalable)
      {
        total += leg.seconds;
      }
    }
    return total;
  }

  double TowerCycle::fixed_s() const
  {
    return total_s() - scalable_s();
  }

  double TowerCycle::scaled(double factor) const
  {
    return fixed_s() + scalable_s() * factor;
  }

  std::string TowerCycle::table() const
  {
    std::ostringstream stream;
    stream << "  塔位 " << level << " 单塔节拍（合计 " << format_fixed(total_s(), 1) << "s）\n";
    stream << "  " << std::string(62, '-') << "\n";
    for (const Leg &leg : legs)
    {
      const std::string flag = leg.scalable ? "可优化" : "刚性  ";
      stream << "  " << pad_right(leg.name, 26) << pad_right(format_fixed(leg.seconds, 1), 6) << "s  "
             << flag << "  " << leg.note << "\n";
    }
    stream << "  " << pad_right("可优化段合计", 26) << pad_right(format_fixed(scalable_s(), 1), 6)
           << "s\n";
    stream << "  " << pad_right("刚性段合计", 26) << pad_right(format_fixed(fixed_s(), 1), 6) << "s";
    return stream.str();
  }

  // ---------------------------------------------------------------------------
  // Scenario
  // ---------------------------------------------------------------------------
  double Scenario::slack_s() const
  {
    return budget_s - total_s;
  }

  bool Scenario::feasible() const
  {
    return legal && total_s <= budget_s;
  }

  // ---------------------------------------------------------------------------
  // BudgetPlanner
  // ---------------------------------------------------------------------------
  BudgetPlanner::BudgetPlanner(const common::config::BudgetConfig &config)
      : config_(config), match_s_(common::rules::MATCH.duration_s)
  {
  }

  const common::config::BudgetConfig &BudgetPlanner::config() const
  {
    return config_;
  }

  double BudgetPlanner::match_s() const
  {
    return match_s_;
  }

  Leg BudgetPlanner::travel_to_transfer() const
  {
    Leg leg;
    leg.name = "回传递区";
    leg.seconds = config_.move_to_transfer_m / std::max(config_.speed_ground_mps, 1e-6);
    leg.scalable = false;
    leg.note = "距离/平地速度（3.4.5 交接点）";
    return leg;
  }

  Leg BudgetPlanner::travel_to_build() const
  {
    Leg leg;
    leg.name = "去建塔处";
    leg.seconds = config_.move_to_build_m / std::max(config_.speed_ground_mps, 1e-6);
    leg.scalable = false;
    leg.note = "距离/平地速度";
    return leg;
  }

  std::vector<Leg> BudgetPlanner::climb(const std::string &level) const
  {
    if (upper_ascii(level) != "L2")
    {
      // L1 建塔处没有台阶：上下通行时间不存在，返回空而不是给一个"大概 0"的值。
      return {};
    }
    const double stair = common::rules::FIELD.stair_tread_m / std::max(config_.speed_stair_mps, 1e-6);
    Leg up;
    up.name = "上 L2 阶梯";
    up.seconds = stair;
    up.scalable = false;
    up.note = "术语 17：300/150 一级";
    Leg down;
    down.name = "下 L2 阶梯";
    down.seconds = stair;
    down.scalable = false;
    down.note = "术语 17：回传递区取下一件";
    return {up, down};
  }

  TowerCycle BudgetPlanner::tower_cycle(const std::string &level, bool first_tower) const
  {
    TowerCycle cycle;
    cycle.level = upper_ascii(level);

    std::vector<Leg> legs = climb(level);
    if (first_tower)
    {
      Leg ramp;
      ramp.name = "开赛上坡道";
      ramp.seconds = common::rules::FIELD.ramp_length_m / std::max(config_.speed_ramp_mps, 1e-6);
      ramp.scalable = false;
      ramp.note = "术语 16：3500 mm 坡道（空手进入）";
      legs.push_back(ramp);
    }

    // ---- 趟 A：2 件 350 ----
    Leg first_transfer;
    first_transfer.name = "首趟到传递区";
    first_transfer.seconds = config_.move_to_transfer_m / std::max(config_.speed_ground_mps, 1e-6);
    first_transfer.scalable = false;
    first_transfer.note = "3.4.5";
    legs.push_back(first_transfer);

    Leg pick_two;
    pick_two.name = "取 2 件（含对位）";
    pick_two.seconds = 2.0 * config_.pick_s;
    pick_two.scalable = true;
    pick_two.note = "3.4.4 额度 2 件";
    legs.push_back(pick_two);

    legs.push_back(travel_to_build());

    Leg stack;
    stack.name = "叠 2 层";
    stack.seconds = 2.0 * config_.place_layer_s;
    stack.scalable = true;
    stack.note = "3.5.2 塔基->中段";
    legs.push_back(stack);

    Leg verify_layers;
    verify_layers.name = "逐层验证 ×2";
    verify_layers.seconds = 2.0 * config_.verify_layer_s;
    verify_layers.scalable = true;
    verify_layers.note = "I5：Δz=350±10mm";
    legs.push_back(verify_layers);

    // ---- 趟 B：1 件 200 ----
    legs.push_back(travel_to_transfer());

    Leg pick_top;
    pick_top.name = "取塔顶 + 翻转";
    pick_top.seconds = config_.pick_s + config_.flip_s;
    pick_top.scalable = true;
    pick_top.note = "4.1.4 开赛侧面向上；3.5.8 允许翻转";
    legs.push_back(pick_top);

    legs.push_back(travel_to_build());

    Leg place_top;
    place_top.name = "放顶层";
    place_top.seconds = config_.place_layer_s;
    place_top.scalable = true;
    place_top.note = "3.5.2 塔顶";
    legs.push_back(place_top);

    Leg verify_tower;
    verify_tower.name = "全塔校验";
    verify_tower.seconds = config_.verify_tower_s;
    verify_tower.scalable = true;
    verify_tower.note = "3.5.1/3.5.2/8.1.6b";
    legs.push_back(verify_tower);

    cycle.legs = legs;
    return cycle;
  }

  std::vector<Leg> BudgetPlanner::stone_legs() const
  {
    std::vector<Leg> legs;

    Leg to_transfer;
    to_transfer.name = "去传递区取石";
    to_transfer.seconds = config_.move_to_transfer_m / std::max(config_.speed_ground_mps, 1e-6);
    to_transfer.scalable = false;
    to_transfer.note = "3.6.3";
    legs.push_back(to_transfer);

    Leg pick;
    pick.name = "取球（球面夹持）";
    pick.seconds = config_.stone_pick_s;
    pick.scalable = true;
    pick.note = "术语 14：Ø200 球";
    legs.push_back(pick);

    Leg climb_to_pedestal;
    climb_to_pedestal.name = "上 L2 + 到中央基座";
    climb_to_pedestal.seconds =
        config_.move_to_build_m / std::max(config_.speed_ground_mps, 1e-6) +
        common::rules::FIELD.stair_tread_m / std::max(config_.speed_stair_mps, 1e-6);
    climb_to_pedestal.scalable = false;
    climb_to_pedestal.note = "术语 17 阶梯 + 术语 20";
    legs.push_back(climb_to_pedestal);

    Leg align;
    align.name = "对孔 + 下降 + 静止确认";
    align.seconds = config_.stone_align_s;
    align.scalable = true;
    align.note = "座孔 Ø180/深 100，须 ≤15 mm 并静止 300 ms";
    legs.push_back(align);

    return legs;
  }

  Scenario BudgetPlanner::scenario(
      const std::string &name, const std::vector<std::string> &towers, bool with_stone, bool legal,
      const std::string &note) const
  {
    double total = 0.0;
    for (std::size_t index = 0; index < towers.size(); ++index)
    {
      total += tower_cycle(towers[index], index == 0).total_s();
    }
    if (with_stone)
    {
      for (const Leg &leg : stone_legs())
      {
        total += leg.seconds;
      }
    }
    Scenario result;
    result.name = name;
    for (const std::string &level : towers)
    {
      result.towers.push_back(upper_ascii(level));
    }
    result.with_stone = with_stone;
    result.total_s = total;
    result.budget_s = match_s_;
    result.legal = legal;
    result.note = note;
    return result;
  }

  std::vector<Scenario> BudgetPlanner::scenarios() const
  {
    return {
        scenario("1 塔（L1）", {"L1"}, false),
        // 「1 塔 + 石」保留在表里是为了防回退：3.6.1 的保护法则是**资格**而不是加分项，
        // 少于 2 座本队全塔时取五色石在规则上不成立。
        scenario(
            "1 塔 + 石", {"L1"}, true, false,
            "违反 3.6.1：保护法则要求 ≥2 座本队全塔且 ≥1 座在公共建塔处"),
        scenario("2 塔（L1+L1公共）", {"L1", "L1"}, false, true, "可满足 3.6.1 的保护法则"),
        scenario("2 塔 + 石", {"L1", "L1"}, true, true, "**唯一能拿 250 分的合法组合**"),
        scenario("2 塔（L2+L2）", {"L2", "L2"}, true, true, "L2 每层分更高，但多两次阶梯"),
        scenario("3 塔 + 石", {"L1", "L1", "L1"}, true, true),
    };
  }

  double BudgetPlanner::required_scale(
      const std::vector<std::string> &towers, bool with_stone) const
  {
    double fixed = 0.0;
    double scalable = 0.0;
    for (std::size_t index = 0; index < towers.size(); ++index)
    {
      const TowerCycle cycle = tower_cycle(towers[index], index == 0);
      fixed += cycle.fixed_s();
      scalable += cycle.scalable_s();
    }
    if (with_stone)
    {
      for (const Leg &leg : stone_legs())
      {
        if (leg.scalable)
        {
          scalable += leg.seconds;
        }
        else
        {
          fixed += leg.seconds;
        }
      }
    }
    if (scalable <= 1e-9)
    {
      return std::numeric_limits<double>::infinity();
    }
    return (match_s_ - fixed) / scalable;
  }

  std::string BudgetPlanner::report() const
  {
    const std::string rule = std::string(68, '=');
    std::ostringstream stream;
    stream << rule << "\n";
    stream << "  180 s 节拍账（V3 规则）\n";
    stream << rule << "\n";
    stream << "  比赛时长：" << format_fixed(match_s_, 0) << " s（3.1.2）；开赛前 setup "
           << format_fixed(common::rules::MATCH.setup_s, 0)
           << " s 可做全场景初始化观测\n";
    stream << "  刚性约束：BR 携带上限 " << common::rules::ROBOT.br_max_items
           << " 件（3.4.4）-> 三层塔必须两趟\n";
    stream << "  资格约束：保护法则 ≥" << common::rules::PROTECTION.towers_required
           << " 座本队全塔、≥" << common::rules::PROTECTION.public_required
           << " 座在公共建塔处（3.6.1）-> 五色石的前置条件\n";
    stream << "\n【单塔节拍】\n";
    stream << tower_cycle("L1", true).table() << "\n";
    stream << "\n【情景对比】\n";
    stream << "  " << pad_right("情景", 22) << pad_right("用时", 9) << pad_right("余量", 9)
           << "  判定\n";
    stream << "  " << std::string(62, '-') << "\n";

    std::vector<Scenario> ordered = scenarios();
    std::stable_sort(ordered.begin(), ordered.end(), [](const Scenario &left, const Scenario &right)
                     { return left.total_s < right.total_s; });
    for (const Scenario &item : ordered)
    {
      std::string verdict = "可行";
      if (!item.feasible())
      {
        verdict = item.legal ? "**超时**" : "违规";
      }
      stream << "  " << pad_right(item.name, 22) << pad_right(format_fixed(item.total_s, 1) + "s", 9)
             << pad_right(format_fixed(item.slack_s(), 1) + "s", 9) << "  " << verdict << "\n";
    }

    stream << "\n【要达标必须多快】\n";
    struct Target
    {
      std::string name;
      std::vector<std::string> towers;
      bool stone;
    };
    const std::array<Target, 3> targets{{{"2 塔 + 石（推荐目标）", {"L1", "L1"}, true},
                                         {"2 塔", {"L1", "L1"}, false},
                                         {"3 塔 + 石", {"L1", "L1", "L1"}, true}}};
    for (const Target &target : targets)
    {
      const double factor = required_scale(target.towers, target.stone);
      std::string verdict;
      if (factor >= 1.0)
      {
        verdict = "有余量（可缩放段可以慢到 " + format_fixed(factor, 2) + "×）";
      }
      else
      {
        verdict = "**必须压缩到 " + format_fixed(factor, 2) + "×**（即抓取/放置整体快 " +
                  format_fixed(1.0 / factor, 2) + " 倍）";
      }
      stream << "  " << pad_right(target.name, 24) << verdict << "\n";
    }

    stream << "\n【结论】\n";
    stream << "  1. 五色石（250 分，8.1.5）单笔最高，但必须等保护法则（3.6.1）成立 -> 不能先做石头。\n";
    stream << "  2. 因此 180 s 的实际目标不是'建最多的塔'，而是'用最短时间凑出 2 座本队全塔'。\n";
    stream << "  3. 视觉侧对节拍的贡献只有 2–3%：单次测量约 0.5 s，单塔 6–8 次 -> 约 3–4 s。\n";
    stream << "     所以**视觉的 KPI 是'一次成功'而不是'更高帧率'**：一次重摆 9 s、\n";
    stream << "     一次强制重试罚 15 s（5.3.3），都比优化测量速度值钱得多。\n";
    stream << "  4. 上表所有参数须真机实测替换后，本报告才可用于策略决策。";
    return stream.str();
  }
} // namespace nvwa::perception
