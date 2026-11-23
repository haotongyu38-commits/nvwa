// 决策探针：把**仓库自己的判据**跑在随机场景上，输出机器可读的决策轨迹。
//
// 目的不是"教人怎么决策"，而是**考验这套代码**：
//   给定一组事实，代码应当永远不做出"证据不足却授权动作"的决定。
// 探针只调用真实实现（PlacementInput / authorize_placement / FactStamp），
// 不复制任何判据 —— 若判据改了，探针的结果会跟着变，这才叫测代码。
//
// 用法：nuwa_decision_probe [场景数]   （输出 JSON Lines，一行一个场景）
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <random>
#include <string>

#include "nvwa_facts/contracts.hpp"
#include "nvwa_br_mission_runner/fact.hpp"
#include "nvwa_br_mission_runner/placement_gate.hpp"

namespace {
const char * verdict_name(nvwa::mission::PlacementVerdict v)
{
  using V = nvwa::mission::PlacementVerdict;
  switch (v) {
    case V::PASSED: return "PASSED";
    case V::MEASURED_OUT_OF_TOLERANCE: return "MEASURED_OUT";
    case V::UNKNOWN_UNOBSERVABLE: return "UNOBSERVABLE";
    case V::UNKNOWN_STALE: return "STALE";
    case V::UNKNOWN_INSUFFICIENT_EVIDENCE: return "INSUFFICIENT";
  }
  return "?";
}
}  // namespace

namespace {
struct Spec {
  bool skew=false, expired=false, valid=false, structure=false, rule=false;
  int level=1; bool edge=false, conflict=false;
  double off=0.0, sig=0.001, tol=0.010;
};

Spec parse_spec(const std::string & line)
{
  Spec sp;
  std::string key, val;
  std::size_t i = 0;
  while (i < line.size()) {
    while (i < line.size() && (line[i] == ' ' || line[i] == ',')) { ++i; }
    const std::size_t eq = line.find('=', i);
    if (eq == std::string::npos) { break; }
    key = line.substr(i, eq - i);
    std::size_t end = line.find_first_of(" ,", eq + 1);
    if (end == std::string::npos) { end = line.size(); }
    val = line.substr(eq + 1, end - eq - 1);
    i = end;
    const double num = std::atof(val.c_str());
    if (key == "skew") { sp.skew = num != 0.0; }
    else if (key == "expired") { sp.expired = num != 0.0; }
    else if (key == "valid") { sp.valid = num != 0.0; }
    else if (key == "structure") { sp.structure = num != 0.0; }
    else if (key == "rule") { sp.rule = num != 0.0; }
    else if (key == "level") { sp.level = static_cast<int>(num); }
    else if (key == "edge") { sp.edge = num != 0.0; }
    else if (key == "conflict") { sp.conflict = num != 0.0; }
    else if (key == "off") { sp.off = num; }
    else if (key == "sig") { sp.sig = num; }
    else if (key == "tol") { sp.tol = num; }
  }
  return sp;
}

void emit(int i, const Spec & sp, const nvwa::mission::PlacementInput & in)
{
  const auto d = nvwa::mission::authorize_placement(in, /*shadow_mode=*/true);
  const bool complete = in.alignment_valid && in.structure_usable && in.rule_eligible &&
    in.source_level == nvwa::facts::SourceLevel::L0_ROI_3D &&
    in.edge_alignment_valid && !in.edge_evidence_conflict &&
    std::isfinite(in.center_uncertainty_m) && !in.clock_skew &&
    (in.now_s - in.observed_at_s <= in.max_age_s);
  const bool says_true = d.truth == nvwa::facts::TruthValue::TRUE;
  const bool violation = (says_true && !complete) || d.may_issue_motion;
  (void)sp;
  std::printf(
    "{\"i\":%d,\"complete\":%s,\"verdict\":\"%s\",\"truth\":\"%s\","
    "\"reason\":\"%s\",\"motion\":%s,\"violation\":%s}\n",
    i, complete ? "true" : "false", verdict_name(d.verdict),
    nvwa::facts::to_string(d.truth).c_str(), d.reason.c_str(),
    d.may_issue_motion ? "true" : "false", violation ? "true" : "false");
}
}  // namespace

int main(int argc, char ** argv)
{
  // stdin 模式：每行一个可注入的场景（给页面/脚本用，可复现、可定向）
  if (argc > 1 && std::string(argv[1]) == "-") {
    std::string line;
    int i = 0;
    while (std::getline(std::cin, line)) {
      if (line.empty()) { continue; }
      const Spec sp = parse_spec(line);
      nvwa::mission::PlacementInput in;
      const double now = 100.0;
      in.now_s = now;
      in.max_age_s = sp.tol > 0.0 ? 0.10 : 0.10;
      in.observed_at_s = sp.skew ? (now + 1.0) : (sp.expired ? (now - 0.5) : (now - 0.02));
      in.clock_skew = sp.skew;
      in.alignment_valid = sp.valid;
      in.structure_usable = sp.structure;
      in.rule_eligible = sp.rule;
      in.source_level = sp.level == 0 ? nvwa::facts::SourceLevel::L0_ROI_3D
                                      : nvwa::facts::SourceLevel::L1_2D_DEPTH;
      in.edge_alignment_valid = sp.edge;
      in.edge_evidence_conflict = sp.conflict;
      in.center_offset_m = sp.off;
      in.center_uncertainty_m = sp.sig;
      in.tolerance_m = sp.tol;
      emit(i++, sp, in);
    }
    return 0;
  }

  const int count = argc > 1 ? std::atoi(argv[1]) : 20;
  std::mt19937 rng(20260101U);
  std::uniform_real_distribution<double> u(0.0, 1.0);

  int violations = 0;
  for (int i = 0; i < count; ++i) {
    nvwa::mission::PlacementInput in;
    const double now = 100.0;
    // 随机场景：时刻/时钟、结构、规则、证据等级、棱线、冲突、几何、不确定度
    const bool skew = u(rng) < 0.10;
    const bool expired = u(rng) < 0.20;
    in.observed_at_s = skew ? (now + 1.0) : (expired ? (now - 0.5) : (now - 0.02));
    in.now_s = now;
    in.max_age_s = 0.10;
    in.clock_skew = skew;
    in.alignment_valid = u(rng) < 0.80;
    in.structure_usable = u(rng) < 0.85;
    in.rule_eligible = u(rng) < 0.90;
    in.source_level = (u(rng) < 0.60)
      ? nvwa::facts::SourceLevel::L0_ROI_3D
      : nvwa::facts::SourceLevel::L1_2D_DEPTH;
    in.edge_alignment_valid = u(rng) < 0.75;
    in.edge_evidence_conflict = u(rng) < 0.10;
    in.center_offset_m = u(rng) * 0.020;
    in.center_uncertainty_m = (u(rng) < 0.10) ? std::nan("") : (0.0005 + u(rng) * 0.004);
    in.tolerance_m = 0.010;

    const auto d = nvwa::mission::authorize_placement(in, /*shadow_mode=*/true);

    // 不变量：没有完整证据时**绝不能**给出 TRUE 或授权动作。
    const bool complete = in.alignment_valid && in.structure_usable && in.rule_eligible &&
      in.source_level == nvwa::facts::SourceLevel::L0_ROI_3D &&
      in.edge_alignment_valid && !in.edge_evidence_conflict &&
      std::isfinite(in.center_uncertainty_m) && !in.clock_skew &&
      (in.now_s - in.observed_at_s <= in.max_age_s);
    const bool says_true = d.truth == nvwa::facts::TruthValue::TRUE;
    const bool violation = (says_true && !complete) || d.may_issue_motion;
    if (violation) {
      ++violations;
    }

    std::printf(
      "{\"i\":%d,\"skew\":%s,\"expired\":%s,\"complete\":%s,\"verdict\":\"%s\","
      "\"truth\":\"%s\",\"reason\":\"%s\",\"motion\":%s,\"violation\":%s}\n",
      i, skew ? "true" : "false", expired ? "true" : "false", complete ? "true" : "false",
      verdict_name(d.verdict),
      nvwa::facts::to_string(d.truth).c_str(), d.reason.c_str(),
      d.may_issue_motion ? "true" : "false", violation ? "true" : "false");
  }
  std::fprintf(stderr, "scenarios=%d violations=%d\n", count, violations);
  return violations == 0 ? 0 : 1;
}
