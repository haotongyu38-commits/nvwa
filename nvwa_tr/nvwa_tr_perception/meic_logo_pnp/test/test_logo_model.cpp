// 点表来源测试：大/小两种纸 logo 必须来自不同 yaml，且"拿错点表"能被发现。
#include <cstdio>
#include <fstream>
#include <string>
#include "meic_logo_pnp/logo_model.hpp"
namespace {
int failures = 0;
void expect(bool cond, const std::string & what)
{
  if (!cond) {std::fprintf(stderr, "FAIL: %s\n", what.c_str()); ++failures;}
}
}  // namespace
int main()
{
  using nvwa::logo::builtin_paperlogo_big;
  using nvwa::logo::builtin_paperlogo_small;
  using nvwa::logo::load_logo_model;
  const auto big = builtin_paperlogo_big();
  const auto small = builtin_paperlogo_small();
  expect(big.points_m.size() == 9 && small.points_m.size() == 9, "内置点表应为 9 点");
  // 跨度是"点表选错"唯一可自动发现的特征：两者必须显著不同。
  expect(big.span_m > 0.17 && big.span_m < 0.20, "大号跨度应在 0.17~0.20 m");
  expect(small.span_m > 0.085 && small.span_m < 0.100, "小号跨度应在 0.085~0.100 m");
  // 实测：大 18.25 cm / 小 9.31 cm = 1.96 倍（不是 2.2 —— 差的方向按最长点对算）。
  expect(big.span_m / small.span_m > 1.8 && big.span_m / small.span_m < 2.2,
         "大/小跨度比应约 2 倍");
  // 第 9 点应贴近原点（reference_id=8 的前提）。
  expect(std::hypot(small.points_m[8].x, small.points_m[8].y) < 0.01, "小号第 9 点应贴近原点");
  std::string error;
  const auto from_yaml_big = load_logo_model(std::string(LOGO_CONFIG_DIR) + "/paperlogo_big.yaml", error);
  expect(error.empty(), "大号 yaml 应能解析：" + error);
  expect(from_yaml_big.name == "paperlogo_big", "大号 yaml 名字");
  expect(from_yaml_big.reference_id == 8, "大号 yaml reference_id");
  expect(std::abs(from_yaml_big.span_m - big.span_m) < 1e-6, "yaml 与内置大号一致");
  const auto from_yaml_small =
    load_logo_model(std::string(LOGO_CONFIG_DIR) + "/paperlogo_small.yaml", error);
  expect(error.empty(), "小号 yaml 应能解析：" + error);
  expect(from_yaml_small.name == "paperlogo_small", "小号 yaml 名字");
  expect(std::abs(from_yaml_small.span_m - small.span_m) < 1e-6, "yaml 与内置小号一致");
  // 两份点表必须真的不同：第 7 点（id=6）大号 (-3.2,-8.3) / 小号 (-1.45,-3.7)。
  expect(std::abs(from_yaml_big.points_m[6].x + 0.032f) < 1e-6f, "大号第 7 点 x");
  expect(std::abs(from_yaml_small.points_m[6].x + 0.0145f) < 1e-6f, "小号第 7 点 x");
  const auto missing = load_logo_model("/nonexistent/logo.yaml", error);
  expect(!error.empty() && missing.name.empty(), "缺文件应报错");
  const std::string bad = "/tmp/bad_logo_model.yaml";
  {std::ofstream f(bad); f << "name: broken\npoints:\n  - {id: 0, x_cm: 1, y_cm: 1}\n";}
  error.clear();
  const auto broken = load_logo_model(bad, error);
  expect(!error.empty() && broken.name.empty(), "点数不足应报错");
  std::remove(bad.c_str());
  return failures == 0 ? 0 : 1;
}
