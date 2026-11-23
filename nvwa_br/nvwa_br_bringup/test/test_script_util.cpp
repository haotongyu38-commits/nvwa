// 工具层的纯逻辑单测：按键解析、判据措辞、YAML 片段落盘、参数解析。
//
// 这些用例防的都是**现场会重复发生**的低级错误：
// * 把 q 认成别的键 -> 采集停不下来，只能 kill -9（终端还会留在 raw 模式）；
// * `.suggest.yaml` 的命名规则漂移 -> 现场按文档找不到建议文件，然后手抄数字；
// * `--pattern` 把内角点数当成方格数 -> 标定出来 RMS 正常但内参错 1 格；
// * 参数解析静默接受 "12abc" -> 阈值实际是 12，而人以为是别的数。
#include <gtest/gtest.h>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include <yaml-cpp/yaml.h>

#include "nvwa_br_bringup/args.hpp"
#include "nvwa_br_bringup/script_util.hpp"

namespace
{
using nvwa::bringup::ArgParser;
using nvwa::bringup::KeyCommand;
using nvwa::bringup::key_command;

std::string read_file(const std::filesystem::path & path)
{
  std::ifstream stream(path.string());
  std::ostringstream buffer;
  buffer << stream.rdbuf();
  return buffer.str();
}

std::filesystem::path make_temp_dir(const std::string & tag)
{
  const std::filesystem::path dir =
    std::filesystem::temp_directory_path() / ("meic_bringup_test_" + tag);
  std::error_code code;
  std::filesystem::remove_all(dir, code);
  std::filesystem::create_directories(dir, code);
  return dir;
}
}  // namespace

// ---------------------------------------------------------------------------
// 按键解析
// ---------------------------------------------------------------------------
TEST(KeyCommand, MapsDocumentedKeys)
{
  // 键位表就是现场文档里的那一行：r=红 b=蓝 m=混合 g=背景 s=采集 q=结束。
  EXPECT_EQ(key_command('q'), KeyCommand::QUIT);
  EXPECT_EQ(key_command('s'), KeyCommand::CAPTURE);
  EXPECT_EQ(key_command('r'), KeyCommand::RED);
  EXPECT_EQ(key_command('b'), KeyCommand::BLUE);
  EXPECT_EQ(key_command('g'), KeyCommand::BACKGROUND);
  EXPECT_EQ(key_command('m'), KeyCommand::MIXED);
}

TEST(KeyCommand, SpaceAndReturnAlsoCapture)
{
  // raw 模式下 Enter 得到的是 '\n'；只认空格会让现场觉得"按了没反应"。
  EXPECT_EQ(key_command(' '), KeyCommand::CAPTURE);
  EXPECT_EQ(key_command('\n'), KeyCommand::CAPTURE);
  EXPECT_EQ(key_command('\r'), KeyCommand::CAPTURE);
}

TEST(KeyCommand, IsCaseInsensitive)
{
  // Shift 是否按下不该改变语义（CapsLock 忘了关也不该让工具失灵）。
  EXPECT_EQ(key_command('Q'), KeyCommand::QUIT);
  EXPECT_EQ(key_command('R'), KeyCommand::RED);
  EXPECT_EQ(key_command('M'), KeyCommand::MIXED);
}

TEST(KeyCommand, NoKeyAndUnknownKeysAreInert)
{
  EXPECT_EQ(key_command(std::nullopt), KeyCommand::NONE);
  EXPECT_EQ(key_command('z'), KeyCommand::UNKNOWN);
  EXPECT_EQ(key_command('\x1b'), KeyCommand::UNKNOWN);  // 方向键的第一个字节
}

// ---------------------------------------------------------------------------
// 判据措辞与小数字格式
// ---------------------------------------------------------------------------
TEST(Verdict, PrefixesOkAndFail)
{
  EXPECT_EQ(
    nvwa::bringup::verdict(true, "可以生产", "不该出现"), "[OK] 可以生产");
  EXPECT_EQ(
    nvwa::bringup::verdict(false, "不该出现", "重采"), "[FAIL] 重采");
}

TEST(NumberFormat, MatchesPythonFixedPoint)
{
  // 现场日志里的数字格式必须与 Python 版一致，否则同样的数在两份日志里对不上。
  EXPECT_EQ(nvwa::bringup::fixed(0.5, 3), "0.500");
  EXPECT_EQ(nvwa::bringup::fixed(447.0, 2), "447.00");
  EXPECT_EQ(nvwa::bringup::signed_fixed(0.22, 4), "+0.2200");
  EXPECT_EQ(nvwa::bringup::signed_fixed(-1.5, 1), "-1.5");
}

// ---------------------------------------------------------------------------
// 建议文件命名
// ---------------------------------------------------------------------------
TEST(SuggestPath, DirectoryGetsSuffixAppended)
{
  // 与 Python 的 Path(".../config").with_suffix(".suggest.yaml") 一致：
  // 目录没有后缀，于是直接在名字后面追加。
  const std::filesystem::path target("/x/src/action/config");
  EXPECT_EQ(
    nvwa::bringup::suggest_path(target).string(), "/x/src/action/config.suggest.yaml");
}

TEST(SuggestPath, FileReplacesItsSuffix)
{
  const std::filesystem::path target("/x/config/vision.yaml");
  EXPECT_EQ(
    nvwa::bringup::suggest_path(target).string(),
    "/x/config/vision.suggest.yaml");
}

TEST(YamlFragmentOutput, WritesSuggestionWithHeaderAndBody)
{
  const std::filesystem::path dir = make_temp_dir("fragment");
  const std::string fragment = "  chromaticity:\n    red:  {r_min: 0.4}\n";
  nvwa::bringup::yaml_fragment_output(fragment, dir / "config", "calib_color");

  const std::filesystem::path suggestion = nvwa::bringup::suggest_path(dir / "config");
  ASSERT_TRUE(std::filesystem::exists(suggestion));
  const std::string text = read_file(suggestion);
  // 头部三行是"给人看的约束"：来源 + 合并后必须重跑哪些检查。
  EXPECT_NE(text.find("标定建议值"), std::string::npos);
  EXPECT_NE(text.find("calib_color"), std::string::npos);
  EXPECT_NE(text.find("selftest"), std::string::npos);
  // 正文必须原样保留（可以直接粘进 vision.yaml）。
  EXPECT_NE(text.find(fragment), std::string::npos);
}

TEST(SaveYaml, RoundTripsFieldsInInsertionOrder)
{
  const std::filesystem::path dir = make_temp_dir("save_yaml");
  YAML::Node node;
  node["frames"] = 3;
  node["note"] = "L1 传递区";
  node["sync_tolerance_s"] = 0.06;
  std::string error;
  ASSERT_TRUE(nvwa::bringup::save_yaml(dir / "meta.yaml", node, error)) << error;

  const YAML::Node loaded = YAML::LoadFile((dir / "meta.yaml").string());
  ASSERT_TRUE(loaded.IsMap());
  EXPECT_EQ(loaded["frames"].as<int>(), 3);
  EXPECT_EQ(loaded["note"].as<std::string>(), "L1 传递区");
  // 6 位小数精度：默认精度会把 0.06 打成 0.059999999999999998。
  EXPECT_NEAR(loaded["sync_tolerance_s"].as<double>(), 0.06, 1e-9);
  // 字段顺序必须保持插入顺序（人肉 diff 两份 meta.yaml 时不用重新找位置）。
  std::vector<std::string> keys;
  for (const auto & entry : loaded) {
    keys.push_back(entry.first.as<std::string>());
  }
  ASSERT_EQ(keys.size(), 3U);
  EXPECT_EQ(keys[0], "frames");
  EXPECT_EQ(keys[1], "note");
  EXPECT_EQ(keys[2], "sync_tolerance_s");
}

// ---------------------------------------------------------------------------
// 文本参数解析
// ---------------------------------------------------------------------------
TEST(ParsePattern, AcceptsInnerCornerCounts)
{
  const auto pattern = nvwa::bringup::parse_pattern("8x5");
  ASSERT_TRUE(pattern.has_value());
  EXPECT_EQ(pattern->first, 8);
  EXPECT_EQ(pattern->second, 5);
  // 大写 X 也要认（现场手抄参数很常见）。
  const auto upper = nvwa::bringup::parse_pattern("8X5");
  ASSERT_TRUE(upper.has_value());
  EXPECT_EQ(upper->first, 8);
}

TEST(ParsePattern, RejectsGarbageAndDegenerateBoards)
{
  // "8" 表示给了方格数却没给行列 —— 这正是"内角点数 vs 方格数"混淆的入口。
  EXPECT_FALSE(nvwa::bringup::parse_pattern("8").has_value());
  EXPECT_FALSE(nvwa::bringup::parse_pattern("axb").has_value());
  EXPECT_FALSE(nvwa::bringup::parse_pattern("-8x5").has_value());
  // 单行/单列棋盘没有任何几何约束力。
  EXPECT_FALSE(nvwa::bringup::parse_pattern("1x5").has_value());
  EXPECT_FALSE(nvwa::bringup::parse_pattern("8x0").has_value());
}

TEST(ParseRoi, RequiresFourPositiveSizes)
{
  const auto roi = nvwa::bringup::parse_roi("200,150,300,300");
  ASSERT_TRUE(roi.has_value());
  EXPECT_EQ((*roi)[0], 200);
  EXPECT_EQ((*roi)[3], 300);
  EXPECT_FALSE(nvwa::bringup::parse_roi("1,2,3").has_value());
  EXPECT_FALSE(nvwa::bringup::parse_roi("1,2,0,3").has_value());
  EXPECT_FALSE(nvwa::bringup::parse_roi("1,2,3,x").has_value());
}

TEST(ToNumber, RejectsTrailingGarbage)
{
  int integer = 0;
  EXPECT_TRUE(nvwa::bringup::to_int("14", integer));
  EXPECT_EQ(integer, 14);
  // std::stoi 会接受 "12abc"，这里必须拒绝：静默取前缀会让阈值与人的预期不一致。
  EXPECT_FALSE(nvwa::bringup::to_int("12abc", integer));
  EXPECT_FALSE(nvwa::bringup::to_int("", integer));

  double value = 0.0;
  EXPECT_TRUE(nvwa::bringup::to_double("0.025", value));
  EXPECT_NEAR(value, 0.025, 1e-12);
  EXPECT_FALSE(nvwa::bringup::to_double("1.0abc", value));
  // nan/inf 在几何计算里是纯粹的陷阱，命令行不接受。
  EXPECT_FALSE(nvwa::bringup::to_double("nan", value));
}

// ---------------------------------------------------------------------------
// 参数解析器
// ---------------------------------------------------------------------------
namespace
{
ArgParser make_parser()
{
  ArgParser parser("ros2 run nvwa_br_bringup calib_color", "色度阈值标定");
  parser.add_repeat("red", "红色纯色面的图片");
  parser.add_flag("live", "从相机实时采样");
  parser.add_option("roi", "采样窗 x,y,w,h", "200,150,300,300");
  return parser;
}

int parse_argv(ArgParser & parser, std::vector<std::string> arguments, std::string & error)
{
  std::vector<char *> argv;
  argv.push_back(const_cast<char *>("calib_color"));
  for (std::string & argument : arguments) {
    argv.push_back(const_cast<char *>(argument.c_str()));
  }
  return static_cast<int>(parser.parse(static_cast<int>(argv.size()), argv.data(), error));
}
}  // namespace

TEST(ArgParser, ParsesOptionsFlagsAndRepeats)
{
  ArgParser parser = make_parser();
  std::string error;
  ASSERT_EQ(
    parse_argv(parser, {"--red", "a.png", "--red=b.png", "--live", "--roi", "10,20,30,40"}, error),
    static_cast<int>(ArgParser::Result::OK)) << error;
  const std::vector<std::string> & red = parser.values("red");
  ASSERT_EQ(red.size(), 2U);
  EXPECT_EQ(red[0], "a.png");
  EXPECT_EQ(red[1], "b.png");  // 顺序必须保持，否则日志里看不出采了哪些图
  EXPECT_TRUE(parser.flag("live"));
  EXPECT_EQ(parser.get("roi"), "10,20,30,40");
}

TEST(ArgParser, DefaultsSurviveWhenOptionAbsent)
{
  ArgParser parser = make_parser();
  std::string error;
  ASSERT_EQ(
    parse_argv(parser, {}, error), static_cast<int>(ArgParser::Result::OK)) << error;
  EXPECT_FALSE(parser.flag("live"));
  EXPECT_EQ(parser.get("roi"), "200,150,300,300");
  EXPECT_TRUE(parser.values("red").empty());
}

TEST(ArgParser, HelpAndUnknownOptions)
{
  ArgParser parser = make_parser();
  std::string error;
  EXPECT_EQ(
    parse_argv(parser, {"--help"}, error), static_cast<int>(ArgParser::Result::HELP));
  EXPECT_EQ(
    parse_argv(parser, {"-h"}, error), static_cast<int>(ArgParser::Result::HELP));

  // 未知参数必须报错并给出选项名，不能静默忽略（静默忽略会让人以为参数生效了）。
  EXPECT_EQ(
    parse_argv(parser, {"--reed", "a.png"}, error),
    static_cast<int>(ArgParser::Result::ERROR));
  EXPECT_NE(error.find("--reed"), std::string::npos);
  // 缺值也是错误。
  EXPECT_EQ(
    parse_argv(parser, {"--roi"}, error), static_cast<int>(ArgParser::Result::ERROR));
  // 开关不接受取值。
  EXPECT_EQ(
    parse_argv(parser, {"--live=1"}, error), static_cast<int>(ArgParser::Result::ERROR));
}

TEST(ArgParser, HelpTextMentionsEveryOptionAndDefault)
{
  const std::string help = make_parser().help_text();
  EXPECT_NE(help.find("--red <值>"), std::string::npos);
  EXPECT_NE(help.find("--live"), std::string::npos);
  EXPECT_NE(help.find("--roi <值>"), std::string::npos);
  EXPECT_NE(help.find("200,150,300,300"), std::string::npos);
  EXPECT_NE(help.find("--help"), std::string::npos);
}

TEST(ArgParser, PassesRosArgsThrough)
{
  // `ros2 run ... --ros-args -p foo:=1` 必须留给 rclcpp，不能被当成未知参数。
  ArgParser parser = make_parser();
  std::string error;
  EXPECT_EQ(
    parse_argv(parser, {"--live", "--ros-args", "-p", "foo:=1"}, error),
    static_cast<int>(ArgParser::Result::OK)) << error;
  EXPECT_TRUE(parser.flag("live"));
}
