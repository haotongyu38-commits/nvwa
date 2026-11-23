// 数据集落盘的格式单测：目录命名、meta.yaml 字段、frames.csv、.npy 头。
//
// 为什么这些必须钉死
// ------------------
// 数据集是"赛后唯一能复现现场的证据"。它的字段名一旦漂移，下游分析脚本
// （calib_color 的离线模式、devtools 的回放）会静默读到空值而不是报错 ——
// 于是"用错内参反投影出来的点"会被当成真值继续喂进结论。
#include <gtest/gtest.h>

#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "nvwa_br_bringup/collect_dataset.hpp"
#include "nvwa_br_bringup/dataset_layout.hpp"

namespace
{
using namespace nvwa::bringup;  // NOLINT(readability/namespace) 测试里刻意简洁

std::vector<std::string> map_keys(const YAML::Node & node)
{
  std::vector<std::string> keys;
  for (const auto & entry : node) {
    keys.push_back(entry.first.as<std::string>());
  }
  return keys;
}

std::filesystem::path make_temp_dir(const std::string & tag)
{
  const std::filesystem::path dir =
    std::filesystem::temp_directory_path() / ("meic_bringup_dataset_" + tag);
  std::error_code code;
  std::filesystem::remove_all(dir, code);
  std::filesystem::create_directories(dir, code);
  return dir;
}

std::vector<unsigned char> read_bytes(const std::filesystem::path & path)
{
  std::ifstream stream(path.string(), std::ios::binary);
  return std::vector<unsigned char>(
    std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>());
}
}  // namespace

// ---------------------------------------------------------------------------
// 目录命名
// ---------------------------------------------------------------------------
TEST(FrameDirName, ZeroPadsToSixDigits)
{
  // 定长零填充不是审美：目录按字符串排序，"10" < "2"，回放会跳帧。
  EXPECT_EQ(dataset::frame_dir_name(1), "000001");
  EXPECT_EQ(dataset::frame_dir_name(42), "000042");
  EXPECT_EQ(dataset::frame_dir_name(123456), "123456");
  // 超过 6 位不截断（宁可排序错也不要丢帧）。
  EXPECT_EQ(dataset::frame_dir_name(1234567), "1234567");
}

TEST(DefaultDatasetRoot, UsesLocalTimestampFormat)
{
  const std::string root = dataset::default_dataset_root(std::time(nullptr));
  // dataset_ + YYYYmmdd_HHMMSS = 8 + 15 = 23 个字符
  EXPECT_EQ(root.rfind("dataset_", 0), 0U);
  ASSERT_EQ(root.size(), 8U + 15U);
  const std::string stamp = root.substr(8);
  EXPECT_EQ(stamp[8], '_');
  for (std::size_t index = 0; index < stamp.size(); ++index) {
    if (index == 8) {
      continue;
    }
    // 每一个位置都必须是数字：漏掉 %02d 的零填充会在这里被发现。
    EXPECT_TRUE(std::isdigit(static_cast<unsigned char>(stamp[index]))) << index;
  }
}

// ---------------------------------------------------------------------------
// camera_info / odom / tf / label
// ---------------------------------------------------------------------------
TEST(CameraInfoYaml, KeepsEveryFieldAndOrder)
{
  dataset::CameraInfoSnapshot snapshot;
  snapshot.valid = true;
  snapshot.width = 848;
  snapshot.height = 480;
  snapshot.k = {447.0, 0.0, 424.0, 0.0, 447.0, 240.0, 0.0, 0.0, 1.0};
  snapshot.d = {0.0, 0.0, 0.0, 0.0, 0.0};
  snapshot.distortion_model = "plumb_bob";
  snapshot.frame_id = "head_camera_optical_frame";

  const YAML::Node node = dataset::camera_info_yaml(snapshot);
  EXPECT_EQ(
    map_keys(node),
    (std::vector<std::string>{"width", "height", "k", "d", "distortion_model", "frame_id"}));
  EXPECT_EQ(node["width"].as<int>(), 848);
  ASSERT_EQ(node["k"].size(), 9U);
  EXPECT_DOUBLE_EQ(node["k"][0].as<double>(), 447.0);
  EXPECT_EQ(node["distortion_model"].as<std::string>(), "plumb_bob");
}

TEST(CameraInfoYaml, MissingSnapshotIsNull)
{
  // 没收到 camera_info 时写 null，**不是**写一组全 0 的内参：
  // 全 0 会让下游得到 NaN，故障现场离原因更远。
  const YAML::Node node = dataset::camera_info_yaml(dataset::CameraInfoSnapshot{});
  EXPECT_TRUE(node.IsNull());
}

TEST(OdomYaml, WritesPoseComponentsAndFrames)
{
  dataset::OdomSnapshot odom;
  odom.valid = true;
  odom.x = 1.5;
  odom.y = -0.5;
  odom.qz = 0.7071;
  odom.qw = 0.7071;
  odom.frame_id = "odom";
  odom.child_frame_id = "base_link";
  odom.stamp = 12.5;

  const YAML::Node node = dataset::odom_yaml(odom);
  EXPECT_EQ(
    map_keys(node),
    (std::vector<std::string>{
      "x", "y", "z", "qx", "qy", "qz", "qw", "frame_id", "child_frame_id", "stamp"}));
  EXPECT_DOUBLE_EQ(node["x"].as<double>(), 1.5);
  EXPECT_EQ(node["frame_id"].as<std::string>(), "odom");
  EXPECT_DOUBLE_EQ(node["stamp"].as<double>(), 12.5);

  // 没有里程计时写空映射（而不是编一个 0 位姿）。
  EXPECT_TRUE(dataset::odom_yaml(dataset::OdomSnapshot{}).size() == 0U);
}

TEST(TfYaml, RecordsErrorInsteadOfSilentlyOmitting)
{
  dataset::TransformSnapshot missing;
  missing.error = "Frame head_camera_link does not exist";
  const YAML::Node node = dataset::tf_yaml("base_link<-head_camera_link", missing);
  ASSERT_TRUE(node["base_link<-head_camera_link"].IsMap());
  EXPECT_EQ(
    node["base_link<-head_camera_link"]["error"].as<std::string>(),
    "Frame head_camera_link does not exist");

  dataset::TransformSnapshot present;
  present.valid = true;
  present.translation = {{0.22, 0.0, 1.28}};
  present.rotation = {{0.0, 0.0, -0.7071, 0.7071}};
  const YAML::Node good = dataset::tf_yaml("base_link<-head_camera_link", present);
  ASSERT_EQ(good["base_link<-head_camera_link"]["translation"].size(), 3U);
  ASSERT_EQ(good["base_link<-head_camera_link"]["rotation"].size(), 4U);
  EXPECT_DOUBLE_EQ(good["base_link<-head_camera_link"]["translation"][2].as<double>(), 1.28);
}

TEST(LabelYaml, CarriesSyncStatistics)
{
  dataset::FrameLabel label;
  label.label = "L1 传递区";
  label.note = "顶灯全开";
  label.rgb_stamp = 100.0;
  label.depth_stamp = 100.012;
  label.sync_delta_s = 0.012;
  label.depth_encoding = "16UC1";
  label.valid_depth_ratio = 0.93;

  const YAML::Node node = dataset::label_yaml(label);
  EXPECT_EQ(
    map_keys(node),
    (std::vector<std::string>{
      "label", "note", "rgb_stamp", "depth_stamp", "sync_delta_s", "depth_encoding",
      "valid_depth_ratio"}));
  EXPECT_EQ(node["depth_encoding"].as<std::string>(), "16UC1");
  EXPECT_NEAR(node["valid_depth_ratio"].as<double>(), 0.93, 1e-9);
}

// ---------------------------------------------------------------------------
// meta.yaml
// ---------------------------------------------------------------------------
TEST(MetaYaml, ContainsEveryFieldDownstreamReliesOn)
{
  dataset::MetaInputs inputs;
  inputs.created_at = "2026-05-01T12:00:00";
  inputs.note = "L1 传递区，顶灯全开";
  inputs.rgb_topic = "/nuwa/camera_head/rgb";
  inputs.depth_topic = "/nuwa/camera_head/depth";
  inputs.info_topic = "/nuwa/camera_head/camera_info";
  inputs.odom_topic = "/nuwa/br/odometry";
  inputs.frames = 60;
  inputs.skipped_sync = 3;
  inputs.sync_tolerance_s = 0.060;
  inputs.camera_info.valid = true;
  inputs.camera_info.width = 848;
  inputs.camera_info.height = 480;
  inputs.camera_info.k = {447.0, 0.0, 424.0, 0.0, 447.0, 240.0, 0.0, 0.0, 1.0};
  inputs.camera_info.distortion_model = "plumb_bob";
  inputs.git_commit = "abc1234";

  const YAML::Node meta = dataset::meta_yaml(inputs);
  EXPECT_EQ(
    map_keys(meta),
    (std::vector<std::string>{
      "created_at", "note", "ros_topics", "frames", "skipped_sync", "sync_tolerance_s",
      "depth_units", "camera_info", "conventions", "labels", "git_commit"}));
  EXPECT_EQ(meta["frames"].as<int>(), 60);
  EXPECT_EQ(meta["skipped_sync"].as<int>(), 3);
  // 单位必须写死在文件里：曾出现"把 16UC1 的毫米当成米"，深度整体错 1000 倍。
  EXPECT_EQ(
    meta["depth_units"].as<std::string>(), "meters (float32, saved as depth.npy)");
  EXPECT_EQ(meta["ros_topics"]["odometry"].as<std::string>(), "/nuwa/br/odometry");
  EXPECT_EQ(meta["camera_info"]["width"].as<int>(), 848);

  // 坐标系约定：三个量各自说明"谁是参考系、哪只手系"。
  const YAML::Node conventions = meta["conventions"];
  EXPECT_NE(conventions["pose_frame"].as<std::string>().find("base_link"), std::string::npos);
  EXPECT_NE(conventions["depth_frame"].as<std::string>().find("x右"), std::string::npos);
  EXPECT_NE(conventions["yaw"].as<std::string>().find("逆时针为正"), std::string::npos);

  // 标签含义必须随数据集走：半年后没人记得 200/350 的区别。
  const YAML::Node labels = meta["labels"];
  EXPECT_EQ(labels.size(), 3U);
  EXPECT_NE(labels["350 件"].as<std::string>().find("术语 11/12"), std::string::npos);
  EXPECT_NE(labels["200 件"].as<std::string>().find("半红半蓝"), std::string::npos);
  EXPECT_NE(labels["开赛初态"].as<std::string>().find("MIXED"), std::string::npos);
  EXPECT_EQ(meta["git_commit"].as<std::string>(), "abc1234");
}

TEST(MetaYaml, GitCommitMayBeNull)
{
  dataset::MetaInputs inputs;
  inputs.created_at = "2026-05-01T12:00:00";
  const YAML::Node meta = dataset::meta_yaml(inputs);
  // 不在 git 仓库里也很正常（现场跑的是拷贝过去的 install），写 null 而不是编一个字符串。
  EXPECT_FALSE(meta["git_commit"].IsDefined() && !meta["git_commit"].IsNull());
}

// ---------------------------------------------------------------------------
// frames.csv
// ---------------------------------------------------------------------------
TEST(FramesCsv, HeaderAndRowsUseRelativeFramePaths)
{
  const std::string csv =
    dataset::frames_csv_text({"000002", "000001"}, "L1 传递区");
  EXPECT_EQ(
    csv,
    "index,frame_dir,note\n000001,frames/000001,L1 传递区\n000002,frames/000002,L1 传递区\n");
}

TEST(FramesCsv, QuotesFieldsLikePythonCsvModule)
{
  // 说明里带半角逗号时必须加引号，否则表格软件会把一列拆成两列。
  const std::string csv = dataset::frames_csv_text({"000001"}, "a,b");
  EXPECT_NE(csv.find("\"a,b\""), std::string::npos);
  // 引号本身要翻倍。
  const std::string quoted = dataset::frames_csv_text({"000001"}, "say \"hi\"");
  EXPECT_NE(quoted.find("\"say \"\"hi\"\"\""), std::string::npos);
}

// ---------------------------------------------------------------------------
// .npy
// ---------------------------------------------------------------------------
TEST(NpyHeader, PadsToMultipleOf64LikeNumpy)
{
  const std::string header = dataset::npy_header_f32({480, 848});
  // numpy 的约定：magic(6) + 版本(2) + 长度(2) + 头，总长必须是 64 的整数倍。
  EXPECT_EQ((10U + header.size()) % 64U, 0U);
  EXPECT_EQ(header.back(), '\n');
  EXPECT_NE(header.find("{'descr': '<f4', 'fortran_order': False, 'shape': (480, 848), }"),
    std::string::npos);
}

TEST(NpyHeader, OneDimensionalShapeKeepsTrailingComma)
{
  // 少那个逗号 numpy 会把形状读成一维长度 5（数据仍能读，但维度错）。
  const std::string header = dataset::npy_header_f32({5});
  EXPECT_NE(header.find("'shape': (5,), }"), std::string::npos);
  EXPECT_EQ((10U + header.size()) % 64U, 0U);
}

TEST(NpyPrefix, StartsWithNumpyMagicAndVersion)
{
  const std::string prefix = dataset::npy_prefix_f32({4, 5});
  ASSERT_GE(prefix.size(), 12U);
  EXPECT_EQ(prefix.compare(0, 6, std::string("\x93NUMPY", 6)), 0);
  EXPECT_EQ(static_cast<unsigned char>(prefix[6]), 1U);  // major
  EXPECT_EQ(static_cast<unsigned char>(prefix[7]), 0U);  // minor
  const std::size_t length = static_cast<unsigned char>(prefix[8]) |
    (static_cast<std::size_t>(static_cast<unsigned char>(prefix[9])) << 8);
  EXPECT_EQ(10U + length, prefix.size());
  EXPECT_EQ(prefix.size() % 64U, 0U);
}

TEST(WriteNpy, ProducesFileThatNumpyCanParse)
{
  const std::filesystem::path dir = make_temp_dir("npy");
  cv::Mat depth(2, 3, CV_32FC1);
  for (int row = 0; row < depth.rows; ++row) {
    for (int column = 0; column < depth.cols; ++column) {
      depth.at<float>(row, column) = static_cast<float>(row * 3 + column) * 0.5F;
    }
  }
  std::string error;
  const std::filesystem::path path = dir / "frames" / "000001" / "depth.npy";
  ASSERT_TRUE(write_npy_f32(path, depth, error)) << error;
  ASSERT_TRUE(std::filesystem::exists(path));

  const std::vector<unsigned char> bytes = read_bytes(path);
  ASSERT_GT(bytes.size(), 10U);
  EXPECT_EQ(std::string(bytes.begin(), bytes.begin() + 6), std::string("\x93NUMPY", 6));
  const std::size_t length =
    static_cast<std::size_t>(bytes[8]) | (static_cast<std::size_t>(bytes[9]) << 8);
  ASSERT_EQ(bytes.size(), 10U + length + static_cast<std::size_t>(depth.total()) * sizeof(float));
  // 逐字节核对前三个值（0.0 / 0.5 / 1.0）：字节序或缩放搞错都会在这里暴露。
  const std::size_t data_offset = 10U + length;
  const float expected[3] = {0.0F, 0.5F, 1.0F};
  for (int index = 0; index < 3; ++index) {
    float actual = 0.0F;
    std::memcpy(&actual, bytes.data() + data_offset + static_cast<std::size_t>(index) * 4U, 4U);
    EXPECT_FLOAT_EQ(actual, expected[index]);
  }
}

TEST(WriteNpy, RejectsWrongType)
{
  const std::filesystem::path dir = make_temp_dir("npy_bad");
  const cv::Mat wrong(2, 2, CV_8UC1, cv::Scalar(1));
  std::string error;
  // 类型不对必须报错而不是"顺手转换"：米制 float32 是数据集对外承诺的单位。
  EXPECT_FALSE(write_npy_f32(dir / "depth.npy", wrong, error));
  EXPECT_FALSE(error.empty());
}
