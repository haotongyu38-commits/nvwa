// 五个现场工具里**不依赖 ROS**的那部分逻辑：标定板的物点约定、ArUco 字典白名单、
// 假里程计的位姿序列、.npy 落盘。
//
// 为什么单独一个编译单元
// ----------------------
// 这些函数是标定/采集"会不会把数据搞错"的关键点（物点顺序、字典名、深度单位），
// 但它们不需要节点、相机或 ROS 上下文。放在工具库里就能被 gtest 直接链接与断言，
// 而不必为了测一行坐标生成去起一个节点。
#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "nvwa_br_bringup/calib_extrinsics.hpp"
#include "nvwa_br_bringup/calib_intrinsics.hpp"
#include "nvwa_br_bringup/collect_dataset.hpp"
#include "nvwa_br_bringup/dataset_layout.hpp"
#include "nvwa_br_bringup/fake_odom.hpp"
#include "nvwa_br_bringup/script_util.hpp"

namespace nvwa::bringup
{
// ---------------------------------------------------------------------------
// 内参：棋盘物点
// ---------------------------------------------------------------------------
std::vector<cv::Point3f> chessboard_object_points(int columns, int rows, double square_size)
{
  std::vector<cv::Point3f> points;
  points.reserve(static_cast<std::size_t>(std::max(0, columns) * std::max(0, rows)));
  for (int row = 0; row < rows; ++row) {
    for (int column = 0; column < columns; ++column) {
      points.emplace_back(
        static_cast<float>(column) * static_cast<float>(square_size),
        static_cast<float>(row) * static_cast<float>(square_size), 0.0F);
    }
  }
  return points;
}

// ---------------------------------------------------------------------------
// 外参：ArUco 字典白名单与 marker 物点
// ---------------------------------------------------------------------------
namespace
{
struct DictionaryEntry {
  const char * name;
  cv::aruco::PredefinedDictionaryType value;
};

const DictionaryEntry * dictionary_table(std::size_t & count)
{
  static const DictionaryEntry entries[] = {
    {"DICT_4X4_50", cv::aruco::DICT_4X4_50},
    {"DICT_4X4_100", cv::aruco::DICT_4X4_100},
    {"DICT_4X4_250", cv::aruco::DICT_4X4_250},
    {"DICT_4X4_1000", cv::aruco::DICT_4X4_1000},
    {"DICT_5X5_50", cv::aruco::DICT_5X5_50},
    {"DICT_5X5_100", cv::aruco::DICT_5X5_100},
    {"DICT_5X5_250", cv::aruco::DICT_5X5_250},
    {"DICT_5X5_1000", cv::aruco::DICT_5X5_1000},
    {"DICT_6X6_50", cv::aruco::DICT_6X6_50},
    {"DICT_6X6_100", cv::aruco::DICT_6X6_100},
    {"DICT_6X6_250", cv::aruco::DICT_6X6_250},
    {"DICT_6X6_1000", cv::aruco::DICT_6X6_1000},
    {"DICT_7X7_50", cv::aruco::DICT_7X7_50},
    {"DICT_7X7_100", cv::aruco::DICT_7X7_100},
    {"DICT_7X7_250", cv::aruco::DICT_7X7_250},
    {"DICT_7X7_1000", cv::aruco::DICT_7X7_1000},
    {"DICT_ARUCO_ORIGINAL", cv::aruco::DICT_ARUCO_ORIGINAL},
    {"DICT_APRILTAG_16h5", cv::aruco::DICT_APRILTAG_16h5},
    {"DICT_APRILTAG_25h9", cv::aruco::DICT_APRILTAG_25h9},
    {"DICT_APRILTAG_36h10", cv::aruco::DICT_APRILTAG_36h10},
    {"DICT_APRILTAG_36h11", cv::aruco::DICT_APRILTAG_36h11},
  };
  count = sizeof(entries) / sizeof(entries[0]);
  return entries;
}

std::string upper_ascii(const std::string & text)
{
  std::string result = text;
  std::transform(result.begin(), result.end(), result.begin(),
    [](unsigned char character) { return static_cast<char>(std::toupper(character)); });
  return result;
}
}  // namespace

std::optional<cv::aruco::PredefinedDictionaryType> aruco_dictionary_from_name(
  const std::string & name)
{
  std::size_t count = 0;
  const DictionaryEntry * entries = dictionary_table(count);
  const std::string wanted = upper_ascii(name);
  for (std::size_t index = 0; index < count; ++index) {
    if (wanted == entries[index].name) {
      return entries[index].value;
    }
  }
  return std::nullopt;
}

std::vector<std::string> aruco_dictionary_names()
{
  std::size_t count = 0;
  const DictionaryEntry * entries = dictionary_table(count);
  std::vector<std::string> names;
  names.reserve(count);
  for (std::size_t index = 0; index < count; ++index) {
    names.emplace_back(entries[index].name);
  }
  return names;
}

std::vector<cv::Point3f> marker_object_corners(double tag_size)
{
  const float half = static_cast<float>(tag_size / 2.0);
  // 板坐标系：x 向右、y 向上、z 指向观察者（板面法向）。
  // 板放在地面时，"y 向上"在相机光学系里对应的是"往上"，因此与 ArUco 的
  // 左上/右上/右下/左下顺序天然一致。
  return {
    cv::Point3f(-half, +half, 0.0F),  // 左上
    cv::Point3f(+half, +half, 0.0F),  // 右上
    cv::Point3f(+half, -half, 0.0F),  // 右下
    cv::Point3f(-half, -half, 0.0F),  // 左下
  };
}

// ---------------------------------------------------------------------------
// 假里程计
// ---------------------------------------------------------------------------
OdomSample fake_odom_sample(const FakeOdomOptions & options, double elapsed_s)
{
  OdomSample sample;
  sample.x = options.x;
  sample.y = options.y;
  sample.yaw = options.yaw;
  if (options.drift) {
    // 见头文件：振幅 0.1 m、角频率 1.5 rad/s（周期约 4.2 s）。
    sample.x = options.x + 0.1 * std::sin(elapsed_s * 1.5);
  }
  return sample;
}

// ---------------------------------------------------------------------------
// 数据集：深度图落盘
// ---------------------------------------------------------------------------
bool write_npy_f32(
  const std::filesystem::path & path, const cv::Mat & matrix, std::string & error)
{
  error.clear();
  if (matrix.empty() || matrix.type() != CV_32FC1) {
    error = "深度图必须是非空的 CV_32FC1（米制 float32）：" + path.string();
    return false;
  }
  std::string parent_error;
  if (!ensure_parent_dir(path, parent_error)) {
    error = parent_error;
    return false;
  }
  std::FILE * handle = std::fopen(path.string().c_str(), "wb");
  if (handle == nullptr) {
    error = "无法写入 " + path.string() + "：" + std::strerror(errno);
    return false;
  }
  const std::string prefix = dataset::npy_prefix_f32(
    {static_cast<std::size_t>(matrix.rows), static_cast<std::size_t>(matrix.cols)});
  bool ok = std::fwrite(prefix.data(), 1, prefix.size(), handle) == prefix.size();
  // 逐行写：矩阵可能不是内存连续的（convertTo 之后一般是，但不能假设），
  // 按行 ptr<float>() 取指针与 .npy 的 C 序要求天然一致。
  for (int row = 0; ok && row < matrix.rows; ++row) {
    const std::size_t bytes = static_cast<std::size_t>(matrix.cols) * sizeof(float);
    ok = std::fwrite(matrix.ptr<float>(row), 1, bytes, handle) == bytes;
  }
  std::fclose(handle);
  if (!ok) {
    error = "写入不完整：" + path.string();
    return false;
  }
  return true;
}
}  // namespace nvwa::bringup
