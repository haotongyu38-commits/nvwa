// 数据集落盘的**纯逻辑**：目录命名、各 YAML 的字段拼装、frames.csv、.npy 头。
//
// 为什么把这一层单独拿出来
// ------------------------
// 数据集是"事后唯一能复现现场的证据"。它的目录结构与字段名一旦漂移，
// 下游的分析脚本（calib_color 的离线模式、devtools 的回放）就会静默读到空值
// 而不是报错。这里的每个字段名都**与 Python 版逐字一致**，并由 gtest 钉死；
// 落盘行为本身（cv::imwrite / fwrite）才留在 collect_dataset 里。
//
// 字段顺序刻意保持与 Python 版相同：人肉 diff 两份 meta.yaml 时不需要重新找位置。
#pragma once

#include <array>
#include <cstddef>
#include <ctime>
#include <optional>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace nvwa::bringup
{
namespace dataset
{
std::string frame_dir_name(int index);

std::string default_dataset_root(std::time_t now);
std::string default_dataset_root_now();

struct CameraInfoSnapshot {
  bool valid = false;
  int width = 0;
  int height = 0;
  std::vector<double> k;
  std::vector<double> d;
  std::string distortion_model;
  std::string frame_id;
};

struct OdomSnapshot {
  bool valid = false;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double qx = 0.0;
  double qy = 0.0;
  double qz = 0.0;
  double qw = 1.0;
  std::string frame_id;
  std::string child_frame_id;
  double stamp = 0.0;
};

struct TransformSnapshot {
  bool valid = false;
  std::array<double, 3> translation{{0.0, 0.0, 0.0}};
  std::array<double, 4> rotation{{0.0, 0.0, 0.0, 1.0}};
  std::string error;
};

struct FrameLabel {
  std::string label;
  std::string note;
  double rgb_stamp = 0.0;
  double depth_stamp = 0.0;
  double sync_delta_s = 0.0;
  std::string depth_encoding;
  double valid_depth_ratio = 0.0;
};

struct MetaInputs {
  std::string created_at;
  std::string note;
  std::string rgb_topic;
  std::string depth_topic;
  std::string info_topic;
  std::string odom_topic;
  int frames = 0;
  int skipped_sync = 0;
  double sync_tolerance_s = 0.060;
  CameraInfoSnapshot camera_info;
  std::optional<std::string> git_commit;
};

YAML::Node camera_info_yaml(const CameraInfoSnapshot & snapshot);
YAML::Node odom_yaml(const OdomSnapshot & snapshot);
YAML::Node tf_yaml(const std::string & key, const TransformSnapshot & snapshot);
YAML::Node label_yaml(const FrameLabel & label);
YAML::Node meta_yaml(const MetaInputs & inputs);

std::string frames_csv_text(const std::vector<std::string> & frame_dirs, const std::string & note);

std::string npy_header_f32(const std::vector<std::size_t> & shape);

std::string npy_prefix_f32(const std::vector<std::size_t> & shape);
}  // namespace dataset
}  // namespace nvwa::bringup
