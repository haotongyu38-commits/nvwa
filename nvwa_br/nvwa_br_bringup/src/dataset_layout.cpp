#include "nvwa_br_bringup/dataset_layout.hpp"

#include <algorithm>
#include <cstdio>
#include <sstream>

namespace nvwa::bringup
{
namespace dataset
{
namespace
{
YAML::Node double_sequence(const std::vector<double> & values)
{
  YAML::Node node(YAML::NodeType::Sequence);
  for (const double value : values) {
    node.push_back(value);
  }
  return node;
}

std::string csv_field(const std::string & text)
{
  const bool needs_quote = text.find_first_of(",\"\r\n") != std::string::npos;
  if (!needs_quote) {
    return text;
  }
  std::string escaped = "\"";
  for (const char character : text) {
    if (character == '"') {
      escaped.push_back('"');
    }
    escaped.push_back(character);
  }
  escaped.push_back('"');
  return escaped;
}
}  // namespace

std::string frame_dir_name(int index)
{
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%06d", index);
  return std::string(buffer);
}

std::string default_dataset_root(std::time_t now)
{
  std::tm local {};
  ::localtime_r(&now, &local);
  char buffer[32];
  std::strftime(buffer, sizeof(buffer), "%Y%m%d_%H%M%S", &local);
  return std::string("dataset_") + buffer;
}

std::string default_dataset_root_now()
{
  return default_dataset_root(std::time(nullptr));
}

YAML::Node camera_info_yaml(const CameraInfoSnapshot & snapshot)
{
  if (!snapshot.valid) {
    // 没收到 camera_info 时写 null，而不是写一个全 0 的内参：
    // 全 0 会让下游"反投影得到 NaN"这种更隐蔽的故障取代"缺数据"这个明确结论。
    return YAML::Node(YAML::NodeType::Null);
  }
  YAML::Node node;
  node["width"] = snapshot.width;
  node["height"] = snapshot.height;
  node["k"] = double_sequence(snapshot.k);
  node["d"] = double_sequence(snapshot.d);
  node["distortion_model"] = snapshot.distortion_model;
  node["frame_id"] = snapshot.frame_id;
  return node;
}

YAML::Node odom_yaml(const OdomSnapshot & snapshot)
{
  if (!snapshot.valid) {
    return YAML::Node(YAML::NodeType::Map);
  }
  YAML::Node node;
  node["x"] = snapshot.x;
  node["y"] = snapshot.y;
  node["z"] = snapshot.z;
  node["qx"] = snapshot.qx;
  node["qy"] = snapshot.qy;
  node["qz"] = snapshot.qz;
  node["qw"] = snapshot.qw;
  node["frame_id"] = snapshot.frame_id;
  node["child_frame_id"] = snapshot.child_frame_id;
  node["stamp"] = snapshot.stamp;
  return node;
}

YAML::Node tf_yaml(const std::string & key, const TransformSnapshot & snapshot)
{
  YAML::Node node(YAML::NodeType::Map);
  if (!snapshot.valid) {
    // 缺失 TF 不中断采集，但必须留下**原因**：回放时"外参是 0"和"当时没有 TF"
    // 的处理完全不同，靠猜会得到错位 1.3 m 的 3D 点。
    YAML::Node entry;
    entry["error"] = snapshot.error;
    node[key] = entry;
    return node;
  }
  YAML::Node entry;
  YAML::Node translation(YAML::NodeType::Sequence);
  for (const double value : snapshot.translation) {
    translation.push_back(value);
  }
  YAML::Node rotation(YAML::NodeType::Sequence);
  for (const double value : snapshot.rotation) {
    rotation.push_back(value);
  }
  entry["translation"] = translation;
  entry["rotation"] = rotation;
  node[key] = entry;
  return node;
}

YAML::Node label_yaml(const FrameLabel & label)
{
  YAML::Node node;
  node["label"] = label.label;
  node["note"] = label.note;
  node["rgb_stamp"] = label.rgb_stamp;
  node["depth_stamp"] = label.depth_stamp;
  node["sync_delta_s"] = label.sync_delta_s;
  node["depth_encoding"] = label.depth_encoding;
  node["valid_depth_ratio"] = label.valid_depth_ratio;
  return node;
}

YAML::Node meta_yaml(const MetaInputs & inputs)
{
  YAML::Node meta;
  meta["created_at"] = inputs.created_at;
  meta["note"] = inputs.note;

  YAML::Node topics;
  topics["rgb"] = inputs.rgb_topic;
  topics["depth"] = inputs.depth_topic;
  topics["camera_info"] = inputs.info_topic;
  topics["odometry"] = inputs.odom_topic;
  meta["ros_topics"] = topics;

  meta["frames"] = inputs.frames;
  meta["skipped_sync"] = inputs.skipped_sync;
  meta["sync_tolerance_s"] = inputs.sync_tolerance_s;
  // 单位写死在文件里：曾出现"有人把 16UC1 的毫米当成米"，深度图整体错 1000 倍，
  // 而 meta.yaml 里没有任何线索。
  meta["depth_units"] = "meters (float32, saved as depth.npy)";
  meta["camera_info"] = camera_info_yaml(inputs.camera_info);

  YAML::Node conventions;
  conventions["pose_frame"] = "base_link (当帧相对测量)";
  conventions["depth_frame"] = "相机光学系 x右 y下 z前（与 rgb 同一次 align_depth）";
  conventions["yaw"] = "右手系、绕 +Z、逆时针为正、rad";
  meta["conventions"] = conventions;

  // 标签含义必须随数据集一起走：半年后没人记得"200 件"和"350 件"的区别，
  // 而标注错一次就会把阈值调到只对某一类成立。
  YAML::Node labels;
  labels["350 件"] = "塔基或中段（术语 11/12 同规格，视觉不区分层位）";
  labels["200 件"] = "塔顶（术语 13：4 侧面半红半蓝、2 顶面一红一蓝）";
  labels["开赛初态"] = "塔顶『某一侧面向上』(4.1.4) -> 彩色面占比约 0.5，必须判成 MIXED";
  meta["labels"] = labels;

  meta["git_commit"] = inputs.git_commit.has_value()
    ? YAML::Node(*inputs.git_commit)
    : YAML::Node(YAML::NodeType::Null);
  return meta;
}

std::string frames_csv_text(
  const std::vector<std::string> & frame_dirs, const std::string & note)
{
  std::vector<std::string> sorted = frame_dirs;
  std::sort(sorted.begin(), sorted.end());
  std::ostringstream text;
  text << "index,frame_dir,note\n";
  for (const std::string & name : sorted) {
    text << csv_field(name) << ',' << csv_field("frames/" + name) << ',' << csv_field(note)
         << '\n';
  }
  return text.str();
}

std::string npy_header_f32(const std::vector<std::size_t> & shape)
{
  // shape 的写法必须与 numpy 的 tuple repr 一致：
  // 二维是 (480, 848)，一维是 (5,) —— 少那个逗号 numpy 会把形状读成一维长度 5 的标量，
  // 表现为"深度图读出来是一维数组"。
  std::string dims;
  if (shape.size() == 1) {
    dims = "(" + std::to_string(shape[0]) + ",)";
  } else {
    dims = "(";
    for (std::size_t index = 0; index < shape.size(); ++index) {
      if (index != 0) {
        dims += ", ";
      }
      dims += std::to_string(shape[index]);
    }
    dims += ")";
  }
  std::string header =
    "{'descr': '<f4', 'fortran_order': False, 'shape': " + dims + ", }";
  // numpy 的格式约定：magic(6) + 版本(2) + 头长度(2) + 头，总长必须是 64 的整数倍，
  // 头以空格填充、以 '\n' 结尾。
  const std::size_t prefix = 10;
  const std::size_t unpadded = prefix + header.size() + 1;  // +1 是结尾的 '\n'
  const std::size_t remainder = unpadded % 64;
  if (remainder != 0) {
    header.append(64 - remainder, ' ');
  }
  header.push_back('\n');
  return header;
}

std::string npy_prefix_f32(const std::vector<std::size_t> & shape)
{
  const std::string header = npy_header_f32(shape);
  std::string prefix = "\x93NUMPY";
  prefix.push_back('\x01');  // major = 1
  prefix.push_back('\x00');  // minor = 0
  const std::size_t length = header.size();
  // 头长度是 uint16 小端：形状再大也到不了 64 KiB（只要维数不是几千维）。
  prefix.push_back(static_cast<char>(length & 0xFF));
  prefix.push_back(static_cast<char>((length >> 8) & 0xFF));
  prefix += header;
  return prefix;
}
}  // namespace dataset
}  // namespace nvwa::bringup
