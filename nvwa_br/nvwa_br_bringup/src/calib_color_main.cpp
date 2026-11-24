#include "nvwa_br_bringup/calib_color.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>
#include <sstream>

#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "nvwa_br_bringup/args.hpp"
#include "nvwa_br_bringup/image_helpers.hpp"
#include "nvwa_br_bringup/script_util.hpp"
#include "nvwa_facts/calibration.hpp"

namespace nvwa::bringup
{
namespace
{
using nvwa::facts::color::Rgb;

using PixelBucket = std::vector<Rgb>;

PixelBucket collect_pixels(const cv::Mat & patch)
{
  PixelBucket pixels;
  if (patch.empty()) {
    return pixels;
  }
  pixels.reserve(static_cast<std::size_t>(patch.rows) * static_cast<std::size_t>(patch.cols));
  for (int row = 0; row < patch.rows; ++row) {
    const cv::Vec3b * line = patch.ptr<cv::Vec3b>(row);
    for (int column = 0; column < patch.cols; ++column) {
      // cv::Vec3b 的分量顺序是 B, G, R —— 这里换成 Rgb 的 R, G, B。
      pixels.push_back(Rgb{{static_cast<int>(line[column][2]),
          static_cast<int>(line[column][1]), static_cast<int>(line[column][0])}});
    }
  }
  return pixels;
}

class ColorSampler : public rclcpp::Node
{
public:
  explicit ColorSampler(const std::string & topic) : rclcpp::Node("calib_color")
  {
    subscription_ = create_subscription<sensor_msgs::msg::Image>(
      topic, rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::Image::SharedPtr message) { on_image(*message); });
  }

  bool has_frame() const { return has_frame_; }
  const cv::Mat & frame() const { return frame_; }

private:
  void on_image(const sensor_msgs::msg::Image & message)
  {
    cv::Mat bgr;
    std::string error;
    if (!to_bgr8(message, bgr, error)) {
      if (!error_reported_) {
        error_reported_ = true;
        RCLCPP_WARN(get_logger(), "%s", error.c_str());
      }
      return;
    }
    frame_ = std::move(bgr);
    has_frame_ = true;
  }

  cv::Mat frame_;
  bool has_frame_ = false;
  bool error_reported_ = false;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
};

bool collect_from_files(
  const std::vector<std::filesystem::path> & paths, PixelBucket & bucket,
  std::vector<PixelBucket> * faces, bool verbose)
{
  bool any = false;
  for (const std::filesystem::path & path : paths) {
    // 默认按彩色读入（与 Python 版 cv2.imread 一致）；读不到时返回空 Mat。
    const cv::Mat image = cv::imread(path.string(), cv::IMREAD_COLOR);
    if (image.empty()) {
      std::cout << "  [WARN] 读不到图片：" << path.string() << "\n";
      continue;
    }
    const PixelBucket pixels = sample_center(image);
    bucket.insert(bucket.end(), pixels.begin(), pixels.end());
    if (faces != nullptr) {
      faces->push_back(pixels);
    }
    any = true;
    if (verbose) {
      std::cout << "  读入 " << path.filename().string() << "（" << pixels.size()
                << " 像素）\n";
    }
  }
  return any;
}

void report_face_dominance(const std::vector<PixelBucket> & mixed_faces)
{
  if (mixed_faces.empty()) {
    return;
  }
  const nvwa::facts::calibration::FaceDominance stats =
    nvwa::facts::calibration::face_dominance_samples(mixed_faces);
  // pure_dominance 的默认值从公共库取，而不是在这里再写死一个 0.85：
  // 判据与模型必须只有一个出处，否则"配置文件说一套、工具说另一套"。
  const double pure_dominance = nvwa::facts::color::ColorModelOptions{}.pure_dominance;

  std::ostringstream ratios;
  const std::size_t shown = std::min<std::size_t>(8, stats.red_ratios.size());
  for (std::size_t index = 0; index < shown; ++index) {
    ratios << (index == 0 ? "" : ", ") << fixed(stats.red_ratios[index], 2);
  }
  if (stats.red_ratios.size() > shown) {
    ratios << " …";
  }
  banner("面级判据验证（pure_dominance）", {
    "半红半蓝面的红占比：" + ratios.str(),
    "离 0.5 最近的偏移量 margin = " + fixed(stats.margin_red, 3),
    "判据要求：pure_dominance（默认 " + fixed(pure_dominance, 2) +
      "）必须 > 半红半蓝占比的上界，",
    "并且 < 纯色面占比的下界；margin 越大越安全。",
  });
  // 上界 = 0.5 + max|ratio - 0.5|：离 0.5 最远的那个混合面就是最危险的一个，
  // 因为它最接近纯色。这个量直接告诉现场"pure_dominance 还剩多少余量"。
  double upper = 0.5;
  for (const double ratio : stats.red_ratios) {
    upper = std::max(upper, 0.5 + std::abs(ratio - 0.5));
  }
  std::cout << verdict(
    upper < pure_dominance,
    "半红半蓝面最高占比 " + fixed(upper, 2) + " < " + fixed(pure_dominance, 2) +
      "，pure_dominance 有余量",
    "半红半蓝面最高占比 " + fixed(upper, 2) + " 已接近 " + fixed(pure_dominance, 2) +
      "：会把侧放件判成纯色面（8.1.4 送分）") << "\n";
}

void report(
  const nvwa::facts::calibration::ChromaticitySuggestion & suggestion,
  const nvwa::facts::calibration::ConfusionReport & confusion,
  const std::vector<PixelBucket> & mixed_faces, const ColorOptions & options)
{
  const std::string separation_note = suggestion.separation >= 0.05
    ? "（≥0.05 可用）"
    : "（**太小：光照太差或采样被污染**）";
  banner("色度阈值建议", {
    "样本：红 " + std::to_string(suggestion.red_samples) + "、蓝 " +
      std::to_string(suggestion.blue_samples) + "、面 " + std::to_string(mixed_faces.size()),
    "红/蓝参考色度距离 " + fixed(suggestion.separation, 3) + separation_note,
  });
  std::cout << "分类表现：" << confusion.report() << "\n";
  std::cout << verdict(
    confusion.background_false_rate() <= 0.01, "背景误判 ≤1%，可用",
    "背景误判 >1%：地面反光/围栏颜色被当成红或蓝，会诱导行为树去抓空气") << "\n";
  std::cout << verdict(
    suggestion.ok(), "样本量与分离度达标", "样本量或分离度不足：多采几个位置") << "\n";

  report_face_dominance(mixed_faces);
  yaml_fragment_output(suggestion.to_yaml_fragment(), options.save, "calib_color");
}
}  // namespace

std::vector<Rgb> sample_center(const cv::Mat & bgr, double fraction)
{
  if (bgr.empty()) {
    return {};
  }
  const int height = bgr.rows;
  const int width = bgr.cols;
  const double safe_fraction = std::max(0.01, std::min(1.0, fraction));
  const int size = static_cast<int>(std::min(height, width) * safe_fraction);
  if (size <= 0) {
    return {};
  }
  const int y0 = (height - size) / 2;
  const int x0 = (width - size) / 2;
  return collect_pixels(bgr(cv::Rect(x0, y0, size, size)));
}

std::vector<Rgb> sample_roi(const cv::Mat & bgr, const std::array<int, 4> & roi)
{
  if (bgr.empty()) {
    return {};
  }
  // 先裁剪到图像范围内：ROI 越界时 OpenCV 的 Rect 会抛异常，
  // 而现场最常见的情况就是"换了分辨率但 ROI 没改"。
  const cv::Rect requested(roi[0], roi[1], roi[2], roi[3]);
  const cv::Rect image_rect(0, 0, bgr.cols, bgr.rows);
  const cv::Rect clipped = requested & image_rect;
  if (clipped.width <= 0 || clipped.height <= 0) {
    return {};
  }
  return collect_pixels(bgr(clipped));
}

int run_color_calibration(const ColorOptions & options)
{
  PixelBucket red_pixels;
  PixelBucket blue_pixels;
  PixelBucket background_pixels;
  std::vector<PixelBucket> mixed_faces;

  const bool has_offline = !options.red.empty() || !options.blue.empty();
  if (has_offline) {
    banner("色度标定（离线图片）");
    collect_from_files(options.red, red_pixels, nullptr, true);
    collect_from_files(options.blue, blue_pixels, nullptr, true);
    // mixed 只用于"面级判据验证"，其像素**不能**混进背景样本：
    // 半红半蓝面本来就含红色像素，算进背景误判率会把可用阈值判成不可用。
    PixelBucket mixed_ignore;
    collect_from_files(options.mixed, mixed_ignore, &mixed_faces, true);
    collect_from_files(options.background, background_pixels, nullptr, true);
  } else if (options.live) {
    // 交互模式依赖单键输入。非 TTY 时按键永远收不到，Python 版在这里会一直空转
    // （表现为"卡死"）。这里给出可执行的替代方案后退出。
    if (!stdin_is_tty()) {
      banner("色度标定（实时采样）", {
        "[FAIL] stdin 不是终端：实时模式的按键采样不可用。",
        "请在真实终端里运行；或改用离线图片模式：",
        "    ros2 run nvwa_br_bringup calib_color --red a.png --blue b.png",
      });
      return 1;
    }
    banner("色度标定（实时采样）", {
      "话题 " + options.rgb_topic + "，采样窗 x,y,w,h = " + std::to_string(options.roi[0]) +
        "," + std::to_string(options.roi[1]) + "," + std::to_string(options.roi[2]) + "," +
        std::to_string(options.roi[3]),
      "把目标填满采样窗后按：r=红  b=蓝  m=半红半蓝侧面  g=背景  q=结束",
      "建议：换 2–3 个位置/角度各采几次；光照要包含赛场最亮与最暗的情况",
    });
    auto node = std::make_shared<ColorSampler>(options.rgb_topic);
    NodeSpinner spinner(node);
    Keypress keys;
    while (rclcpp::ok()) {
      if (!spinner.spin_once(std::chrono::milliseconds(50))) {
        break;
      }
      const std::optional<char> key = keys.poll();
      if (!key.has_value() || !node->has_frame()) {
        continue;
      }
      const KeyCommand command = key_command(key);
      if (command == KeyCommand::QUIT) {
        break;
      }
      if (command != KeyCommand::RED && command != KeyCommand::BLUE &&
        command != KeyCommand::BACKGROUND && command != KeyCommand::MIXED)
      {
        continue;
      }
      const PixelBucket pixels = sample_roi(node->frame(), options.roi);
      if (pixels.empty()) {
        std::cout << "  [WARN] 采样窗完全落在画面外：检查 --roi 与图像分辨率\n";
        std::cout.flush();
        continue;
      }
      switch (command) {
        case KeyCommand::RED:
          red_pixels.insert(red_pixels.end(), pixels.begin(), pixels.end());
          break;
        case KeyCommand::BLUE:
          blue_pixels.insert(blue_pixels.end(), pixels.begin(), pixels.end());
          break;
        case KeyCommand::BACKGROUND:
          background_pixels.insert(background_pixels.end(), pixels.begin(), pixels.end());
          break;
        default:
          mixed_faces.push_back(pixels);
          break;
      }
      std::cout << "  采样 " << *key << "：累计 红" << red_pixels.size() << " 蓝"
                << blue_pixels.size() << " 背" << background_pixels.size() << " 面"
                << mixed_faces.size() << "\n";
      std::cout.flush();
    }
  } else {
    std::cout << "需要给 --red/--blue 图片，或加 --live 实时采样。详见 --help\n";
    return 2;
  }

  // 单类样本少于 50 个时，5% 分位数基本由噪声决定，给的阈值就是噪声。
  if (red_pixels.size() < 50 || blue_pixels.size() < 50) {
    if (red_pixels.empty() && blue_pixels.empty()) {
      // 最可能的情况：没有相机、或者按键没被收到（非 TTY、经管道/launch 启动）。
      std::cout << "[FAIL] 一帧都没采到。检查两件事：\n";
      std::cout << "   1) 话题 " << options.rgb_topic << " 有没有数据（ros2 topic hz）；\n";
      std::cout << "   2) 必须在**真实终端**里跑 —— 按键靠 stdin，经管道/launch 转发时会收不到；\n";
      std::cout << "      没有相机时改用离线图片模式：--red a.png --blue b.png\n";
    } else {
      std::cout << "[FAIL] 样本不足：红 " << red_pixels.size() << "、蓝 " << blue_pixels.size()
                << "（各需 ≥50）\n";
    }
    return 1;
  }

  const nvwa::facts::calibration::ChromaticitySuggestion suggestion =
    nvwa::facts::calibration::suggest_chromaticity(
    red_pixels, blue_pixels, options.margin, options.percentile);
  const nvwa::facts::calibration::ConfusionReport confusion =
    nvwa::facts::calibration::evaluate_thresholds(
    suggestion, red_pixels, blue_pixels, background_pixels, options.min_sum);
  report(suggestion, confusion, mixed_faces, options);
  return (suggestion.ok() && confusion.background_false_rate() <= 0.01) ? 0 : 1;
}
}  // namespace nvwa::bringup

// ---------------------------------------------------------------------------
int main(int argc, char ** argv)
{
  using namespace nvwa::bringup;

  ArgParser parser(
    "ros2 run nvwa_br_bringup calib_color",
    "色度阈值标定与面级判据验证（红/蓝阈值 + pure_dominance 余量）。");
  parser.add_repeat("red", "红色纯色面的图片");
  parser.add_repeat("blue", "蓝色纯色面的图片");
  parser.add_repeat("mixed", "半红半蓝面（塔顶侧面）的图片");
  parser.add_repeat("background", "背景图片（场地/围栏/地面反光）");
  parser.add_flag("live", "从相机实时采样（需要真实终端）");
  parser.add_option("rgb-topic", "彩色图话题", "/nuwa/camera_head/rgb");
  parser.add_option("roi", "实时模式采样窗 x,y,w,h（像素）", "200,150,300,300");
  parser.add_option("min-sum", "亮度下限（太暗的像素不参与判定）", "60");
  parser.add_option("margin", "阈值余量（越大越保守）", "0.02");
  parser.add_option("percentile", "取低分位作下限", "5.0");
  parser.add_option("save", "bringup 的 config 目录（写 *.suggest.yaml）");

  std::string error;
  const ArgParser::Result parsed = parser.parse(argc, argv, error);
  if (parsed == ArgParser::Result::HELP) {
    std::cout << parser.help_text();
    return 0;
  }
  if (parsed == ArgParser::Result::ERROR) {
    std::cerr << "[FAIL] " << error << "\n";
    return 2;
  }

  ColorOptions options;
  for (const std::string & path : parser.values("red")) {
    options.red.emplace_back(path);
  }
  for (const std::string & path : parser.values("blue")) {
    options.blue.emplace_back(path);
  }
  for (const std::string & path : parser.values("mixed")) {
    options.mixed.emplace_back(path);
  }
  for (const std::string & path : parser.values("background")) {
    options.background.emplace_back(path);
  }
  options.live = parser.flag("live");
  options.rgb_topic = parser.get("rgb-topic");
  const std::optional<std::array<int, 4>> roi = parse_roi(parser.get("roi"));
  if (!roi.has_value()) {
    std::cerr << "[FAIL] --roi 需要形如 x,y,w,h 的四个整数（w/h 必须为正）\n";
    return 2;
  }
  options.roi = *roi;
  if (!to_int(parser.get("min-sum"), options.min_sum) || options.min_sum < 0) {
    std::cerr << "[FAIL] --min-sum 需要 >= 0 的整数\n";
    return 2;
  }
  if (!to_double(parser.get("margin"), options.margin) || options.margin < 0.0) {
    std::cerr << "[FAIL] --margin 需要 >= 0 的数\n";
    return 2;
  }
  if (!to_double(parser.get("percentile"), options.percentile) ||
    options.percentile < 0.0 || options.percentile > 100.0)
  {
    std::cerr << "[FAIL] --percentile 需要 0–100 之间的数\n";
    return 2;
  }
  if (!parser.get("save").empty()) {
    options.save = std::filesystem::path(parser.get("save"));
  }

  return run_with_lifecycle(
    argc, argv, [&options]() { return run_color_calibration(options); });
}
