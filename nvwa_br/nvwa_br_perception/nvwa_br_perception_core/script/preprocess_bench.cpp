// 2D 预处理基准：`ros2 run nvwa_br_perception_core nvwa_br_perception_core_bench [宽] [高] [重复次数]`。
//
// 为什么单独一个工具：2D 色度连通域是整条感知链里**唯一的"与像素数成正比"**的环节，
// 也是历史上唯一出现过数量级退化（纯 Python BFS 399 ms/帧）的地方。把它做成可随时
// 复测的命令，赛前换机器/换镜像时能立刻看出"是不是退回了逐元素实现"。
//
// 同时打印后端名：一旦 OpenCV 后端不可用（运行期自检失败或构建时没链上），
// 预处理会静默返回"没有候选件"，表现为"感知一直没反应" —— 这个工具会先喊出来。
//
// 错误处理：所有异常在 main 内兜住，返回非零退出码而不是让 std::terminate 收拾。
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <string>
#include <vector>

#include "nvwa_facts/color.hpp"
#include "nvwa_facts/types.hpp"
#include "nvwa_br_perception_core/preprocess.hpp"

namespace
{
nvwa::facts::ImageFrame synthetic_frame(int width, int height)
{
  nvwa::facts::ImageFrame frame;
  frame.width = width;
  frame.height = height;
  frame.rgb.assign(
    static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 3U,
    static_cast<std::uint8_t>(0));
  for (std::size_t index = 0; index < frame.rgb.size(); index += 3U) {
    frame.rgb[index] = 30;  // 场地绿：既不是红也不是蓝
    frame.rgb[index + 1] = 70;
    frame.rgb[index + 2] = 30;
  }
  auto block = [&frame, width](int x0, int y0, int size, int red, int green, int blue) {
    for (int y = y0; y < y0 + size && y < frame.height; ++y) {
      for (int x = x0; x < x0 + size && x < frame.width; ++x) {
        const std::size_t offset =
          (static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
           static_cast<std::size_t>(x)) *
          3U;
        frame.rgb[offset] = static_cast<std::uint8_t>(red);
        frame.rgb[offset + 1] = static_cast<std::uint8_t>(green);
        frame.rgb[offset + 2] = static_cast<std::uint8_t>(blue);
      }
    }
  };
  const int scale = width >= 640 ? width / 848 + 1 : 1;
  block(200, 180, 120 * scale, 223, 34, 34);
  block(430, 180, 70 * scale, 50, 0, 255);
  block(600, 300, 60 * scale, 223, 34, 34);
  return frame;
}
}  // namespace
int main(int argc, char ** argv)
{
  int width = 640;
  int height = 480;
  int runs = 20;
  try {
    if (argc > 1) {
      width = std::stoi(argv[1]);
    }
    if (argc > 2) {
      height = std::stoi(argv[2]);
    }
    if (argc > 3) {
      runs = std::stoi(argv[3]);
    }
    if (width <= 0 || height <= 0 || runs <= 0) {
      std::cerr << "宽/高/重复次数必须是正整数\n";
      return EXIT_FAILURE;
    }
    const nvwa::facts::color::ChromaticityColorModel model;
    // ROI 取配置里的默认量级（0.02..0.98 / 0.05..0.95）：与真机一致，避免"只测了中间一小块"。
    const nvwa::perception::ImagePreprocessor preprocessor(model, {0.02, 0.05, 0.98, 0.95}, 60, true);
    const nvwa::facts::ImageFrame frame = synthetic_frame(width, height);

    std::cout << "ImagePreprocessor backend = " << preprocessor.backend() << '\n';
    std::cout << "frame = " << width << "x" << height << "，重复 " << runs << " 次\n";

    const std::size_t warmup = preprocessor.components(frame).size();  // 预热
    const auto started = std::chrono::steady_clock::now();
    std::size_t last_count = warmup;
    for (int index = 0; index < runs; ++index) {
      const std::vector<nvwa::perception::ColorComponent> components = preprocessor.components(frame);
      last_count = components.size();
      if (components.empty()) {
        std::cerr << "没有检出任一色块：后端可能不可用（backend=" << preprocessor.backend()
                  << "），或者合成帧尺寸太小导致色块被裁到 ROI 外\n";
        return EXIT_FAILURE;
      }
    }
    const auto finished = std::chrono::steady_clock::now();
    const double elapsed_ms =
      std::chrono::duration<double, std::milli>(finished - started).count() / runs;

    std::cout << "components(" << width << "x" << height << ") = " << elapsed_ms
              << " ms/frame，候选数 " << last_count << '\n';
    std::cout << "预算：一帧 2D 预处理 <= 50 ms（20 Hz + 余量）；本次 "
              << (elapsed_ms <= 50.0 ? "通过" : "超出") << '\n';

    // 附带把深度反投影也测一遍：它是另一条"与点数成正比"的路径。
    nvwa::facts::CameraIntrinsics intrinsics;
    intrinsics.fx = 447.0;
    intrinsics.fy = 447.0;
    intrinsics.cx = 424.0;
    intrinsics.cy = 240.0;
    nvwa::perception::DepthImage depth;
    depth.width = 848;
    depth.height = 480;
    depth.values.assign(848U * 480U, 1.0F);
    nvwa::perception::depth_to_points(depth, intrinsics, std::array<int, 4>{{0, 0, 9, 9}});
    const auto depth_started = std::chrono::steady_clock::now();
    std::size_t depth_points = 0;
    for (int index = 0; index < 5; ++index) {
      depth_points = nvwa::perception::depth_to_points(
                       depth, intrinsics, std::array<int, 4>{{100, 100, 399, 399}})
                       .size();
    }
    const auto depth_finished = std::chrono::steady_clock::now();
    const double depth_ms =
      std::chrono::duration<double, std::milli>(depth_finished - depth_started).count() / 5.0;
    std::cout << "depth_to_points(" << depth_points << " 点) = " << depth_ms << " ms\n";

    return elapsed_ms <= 50.0 ? EXIT_SUCCESS : EXIT_FAILURE;
  } catch (const std::exception & error) {
    std::cerr << "基准中断：" << error.what() << '\n';
    return EXIT_FAILURE;
  }
}
