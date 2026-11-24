// 离线构建 TensorRT 引擎（对应你工程里 TRT::buildEngine 的用法）。
//
// 为什么必须离线：TensorRT 编译 YOLO11n 引擎需要几十秒到几分钟，而且引擎与
// **GPU 架构 / 驱动版本 / TensorRT 版本**绑定。放进 ROS 节点启动路径会让每次启动
// 卡住（还会在赛场上超时），所以拆成一条独立命令，部署时跑一次即可。
//
// 用法：
//   ros2 run nvwa_tr_servo logo_build_engine \
//     --onnx <fp32.onnx> [--engine <out.engine>] [--no-fp16]
//
// 不给 --engine 时写到 ~/.cache/nvwa_tr_servo/<模型名>_<GPU+TRT指纹>.engine，
// 与节点运行时的默认缓存路径一致，节点下次启动直接反序列化（毫秒级）。
#include <cstdio>
#include <cstring>
#include <string>

#include "nvwa_tr_servo/trt.hpp"

int main(int argc, char ** argv)
{
  std::string onnx;
  std::string engine;
  bool fp16 = true;
  for (int index = 1; index < argc; ++index) {
    if (std::strcmp(argv[index], "--onnx") == 0 && index + 1 < argc) {
      onnx = argv[++index];
    } else if (std::strcmp(argv[index], "--engine") == 0 && index + 1 < argc) {
      engine = argv[++index];
    } else if (std::strcmp(argv[index], "--no-fp16") == 0) {
      fp16 = false;
    } else if (std::strcmp(argv[index], "--help") == 0 || std::strcmp(argv[index], "-h") == 0) {
      std::printf(
        "用法：%s --onnx <fp32.onnx> [--engine <out.engine>] [--no-fp16]\n"
        "  --onnx    fp32 I/O 的 ONNX（fp16 模型先用 env/convert_onnx_fp32.py 转换）\n"
        "  --engine  输出引擎路径；默认 ~/.cache/nvwa_tr_servo/<模型名>_<指纹>.engine\n"
        "  --no-fp16 关闭 FP16 tactic（默认开启）\n", argv[0]);
      return 0;
    } else {
      std::printf("未知参数：%s（--help 看用法）\n", argv[index]);
      return 2;
    }
  }
  if (onnx.empty()) {
    std::printf("必须给 --onnx\n");
    return 2;
  }
  if (engine.empty()) {
    engine = nvwa::servo::TRT::default_engine_path(
      onnx, nvwa::servo::TRT::engine_fingerprint());
  }

  nvwa::servo::TRT trt;
  nvwa::servo::TrtBuildOptions options;
  options.enable_fp16 = fp16;
  std::printf("正在构建引擎：%s\n  输出：%s\n  FP16 tactic：%s\n", onnx.c_str(), engine.c_str(),
              fp16 ? "开" : "关");
  std::string error;
  if (!trt.build_engine(onnx, engine, options, error)) {
    std::printf("构建失败：%s\n", error.c_str());
    return 1;
  }
  // 立刻回读验证：能反序列化 + I/O 形状正确才算真正成功（只写文件成功不算）
  nvwa::servo::TRT verifier;
  if (!verifier.init(engine, error)) {
    std::printf("引擎已生成但无法加载：%s\n", error.c_str());
    return 1;
  }
  std::printf(
    "完成：输入 %dx%d（%s）、输出 %d×%d（%s）\n", verifier.input_width(),
    verifier.input_height(), verifier.input_name().c_str(), verifier.num_attributes(),
    verifier.num_anchors(), verifier.output_name().c_str());
  return 0;
}
