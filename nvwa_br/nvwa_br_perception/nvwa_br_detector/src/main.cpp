// 两个可执行文件共用的启动骨架。
//
// 为什么用编译期开关而不是两份 main.cpp
// ------------------------------------
// meic_vision_node 与 meic_vision_debug 的启动过程（初始化、异常兜底、关停）必须一致。
// 一旦拆成两份文件，其中一份迟早会落后（例如只在感知节点里加了"构造失败时打印修法"），
// 而这类差异在赛场上的表现是"调试窗口正常、感知节点静默退出"——最难查的一种。
// 所以骨架只有这一份，差别只在下面那个 #if 选哪个顶层函数。
//
// 用法（CMake 里两个 target 分别定义其中一个宏，见 CMakeLists.txt）：
//   -DMEIC_VISION_ENTRY_NODE  -> meic_vision_node
//   -DMEIC_VISION_ENTRY_DEBUG -> meic_vision_debug
#if !defined(MEIC_VISION_ENTRY_NODE) && !defined(MEIC_VISION_ENTRY_DEBUG)
#error "编译本文件必须定义 MEIC_VISION_ENTRY_NODE 或 MEIC_VISION_ENTRY_DEBUG（见 CMakeLists.txt）"
#endif

#include <cstdio>
#include <exception>

#include "nvwa_br_detector/debug_view.hpp"
#include "nvwa_br_detector/node.hpp"

namespace
{
int run(int argc, char ** argv)
{
  try {
#if defined(MEIC_VISION_ENTRY_NODE)
    return nvwa::detector::run_node(argc, argv);
#else
    return nvwa::detector::run_debug(argc, argv);
#endif
  } catch (const std::exception & error) {
    std::fprintf(stderr, "致命错误：%s\n", error.what());
    return 1;
  } catch (...) {
    std::fprintf(stderr, "致命错误：未知异常（不是 std::exception 派生类）\n");
    return 1;
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  return run(argc, argv);
}
