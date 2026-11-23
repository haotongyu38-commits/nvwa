// logo 点表模型：把 9 点几何从代码里挪到 yaml，大/小两种纸 logo 各自一份。
//
// 为什么必须分开：点表决定 PnP 的尺度。用错一份（拿大号点表算小号 logo），
// 距离会按比例错 2.2 倍，而**所有下游都看不出异常** —— 位姿合法、RMS 很小、
// 只是数是错的。所以这里把点表变显式来源，不再由代码常量隐式决定。
#pragma once
#include <string>
#include <vector>
#include <opencv2/core.hpp>
namespace nvwa::logo
{
struct LogoModel
{
  std::string name;
  std::vector<cv::Point3f> points_m;
  int reference_id = 8;
  double span_m = 0.0;     // 点集最大点对距离，用于"点表选错了"的自检
};
// 最大点对距离：拿错点表时这个值与实测像素跨度对不上，可以被下游发现。
double max_pairwise_span_m(const std::vector<cv::Point3f> & points_m);
// 内置两份点表（跟 config/*.yaml 同值），测试与无配置文件场景使用。
LogoModel builtin_paperlogo_big();
LogoModel builtin_paperlogo_small();
// 从 yaml 读。失败时 error 非空且返回值 name 为空。
LogoModel load_logo_model(const std::string & path, std::string & error);
// 进程内当前使用的点表。默认是**小号**（与当前硬件一致）。
const LogoModel & active_logo_model();
void set_active_logo_model(const LogoModel & model);
}  // namespace nvwa::logo
