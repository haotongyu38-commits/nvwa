#include "meic_logo_pnp/logo_model.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <yaml-cpp/yaml.h>
namespace meic_logo_pnp
{
  namespace
  {
    const std::vector<cv::Point2d> kBigCm{
        {-5, 7}, {4.8, 7}, {-8.95, -1.5}, {9.3, -1.2}, {-7.4, -3.7}, {7, -3.6}, {-3.2, -8.3}, {3.5, -8}, {1.2, .7}};
    const std::vector<cv::Point2d> kSmallCm{
        {-2.3, 3.9}, {2.2, 3.8}, {-4.0, 0.6}, {4.2, 0.3}, {-3.4, -1.6}, {3.15, -1.55}, {-1.45, -3.7}, {1.61, -4.55}, {0.55, 0.45}};
    LogoModel from_cm(const std::string &name, const std::vector<cv::Point2d> &cm)
    {
      LogoModel m;
      m.name = name;
      for (const auto &p : cm)
      {
        m.points_m.emplace_back(p.x * .01, p.y * .01, 0);
      }
      m.span_m = max_pairwise_span_m(m.points_m);
      return m;
    }
    LogoModel g_active = from_cm("paperlogo_small", kSmallCm);
  } // namespace
  double max_pairwise_span_m(const std::vector<cv::Point3f> &points_m)
  {
    double best = 0.0;
    for (std::size_t i = 0; i < points_m.size(); ++i)
    {
      for (std::size_t j = i + 1; j < points_m.size(); ++j)
      {
        const cv::Point3f d = points_m[i] - points_m[j];
        const double dist = std::hypot(static_cast<double>(d.x), static_cast<double>(d.y),
                                       static_cast<double>(d.z));
        best = std::max(best, dist);
      }
    }
    return best;
  }
  LogoModel builtin_paperlogo_big() { return from_cm("paperlogo_big", kBigCm); }
  LogoModel builtin_paperlogo_small() { return from_cm("paperlogo_small", kSmallCm); }
  LogoModel load_logo_model(const std::string &path, std::string &error)
  {
    error.clear();
    std::ifstream probe(path);
    if (!probe.good())
    {
      error = "LOGO_MODEL_NOT_FOUND: " + path;
      return {};
    }
    try
    {
      const YAML::Node root = YAML::LoadFile(path);
      const auto pts = root["points"];
      if (!pts || !pts.IsSequence() || pts.size() != 9)
      {
        error = "LOGO_MODEL_BAD_POINTS: 需要 9 个点";
        return {};
      }
      LogoModel m;
      m.name = root["name"] ? root["name"].as<std::string>() : std::string("unnamed");
      m.reference_id = root["reference_id"] ? root["reference_id"].as<int>() : 8;
      const double z0 = root["plane_z_m"] ? root["plane_z_m"].as<double>() : 0.0;
      // 整体缩放：不想重画点表时，改一个数就能把尺寸对齐实物（打印缩放/量错时用）。
      const double scale = root["span_scale"] ? root["span_scale"].as<double>() : 1.0;
      for (const auto &node : pts)
      {
        const double x = node["x_cm"].as<double>() * .01 * scale;
        const double y = node["y_cm"].as<double>() * .01 * scale;
        m.points_m.emplace_back(x, y, z0);
      }
      if (m.reference_id < 0 || m.reference_id >= 9)
      {
        error = "LOGO_MODEL_BAD_REFERENCE_ID";
        return {};
      }
      m.span_m = max_pairwise_span_m(m.points_m);
      if (!(m.span_m > 0.0) || !std::isfinite(m.span_m))
      {
        error = "LOGO_MODEL_DEGENERATE";
        return {};
      }
      return m;
    }
    catch (const std::exception &e)
    {
      error = std::string("LOGO_MODEL_PARSE_ERROR: ") + e.what();
      return {};
    }
  }
  const LogoModel &active_logo_model() { return g_active; }
  void set_active_logo_model(const LogoModel &model)
  {
    if (model.points_m.size() == 9)
    {
      g_active = model;
    }
  }
} // namespace meic_logo_pnp
