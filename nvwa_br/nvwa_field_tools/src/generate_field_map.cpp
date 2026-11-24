#include <yaml-cpp/yaml.h>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>
namespace fs = std::filesystem;
namespace
{
  std::vector<cv::Point2d> parsePolygon(const YAML::Node &node)
  {
    if (!node || !node.IsSequence() || node.size() < 3)
      throw std::runtime_error("polygon missing/invalid");
    std::vector<cv::Point2d> points;
    for (const auto &item : node)
    {
      if (!item.IsSequence() || item.size() != 2)
        throw std::runtime_error("polygon vertex must have 2 coordinates");
      const double x = item[0].as<double>(), y = item[1].as<double>();
      if (!std::isfinite(x) || !std::isfinite(y))
        throw std::runtime_error("nonfinite field coordinate");
      points.emplace_back(x, y);
    }
    return points;
  }
  std::vector<cv::Point> toPixels(const std::vector<cv::Point2d> &meters,
                                  const cv::Point2d &origin, double res, int height)
  {
    std::vector<cv::Point> output;
    for (const auto &p : meters)
      output.emplace_back(int(std::lround((p.x - origin.x) / res)),
                          height - 1 - int(std::lround((p.y - origin.y) / res)));
    return output;
  }
}
int main(int argc, char **argv)
{
  if (argc != 3)
  {
    std::cerr << "Usage: nvwa_generate_field_map field_geometry.yaml output_directory\n";
    return 2;
  }
  try
  {
    YAML::Node root = YAML::LoadFile(argv[1]);
    const double res = root["resolution_m"].as<double>();
    const auto originNode = root["origin_xy"];
    if (!(res > 0) || !originNode || !originNode.IsSequence() || originNode.size() != 2)
      throw std::runtime_error("Official map origin/resolution not supplied");
    cv::Point2d origin(originNode[0].as<double>(), originNode[1].as<double>());
    auto bounds = parsePolygon(root["bounds_polygon"]);
    double xmax = -INFINITY, ymax = -INFINITY;
    for (const auto &p : bounds)
    {
      if (p.x < origin.x || p.y < origin.y)
        throw std::runtime_error("field polygon falls outside grid origin");
      xmax = std::max(xmax, p.x);
      ymax = std::max(ymax, p.y);
    }
    const int width = int(std::ceil((xmax - origin.x) / res)) + 2;
    const int height = int(std::ceil((ymax - origin.y) / res)) + 2;
    if (width < 2 || height < 2 || double(width) * height > 5e7)
      throw std::runtime_error("unreasonable dimensions");
    cv::Mat occupied(height, width, CV_8UC1, cv::Scalar(205));
    cv::fillPoly(occupied, std::vector<std::vector<cv::Point>>{toPixels(bounds, origin, res, height)}, cv::Scalar(254));
    for (const char *name : {"obstacle_polygons", "keepout_polygons"})
    {
      const auto array = root[name];
      if (array && array.IsSequence())
        for (const auto &polygon : array)
        {
          auto p = parsePolygon(polygon);
          cv::fillPoly(occupied, std::vector<std::vector<cv::Point>>{toPixels(p, origin, res, height)}, cv::Scalar(0));
        }
    }
    fs::path out = argv[2];
    fs::create_directories(out);
    if (!cv::imwrite((out / "nvwa_field.pgm").string(), occupied))
      throw std::runtime_error("PGM image write failed");
    YAML::Emitter meta;
    meta << YAML::BeginMap;
    meta << YAML::Key << "image" << YAML::Value << "nvwa_field.pgm";
    meta << YAML::Key << "mode" << YAML::Value << "trinary";
    meta << YAML::Key << "resolution" << YAML::Value << res;
    meta << YAML::Key << "origin" << YAML::Value << YAML::Flow
         << YAML::BeginSeq << origin.x << origin.y << 0.0 << YAML::EndSeq;
    meta << YAML::Key << "negate" << YAML::Value << 0;
    meta << YAML::Key << "occupied_thresh" << YAML::Value << 0.65;
    meta << YAML::Key << "free_thresh" << YAML::Value << 0.196;
    meta << YAML::EndMap;
    std::ofstream stream(out / "nvwa_field.yaml");
    stream << meta.c_str() << "\n";
    if (!stream)
      throw std::runtime_error("Nav2 YAML write failed");
    std::cout << "Generated " << width << "x" << height << " official-geometry PGM grid\n";
  }
  catch (const std::exception &e)
  {
    std::cerr << "Refused field prior: " << e.what() << "\n";
    return 1;
  }
}
