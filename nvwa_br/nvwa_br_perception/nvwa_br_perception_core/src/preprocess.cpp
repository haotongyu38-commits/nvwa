#include "nvwa_br_perception_core/preprocess.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <tuple>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "nvwa_facts/geometry.hpp"
#include "nvwa_facts/tf.hpp"
#include "nvwa_br_perception_core/detail.hpp"

namespace nvwa::perception
{
  namespace
  {
    constexpr double kOutlierCellM = 0.10;

    constexpr int kOutlierMaxRings = 6;

  } // namespace

  // ---------------------------------------------------------------------------
  // ColorComponent
  // ---------------------------------------------------------------------------
  int ColorComponent::area_px() const
  {
    return (bbox[2] - bbox[0] + 1) * (bbox[3] - bbox[1] + 1);
  }

  double ColorComponent::edge_px() const
  {
    return static_cast<double>(std::max(bbox[2] - bbox[0], bbox[3] - bbox[1]));
  }

  bool ColorComponent::contains(double x, double y, double margin) const
  {
    return static_cast<double>(bbox[0]) - margin <= x && x <= static_cast<double>(bbox[2]) + margin &&
           static_cast<double>(bbox[1]) - margin <= y && y <= static_cast<double>(bbox[3]) + margin;
  }

  std::array<int, 4> ColorComponent::expanded(double ratio, int width, int height) const
  {
    const double dx = static_cast<double>(bbox[2] - bbox[0]) * ratio;
    const double dy = static_cast<double>(bbox[3] - bbox[1]) * ratio;
    return std::array<int, 4>{{
        std::max(0, static_cast<int>(static_cast<double>(bbox[0]) - dx)),
        std::max(0, static_cast<int>(static_cast<double>(bbox[1]) - dy)),
        std::min(width - 1, static_cast<int>(static_cast<double>(bbox[2]) + dx)),
        std::min(height - 1, static_cast<int>(static_cast<double>(bbox[3]) + dy)),
    }};
  }

  // ---------------------------------------------------------------------------
  // ColorComponentMask
  // ---------------------------------------------------------------------------
  std::size_t ColorComponentMask::count() const
  {
    std::size_t total = 0;
    for (const std::uint8_t value : data)
    {
      total += (value != 0U) ? 1U : 0U;
    }
    return total;
  }

  bool ColorComponentMask::at(int x, int y) const
  {
    const int local_x = x - x0;
    const int local_y = y - y0;
    if (local_x < 0 || local_y < 0 || local_x >= width || local_y >= height)
    {
      return false;
    }
    return data[static_cast<std::size_t>(local_y) * static_cast<std::size_t>(width) +
                static_cast<std::size_t>(local_x)] != 0U;
  }

  // ---------------------------------------------------------------------------
  // ImagePreprocessor
  // ---------------------------------------------------------------------------
  bool ImagePreprocessor::opencv_backend_available()
  {
    // 运行期自检：真的跑一次 4 邻域连通域，确认后端不是"编进来了但跑不起来"
    // （例如 OpenCV 动态库版本不匹配时会在首次调用处抛 cv::Exception）。
    // 结果缓存：这是启动期检查，不该出现在每帧的热路径上。
    static const bool available = []()
    {
      try
      {
        cv::Mat probe = cv::Mat::zeros(4, 4, CV_8UC1);
        probe.at<std::uint8_t>(1, 1) = 1;
        probe.at<std::uint8_t>(1, 2) = 1;
        cv::Mat labels;
        cv::Mat stats;
        cv::Mat centroids;
        const int count = cv::connectedComponentsWithStats(probe, labels, stats, centroids, 4, CV_32S);
        // 背景 + 一个 2 像素的连通域 = 2 个标签。不是 2 就说明后端行为不可信。
        return count == 2 && stats.at<int>(1, cv::CC_STAT_AREA) == 2;
      }
      catch (const cv::Exception &)
      {
        return false;
      }
    }();
    return available;
  }

  ImagePreprocessor::ImagePreprocessor(
      const common::color::ChromaticityColorModel &color, std::vector<double> roi_normalized,
      int min_pixels, bool prefer_cv2)
      : color_(color), roi_{}, min_pixels_(min_pixels)
  {
    if (roi_normalized.size() != 4U)
    {
      throw std::invalid_argument("roi_normalized 必须是 4 个归一化值 (x_min, y_min, x_max, y_max)");
    }
    for (std::size_t index = 0; index < 4; ++index)
    {
      roi_[index] = roi_normalized[index];
    }
    // prefer_cv2=false 表示"想退回纯 Python 实现"。回退路径未移植（见文件头说明），
    // 因此这里给一个显式的 "unavailable"，而不是偷偷用 OpenCV 假装回退了：
    // 静默地用另一条路径会让"性能对拍"失去意义。
    backend_ = (prefer_cv2 && opencv_backend_available()) ? "cv2" : "unavailable";
  }

  std::string ImagePreprocessor::backend() const
  {
    return backend_;
  }

  int ImagePreprocessor::min_pixels() const
  {
    return min_pixels_;
  }

  const common::color::ChromaticityColorModel &ImagePreprocessor::color_model() const
  {
    return color_;
  }

  std::array<int, 4> ImagePreprocessor::roi_pixels(const common::ImageFrame &frame) const
  {
    const int x0 = std::max(0, static_cast<int>(static_cast<double>(frame.width) * roi_[0]));
    const int y0 = std::max(0, static_cast<int>(static_cast<double>(frame.height) * roi_[1]));
    const int x1 = std::min(frame.width, static_cast<int>(static_cast<double>(frame.width) * roi_[2]));
    const int y1 = std::min(frame.height, static_cast<int>(static_cast<double>(frame.height) * roi_[3]));
    return std::array<int, 4>{{x0, y0, x1, y1}};
  }

  void ImagePreprocessor::build_masks(
      const common::ImageFrame &frame, const std::array<int, 4> &window,
      std::uint8_t *labels) const
  {
    const int x0 = window[0];
    const int y0 = window[1];
    const int x1 = window[2];
    const int y1 = window[3];
    const int width = x1 - x0;
    for (int y = y0; y < y1; ++y)
    {
      const std::uint8_t *row = frame.rgb.data() + (static_cast<std::size_t>(y) * frame.width + x0) * 3;
      std::uint8_t *out = labels + static_cast<std::size_t>(y - y0) * width;
      for (int x = 0; x < width; ++x)
      {
        const common::color::Rgb rgb{
            static_cast<int>(row[x * 3]), static_cast<int>(row[x * 3 + 1]),
            static_cast<int>(row[x * 3 + 2])};
        // 判据只来自颜色模型：本函数不复制任何阈值。1=红 / 2=蓝 / 0=背景，
        // 与 color::classify_array 的编码一致（单测逐像素对拍这一点）。
        const common::TeamColor color = color_.classify(rgb);
        out[x] = color == common::TeamColor::RED ? 1U : (color == common::TeamColor::BLUE ? 2U : 0U);
      }
    }
  }

  std::vector<ColorComponent> ImagePreprocessor::components(
      const common::ImageFrame &frame, int max_components) const
  {
    const ColorScanResult result = scan(frame, max_components);
    std::vector<ColorComponent> found;
    found.reserve(result.candidates.size());
    for (const ColorCandidate &candidate : result.candidates)
    {
      found.push_back(candidate.component);
    }
    return found;
  }

  ColorScanResult ImagePreprocessor::scan(
      const common::ImageFrame &frame, int max_components, const std::string &camera_id) const
  {
    ColorScanResult result;
    result.backend = backend_;
    frame.validate();
    if (backend_ != "cv2")
    {
      // 后端不可用时返回空而不是抛异常（理由见 components() 原注释）。
      result.status = "BACKEND_UNAVAILABLE";
      return result;
    }

    const std::array<int, 4> window = roi_pixels(frame);
    if (window[2] <= window[0] || window[3] <= window[1])
    {
      result.status = "ROI_EMPTY";
      return result;
    }
    const int width = window[2] - window[0];
    const int height = window[3] - window[1];
    result.stats.roi_total_pixels = width * height;
    std::vector<std::uint8_t> labels(static_cast<std::size_t>(width) * height, 0U);
    build_masks(frame, window, labels.data());
    // 原始色度命中统计：与最终组件列表**分离**，回答"完全没命中 / 命中了但被拒"。
    for (const std::uint8_t label : labels)
    {
      if (label == 1U)
      {
        ++result.stats.red_hit_pixels;
      }
      else if (label == 2U)
      {
        ++result.stats.blue_hit_pixels;
      }
    }

    const std::array<common::TeamColor, 2> teams{{common::TeamColor::RED, common::TeamColor::BLUE}};
    int candidate_id = 0;
    for (std::size_t mask_index = 0; mask_index < teams.size(); ++mask_index)
    {
      const std::uint8_t value = static_cast<std::uint8_t>(mask_index + 1);
      cv::Mat mask(height, width, CV_8UC1);
      bool any = false;
      for (int y = 0; y < height; ++y)
      {
        const std::uint8_t *row = labels.data() + static_cast<std::size_t>(y) * width;
        std::uint8_t *target = mask.ptr<std::uint8_t>(y);
        for (int x = 0; x < width; ++x)
        {
          const std::uint8_t hit = row[x] == value ? 1U : 0U;
          target[x] = hit;
          any = any || (hit != 0U);
        }
      }
      if (!any)
      {
        continue;
      }

      // connectivity=4：**必须**是 4 邻域（见头文件里"为什么不是 8 邻域"）。
      cv::Mat component_labels;
      cv::Mat stats;
      cv::Mat centroids;
      const int count =
          cv::connectedComponentsWithStats(mask, component_labels, stats, centroids, 4, CV_32S);
      if (mask_index == 0U)
      {
        result.stats.red_components_total = count - 1; // 0 是背景
      }
      else
      {
        result.stats.blue_components_total = count - 1;
      }
      for (int index = 1; index < count; ++index)
      { // 0 是背景
        const int left = stats.at<int>(index, cv::CC_STAT_LEFT);
        const int top = stats.at<int>(index, cv::CC_STAT_TOP);
        const int box_width = stats.at<int>(index, cv::CC_STAT_WIDTH);
        const int box_height = stats.at<int>(index, cv::CC_STAT_HEIGHT);
        const int area = stats.at<int>(index, cv::CC_STAT_AREA);

        ColorComponent component;
        component.color = teams[mask_index];
        // 转回整幅图坐标：Python 版的 bbox 是闭区间，cv2 给的是左上角 + 宽高。
        component.bbox = std::array<int, 4>{{left + window[0], top + window[1], left + box_width - 1 + window[0],
                                             top + box_height - 1 + window[1]}};
        component.pixel_count = area;
        component.centroid_px = std::array<double, 2>{{centroids.at<double>(index, 0) + static_cast<double>(window[0]),
                                                       centroids.at<double>(index, 1) + static_cast<double>(window[1])}};
        component.fill_ratio =
            static_cast<double>(area) / static_cast<double>(std::max(1, box_width * box_height));

        ColorCandidate candidate;
        candidate.candidate_id = candidate_id;
        candidate.camera_id = camera_id;
        candidate.capture_stamp_s = frame.stamp_s;
        candidate.frame_id = frame.frame_id;
        candidate.image_width = frame.width;
        candidate.image_height = frame.height;
        candidate.roi_pixels = window;
        candidate.component = component;

        if (area >= min_pixels_)
        {
          // 提取实际像素掩膜（bbox 相对，1 = 命中）。这是 T2 半透明覆盖的像素来源。
          ColorComponentMask component_mask;
          component_mask.width = box_width;
          component_mask.height = box_height;
          component_mask.x0 = left + window[0];
          component_mask.y0 = top + window[1];
          component_mask.data.assign(
              static_cast<std::size_t>(box_width) * static_cast<std::size_t>(box_height), 0U);
          for (int y = 0; y < box_height; ++y)
          {
            const int *label_row = component_labels.ptr<int>(top + y);
            std::uint8_t *out = component_mask.data.data() +
                                static_cast<std::size_t>(y) * static_cast<std::size_t>(box_width);
            for (int x = 0; x < box_width; ++x)
            {
              out[x] = (label_row[left + x] == index) ? 1U : 0U;
            }
          }
          candidate.mask = std::move(component_mask);
          result.candidates.push_back(std::move(candidate));
        }
        else
        {
          // 连通域存在但过小：保留几何/面积用于"COLOR_COMPONENT_TOO_SMALL"诊断，
          // mask 置空以控制内存（诊断只需要定位，不需要像素级掩膜）。
          ++result.stats.rejected_too_small;
          result.rejected.push_back(std::move(candidate));
        }
        ++candidate_id;
      }
    }

    // 稳定排序：像素数相同的两个块保持"红在前、蓝在后"的生成顺序（同 components()）。
    const auto by_area = [](const ColorCandidate &left, const ColorCandidate &right)
    {
      return left.component.pixel_count > right.component.pixel_count;
    };
    std::stable_sort(result.candidates.begin(), result.candidates.end(), by_area);
    std::stable_sort(result.rejected.begin(), result.rejected.end(), by_area);
    // 拒绝项上界：噪声可产生海量小连通域，诊断只需看最大的若干。
    if (result.rejected.size() > 64U)
    {
      result.rejected.resize(64U);
    }

    if (max_components >= 0 && static_cast<int>(result.candidates.size()) > max_components)
    {
      result.candidates.resize(static_cast<std::size_t>(max_components));
    }
    if (result.stats.red_hit_pixels + result.stats.blue_hit_pixels == 0)
    {
      result.status = "NO_PIXELS";
    }
    return result;
  }

  RawHitCounts ImagePreprocessor::raw_hit_counts(const common::ImageFrame &frame) const
  {
    RawHitCounts counts;
    frame.validate();
    counts.total_pixels = frame.width * frame.height;
    for (int y = 0; y < frame.height; ++y)
    {
      const std::uint8_t *row = frame.rgb.data() + static_cast<std::size_t>(y) * frame.width * 3U;
      for (int x = 0; x < frame.width; ++x)
      {
        const common::color::Rgb rgb{
            static_cast<int>(row[x * 3]), static_cast<int>(row[x * 3 + 1]),
            static_cast<int>(row[x * 3 + 2])};
        const common::TeamColor color = color_.classify(rgb);
        if (color == common::TeamColor::RED)
        {
          ++counts.red;
        }
        else if (color == common::TeamColor::BLUE)
        {
          ++counts.blue;
        }
      }
    }
    return counts;
  }
  // ---------------------------------------------------------------------------
  // RoiCloudProcessor
  // ---------------------------------------------------------------------------
  RoiCloudProcessor::RoiCloudProcessor(
      double voxel_size, double ground_distance_threshold, const common::Vec3 &ground_normal_hint,
      double ground_max_angle_deg, double ground_min_inlier_ratio, int ground_max_iterations,
      int outlier_k, double outlier_stddev)
      : voxel_size_(voxel_size),
        ground_threshold_(ground_distance_threshold),
        ground_normal_hint_(ground_normal_hint),
        ground_max_angle_deg_(ground_max_angle_deg),
        ground_min_inlier_ratio_(ground_min_inlier_ratio),
        ground_iterations_(ground_max_iterations),
        outlier_k_(outlier_k),
        outlier_stddev_(outlier_stddev)
  {
  }

  double RoiCloudProcessor::voxel_size() const
  {
    return voxel_size_;
  }

  std::pair<std::vector<common::Vec3>, int> RoiCloudProcessor::remove_dominant_plane(
      const std::vector<common::Vec3> &points) const
  {
    const common::geometry::PlaneFit fit = common::geometry::fit_plane_ransac(
        points, ground_threshold_, ground_iterations_,
        std::optional<common::Vec3>(ground_normal_hint_), ground_max_angle_deg_,
        ground_min_inlier_ratio_);
    if (!fit.plane.has_value())
    {
      return {points, 0};
    }
    const int removed = detail::count_inliers(fit.inliers);
    if (removed == 0)
    {
      return {points, 0};
    }
    return {detail::reject_inliers(points, fit.inliers), removed};
  }

  std::pair<std::vector<common::Vec3>, int> RoiCloudProcessor::remove_outliers(
      const std::vector<common::Vec3> &points) const
  {
    if (static_cast<int>(points.size()) <= outlier_k_ + 1)
    {
      // 点太少时统计量本身不可信（k 近邻平均距离的分布还没成形）-> 原样返回。
      return {points, 0};
    }

    // 空间哈希分桶，避免 O(n²)。
    std::map<std::tuple<int, int, int>, std::vector<int>> grid;
    auto key_of = [](const common::Vec3 &point)
    {
      return std::make_tuple(
          static_cast<int>(std::floor(point.x / kOutlierCellM)),
          static_cast<int>(std::floor(point.y / kOutlierCellM)),
          static_cast<int>(std::floor(point.z / kOutlierCellM)));
    };
    for (std::size_t index = 0; index < points.size(); ++index)
    {
      grid[key_of(points[index])].push_back(static_cast<int>(index));
    }

    std::vector<double> distances;
    distances.reserve(points.size());
    for (std::size_t index = 0; index < points.size(); ++index)
    {
      const common::Vec3 &point = points[index];
      const std::tuple<int, int, int> key = key_of(point);
      std::vector<int> candidates;
      int ring = 0;
      while (static_cast<int>(candidates.size()) < outlier_k_ + 1 && ring <= kOutlierMaxRings)
      {
        for (int ix = std::get<0>(key) - ring; ix <= std::get<0>(key) + ring; ++ix)
        {
          for (int iy = std::get<1>(key) - ring; iy <= std::get<1>(key) + ring; ++iy)
          {
            for (int iz = std::get<2>(key) - ring; iz <= std::get<2>(key) + ring; ++iz)
            {
              const auto bucket = grid.find(std::make_tuple(ix, iy, iz));
              if (bucket == grid.end())
              {
                continue;
              }
              candidates.insert(candidates.end(), bucket->second.begin(), bucket->second.end());
            }
          }
        }
        ++ring;
      }
      std::vector<double> local;
      local.reserve(candidates.size());
      for (const int other : candidates)
      {
        if (other == static_cast<int>(index))
        {
          continue;
        }
        local.push_back((points[static_cast<std::size_t>(other)] - point).norm());
      }
      if (static_cast<int>(local.size()) < outlier_k_)
      {
        // 邻域内点不够时退化为全局
        local.clear();
        for (std::size_t other = 0; other < points.size(); ++other)
        {
          if (other != index)
          {
            local.push_back((points[other] - point).norm());
          }
        }
      }
      std::sort(local.begin(), local.end());
      if (local.empty())
      {
        distances.push_back(std::numeric_limits<double>::infinity());
        continue;
      }
      const std::size_t take = std::min<std::size_t>(static_cast<std::size_t>(outlier_k_), local.size());
      double sum = 0.0;
      for (std::size_t position = 0; position < take; ++position)
      {
        sum += local[position];
      }
      distances.push_back(sum / static_cast<double>(take));
    }

    const double limit = detail::mean(distances) + outlier_stddev_ * detail::pstdev(distances);
    std::vector<common::Vec3> kept;
    kept.reserve(points.size());
    for (std::size_t index = 0; index < points.size(); ++index)
    {
      if (distances[index] <= limit)
      {
        kept.push_back(points[index]);
      }
    }
    return {kept, static_cast<int>(points.size()) - static_cast<int>(kept.size())};
  }

  RoiCloud RoiCloudProcessor::process(const std::vector<common::Vec3> &points, bool remove_ground) const
  {
    RoiCloud cloud;
    cloud.input_count = static_cast<int>(points.size());

    std::vector<common::Vec3> kept = points;
    if (remove_ground && kept.size() >= 12)
    {
      // 少于 12 点时平面拟合不可信（RANSAC 每次 3 点采样，内点比例统计没有意义），
      // 强行剔除容易把整个 ROI 都当"地面"删光。
      const std::pair<std::vector<common::Vec3>, int> filtered = remove_dominant_plane(kept);
      kept = filtered.first;
      cloud.removed_ground = filtered.second;
    }

    const std::vector<common::Vec3> downsampled = common::geometry::voxel_downsample(kept, voxel_size_);
    const std::pair<std::vector<common::Vec3>, int> filtered = remove_outliers(downsampled);
    cloud.points = filtered.first;
    cloud.removed_outliers = filtered.second;
    return cloud;
  }
  // ---------------------------------------------------------------------------
  // 深度图反投影
  // ---------------------------------------------------------------------------
  DepthStatistics depth_statistics(
      const DepthImage &depth, const std::array<int, 4> &bbox, double unit_scale,
      double max_range_m, double min_range_m, const ColorComponentMask *mask)
  {
    DepthStatistics stat;
    if (depth.width <= 0 || depth.height <= 0)
    {
      stat.status = "DEPTH_MISSING";
      return stat;
    }
    if (depth.values.size() != static_cast<std::size_t>(depth.width) * depth.height)
    {
      // 长度不符是数据损坏，不是"没有深度"：与 depth_to_points 一致地显式失败。
      throw std::invalid_argument(
          "DepthImage.values 长度(" + std::to_string(depth.values.size()) + ") 与 width*height(" +
          std::to_string(static_cast<std::size_t>(depth.width) * depth.height) + ") 不符");
    }

    const int x0 = std::max(0, bbox[0]);
    const int y0 = std::max(0, bbox[1]);
    const int x1 = std::min(depth.width - 1, bbox[2]);
    const int y1 = std::min(depth.height - 1, bbox[3]);
    if (x1 < x0 || y1 < y0)
    {
      stat.status = "ROI_EMPTY";
      return stat;
    }
    stat.total_count = (x1 - x0 + 1) * (y1 - y0 + 1);

    const bool have_mask = (mask != nullptr) && !mask->empty();
    std::vector<double> valid;
    std::vector<double> valid_masked;
    valid.reserve(static_cast<std::size_t>(stat.total_count));
    for (int v = y0; v <= y1; ++v)
    {
      const float *row = depth.values.data() + static_cast<std::size_t>(v) * depth.width;
      for (int u = x0; u <= x1; ++u)
      {
        // 分母口径：mask 存在时按 mask 内像素算，否则按矩形 ROI。
        const bool in_mask = !have_mask || mask->at(u, v);
        if (have_mask && in_mask)
        {
          ++stat.mask_pixel_count;
        }
        const double meters = static_cast<double>(row[u]) * unit_scale;
        // 0 = 无测量；NaN/Inf = 无效；超距 = 噪声大且无用于近距作业。
        if (!std::isfinite(meters) || meters < min_range_m || meters > max_range_m)
        {
          continue;
        }
        valid.push_back(meters);
        if (in_mask)
        {
          valid_masked.push_back(meters);
        }
      }
    }

    stat.sample_count = static_cast<int>(valid.size());
    stat.valid_ratio =
        stat.total_count > 0
            ? static_cast<double>(valid.size()) / static_cast<double>(stat.total_count)
            : 0.0;
    if (have_mask)
    {
      stat.mask_valid_ratio =
          stat.mask_pixel_count > 0
              ? static_cast<double>(valid_masked.size()) / static_cast<double>(stat.mask_pixel_count)
              : 0.0;
      // 几何拟合只用 mask 内的点，分位数统计必须同口径 —— 否则"桌面深度很好"会被
      // 当成"件可测"，而实际取到的点数寥寥。
      stat.distribution_uses_mask = !valid_masked.empty();
    }
    if (valid.empty())
    {
      stat.status = "DEPTH_INVALID";
      return stat;
    }

    // p10 / 中位 / p90：排序一次，线性插值分位（标准分位定义，偶数 n 的中位取两中值均值）。
    std::vector<double> sorted =
        stat.distribution_uses_mask ? valid_masked : valid;
    std::sort(sorted.begin(), sorted.end());
    const auto quantile = [&sorted](double rank)
    {
      if (sorted.size() == 1U)
      {
        return sorted[0];
      }
      const double position = rank * static_cast<double>(sorted.size() - 1U);
      const std::size_t lower = static_cast<std::size_t>(std::floor(position));
      const std::size_t upper = static_cast<std::size_t>(std::ceil(position));
      const double fraction = position - static_cast<double>(lower);
      return sorted[lower] * (1.0 - fraction) + sorted[upper] * fraction;
    };
    stat.p10_m = quantile(0.10);
    stat.median_m = quantile(0.50);
    stat.p90_m = quantile(0.90);
    stat.distance_m = stat.median_m;
    stat.status = "OK";
    return stat;
  }

  std::vector<common::Vec3> depth_to_points(
      const DepthImage &depth, const common::CameraIntrinsics &intrinsics,
      const std::optional<std::array<int, 4>> &bbox, double unit_scale, double max_range_m,
      const ColorComponentMask *mask)
  {
    if (depth.width <= 0 || depth.height <= 0)
    {
      return {};
    }
    if (depth.values.size() != static_cast<std::size_t>(depth.width) * depth.height)
    {
      // 长度不符时"读越界"比抛异常危险得多，因此显式失败。
      throw std::invalid_argument(
          "DepthImage.values 长度(" + std::to_string(depth.values.size()) + ") 与 width*height(" +
          std::to_string(static_cast<std::size_t>(depth.width) * depth.height) + ") 不符");
    }

    int x0 = 0;
    int y0 = 0;
    int x1 = depth.width - 1;
    int y1 = depth.height - 1;
    if (bbox.has_value())
    {
      x0 = std::max(0, (*bbox)[0]);
      y0 = std::max(0, (*bbox)[1]);
      x1 = std::min(depth.width - 1, (*bbox)[2]);
      y1 = std::min(depth.height - 1, (*bbox)[3]);
    }
    if (x1 < x0 || y1 < y0)
    {
      return {};
    }
    std::vector<common::Vec3> points;
    points.reserve(static_cast<std::size_t>(x1 - x0 + 1) * static_cast<std::size_t>(y1 - y0 + 1));
    const double fx = intrinsics.fx;
    const double fy = intrinsics.fy;
    const double cx = intrinsics.cx;
    const double cy = intrinsics.cy;
    if (!(fx > 0.0) || !(fy > 0.0))
    {
      // 内参未就绪（全 0）时反投影会得到 inf/NaN 点云，那比返回空更难查。
      return {};
    }
    for (int v = y0; v <= y1; ++v)
    {
      const float *row = depth.values.data() + static_cast<std::size_t>(v) * depth.width;
      for (int u = x0; u <= x1; ++u)
      {
        if (mask != nullptr && !mask->at(u, v))
        {
          // 掩膜约束：只取真实颜色命中像素（块的顶面），而不是整个膨胀 bbox。
          // 这是把"桌子背景"从几何归属里剔除的关键（T3/M2 几何可信）。
          continue;
        }
        const double z = static_cast<double>(row[u]) * unit_scale;
        if (!std::isfinite(z) || z <= 0.0 || z > max_range_m)
        {
          // 0 = 无测量；NaN = 无效；超距 = 噪声大且无用于近距作业。
          continue;
        }
        const double x = (static_cast<double>(u) - cx) * z / fx;
        const double y = (static_cast<double>(v) - cy) * z / fy;
        points.push_back(common::Vec3{x, y, z});
      }
    }
    return points;
  }
  std::vector<common::Vec3> points_in_projected_bbox(
      const std::vector<common::Vec3> &points, const std::array<int, 4> &bbox,
      const common::CameraIntrinsics &intrinsics, const std::string &frame_id,
      const std::string &camera_frame)
  {
    common::tf::require_frame(frame_id, camera_frame, "投影裁剪的点云");

    std::vector<common::Vec3> selected;
    selected.reserve(points.size());
    // 逐点算像素坐标是**纯算术**（三次乘除），不是"逐点构造对象"那种陷阱；
    // 关键是不要调 intrinsics.pixel_of（它返回 optional，且背后是同样的算术）。
    const double fx = intrinsics.fx;
    const double fy = intrinsics.fy;
    const double cx = intrinsics.cx;
    const double cy = intrinsics.cy;
    for (const common::Vec3 &point : points)
    {
      if (!(point.z > 1e-9))
      {
        continue;
      }
      const double u = fx * point.x / point.z + cx;
      const double v = fy * point.y / point.z + cy;
      if (static_cast<double>(bbox[0]) <= u && u <= static_cast<double>(bbox[2]) &&
          static_cast<double>(bbox[1]) <= v && v <= static_cast<double>(bbox[3]))
      {
        selected.push_back(point);
      }
    }
    return selected;
  }
} // namespace nvwa::perception
