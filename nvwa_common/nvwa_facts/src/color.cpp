#include "nvwa_facts/color.hpp"
#include <algorithm>
#include <cmath>
namespace nvwa::facts
{
  namespace color
  {
    std::optional<Chromaticity> Chromaticity::from_rgb(const Rgb &rgb)
    {
      const int total = rgb[0] + rgb[1] + rgb[2];
      if (total <= 0)
      {
        // 全黑像素没有色度（分母为 0）。返回 nullopt 而不是 (0,0,0)：
        // 后者会和"纯黑但合法"的样本混在一起拉低参考色度。
        return std::nullopt;
      }
      const double denominator = static_cast<double>(total);
      Chromaticity chroma;
      chroma.r = static_cast<double>(rgb[0]) / denominator;
      chroma.g = static_cast<double>(rgb[1]) / denominator;
      chroma.b = static_cast<double>(rgb[2]) / denominator;
      return chroma;
    }
    double Chromaticity::distance(const Chromaticity &other) const
    {
      return std::sqrt(
          (r - other.r) * (r - other.r) + (g - other.g) * (g - other.g) +
          (b - other.b) * (b - other.b));
    }

    bool FaceColorStat::is_pure() const
    {
      return up_face == UpFace::PURE_RED || up_face == UpFace::PURE_BLUE;
    }

    Chromaticity mean_chromaticity(const std::vector<Chromaticity> &samples)
    {
      if (samples.empty())
      {
        return Chromaticity{};
      }
      Chromaticity sum;
      for (const Chromaticity &sample : samples)
      {
        sum.r += sample.r;
        sum.g += sample.g;
        sum.b += sample.b;
      }
      const double count = static_cast<double>(samples.size());
      return Chromaticity{sum.r / count, sum.g / count, sum.b / count};
    }

    ChromaticityColorModel::ChromaticityColorModel(const ColorModelOptions &options)
        : options_(options)
    {
    }
    const ColorModelOptions &ChromaticityColorModel::options() const
    {
      return options_;
    }
    TeamColor ChromaticityColorModel::classify(const Rgb &rgb) const
    {
      if (rgb[0] + rgb[1] + rgb[2] < options_.min_sum)
      {
        return TeamColor::UNKNOWN; // 太暗：任何比值都是噪声
      }
      const std::optional<Chromaticity> chroma = Chromaticity::from_rgb(rgb);
      if (!chroma.has_value())
      {
        return TeamColor::UNKNOWN;
      }
      if (red_reference_.has_value() && blue_reference_.has_value())
      {
        const double red_distance = chroma->distance(*red_reference_);
        const double blue_distance = chroma->distance(*blue_reference_);
        if (std::min(red_distance, blue_distance) > REFERENCE_DISTANCE_MAX)
        {
          // 与两个参考色都不像：地面绿、木色围栏、皮肤、灰色墙面都落在这里。
          return TeamColor::UNKNOWN;
        }
        // 平局（完全等距）判蓝，与 Python 版的 `red if red < blue else blue` 一致。
        return red_distance < blue_distance ? TeamColor::RED : TeamColor::BLUE;
      }
      if (chroma->r >= options_.red_r_min &&
          chroma->r - chroma->g >= options_.red_r_minus_g_min &&
          chroma->r - chroma->b >= options_.red_r_minus_b_min)
      {
        return TeamColor::RED;
      }
      if (chroma->b >= options_.blue_b_min &&
          chroma->b - chroma->r >= options_.blue_b_minus_r_min &&
          chroma->b - chroma->g >= options_.blue_b_minus_g_min)
      {
        return TeamColor::BLUE;
      }
      return TeamColor::UNKNOWN;
    }

    std::pair<TeamColor, double> ChromaticityColorModel::color_ratio(const Rgb &rgb) const
    {
      const TeamColor color = classify(rgb);
      const std::optional<Chromaticity> chroma = Chromaticity::from_rgb(rgb);
      if (!chroma.has_value() || color == TeamColor::UNKNOWN)
      {
        return {TeamColor::UNKNOWN, 0.0};
      }
      if (color == TeamColor::RED)
      {
        return {color, std::max(0.0, chroma->r - chroma->b)};
      }
      return {color, std::max(0.0, chroma->b - chroma->r)};
    }

    std::vector<std::int8_t> ChromaticityColorModel::classify_array(
        const std::vector<Rgb> &pixels) const
    {
      std::vector<std::int8_t> labels(pixels.size(), 0);
      for (std::size_t index = 0; index < pixels.size(); ++index)
      {
        const TeamColor color = classify(pixels[index]);
        if (color == TeamColor::RED)
        {
          labels[index] = 1;
        }
        else if (color == TeamColor::BLUE)
        {
          labels[index] = 2;
        }
      }
      return labels;
    }

    FaceColorStat ChromaticityColorModel::classify_face(const std::vector<Rgb> &pixels) const
    {
      FaceColorStat stat;
      const int total = static_cast<int>(pixels.size());
      stat.sample_pixels = total;
      if (total < options_.min_samples)
      {
        // 样本太少：占比的统计误差比判据本身的余量还大。
        return stat;
      }

      int red = 0;
      int blue = 0;
      for (const Rgb &rgb : pixels)
      {
        const TeamColor color = classify(rgb);
        if (color == TeamColor::RED)
        {
          ++red;
        }
        else if (color == TeamColor::BLUE)
        {
          ++blue;
        }
      }
      const int colored = red + blue;
      const double coverage = static_cast<double>(colored) / static_cast<double>(total);
      if (colored == 0)
      {
        return stat;
      }

      const double red_ratio = static_cast<double>(red) / static_cast<double>(colored);
      const double blue_ratio = static_cast<double>(blue) / static_cast<double>(colored);

      if (coverage < options_.min_coverage)
      {
        // 覆盖率不足：可能是半边阴影、半边被夹爪挡住 -> 不作结论。
        // 置信度按 coverage*0.5 给，明确低于任何"可用"门限。
        stat.red_ratio = red_ratio;
        stat.blue_ratio = blue_ratio;
        stat.coverage = coverage;
        stat.confidence = coverage * 0.5;
        return stat;
      }

      if (red_ratio >= options_.pure_dominance)
      {
        stat.up_face = UpFace::PURE_RED;
      }
      else if (blue_ratio >= options_.pure_dominance)
      {
        stat.up_face = UpFace::PURE_BLUE;
      }
      else if (red_ratio >= options_.mixed_low && red_ratio <= options_.mixed_high)
      {
        stat.up_face = UpFace::MIXED;
      }
      else
      {
        // 灰区：既不像纯色、也不像对半分。**弃权**（UNKNOWN），交给多视角复测。
        stat.up_face = UpFace::UNKNOWN;
      }

      // 置信度：覆盖率越高越可信；越接近 0.5 的 MIXED 越可信，越接近纯色的越可信，
      // 恰恰是"卡在灰区"的最不可信。
      const double margin = std::max(red_ratio, blue_ratio) - 0.5; // 0=完全对半, 0.5=纯色
      const double separation = 1.0 - std::min(1.0, std::abs(margin - 0.35) / 0.35);
      double confidence = coverage * (0.6 + 0.4 * separation);
      confidence = std::max(0.0, std::min(1.0, confidence));
      if (stat.up_face == UpFace::UNKNOWN)
      {
        // 弃权结论必须自带低置信度，否则消费方会拿 UNKNOWN 当"有把握地不知道"去当依据。
        confidence *= 0.3;
      }
      stat.red_ratio = red_ratio;
      stat.blue_ratio = blue_ratio;
      stat.coverage = coverage;
      stat.confidence = confidence;
      return stat;
    }

    bool ChromaticityColorModel::calibrate_from_faces(
        const std::vector<Rgb> &red_reference_pixels,
        const std::vector<Rgb> &blue_reference_pixels)
    {
      std::vector<Chromaticity> red;
      std::vector<Chromaticity> blue;
      red.reserve(red_reference_pixels.size());
      blue.reserve(blue_reference_pixels.size());
      for (const Rgb &rgb : red_reference_pixels)
      {
        const std::optional<Chromaticity> chroma = Chromaticity::from_rgb(rgb);
        if (chroma.has_value())
        {
          red.push_back(*chroma);
        }
      }
      for (const Rgb &rgb : blue_reference_pixels)
      {
        const std::optional<Chromaticity> chroma = Chromaticity::from_rgb(rgb);
        if (chroma.has_value())
        {
          blue.push_back(*chroma);
        }
      }
      if (static_cast<int>(red.size()) < options_.min_samples ||
          static_cast<int>(blue.size()) < options_.min_samples)
      {
        // 样本不足：**不改变现有参考**。用少量脏样本覆盖参考，会让此后每一帧的
        // 分类都偏移，而且没有任何日志能指出"是从哪一帧开始错的"。
        return false;
      }
      const Chromaticity red_center = mean_chromaticity(red);
      const Chromaticity blue_center = mean_chromaticity(blue);
      if (red_center.distance(blue_center) < REFERENCE_SEPARATION_MIN)
      {
        // 两类样本几乎同色（例如把两块同一队的件都当成参考面）：阈值方法本身不成立，
        // 必须清空参考回到冷启动门限，而不是给出一组"看起来标定成功"的数。
        red_reference_.reset();
        blue_reference_.reset();
        return false;
      }
      red_reference_ = red_center;
      blue_reference_ = blue_center;
      return true;
    }

    bool ChromaticityColorModel::has_reference() const
    {
      return red_reference_.has_value() && blue_reference_.has_value();
    }

    std::optional<Chromaticity> ChromaticityColorModel::red_reference() const
    {
      return red_reference_;
    }

    std::optional<Chromaticity> ChromaticityColorModel::blue_reference() const
    {
      return blue_reference_;
    }

  } // namespace color
} // namespace nvwa::facts
