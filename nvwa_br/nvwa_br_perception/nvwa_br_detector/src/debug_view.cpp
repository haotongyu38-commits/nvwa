#include "nvwa_br_detector/debug_view.hpp"
#include "nvwa_br_detector/target_display_state.hpp"

#include <algorithm>
#include <deque>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <ft2build.h>
#include FT_FREETYPE_H

#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <std_msgs/msg/string.hpp>

#include "nvwa_facts/config.hpp"
#include "nvwa_facts/rules.hpp"
#include "nvwa_facts/types.hpp"
#include "nvwa_br_perception_core/pipeline.hpp"
#include "nvwa_br_perception_core/transfer.hpp"
#include "nvwa_br_detector/node.hpp"

namespace nvwa::detector
{
namespace
{
namespace core = nvwa::perception;

Color3 sync_color(const SyncVerdict & verdict)
{
  if (verdict.state == SyncState::OK) {
    return OK;
  }
  if (verdict.allow_2d || verdict.allow_3d) {
    return WARN;
  }
  return BAD;
}

// ---------------------------------------------------------------------------
// 文本光栅化（FreeType）
// ---------------------------------------------------------------------------
constexpr const char * FONT_REGULAR = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc";
constexpr const char * FONT_BOLD = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc";
constexpr FT_Long FONT_FACE_INDEX = 2;
constexpr const char * FONT_FALLBACK = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf";

struct Glyph {
  int width = 0;
  int rows = 0;
  int left = 0;
  int top = 0;
  int advance = 0;
  std::vector<std::uint8_t> bitmap;
};

std::vector<std::uint32_t> decode_utf8(const std::string & text)
{
  std::vector<std::uint32_t> codepoints;
  codepoints.reserve(text.size());
  std::size_t index = 0;
  while (index < text.size()) {
    const unsigned char lead = static_cast<unsigned char>(text[index]);
    std::uint32_t codepoint = 0;
    int extra = 0;
    if (lead < 0x80U) {
      codepoint = lead;
      extra = 0;
    } else if ((lead & 0xE0U) == 0xC0U) {
      codepoint = lead & 0x1FU;
      extra = 1;
    } else if ((lead & 0xF0U) == 0xE0U) {
      codepoint = lead & 0x0FU;
      extra = 2;
    } else if ((lead & 0xF8U) == 0xF0U) {
      codepoint = lead & 0x07U;
      extra = 3;
    } else {
      codepoints.push_back(0xFFFDU);
      ++index;
      continue;
    }
    if (index + static_cast<std::size_t>(extra) >= text.size()) {
      codepoints.push_back(0xFFFDU);
      break;
    }
    bool valid = true;
    for (int offset = 1; offset <= extra; ++offset) {
      const unsigned char continuation = static_cast<unsigned char>(text[index + static_cast<std::size_t>(offset)]);
      if ((continuation & 0xC0U) != 0x80U) {
        valid = false;
        break;
      }
      codepoint = (codepoint << 6U) | (continuation & 0x3FU);
    }
    codepoints.push_back(valid ? codepoint : 0xFFFDU);
    index += static_cast<std::size_t>(extra) + 1U;
  }
  return codepoints;
}

class TextRenderer
{
public:
  static TextRenderer & instance()
  {
    static TextRenderer renderer;
    return renderer;
  }

  bool available() const { return regular_ != nullptr; }

  int text_width(const std::string & text, int size, bool bold)
  {
    FT_Face face = bold ? bold_ : regular_;
    if (face == nullptr) {
      return static_cast<int>(decode_utf8(text).size()) * (size / 2 + 1);
    }
    FT_Set_Pixel_Sizes(face, 0, static_cast<FT_UInt>(size));
    int width = 0;
    for (const std::uint32_t codepoint : decode_utf8(text)) {
      if (codepoint == '\n') {
        continue;
      }
      if (FT_Load_Char(face, codepoint, FT_LOAD_DEFAULT) != 0) {
        continue;
      }
      width += static_cast<int>(face->glyph->advance.x >> 6);
    }
    return width;
  }

  void draw(
    cv::Mat & canvas, int x, int y_top, const std::string & text, int size, Color3 color,
    bool bold)
  {
    FT_Face face = bold ? bold_ : regular_;
    if (face == nullptr) {
      draw_legacy(canvas, x, y_top + size, text, size, color);
      return;
    }
    FT_Set_Pixel_Sizes(face, 0, static_cast<FT_UInt>(size));
    const int ascent = static_cast<int>(face->size->metrics.ascender >> 6);
    const int baseline = y_top + ascent;
    int pen_x = x;
    for (const std::uint32_t codepoint : decode_utf8(text)) {
      if (codepoint == '\n') {
        continue;
      }
      const Glyph * glyph = cached_glyph(face, codepoint, size, bold);
      if (glyph == nullptr) {
        continue;
      }
      blend(canvas, *glyph, pen_x, baseline, color);
      pen_x += glyph->advance;
    }
  }

private:
  TextRenderer()
  {
    if (FT_Init_FreeType(&library_) != 0) {
      library_ = nullptr;
      return;
    }
    regular_ = open_face(FONT_REGULAR, FONT_FACE_INDEX);
    if (regular_ == nullptr) {
      regular_ = open_face(FONT_FALLBACK, 0);
      bold_ = regular_;
      return;
    }
    bold_ = open_face(FONT_BOLD, FONT_FACE_INDEX);
    if (bold_ == nullptr) {
      bold_ = regular_;
    }
  }

  ~TextRenderer()
  {
    if (regular_ != nullptr && regular_ != bold_) {
      FT_Done_Face(regular_);
    }
    if (bold_ != nullptr) {
      FT_Done_Face(bold_);
    }
    if (library_ != nullptr) {
      FT_Done_FreeType(library_);
    }
  }

  TextRenderer(const TextRenderer &) = delete;
  TextRenderer & operator=(const TextRenderer &) = delete;

  FT_Face open_face(const char * path, FT_Long index)
  {
    FT_Face face = nullptr;
    if (FT_New_Face(library_, path, index, &face) != 0) {
      // index 不存在（某些发行版的 ttc 只有 1 个 face）时退回 index 0：
      // 字形可能不是简体中文，但比"整个窗口没有字"好。
      if (FT_New_Face(library_, path, 0, &face) != 0) {
        return nullptr;
      }
    }
    return face;
  }

  const Glyph * cached_glyph(FT_Face face, std::uint32_t codepoint, int size, bool bold)
  {
    const std::uint64_t key =
      (static_cast<std::uint64_t>(bold ? 1U : 0U) << 56U) ^
      (static_cast<std::uint64_t>(static_cast<unsigned int>(size)) << 21U) ^
      static_cast<std::uint64_t>(codepoint);
    const auto found = glyphs_.find(key);
    if (found != glyphs_.end()) {
      return &found->second;
    }
    if (FT_Load_Char(face, codepoint, FT_LOAD_RENDER) != 0) {
      return nullptr;
    }
    const FT_GlyphSlot slot = face->glyph;
    Glyph glyph;
    glyph.width = static_cast<int>(slot->bitmap.width);
    glyph.rows = static_cast<int>(slot->bitmap.rows);
    glyph.left = slot->bitmap_left;
    glyph.top = slot->bitmap_top;
    glyph.advance = static_cast<int>(slot->advance.x >> 6);
    if (slot->bitmap.buffer != nullptr && glyph.width > 0 && glyph.rows > 0) {
      glyph.bitmap.resize(static_cast<std::size_t>(glyph.width) * static_cast<std::size_t>(glyph.rows));
      for (int row = 0; row < glyph.rows; ++row) {
        const unsigned char * source =
          slot->bitmap.buffer + static_cast<std::ptrdiff_t>(row) * slot->bitmap.pitch;
        std::uint8_t * target = glyph.bitmap.data() + static_cast<std::ptrdiff_t>(row) * glyph.width;
        for (int column = 0; column < glyph.width; ++column) {
          target[column] = *(source + column);
        }
      }
    }
    const auto inserted = glyphs_.emplace(key, std::move(glyph));
    return &inserted.first->second;
  }

  static void blend(cv::Mat & canvas, const Glyph & glyph, int pen_x, int baseline, Color3 color)
  {
    if (canvas.empty() || canvas.type() != CV_8UC3) {
      return;
    }
    for (int row = 0; row < glyph.rows; ++row) {
      const int y = baseline - glyph.top + row;
      if (y < 0 || y >= canvas.rows) {
        continue;
      }
      std::uint8_t * line = canvas.ptr<std::uint8_t>(y);
      for (int column = 0; column < glyph.width; ++column) {
        const int x = pen_x + glyph.left + column;
        if (x < 0 || x >= canvas.cols) {
          continue;
        }
        const int alpha = glyph.bitmap[static_cast<std::size_t>(row) * glyph.width + column];
        if (alpha == 0) {
          continue;
        }
        const int inverse = 255 - alpha;
        for (int channel = 0; channel < 3; ++channel) {
          // BGR：0=B 1=G 2=R
          const int source = channel == 0 ? color.b : (channel == 1 ? color.g : color.r);
          std::uint8_t & destination = line[x * 3 + channel];
          destination = static_cast<std::uint8_t>(
            (source * alpha + static_cast<int>(destination) * inverse) / 255);
        }
      }
    }
  }

  static void draw_legacy(
    cv::Mat & canvas, int x, int baseline, const std::string & text, int size, Color3 color)
  {
    std::string ascii;
    ascii.reserve(text.size());
    for (const char raw : text) {
      ascii += (static_cast<unsigned char>(raw) < 0x80U) ? raw : '?';
    }
    const double scale = std::max(0.3, static_cast<double>(size) / 32.0);
    cv::putText(
      canvas, ascii, cv::Point(x, baseline), cv::FONT_HERSHEY_SIMPLEX, scale, bgr(color), 1,
      cv::LINE_AA);
  }

  FT_Library library_ = nullptr;
  FT_Face regular_ = nullptr;
  FT_Face bold_ = nullptr;
  std::map<std::uint64_t, Glyph> glyphs_;
};

TextRenderer & text_renderer() { return TextRenderer::instance(); }

std::string tower_state_label(std::uint8_t code)
{
  for (const auto & entry : TOWER_STATE_CODE) {
    if (entry.code == code) {
      return common::to_string(entry.state);
    }
  }
  return "UNKNOWN";
}

std::string source_level_label(std::uint8_t code)
{
  switch (code) {
    case 0:
      return common::label(common::SourceLevel::L0_ROI_3D);
    case 1:
      return common::label(common::SourceLevel::L1_2D_DEPTH);
    case 2:
      return common::label(common::SourceLevel::L2_SINGLE_3D);
    default:
      return common::label(common::SourceLevel::L3_PRIOR);
  }
}

Color3 piece_color(const PieceFacts & item){
  if (item.color == 1U) {
    return PIECE_RED;
  }
  if (item.color == 2U) {
    return PIECE_BLUE;
  }
  return DIM;
}

std::string piece_label(const PieceFacts & item)
{
  std::string label = (item.kind == 1U) ? "350" : "200";
  if (item.color == 1U) {
    label += "红";
  } else if (item.color == 2U) {
    label += "蓝";
  } else {
    label += "?";
  }
  if (item.up_face == 3U) {
    // 3 = MIXED（半红半蓝）：这是开赛默认朝向（4.1.4），必须翻转才能封顶。
    label += " · 侧面朝上->需翻转";
  } else if (item.up_face == 1U || item.up_face == 2U) {
    label += " · 纯色可封顶";
  }
  if (!item.graspable) {
    label += " · 不可抓";
  }
  return label;
}

std::string truncate_utf8(const std::string & text, std::size_t max_codepoints)
{
  const std::vector<std::uint32_t> codepoints = decode_utf8(text);
  if (codepoints.size() <= max_codepoints) {
    return text;
  }
  std::string out;
  std::size_t taken = 0;
  std::size_t index = 0;
  while (index < text.size() && taken < max_codepoints) {
    const unsigned char lead = static_cast<unsigned char>(text[index]);
    std::size_t length = 1;
    if ((lead & 0xE0U) == 0xC0U) {
      length = 2;
    } else if ((lead & 0xF0U) == 0xE0U) {
      length = 3;
    } else if ((lead & 0xF8U) == 0xF0U) {
      length = 4;
    }
    out.append(text, index, std::min(length, text.size() - index));
    index += length;
    ++taken;
  }
  return out;
}

void draw_rect_outline(cv::Mat & canvas, const Box & box, Color3 color, int thickness)
{
  // 裁到画布内再画：越界矩形在部分 OpenCV 版本上会被静默裁剪，在另一些版本上
  // 会画到相邻区域，调试工具"偶发花屏"就是这么来的。
  const int x0 = std::max(0, box.x - 1);
  const int y0 = std::max(0, box.y - 1);
  const int x1 = std::min(canvas.cols - 1, box.x + box.w);
  const int y1 = std::min(canvas.rows - 1, box.y + box.h);
  if (x1 <= x0 || y1 <= y0) {
    return;
  }
  cv::rectangle(canvas, cv::Rect(cv::Point(x0, y0), cv::Point(x1, y1)), bgr(color), thickness);
}

void fill_rect(cv::Mat & canvas, int x, int y, int width, int height, Color3 color)
{
  const int x0 = std::max(0, x);
  const int y0 = std::max(0, y);
  const int x1 = std::min(canvas.cols, x + width);
  const int y1 = std::min(canvas.rows, y + height);
  if (x1 <= x0 || y1 <= y0) {
    return;
  }
  cv::rectangle(canvas, cv::Rect(cv::Point(x0, y0), cv::Point(x1 - 1, y1 - 1)), bgr(color), cv::FILLED);
}

void paste_into(cv::Mat & canvas, const cv::Mat & source, int x, int y)
{
  if (canvas.empty() || source.empty()) {
    return;
  }
  if (x < 0 || y < 0 || x + source.cols > canvas.cols || y + source.rows > canvas.rows) {
    return;
  }
  if (canvas.type() != source.type()) {
    return;
  }
  source.copyTo(canvas(cv::Rect(x, y, source.cols, source.rows)));
}

void draw_text(
  cv::Mat & canvas, int x, int y, const std::string & text, int size, Color3 color,
  bool bold = false)
{
  text_renderer().draw(canvas, x, y, text, size, color, bold);
}

int text_width(const std::string & text, int size, bool bold = false)
{
  return text_renderer().text_width(text, size, bold);
}

// ---------------------------------------------------------------------------
// 四块面板
// ---------------------------------------------------------------------------
bool center_depth_m(const cv::Mat & depth, double & out_m, double & out_ratio);

void draw_header(cv::Mat & canvas, const DebugFrame & frame)
{
  fill_rect(canvas, 0, 0, CANVAS_W, HEADER_H, PANEL);
  draw_text(canvas, PAD, 12, "MEIC_vision · 感知调试窗口", 24, FG, true);

  struct Chip {
    std::string text;
    Color3 color;
  };
  std::vector<Chip> chips;
  chips.push_back({"本队 " + frame.status.team, ACCENT});
  // 后端不是 cv2 时用告警色：那意味着每帧慢约 400 ms，扫描频率根本达不到标称值。
  chips.push_back({"2D " + frame.status.backend, frame.status.backend == "cv2" ? OK : WARN});
  if (frame.status.static_for.has_value()) {
    const double still = *frame.status.static_for;
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "静止 %.2fs", still);
    // 0.3 s 是 I1 的门限：不到它的时候任何位姿都不允许用于操作。
    chips.push_back({buffer, still >= 0.30 ? OK : WARN});
  }
  if (frame.status.fps.has_value()) {
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "%.0f Hz", *frame.status.fps);
    chips.push_back({buffer, DIM});
  }
  if (frame.status.scan_ms.has_value()) {
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "扫描 %.1fms", *frame.status.scan_ms);
    chips.push_back({buffer, *frame.status.scan_ms > 50.0 ? WARN : DIM});
  }
  {
    const std::string & prod = frame.status.prod_debug;
    Color3 color = DIM;
    if (prod == "OK") {
      color = OK;
    } else if (prod == "STALE_OVERLAY") {
      color = BAD;
    }
    chips.push_back({"生产 " + prod, color});
  }
  {
    // 距离 chip：与图像中心处的十字线读数同源，头部和画面不会互相打架。
    double center_m = 0.0;
    double ratio = 0.0;
    char buffer[64];
    if (center_depth_m(frame.depth, center_m, ratio)) {
      std::snprintf(buffer, sizeof(buffer), "距离 %.2f m", center_m);
      chips.push_back({buffer, (center_m >= 0.5 && center_m <= 2.5) ? OK : WARN});
    } else {
      chips.push_back({"距离 --", BAD});
    }
  }
  chips.push_back({"事件 " + std::to_string(frame.events.size()), DIM});

  int x = PAD;
  for (const auto & chip : chips) {
    const int width = text_width(chip.text, 18) + 20;
    if (x + width >= CANVAS_W) {
      break;
    }
    // 圆角矩形在 OpenCV 里没有对应图元；改画直角框并保留 10px 内边距，
    // 视觉效果一致、代码少一半（圆角是纯装饰，不值得为它引入路径绘制）。
    cv::rectangle(
      canvas, cv::Rect(cv::Point(x, 38), cv::Point(std::min(CANVAS_W - 1, x + width), 62)),
      bgr(chip.color), 1);
    draw_text(canvas, x + 10, 42, chip.text, 18, chip.color);
    x += width + 10;
  }
}


// ---------------------------------------------------------------------------
// 中心距离读数
// ---------------------------------------------------------------------------
// 现场最常被问的一个数就是"我现在离物体多远"。以前只能靠卷尺量，量一次动一次。
// 这里直接把深度图中心窗口的中位深度打到窗口上：相机对准方块时，读到的就是
// 相机到方块顶面的距离，可以一边挪相机一边看数。
bool center_depth_m(const cv::Mat & depth, double & out_m, double & out_ratio)
{
  out_m = 0.0;
  out_ratio = 0.0;
  if (depth.empty() || depth.type() != CV_32FC1) {
    return false;
  }
  // 窗口取短边的 1/24（720p 下约 30x30），太小会被噪点带偏，太大又会被背景和
  // 地面稀释。深度相机在 1 m 处的测距噪声是毫米级，30x30 足够稳定。
  const int half = std::max(8, std::min(depth.cols, depth.rows) / 24);
  const int cx = depth.cols / 2;
  const int cy = depth.rows / 2;
  const int x0 = std::max(0, cx - half);
  const int x1 = std::min(depth.cols, cx + half);
  const int y0 = std::max(0, cy - half);
  const int y1 = std::min(depth.rows, cy + half);
  const int total = (x1 - x0) * (y1 - y0);
  if (total <= 0) {
    return false;
  }
  std::vector<float> values;
  values.reserve(static_cast<std::size_t>(total));
  for (int row = y0; row < y1; ++row) {
    const float * line = depth.ptr<float>(row);
    for (int column = x0; column < x1; ++column) {
      const float value = line[column];
      // 与 depth_statistics 保持同一有效区间，避免两处口径不一致。
      if (value >= 0.05F && value <= 4.0F) {
        values.push_back(value);
      }
    }
  }
  out_ratio = static_cast<double>(values.size()) / static_cast<double>(total);
  if (values.empty()) {
    return false;
  }
  const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
  std::nth_element(values.begin(), middle, values.end());
  out_m = static_cast<double>(*middle);
  return true;
}

void draw_image_area(cv::Mat & canvas, const DebugFrame & frame)
{
  draw_rect_outline(canvas, RGB_BOX, FAINT, 1);
  if (frame.rgb.empty()) {
    draw_text(canvas, RGB_BOX.x + 12, RGB_BOX.y + 12, "相机未就绪（等待 head rgb）", 20, WARN);
    return;
  }
  const int width = RGB_BOX.w;
  const int height = RGB_BOX.h;
  cv::Mat thumbnail;
  cv::resize(frame.rgb, thumbnail, cv::Size(width, height), 0.0, 0.0, cv::INTER_LINEAR);
  if (thumbnail.type() != CV_8UC3) {
    return;
  }
  paste_into(canvas, thumbnail, RGB_BOX.x, RGB_BOX.y);

  const double scale_x = static_cast<double>(width) / static_cast<double>(frame.rgb.cols);
  const double scale_y = static_cast<double>(height) / static_cast<double>(frame.rgb.rows);
  for (const auto & item : frame.pieces) {
    if (!item.image_bbox_valid) {
      // 没有像素框（几何降级路径）不是错误：跳过框，标签仍然在下面的清单里。
      continue;
    }
    const Color3 color = piece_color(item);
    const int x0 = RGB_BOX.x + static_cast<int>(static_cast<double>(item.image_bbox[0]) * scale_x);
    const int y0 = RGB_BOX.y + static_cast<int>(static_cast<double>(item.image_bbox[1]) * scale_y);
    const int x1 = RGB_BOX.x + static_cast<int>(static_cast<double>(item.image_bbox[2]) * scale_x);
    const int y1 = RGB_BOX.y + static_cast<int>(static_cast<double>(item.image_bbox[3]) * scale_y);
    cv::rectangle(
      canvas,
      cv::Rect(cv::Point(std::max(RGB_BOX.x, x0), std::max(RGB_BOX.y, y0)),
               cv::Point(std::min(RGB_BOX.x + RGB_BOX.w - 1, x1),
                         std::min(RGB_BOX.y + RGB_BOX.h - 1, y1))),
      bgr(color), 3);
    const std::string label = piece_label(item);
    const int label_width = text_width(label, 16) + 10;
    const int top = std::max(RGB_BOX.y, y0 - 22);
    fill_rect(canvas, x0, top, label_width, 20, PANEL);
    draw_text(canvas, x0 + 5, top + 2, label, 16, color);
  }

  // 中心十字线 + 距离：把"相机到正前方物体"的距离直接读出来。
  double center_m = 0.0;
  double ratio = 0.0;
  const bool has_depth = center_depth_m(frame.depth, center_m, ratio);
  const int ccx = RGB_BOX.x + RGB_BOX.w / 2;
  const int ccy = RGB_BOX.y + RGB_BOX.h / 2;
  cv::line(canvas, cv::Point(ccx - 24, ccy), cv::Point(ccx - 8, ccy), bgr(FG), 2);
  cv::line(canvas, cv::Point(ccx + 8, ccy), cv::Point(ccx + 24, ccy), bgr(FG), 2);
  cv::line(canvas, cv::Point(ccx, ccy - 24), cv::Point(ccx, ccy - 8), bgr(FG), 2);
  cv::line(canvas, cv::Point(ccx, ccy + 8), cv::Point(ccx, ccy + 24), bgr(FG), 2);
  char distance_text[96];
  Color3 distance_color = BAD;
  if (has_depth) {
    std::snprintf(distance_text, sizeof(distance_text), "中心距离 %.2f m  (有效 %.0f%%)",
                  center_m, ratio * 100.0);
    // 0.5~2.5 m 是这台相机做 350 mm 块几何的有效区间（见 docs/audit/field_test_plan.md）。
    distance_color = (center_m >= 0.5 && center_m <= 2.5) ? OK : WARN;
  } else {
    std::snprintf(distance_text, sizeof(distance_text), "中心距离 -- (无有效深度)");
  }
  const int distance_width = text_width(distance_text, 20, true) + 16;
  const int box_x = std::min(RGB_BOX.x + RGB_BOX.w - distance_width - 8, ccx + 30);
  const int box_y = std::min(RGB_BOX.y + RGB_BOX.h - 30, ccy + 16);
  fill_rect(canvas, box_x, box_y, distance_width, 28, PANEL);
  draw_text(canvas, box_x + 8, box_y + 3, distance_text, 20, distance_color, true);
}

cv::Mat false_color(const cv::Mat & gray)
{
  cv::Mat colored(gray.rows, gray.cols, CV_8UC3);
  for (int row = 0; row < gray.rows; ++row) {
    const std::uint8_t * source = gray.ptr<std::uint8_t>(row);
    std::uint8_t * target = colored.ptr<std::uint8_t>(row);
    for (int column = 0; column < gray.cols; ++column) {
      const int value = source[column];
      const int red = std::min(255, value * 2);
      const int green = std::max(0, 255 - std::abs(value - 128) * 2);
      const int blue = std::max(0, 255 - value * 2);
      target[column * 3 + 0] = static_cast<std::uint8_t>(blue);
      target[column * 3 + 1] = static_cast<std::uint8_t>(green);
      target[column * 3 + 2] = static_cast<std::uint8_t>(red);
    }
  }
  return colored;
}

void draw_depth_area_in(
  cv::Mat & canvas, const Box & box, const cv::Mat & depth,
  const SyncVerdict & verdict, const std::string & title)
{
  draw_rect_outline(canvas, box, FAINT, 1);
  draw_text(canvas, box.x + 8, box.y - 22, title, 16, FAINT);
  // 状态码：深度"有图"和"能用于三维"是两件事。深度伪彩正常但门控说不可画时，
  // 必须在这里也标出来，否则看画面会以为三维叠加缺失是程序忘了画。
  if (!verdict.code.empty()) {
    const int chip_w = text_width(verdict.code, 15) + 12;
    const int chip_x = std::max(box.x, box.x + box.w - chip_w - 6);
    fill_rect(canvas, chip_x, box.y + 6, chip_w, 19, PANEL);
    draw_text(canvas, chip_x + 6, box.y + 8, verdict.code, 15, sync_color(verdict), true);
  }
  if (depth.empty() || depth.type() != CV_32FC1) {
    draw_text(canvas, box.x + 12, box.y + 34, "深度未就绪", 20, WARN);
    return;
  }

  std::vector<float> valid_values;
  valid_values.reserve(static_cast<std::size_t>(depth.rows) * static_cast<std::size_t>(depth.cols) / 2U);
  // 有效区间 0.05–4.0 m：近于 5 cm 是相机自身的盲区（D435i min-z），
  // 远于 4 m 的点在本任务里没有用且噪声极大。上下界写死是有意的：
  // 按实测极值归一化会被一个飞点拉满，整幅图变成一片同色。
  for (int row = 0; row < depth.rows; ++row) {
    const float * line = depth.ptr<float>(row);
    for (int column = 0; column < depth.cols; ++column) {
      const float value = line[column];
      if (std::isfinite(value) && value > 0.05F && value < 4.0F) {
        valid_values.push_back(value);
      }
    }
  }
  if (valid_values.empty()) {
    draw_text(canvas, box.x + 12, box.y + 12, "深度全部无效（检查曝光/距离）", 20, BAD);
    return;
  }
  // 2%/98% 分位数而不是 min/max：玻璃反光与金属高光会造成少量极端值，
  // 用极值归一化会让 99% 的画面挤在一个色阶里，看不出层次。
  const std::size_t low_index = valid_values.size() / 50U;
  const std::size_t high_index = valid_values.size() - 1U - valid_values.size() / 50U;
  std::nth_element(valid_values.begin(), valid_values.begin() + static_cast<std::ptrdiff_t>(low_index), valid_values.end());
  const float low = valid_values[low_index];
  std::nth_element(valid_values.begin(), valid_values.begin() + static_cast<std::ptrdiff_t>(high_index), valid_values.end());
  const float high = valid_values[high_index];
  const float span = std::max(high - low, 1e-6F);

  cv::Mat gray(depth.rows, depth.cols, CV_8UC1, cv::Scalar(0));
  for (int row = 0; row < depth.rows; ++row) {
    const float * source = depth.ptr<float>(row);
    std::uint8_t * target = gray.ptr<std::uint8_t>(row);
    for (int column = 0; column < depth.cols; ++column) {
      const float value = source[column];
      if (!std::isfinite(value) || value <= 0.05F || value >= 4.0F) {
        continue;
      }
      const float normalised = std::min(1.0F, std::max(0.0F, (value - low) / span));
      target[column] = static_cast<std::uint8_t>(normalised * 255.0F);
    }
  }

  cv::Mat colored = false_color(gray);
  cv::Mat resized;
  cv::resize(colored, resized, cv::Size(box.w, box.h), 0.0, 0.0, cv::INTER_NEAREST);
  paste_into(canvas, resized, box.x, box.y);
}

void draw_world_panel_in(
  cv::Mat & canvas, const Box & box, const std::vector<SlotFacts> & world)
{
  draw_rect_outline(canvas, box, FAINT, 1);
  draw_text(canvas, box.x + 8, box.y + 6, "世界状态表（只列非 UNKNOWN）", 17, FG, true);

  std::vector<const SlotFacts *> known;
  for (const auto & record : world) {
    if (record.state != "UNKNOWN") {
      known.push_back(&record);
    }
  }
  int row_y = box.y + 34;
  if (known.empty()) {
    // 全表 UNKNOWN 本身不是故障，但**为什么 UNKNOWN** 必须可解释（T5）：
    // 原因在右侧"生产诊断"面板（INPUT→COLOR→ROI_DEPTH→TF→SEMANTIC→TRACK→GEOMETRY→FACT
    // 逐阶段 status/reason）。这里不再用"属正常"敷衍。
    draw_text(canvas, box.x + 10, row_y, "全部 UNKNOWN —— 原因见右侧生产诊断", 17, FAINT);
    draw_text(canvas, box.x + 10, row_y + 22, "（INPUT/COLOR/ROI_DEPTH/TF/几何/跟踪/事实）", 14, FAINT);
    return;
  }
  const std::size_t limit = std::min<std::size_t>(known.size(), 8U);
  for (std::size_t index = 0; index < limit; ++index) {
    const SlotFacts & record = *known[index];
    Color3 color = DIM;
    if (record.state.rfind("COMPLETE", 0) == 0 || record.state.rfind("350", 0) == 0 ||
        record.state.rfind("200", 0) == 0) {
      color = OK;
    } else if (
      record.state.find("LEANING") != std::string::npos ||
      record.state.find("WRONG") != std::string::npos ||
      record.state.find("OCCUPIED") != std::string::npos) {
      color = BAD;
    }
    const std::string slot = truncate_utf8(record.group, 8) + "/" + record.slot_id;
    draw_text(canvas, box.x + 10, row_y, truncate_utf8(slot, 30), 16, FG);
    draw_text(canvas, box.x + 250, row_y, truncate_utf8(record.state, 16), 16, color);
    char buffer[32];
    std::snprintf(buffer, sizeof(buffer), "%.2f", record.confidence);
    draw_text(canvas, box.x + 390, row_y, buffer, 16, DIM);
    draw_text(
      canvas, box.x + 450, row_y,
      truncate_utf8(source_level_label(record.source_level), 12), 15, FAINT);
    row_y += 24;
  }
}

void draw_facts_panel_in(cv::Mat & canvas, const Box & box, const DebugFrame & frame)
{
  draw_rect_outline(canvas, box, FAINT, 1);
  draw_text(canvas, box.x + 8, box.y + 6, "塔 / 事件", 17, FG, true);
  int row_y = box.y + 34;

  const std::size_t tower_limit = std::min<std::size_t>(frame.towers.size(), 3U);
  for (std::size_t index = 0; index < tower_limit; ++index) {
    const TowerFacts & tower = frame.towers[index];
    const std::string state = tower_state_label(tower.state);
    Color3 color = DIM;
    if (state == "COMPLETE") {
      color = OK;
    } else if (state == "LEANING") {
      color = WARN;
    }
    std::string text = tower.slot_id + " " + state;
    if (tower.verticality_valid) {
      char buffer[32];
      std::snprintf(buffer, sizeof(buffer), "  %.1f°", tower.verticality_deg);
      text += buffer;
    }
    draw_text(canvas, box.x + 10, row_y, truncate_utf8(text, 46), 16, color);
    row_y += 24;
  }

  row_y += 6;
  const std::size_t event_limit = std::min<std::size_t>(frame.events.size(), 6U);
  for (std::size_t index = 0; index < event_limit; ++index) {
    const EventFacts & event = frame.events[index];
    Color3 color = WARN;
    if (event.code == "LAYER_OK" || event.code == "TOWER_OK" || event.code == "STONE_SEATED") {
      color = OK;
    } else if (
      event.code.find("MISMATCH") != std::string::npos ||
      event.code.find("WRONG") != std::string::npos ||
      event.code.find("OCCUPIED") != std::string::npos ||
      event.code.find("LEANING") != std::string::npos) {
      color = BAD;
    }
    draw_text(canvas, box.x + 10, row_y, "● " + event.code, 16, color);
    draw_text(canvas, box.x + 160, row_y, truncate_utf8(event.source_id, 20), 15, DIM);
    row_y += 23;
    if (row_y > box.y + box.h - 24) {
      break;
    }
  }
}

// ---------------------------------------------------------------------------
// 旧签名的包装（pixel-identical，供 render_debug_view 使用）
// ---------------------------------------------------------------------------
// 保留这三个包装而不是把 render_debug_view 改写成传 Box 的形式：
// 既有截图是逐像素对比的基线，布局一旦挪动 diff 会满屏噪声。
void draw_depth_area(cv::Mat & canvas, const cv::Mat & depth)
{
  SyncVerdict verdict;
  verdict.code = depth.empty() ? "NO_DEPTH" : "OK";
  draw_depth_area_in(canvas, DEPTH_BOX, depth, verdict, "深度（伪彩，越亮越近）");
}

void draw_world_panel(cv::Mat & canvas, const std::vector<SlotFacts> & world)
{
  draw_world_panel_in(canvas, WORLD_BOX, world);
}

void draw_facts_panel(cv::Mat & canvas, const DebugFrame & frame)
{
  draw_facts_panel_in(canvas, FACTS_BOX, frame);
}

// T4：生产诊断（只读）的紧凑文本块。放在给定 box 底部，显示阶段流水线 + 配对状态。
void draw_unified_status(
  cv::Mat & canvas, const Box & box, const std::vector<std::string> & lines)
{
  if (lines.empty()) return; // Keep legacy image pixel tests unchanged.
  const int n = std::min<int>(static_cast<int>(lines.size()), 5);
  fill_rect(canvas, box.x + 6, box.y + 25, box.w - 12, 26 + n * 20, PANEL);
  draw_text(canvas, box.x + 12, box.y + 28, "统一视觉状态 / LOGO / STONE", 15, OK, true);
  for (int i = 0; i < n; ++i) {
    draw_text(canvas, box.x + 12, box.y + 50 + i * 20,
              truncate_utf8(lines[static_cast<std::size_t>(i)], 55), 14, FAINT);
  }
}

void draw_prod_diagnostics(
  cv::Mat & canvas, const Box & box, const std::string & status,
  const std::vector<std::string> & lines)
{
  const int label_w = text_width("生产诊断", 16) + 8;
  fill_rect(canvas, box.x + box.w - label_w, box.y + box.h - 20, label_w, 20, PANEL);
  Color3 status_color = DIM;
  if (status == "OK") {
    status_color = OK;
  } else if (status == "STALE_OVERLAY") {
    status_color = BAD;
  }
  draw_text(canvas, box.x + box.w - label_w + 4, box.y + box.h - 18, "生产诊断 " + status, 15, status_color);
  int y = box.y + box.h - 44;
  const std::size_t limit = std::min<std::size_t>(lines.size(), 8U);
  for (std::size_t index = 0; index < limit && y > box.y; ++index) {
    draw_text(canvas, box.x + 8, y, truncate_utf8(lines[index], 44), 14, FAINT);
    y -= 18;
  }
}

// ---------------------------------------------------------------------------
// 合成点云（与 devtools 的 demo 同一套构造）
// ---------------------------------------------------------------------------
std::vector<common::Vec3> cube_surface(const common::Vec3 & center, double edge, double step)
{
  const double half = edge / 2.0;
  const int count = std::max(2, static_cast<int>(std::lround(edge / step)));
  std::vector<double> offsets;
  offsets.reserve(static_cast<std::size_t>(count) + 1U);
  for (int index = 0; index <= count; ++index) {
    offsets.push_back(-half + static_cast<double>(index) * (edge / static_cast<double>(count)));
  }
  std::vector<common::Vec3> points;
  points.reserve(offsets.size() * offsets.size() * 6U);
  for (const double u : offsets) {
    for (const double v : offsets) {
      points.emplace_back(center.x - half, center.y + u, center.z + v);
      points.emplace_back(center.x + half, center.y + u, center.z + v);
      points.emplace_back(center.x + u, center.y - half, center.z + v);
      points.emplace_back(center.x + u, center.y + half, center.z + v);
      points.emplace_back(center.x + u, center.y + v, center.z - half);
      points.emplace_back(center.x + u, center.y + v, center.z + half);
    }
  }
  return points;
}

std::vector<common::Vec3> visible_surfaces(const common::Vec3 & center, double edge)
{
  const double half = edge / 2.0;
  const int count = std::max(2, static_cast<int>(std::lround(edge / 0.030)));
  std::vector<common::Vec3> points;
  for (int u_index = 0; u_index <= count; ++u_index) {
    const double u = -half + static_cast<double>(u_index) * (edge / static_cast<double>(count));
    for (int v_index = 0; v_index <= count; ++v_index) {
      const double v = -half + static_cast<double>(v_index) * (edge / static_cast<double>(count));
      points.emplace_back(center.x + u, center.y + v, center.z + half);
      points.emplace_back(center.x + half, center.y + u, center.z + v);
      points.emplace_back(center.x + u, center.y + half, center.z + v);
    }
  }
  return points;
}

std::vector<common::Vec3> stacked_tower_points(const common::Vec3 & base, double base_z)
{
  const common::rules::TowerSpec & spec = common::rules::TOWER;
  std::vector<common::Vec3> points;
  for (int index = 0; index < 3; ++index) {
    const double center_z = base_z + spec.center_z(index, 0.0);
    const std::vector<common::Vec3> layer =
      cube_surface(common::Vec3(base.x, base.y, center_z), spec.layer_edges_m[static_cast<std::size_t>(index)], 0.030);
    points.insert(points.end(), layer.begin(), layer.end());
  }
  return points;
}

core::ColorProbe mixed_top_color_probe()
{
  const common::color::Rgb red{223, 34, 34};
  const common::color::Rgb blue{50, 0, 255};
  std::vector<common::color::Rgb> mixed;
  for (int index = 0; index < 30; ++index) {
    mixed.push_back(red);
  }
  for (int index = 0; index < 30; ++index) {
    mixed.push_back(blue);
  }
  const std::vector<common::color::Rgb> pure_red(60U, red);
  const std::vector<common::color::Rgb> pure_blue(60U, blue);
  return [mixed, pure_red, pure_blue](
           const common::Vec3 & normal, const common::Vec3 & /*centroid*/) {
    if (std::fabs(normal.z) > 0.7) {
      return mixed;
    }
    if (normal.x > 0.7) {
      return pure_red;
    }
    if (normal.x < -0.7) {
      return pure_blue;
    }
    return mixed;
  };
}

// ---------------------------------------------------------------------------
// 落盘 / 开窗
// ---------------------------------------------------------------------------
bool write_image(const std::string & path, const cv::Mat & image, std::string & error)
{
  std::error_code code;
  const std::filesystem::path target(path);
  if (target.has_parent_path()) {
    std::filesystem::create_directories(target.parent_path(), code);
  }
  std::string extension = target.extension().string();
  if (extension.empty()) {
    extension = ".png";
  }
  std::vector<std::uint8_t> buffer;
  try {
    if (!cv::imencode(extension, image, buffer)) {
      error = "OpenCV 无法编码该后缀：" + extension;
      return false;
    }
  } catch (const cv::Exception & exception) {
    error = std::string("编码失败：") + exception.what();
    return false;
  }
  // RAII 持有文件句柄：后面任何一条早退路径（写入不完整、将来加了别的检查）
  // 都不会漏掉 fclose。裸 FILE* 靠人工在每个 return 前 close 是最容易漏的资源泄漏。
  const std::unique_ptr<std::FILE, int (*)(std::FILE *)> file(std::fopen(path.c_str(), "wb"), &std::fclose);
  if (file == nullptr) {
    error = "无法打开文件写入：" + path;
    return false;
  }
  const std::size_t written = std::fwrite(buffer.data(), 1, buffer.size(), file.get());
  if (written != buffer.size()) {
    error = "写入不完整（" + std::to_string(written) + "/" + std::to_string(buffer.size()) + "）：" + path;
    return false;
  }
  return true;
}

bool display_available()
{
  const char * display = std::getenv("DISPLAY");
  const char * wayland = std::getenv("WAYLAND_DISPLAY");
  return (display != nullptr && display[0] != '\0') || (wayland != nullptr && wayland[0] != '\0');
}

int show_loop(const cv::Mat & image, const std::string & window, int poll_ms)
{
  if (!display_available()) {
    std::fprintf(
      stderr,
      "没有可用的显示（DISPLAY/WAYLAND_DISPLAY 均未设置）：画面已渲染但无法开窗。"
      "改用 --save <路径> 存图后查看。\n");
    return 0;
  }
  try {
    while (true) {
      cv::imshow(window, image);
      const int key = cv::waitKey(poll_ms) & 0xFF;
      if (key == 27 || key == 'q') {
        break;
      }
    }
    cv::destroyAllWindows();
  } catch (const cv::Exception & exception) {
    std::fprintf(
      stderr, "无法打开窗口（%s）：改用 --save <路径> 存图后查看。\n", exception.what());
  }
  return 0;
}

void print_usage()
{
  std::printf(
    "用法：meic_vision_debug [选项]\n"
    "  --synthetic            用合成场景渲染，不需要相机与 ROS\n"
    "  --save <路径>          把当前画面存成图片（png/jpg）后退出\n"
    "  --rgb-topic <话题>     头部彩色话题（旧参数，等同 --head-rgb）\n"
    "  --depth-topic <话题>   头部深度话题（旧参数，等同 --head-depth）\n"
    "  --head-rgb <话题>      头部彩色（默认 /nuwa/camera_head/rgb）\n"
    "  --head-depth <话题>    头部深度（默认 /nuwa/camera_head/depth）\n"
    "  --head-info <话题>     头部内参（默认 /nuwa/camera_head/color/camera_info）\n"
    "  --wrist-rgb <话题>     腕部彩色（默认 /nuwa/camera_wrist/rgb）\n"
    "  --wrist-depth <话题>   腕部深度（默认 /nuwa/camera_wrist/depth）\n"
    "  --wrist-info <话题>    腕部内参（默认 /nuwa/camera_wrist/color/camera_info）\n"
    "  --mode <head|wrist|both>  启动时的相机模式（默认 head）\n"
    "  --overlay <overview|geometry|color|logo>  叠加模式（默认 overview）\n"
    "  --sync-ms <毫秒>       RGB 与深度允许的时间差（默认 60，与 D3 一致）\n"
    "  --fact-age-ms <毫秒>   事实比图像旧多少就拒绝叠加（默认 250）\n"
    "  --save-dir <目录>      截图目录（默认 /tmp/nvwa_debug）\n"
    "  --rate <Hz>            订阅模式的刷新率（默认 10）\n"
    "  --window <标题>        窗口标题（默认 MEIC vision debug）\n"
    "  --team <red|blue>      顶部状态条显示的本队颜色（默认 red）\n"
    "\n"
    "运行时按键：1 头 / 2 腕 / 3 双路 · o 候选叠加 OFF/CANDIDATE/FACT_ASSOC · "
    "space 暂停（图像与事实一起冻结）· s 截图 · q/ESC 退出\n"
    "  -h, --help             显示本帮助\n");
}
}  // namespace

// ---------------------------------------------------------------------------
// 公开接口
// ---------------------------------------------------------------------------
cv::Scalar bgr(Color3 color)
{
  return cv::Scalar(
    static_cast<double>(color.b), static_cast<double>(color.g), static_cast<double>(color.r));
}

// ---------------------------------------------------------------------------
// 颜色候选叠加（T2 核心可见成果）
// ---------------------------------------------------------------------------
namespace
{
// 亮蓝/青蓝填充、白轮廓、黄角点、青 bbox。颜色按 Color3{r,g,b} 定义。
inline constexpr Color3 OVERLAY_FILL{56, 200, 255};
inline constexpr Color3 OVERLAY_CONTOUR{255, 255, 255};
inline constexpr Color3 OVERLAY_CORNER{255, 255, 0};
inline constexpr Color3 OVERLAY_BOX{0, 230, 255};
inline constexpr double OVERLAY_FILL_ALPHA = 0.30;

const char * candidate_color_name(common::TeamColor color)
{
  switch (color) {
    case common::TeamColor::RED:
      return "RED";
    case common::TeamColor::BLUE:
      return "BLUE";
    default:
      return "UNKNOWN";
  }
}

bool candidate_overlaps_piece(const core::ColorComponent & component, const std::vector<PieceFacts> & pieces)
{
  for (const PieceFacts & piece : pieces) {
    if (!piece.image_bbox_valid) {
      continue;
    }
    // 闭区间重叠。
    const bool overlap =
      !(component.bbox[2] < piece.image_bbox[0] || component.bbox[0] > piece.image_bbox[2] ||
        component.bbox[3] < piece.image_bbox[1] || component.bbox[1] > piece.image_bbox[3]);
    if (overlap) {
      return true;
    }
  }
  return false;
}

// 把真实像素掩膜以 fill_alpha 混合到 BGR 图上（只混合命中像素，绝不填满 bbox）。
void blend_mask_fill(cv::Mat & image_bgr, const core::ColorComponentMask & mask)
{
  if (mask.empty() || mask.width <= 0 || mask.height <= 0) {
    return;
  }
  for (int y = 0; y < mask.height; ++y) {
    for (int x = 0; x < mask.width; ++x) {
      if (mask.data[static_cast<std::size_t>(y) * static_cast<std::size_t>(mask.width) +
                    static_cast<std::size_t>(x)] == 0U) {
        continue;
      }
      const int px = mask.x0 + x;
      const int py = mask.y0 + y;
      if (px < 0 || py < 0 || px >= image_bgr.cols || py >= image_bgr.rows) {
        continue;
      }
      std::uint8_t * pixel = image_bgr.ptr<std::uint8_t>(py) + static_cast<std::size_t>(px) * 3U;
      for (int channel = 0; channel < 3; ++channel) {
        const int source = channel == 0 ? OVERLAY_FILL.b : (channel == 1 ? OVERLAY_FILL.g : OVERLAY_FILL.r);
        pixel[channel] = static_cast<std::uint8_t>(
          OVERLAY_FILL_ALPHA * source + (1.0 - OVERLAY_FILL_ALPHA) * pixel[channel]);
      }
    }
  }
}

void blend_instance_mask(cv::Mat & image_bgr, const ProdCandidateFacts & prod)
{
  // 画生产实例的**真实像素掩膜**（bbox 相对），不画源颜色 blob（P0-4 收尾）。
  // 关键：同色横幅与前景块连通时，源 blob 是"横幅+块"一整片，实例掩膜才是块本身。
  if (!prod.mask_valid()) {
    return;
  }
  const int mask_w = prod.instance_bbox[2] - prod.instance_bbox[0] + 1;
  const int mask_h = prod.instance_bbox[3] - prod.instance_bbox[1] + 1;
  if (mask_w <= 0 || mask_h <= 0) {
    return;
  }
  for (int y = 0; y < mask_h; ++y) {
    for (int x = 0; x < mask_w; ++x) {
      if (prod.instance_mask[static_cast<std::size_t>(y) * static_cast<std::size_t>(mask_w) +
                             static_cast<std::size_t>(x)] == 0U) {
        continue;
      }
      const int px = prod.instance_bbox[0] + x;
      const int py = prod.instance_bbox[1] + y;
      if (px < 0 || py < 0 || px >= image_bgr.cols || py >= image_bgr.rows) {
        continue;
      }
      std::uint8_t * pixel = image_bgr.ptr<std::uint8_t>(py) + static_cast<std::size_t>(px) * 3U;
      for (int channel = 0; channel < 3; ++channel) {
        const int source =
          channel == 0 ? OVERLAY_FILL.b : (channel == 1 ? OVERLAY_FILL.g : OVERLAY_FILL.r);
        pixel[channel] = static_cast<std::uint8_t>(
          OVERLAY_FILL_ALPHA * source + (1.0 - OVERLAY_FILL_ALPHA) * pixel[channel]);
      }
    }
  }
}

void draw_mask_contour(cv::Mat & image_bgr, const core::ColorComponentMask & mask)
{
  if (mask.empty() || mask.width <= 0 || mask.height <= 0) {
    return;
  }
  cv::Mat patch(mask.height, mask.width, CV_8UC1);
  for (int y = 0; y < mask.height; ++y) {
    std::uint8_t * row = patch.ptr<std::uint8_t>(y);
    for (int x = 0; x < mask.width; ++x) {
      row[x] = mask.data[static_cast<std::size_t>(y) * static_cast<std::size_t>(mask.width) +
                        static_cast<std::size_t>(x)]
                 ? 255U : 0U;
    }
  }
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(patch, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  for (auto & contour : contours) {
    for (auto & point : contour) {
      point.x += mask.x0;
      point.y += mask.y0;
    }
  }
  cv::drawContours(image_bgr, contours, -1, bgr(OVERLAY_CONTOUR), 2, cv::LINE_AA);
}
}  // namespace

namespace
{
// 按 candidate_id 精确匹配生产候选。
// **不许按 bbox 重叠去猜"这块颜色是不是那个事实"**：bbox 重叠只说明像素位置接近，
// 与"是不是同一个三维物体"无关。背景横幅与前景方块在画面上完全可能重叠。
const ProdCandidateFacts * find_prod_candidate(
  const std::vector<ProdCandidateFacts> & prods, int candidate_id, std::size_t index)
{
  for (const ProdCandidateFacts & prod : prods) {
    if (prod.candidate_id == candidate_id && candidate_id >= 0) {
      return &prod;
    }
  }
  if (index < prods.size() && prods[index].candidate_id < 0) {
    return &prods[index];  // 没有 id 的旧数据：按顺序对齐（仅离线回放会走到）
  }
  return nullptr;
}
}  // namespace

int draw_color_candidates(
  cv::Mat & image_bgr, const nvwa::perception::ColorScanResult & scan,
  const std::vector<PieceFacts> & pieces, CandidateOverlay overlay, OverlayMode mode,
  const std::vector<ProdCandidateFacts> & prods)
{
  if (overlay == CandidateOverlay::OFF) {
    return 0;
  }
  if (image_bgr.empty() || image_bgr.type() != CV_8UC3) {
    return 0;
  }
  int drawn = 0;
  int skipped_no_geometry = 0;
  for (std::size_t index = 0; index < scan.candidates.size(); ++index) {
    const core::ColorCandidate & candidate = scan.candidates[index];
    const core::ColorComponent & component = candidate.component;
    const bool verified = candidate_overlaps_piece(component, pieces);
    if (overlay == CandidateOverlay::FACT_ASSOCIATED && !verified) {
      continue;
    }
    // 默认档：只画几何验证通过的。背景横幅/桌面/屏幕的颜色命中在这里被丢掉——
    // 不是"画得淡一点"，而是**根本不画成方块**。
    const ProdCandidateFacts * geom_prod = nullptr;
    if (overlay == CandidateOverlay::GEOMETRY_VALIDATED) {
      geom_prod = find_prod_candidate(prods, candidate.candidate_id, index);
      // P0-4 修复：严格门控。无生产结果（prod==nullptr）也绝不放行原颜色 blob，
      // 否则"没有几何验证"会被默认画成"已确认实例"（任务书 7.3）。
      if (geom_prod == nullptr || !geom_prod->geometry_validated()) {
        skipped_no_geometry += 1;
        continue;
      }
    }

    // 四种模式必须**画不同的东西**：只换个标题的"模式"等于没有模式。
    //   OVERVIEW：颜色掩膜 + 轮廓 + bbox + 角点（一眼看清"哪里是件"）
    //   COLOR   ：掩膜 + 轮廓 + bbox（不画角点，把注意力留给颜色分类）
    //   GEOMETRY：不画掩膜，画 bbox + 中心十字（几何测量与颜色无关）
    //   LOGO    ：不画颜色/框，只标 PnP 状态（本窗口暂无 PnP 结果，见下方面板提示）
    const bool show_mask = (mode != OverlayMode::GEOMETRY && mode != OverlayMode::LOGO);
    if (show_mask) {
      if (overlay == CandidateOverlay::GEOMETRY_VALIDATED && geom_prod != nullptr &&
          geom_prod->mask_valid()) {
        // 画真实实例像素掩膜，不画源颜色 blob（P0-4 收尾）。
        blend_instance_mask(image_bgr, *geom_prod);
      } else {
        blend_mask_fill(image_bgr, candidate.mask);
        draw_mask_contour(image_bgr, candidate.mask);
      }
    }
    if (mode == OverlayMode::LOGO) {
      continue;  // LOGO 模式不画颜色候选框：避免把"颜色框"误读成"Logo 角点"。
    }

    // 青 bbox（闭区间语义）。GEOMETRY_VALIDATED 画实例 bbox（不是连通 blob 的整片 bbox）。
    const std::array<int, 4> & box_bbox =
      (overlay == CandidateOverlay::GEOMETRY_VALIDATED && geom_prod != nullptr)
        ? geom_prod->bbox : component.bbox;
    const cv::Rect box(
      box_bbox[0], box_bbox[1],
      box_bbox[2] - box_bbox[0] + 1, box_bbox[3] - box_bbox[1] + 1);
    cv::rectangle(image_bgr, box, bgr(OVERLAY_BOX), 2, cv::LINE_AA);

    const int radius = std::max(3, std::min(component.bbox[2] - component.bbox[0],
                                             component.bbox[3] - component.bbox[1]) / 30);
    if (mode == OverlayMode::GEOMETRY) {
      // 几何模式画中心十字：这是"测量中心"，与颜色框的四个角含义不同。
      const int cx = (component.bbox[0] + component.bbox[2]) / 2;
      const int cy = (component.bbox[1] + component.bbox[3]) / 2;
      cv::drawMarker(image_bgr, cv::Point(cx, cy), bgr(OVERLAY_CORNER), cv::MARKER_CROSS,
                     radius * 6, 2, cv::LINE_AA);
      ++drawn;
      continue;
    }
    if (mode != OverlayMode::OVERVIEW) {
      ++drawn;
      continue;  // COLOR 模式不画角点。
    }

    // 黄角点：bbox 四角（实心圆，半径随 bbox 尺寸微调，最少 3）。
    // 画在 bbox **之后**，确保角点不被青框线盖住。
    for (const std::array<int, 2> corner :
         {std::array<int, 2>{{component.bbox[0], component.bbox[1]}},
          std::array<int, 2>{{component.bbox[2], component.bbox[1]}},
          std::array<int, 2>{{component.bbox[0], component.bbox[3]}},
          std::array<int, 2>{{component.bbox[2], component.bbox[3]}}}) {
      cv::circle(image_bgr, cv::Point(corner[0], corner[1]), radius, bgr(OVERLAY_CORNER), cv::FILLED, cv::LINE_AA);
    }
    ++drawn;
  }
  // 标签文字不在本函数画（在 draw_camera_panel 的画布坐标里用大字号画，避免缩到看不清）。
  return drawn;
}

// 候选标签：在**画布坐标**（不是整幅图像坐标）里用大字号画，画在块左上角。
// 只画有效候选；被拒候选/扫描状态行不画（用户要"只要有效的块，不要红黑字"）。
void draw_candidate_labels(
  cv::Mat & canvas, const Box & box, const nvwa::perception::ColorScanResult & scan,
  const std::vector<PieceFacts> & pieces, CandidateOverlay overlay, const cv::Mat & rgb,
  OverlayMode mode, const std::vector<ProdCandidateFacts> & prod_candidates)
{
  if (overlay == CandidateOverlay::OFF || rgb.empty() || rgb.cols <= 0 || rgb.rows <= 0) {
    return;
  }
  const double scale_x = static_cast<double>(box.w) / static_cast<double>(rgb.cols);
  const double scale_y = static_cast<double>(box.h) / static_cast<double>(rgb.rows);
  for (std::size_t index = 0; index < scan.candidates.size(); ++index) {
    const core::ColorCandidate & candidate = scan.candidates[index];
    const core::ColorComponent & component = candidate.component;
    const bool verified = candidate_overlaps_piece(component, pieces);
    if (overlay == CandidateOverlay::FACT_ASSOCIATED && !verified) {
      continue;
    }
    const ProdCandidateFacts * prod =
      find_prod_candidate(prod_candidates, candidate.candidate_id, index);
    const bool geom_ok = prod != nullptr && prod->geometry_validated();
    // P0-4 修复：严格门控，无生产结果也绝不放行原颜色 blob（任务书 7.3）。
    if (overlay == CandidateOverlay::GEOMETRY_VALIDATED && !geom_ok) {
      continue;
    }
    const int x0 = box.x + static_cast<int>(static_cast<double>(component.bbox[0]) * scale_x);
    const int y0 = box.y + static_cast<int>(static_cast<double>(component.bbox[1]) * scale_y);
    const int w = component.bbox[2] - component.bbox[0] + 1;
    const int h = component.bbox[3] - component.bbox[1] + 1;
    // 大字号标签：颜色 + 尺寸，画在块左上角。
    // 标签必须写明"这块是哪一层"。只有文字说清楚了，
    // 才不会再出现"看着像识别结果"的误解。
    const std::string layer =
      (overlay == CandidateOverlay::RAW_COLOR) ? "COLOR_ONLY "
      : (geom_ok ? "GEO_OK " : "");
    const std::string label =
      layer + std::string(candidate_color_name(component.color)) + " " + std::to_string(w) + "x" +
      std::to_string(h);
    const int size = 20;
    const int label_w = text_width(label, size, true) + 12;
    const int top = std::max(box.y, y0);
    fill_rect(canvas, std::max(box.x, x0), top, label_w, size + 8, PANEL);
    draw_text(canvas, std::max(box.x, x0) + 6, top + 4, label, size, ACCENT, true);

    // 模式专属第二行：三种模式给出的是**不同的量**，不是同一句话换皮。
    std::string detail;
    Color3 detail_color = FAINT;
    if (mode == OverlayMode::COLOR) {
      // 颜色模式：填充率与生产候选的颜色判定（有生产数据时优先用生产的）。
      char buf[128];
      std::snprintf(buf, sizeof(buf), "fill=%.2f px=%d", component.fill_ratio,
                    component.pixel_count);
      detail = buf;
      for (const ProdCandidateFacts & prod : prod_candidates) {
        if (prod.bbox[2] < component.bbox[0] || prod.bbox[0] > component.bbox[2] ||
          prod.bbox[3] < component.bbox[1] || prod.bbox[1] > component.bbox[3])
        {
          continue;
        }
        detail += std::string(" 生产=") +
          (prod.color == 1U ? "RED" : (prod.color == 2U ? "BLUE" : "UNKNOWN"));
        break;
      }
    } else if (mode == OverlayMode::GEOMETRY) {
      // 几何模式：尺寸与来源等级。**没测到就写没测到**，不许拿推断值冒充观测。
      bool matched = false;
      for (const PieceFacts & piece : pieces) {
        if (!piece.image_bbox_valid) {
          continue;
        }
        if (piece.image_bbox[2] < component.bbox[0] || piece.image_bbox[0] > component.bbox[2] ||
          piece.image_bbox[3] < component.bbox[1] || piece.image_bbox[1] > component.bbox[3])
        {
          continue;
        }
        char buf[160];
        std::snprintf(
          buf, sizeof(buf), "x=%.0f y=%.0f mm  L%d %s", piece.dimensions.x * 1000.0,
          piece.dimensions.y * 1000.0, static_cast<int>(piece.source_level),
          piece.source_level <= 1U ? "MEASURED" : "INFERRED");
        detail = buf;
        detail_color = piece.source_level <= 1U ? OK : WARN;
        matched = true;
        break;
      }
      if (!matched) {
        detail = "几何 NOT_MEASURED（本候选未形成事实）";
        detail_color = WARN;
      }
    }

    if (!detail.empty()) {
      const int detail_size = 16;
      const int detail_w = text_width(detail, detail_size) + 12;
      const int detail_top = top + size + 10;
      fill_rect(canvas, std::max(box.x, x0), detail_top, detail_w, detail_size + 6, PANEL);
      draw_text(canvas, std::max(box.x, x0) + 6, detail_top + 2, detail, detail_size, detail_color);
    }
  }
}


// ---------------------------------------------------------------------------
// 锁定目标高亮（P0-6）
// ---------------------------------------------------------------------------
// 现场只有**一个**目标需要重点看，所以这里不是"画个框"，而是把这个人关心的
// 东西一次标清楚：四角定位、中心点、身份、类别、实测尺寸、距离、证据状态。
// 类别与尺寸都来自真实测量字段；量不出来就写 UNKNOWN，绝不填示例值。
namespace {

struct LockedReadout {
  std::string size_class;   // HEAVY_350 / TOP_200 / UNKNOWN
  double distance_m = 0.0;  // >0 才有效
  bool distance_valid = false;
};

// 在 bbox 中心区域取深度中位数。bbox 是原始 RGB 坐标，depth 与 RGB 同尺寸
// （Kinect 的深度已对齐到彩色），所以可以直接按同一坐标采样。
LockedReadout read_locked(const ProdCandidateFacts & c, const cv::Mat & depth)
{
  LockedReadout out;
  const double long_m = c.measured_long_m;
  const double short_m = c.measured_short_m;
  // V3 标准件：350 mm 重块、200 mm 顶块。容差 ±15 mm 与现有判据一致。
  if (c.confirmed_kind == 1U) {
    out.size_class = "HEAVY_350";
  } else if (c.confirmed_kind == 2U) {
    out.size_class = "TOP_200";
  } else if (c.measured_valid) {
    const bool is350 =
      std::abs(long_m * 1000.0 - 350.0) <= 15.0 && std::abs(short_m * 1000.0 - 350.0) <= 15.0;
    const bool is200 =
      std::abs(long_m * 1000.0 - 200.0) <= 15.0 && std::abs(short_m * 1000.0 - 200.0) <= 15.0;
    out.size_class = is350 ? "HEAVY_350" : (is200 ? "TOP_200" : "UNKNOWN");
  } else {
    out.size_class = "UNKNOWN";
  }

  if (!depth.empty() && depth.type() == CV_32FC1) {
    // 用紧贴框中心采样：颜色 bbox 的中心可能落在背景上，量出来的是背景距离。
    std::array<int, 4> ref{{0, 0, 0, 0}};
    (void)c.display_bbox(ref, 0, depth.cols, depth.rows);
    const int cx = (ref[0] + ref[2]) / 2;
    const int cy = (ref[1] + ref[3]) / 2;
    const int half = 12;
    std::vector<float> values;
    for (int y = std::max(0, cy - half); y < std::min(depth.rows, cy + half); ++y) {
      const float * line = depth.ptr<float>(y);
      for (int x = std::max(0, cx - half); x < std::min(depth.cols, cx + half); ++x) {
        const float v = line[x];
        if (v >= 0.05F && v <= 4.0F) {
          values.push_back(v);
        }
      }
    }
    if (!values.empty()) {
      const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
      std::nth_element(values.begin(), middle, values.end());
      out.distance_m = static_cast<double>(*middle);
      out.distance_valid = true;
    }
  }
  return out;
}

}  // namespace

// 生产候选（只读）：画布坐标画 bbox + 大字标签（颜色 + stage + reason）。
// 与本地 DEBUG_PREVIEW 的 mask 叠加**分开**：生产候选来自 /nuwa/vision/debug/candidates，
// 无 mask，但带生产算子的真实 stage/reason，编号与诊断一一对应。
namespace
{
// 渲染层**实际**是否画了目标框。这个变量只由真正的绘制分支写入，
// 不允许从 decision.draw_bbox 复制——那样状态机和渲染器同时错也测不出来。
bool g_renderer_draw_bbox = false;
bool g_renderer_draw_dashed = false;

// 虚线段：HOLD_2D 用。相机在动，历史框必须一眼看出"这不是当前同帧结果"。
void draw_dashed_segment(
  cv::Mat & canvas, const cv::Point & a, const cv::Point & b, const cv::Scalar & pen, int thick)
{
  const int dx = b.x - a.x;
  const int dy = b.y - a.y;
  const double len = std::sqrt(static_cast<double>(dx * dx + dy * dy));
  if (len < 1.0)
  {
    return;
  }
  const double ux = dx / len;
  const double uy = dy / len;
  constexpr double kDash = 9.0;
  constexpr double kGap = 6.0;
  for (double t = 0.0; t < len; t += kDash + kGap)
  {
    const double t2 = std::min(len, t + kDash);
    cv::line(canvas,
             cv::Point(static_cast<int>(a.x + ux * t), static_cast<int>(a.y + uy * t)),
             cv::Point(static_cast<int>(a.x + ux * t2), static_cast<int>(a.y + uy * t2)),
             pen, thick, cv::LINE_AA);
  }
}

// 历史框在当前帧上还剩多少颜色支持。用与 vision.yaml 同一套色度判据，
// 不做任何"投其所好"的放宽：目的是判断上次那个目标现在还在不在原位，
// 而不是重新检测。低于阈值就进入 HOLD_UNLOCATED，绝不把旧框画在错位置。
double colour_support_fraction(
  const cv::Mat & bgr, const std::array<int, 4> & bbox, std::uint8_t color)
{
  if (bgr.empty() || bgr.type() != CV_8UC3)
  {
    return 0.0;
  }
  const int x0 = std::max(0, bbox[0]);
  const int y0 = std::max(0, bbox[1]);
  const int x1 = std::min(bgr.cols, bbox[2] + 1);
  const int y1 = std::min(bgr.rows, bbox[3] + 1);
  if (x1 <= x0 || y1 <= y0)
  {
    return 0.0;
  }
  long hit = 0;
  long total = 0;
  for (int y = y0; y < y1; y += 2)
  {
    const cv::Vec3b * row = bgr.ptr<cv::Vec3b>(y);
    for (int x = x0; x < x1; x += 2)
    {
      const double b = row[x][0];
      const double g = row[x][1];
      const double r = row[x][2];
      const double sum = b + g + r;
      if (sum < 40.0)
      {
        continue;
      }
      ++total;
      const double rn = r / sum;
      const double gn = g / sum;
      const double bn = b / sum;
      const bool is_red = rn >= 0.42 && (rn - gn) >= 0.10 && (rn - bn) >= 0.06;
      const bool is_blue = bn >= 0.38 && (bn - rn) >= 0.10 && (bn - gn) >= 0.06;
      if ((color == 1U && is_red) || (color == 2U && is_blue))
      {
        ++hit;
      }
    }
  }
  return total > 0 ? static_cast<double>(hit) / static_cast<double>(total) : 0.0;
}
}  // namespace

void draw_prod_candidates(
  cv::Mat & canvas, const Box & box, const std::vector<ProdCandidateFacts> & prods,
  const cv::Mat & rgb, const cv::Mat & depth, bool dashed = false, double target_age_s = -1.0)
{
  if (rgb.empty() || rgb.cols <= 0 || rgb.rows <= 0) {
    return;
  }
  if (prods.empty()) {
    const std::string label = "NO_CONFIRMED_TARGET";
    const int size = 20;
    const int width = text_width(label, size, true) + 16;
    fill_rect(canvas, box.x + 10, box.y + 10, width, size + 10, PANEL);
    draw_text(canvas, box.x + 18, box.y + 14, label, size, WARN, true);
    return;
  }
  const double scale_x = static_cast<double>(box.w) / static_cast<double>(rgb.cols);
  const double scale_y = static_cast<double>(box.h) / static_cast<double>(rgb.rows);

  // ---- 单目标：画成"锁定目标"而不是调试候选 ----
  // 现场只有一个目标需要重点看，所以这里标的是四角定位 + 身份 + 类别 + 尺寸 +
  // 距离 + 证据状态，而不是 #id 颜色 阶段 原因 这种排查用文本。
  if (prods.size() == 1U) {
    const ProdCandidateFacts & p = prods.front();
    // P0-8：画**实例掩膜的紧贴框**，不是颜色连通域 bbox。
    // 颜色 bbox 会把红色条幅、桌面边缘一起连进来，实测出现过 431x75 px 的横条，
    // 看上去就像"框住了一大片背景"。
    std::array<int, 4> shown{{0, 0, 0, 0}};
    const ProdCandidateFacts::DisplayBBoxState bbox_state =
      p.display_bbox(shown, 3, rgb.cols, rgb.rows);
    (void)bbox_state;
    const std::array<int, 4> & ref = shown;
    const int x0 = std::clamp(box.x + static_cast<int>(ref[0] * scale_x), box.x, box.x + box.w - 1);
    const int y0 = std::clamp(box.y + static_cast<int>(ref[1] * scale_y), box.y, box.y + box.h - 1);
    const int x1 = std::clamp(box.x + static_cast<int>(ref[2] * scale_x), box.x, box.x + box.w - 1);
    const int y1 = std::clamp(box.y + static_cast<int>(ref[3] * scale_y), box.y, box.y + box.h - 1);
    const LockedReadout readout = read_locked(p, depth);

    // 证据状态决定颜色：只有量出标准尺寸才算绿；几何成功但没过门是黄；
    // 其余是蓝（只读预览）。不用红色，红色在调试里表示错误。
    Color3 color = ACCENT;
    const char * state_text = "预览（几何已验证，未通过静止门）";
    const bool camera_preview = p.camera_only_preview_target();
    if (camera_preview) {
      color = WARN;
      state_text = p.stage == "CAMERA_ONLY_PARTIAL" ?
        "相机系部分几何预览/不参与控制" : "相机系几何预览/不参与控制";
    } else if (p.stage == "ACCEPTED") {
      color = OK;
      state_text = "已确认（事实已发布）";
    } else if (p.stage == "TRACK_PENDING") {
      color = WARN;
      state_text = "跟踪确认中";
    } else if (p.stage == "NOT_STATIC") {
      color = WARN;
      state_text = "预览（几何已验证，未通过静止门）";
    } else if (p.stage.find("REJECT") != std::string::npos) {
      color = BAD;
      state_text = "已拒绝（见生产诊断）";
    }

    // 四角短线：比整圈框更容易在杂乱背景里看清边界
    const int w = std::max(1, x1 - x0);
    const int h = std::max(1, y1 - y0);
    const int arm = std::max(14, std::min(w, h) / 4);
    const int thick = 3;
    const cv::Scalar pen = bgr(color);
    const cv::Point tl(x0, y0), tr(x1, y0), bl(x0, y1), br(x1, y1);
    const auto seg = [&](const cv::Point & a, const cv::Point & b) {
      if (dashed)
      {
        draw_dashed_segment(canvas, a, b, pen, thick);
      }
      else
      {
        cv::line(canvas, a, b, pen, thick);
      }
    };
    seg(tl, cv::Point(x0 + arm, y0));
    seg(tl, cv::Point(x0, y0 + arm));
    seg(tr, cv::Point(x1 - arm, y0));
    seg(tr, cv::Point(x1, y0 + arm));
    seg(bl, cv::Point(x0 + arm, y1));
    seg(bl, cv::Point(x0, y1 - arm));
    seg(br, cv::Point(x1 - arm, y1));
    seg(br, cv::Point(x1, y1 - arm));
    // 中心点：高亮框的中心，跟着目标走
    cv::circle(canvas, cv::Point((x0 + x1) / 2, (y0 + y1) / 2), 4, pen, cv::FILLED);

    char line1[96];
    char line2[96];
    char line3[128];
    if (camera_preview && dashed) {
      std::snprintf(line1, sizeof(line1), "HOLD_2D LAST_MEASURED 龄%.0fms  %s",
                    std::max(0.0, target_age_s) * 1000.0,
                    p.color == 1U ? "红色" : (p.color == 2U ? "蓝色" : "未知色"));
    } else if (camera_preview) {
      std::snprintf(line1, sizeof(line1), "CAMERA_ONLY  无正式Track ID  %s",
                    p.color == 1U ? "红色" : (p.color == 2U ? "蓝色" : "未知色"));
    } else {
      std::snprintf(line1, sizeof(line1), "确认目标  %s  %s", p.track_id.c_str(),
                    p.color == 1U ? "红色" : (p.color == 2U ? "蓝色" : "未知色"));
    }
    // 用 size_claimable() 而不是 measured_valid：DEGENERATE（多平面不正交）时
    // 尺寸解算不成立，报出任何一个数字都是伪造精度。此时只说"几何退化"，
    // 并给出颜色支持度，让拒绝理由本身成为可审计信息。
    const bool size_known = p.size_claimable() && readout.size_class != "UNKNOWN";
    if (p.size_claimable()) {
      if (camera_preview) {
        std::snprintf(line2, sizeof(line2), "候选几何尺寸 %.0f x %.0f mm（未正式判类）",
                      p.measured_long_m * 1000.0, p.measured_short_m * 1000.0);
      } else {
        std::snprintf(line2, sizeof(line2), "类别 %s   实测 %.0f x %.0f mm",
                      readout.size_class.c_str(), p.measured_long_m * 1000.0,
                      p.measured_short_m * 1000.0);
      }
    } else if (p.geometry_status == "DEGENERATE") {
      std::snprintf(line2, sizeof(line2), "几何退化·多平面不正交·不报尺寸   红色支持 %.0f%%",
                    (1.0 - p.outside_color_ratio) * 100.0);
    } else {
      std::snprintf(line2, sizeof(line2), "%s",
        camera_preview ? "候选几何尺寸未知（非正式类别）" : "类别 UNKNOWN   尺寸未测出");
    }
    // In preview mode use the production instance depth trace (same ROI)
    // rather than a possibly newer GUI depth frame.
    if (camera_preview) {
      if (p.depth_min_m > 0.0 && p.depth_max_m >= p.depth_min_m) {
        std::snprintf(line3, sizeof(line3), "实例深度 %.2f..%.2f m（非正式定位）",
                      p.depth_min_m, p.depth_max_m);
      } else {
        std::snprintf(line3, sizeof(line3), "实例深度未知（非正式定位）");
      }
    } else if (readout.distance_valid) {
      std::snprintf(line3, sizeof(line3), "距离 %.2f m   %s", readout.distance_m, state_text);
    } else {
      std::snprintf(line3, sizeof(line3), "距离 未知   %s", state_text);
    }
    (void)size_known;

    const int text_size = 20;
    const int panel_w = std::max(text_width(line1, text_size, true),
                                 std::max(text_width(line2, text_size, true),
                                          text_width(line3, text_size, true))) + 20;
    const int panel_h = text_size * 3 + 26;
    int px = x0;
    if (px + panel_w > box.x + box.w - 6) {
      px = box.x + box.w - panel_w - 6;
    }
    int py = y0 - panel_h - 8;
    if (py < box.y + 6) {
      py = std::min(box.y + box.h - panel_h - 6, y1 + 8);
    }
    fill_rect(canvas, px, py, panel_w, panel_h, PANEL);
    fill_rect(canvas, px, py, 6, panel_h, color);
    draw_text(canvas, px + 14, py + 6, line1, text_size, color, true);
    draw_text(canvas, px + 14, py + 6 + text_size + 6, line2, text_size, FG);
    draw_text(canvas, px + 14, py + 6 + (text_size + 6) * 2, line3, text_size,
              (camera_preview || readout.distance_valid) ? FG : WARN);
    return;
  }

  for (const ProdCandidateFacts & p : prods) {
    std::array<int, 4> shown{{0, 0, 0, 0}};
    const auto bbox_state = p.display_bbox(shown, 3, rgb.cols, rgb.rows);
    const int x0 = box.x + static_cast<int>(static_cast<double>(shown[0]) * scale_x);
    const int y0 = box.y + static_cast<int>(static_cast<double>(shown[1]) * scale_y);
    const int x1 = box.x + static_cast<int>(static_cast<double>(shown[2]) * scale_x);
    const int y1 = box.y + static_cast<int>(static_cast<double>(shown[3]) * scale_y);

    Color3 color = ACCENT;
    if (p.stage == "ACCEPTED") {
      color = OK;
    } else if (p.stage == "REJECTED" || p.stage == "NOT_STATIC") {
      color = BAD;
    } else if (p.stage == "TRACK_PENDING") {
      color = WARN;
    }
    cv::rectangle(
      canvas,
      cv::Rect(cv::Point(std::max(box.x, x0), std::max(box.y, y0)),
               cv::Point(std::min(box.x + box.w - 1, x1), std::min(box.y + box.h - 1, y1))),
      bgr(color), 2);

    std::string label = "#" + std::to_string(p.candidate_id) + " " +
                        (p.color == 1U ? "RED" : (p.color == 2U ? "BLUE" : "?")) + " " + p.stage;
    label += " " + std::string(ProdCandidateFacts::display_bbox_state_name(bbox_state));
    if (!p.reason.empty()) {
      label += " " + p.reason;
    }
    const int size = 20;
    const int label_w = text_width(label, size, true) + 12;
    const int top = std::max(box.y, y0);
    fill_rect(canvas, std::max(box.x, x0), top, label_w, size + 8, PANEL);
    draw_text(canvas, std::max(box.x, x0) + 6, top + 4, label, size, color, true);
  }
}

void filter_display_candidates(
  nvwa::perception::ColorScanResult & scan, int max_display,
  double min_fill_ratio, double max_aspect_ratio)
{
  if (max_display <= 0) {
    scan.candidates.clear();
    return;
  }
  std::vector<core::ColorCandidate> kept;
  kept.reserve(std::min<std::size_t>(scan.candidates.size(), static_cast<std::size_t>(max_display)));
  for (core::ColorCandidate & candidate : scan.candidates) {
    const int w = candidate.component.bbox[2] - candidate.component.bbox[0] + 1;
    const int h = candidate.component.bbox[3] - candidate.component.bbox[1] + 1;
    if (w <= 0 || h <= 0) {
      continue;
    }
    const double aspect =
      (w > h) ? static_cast<double>(w) / static_cast<double>(h)
              : static_cast<double>(h) / static_cast<double>(w);
    if (candidate.component.fill_ratio < min_fill_ratio) {
      continue;  // 低填充率 = 纹理/噪声散点
    }
    if (aspect > max_aspect_ratio) {
      continue;  // 细长条，不是方块
    }
    kept.push_back(std::move(candidate));
    if (static_cast<int>(kept.size()) >= max_display) {
      break;
    }
  }
  scan.candidates = std::move(kept);
}

std::optional<std::size_t> select_confirmed_target(
  const std::vector<ProdCandidateFacts> & candidates, const std::string & previous_track_id,
  bool fresh)
{
  if (!fresh) {
    return std::nullopt;
  }
  if (!previous_track_id.empty()) {
    for (std::size_t i = 0; i < candidates.size(); ++i) {
      if (candidates[i].confirmed_target() && candidates[i].track_id == previous_track_id) {
        return i;
      }
    }
  }
  std::optional<std::size_t> best;
  for (std::size_t i = 0; i < candidates.size(); ++i) {
    if (!candidates[i].confirmed_target()) {
      continue;
    }
    if (!best.has_value()) {
      best = i;
      continue;
    }
    const ProdCandidateFacts & current = candidates[i];
    const ProdCandidateFacts & chosen = candidates[*best];
    const bool current_red = current.color == 1U;
    const bool chosen_red = chosen.color == 1U;
    if ((current_red && !chosen_red) ||
        (current_red == chosen_red && current.track_id < chosen.track_id)) {
      best = i;
    }
  }
  return best;
}

std::optional<std::size_t> select_camera_only_preview(
  const std::vector<ProdCandidateFacts> & candidates, bool fresh,
  int image_width, int image_height)
{
  if (!fresh) return std::nullopt;
  std::optional<std::size_t> best;
  double best_score = -1.0;
  for (std::size_t i = 0; i < candidates.size(); ++i) {
    const auto & c = candidates[i];
    // Geometry OK is not the same as a physically plausible block face.
    if (!c.camera_only_preview_displayable()) continue;
    // Bench attention region is deliberately limited to the central table
    // target area. An incidental red object at the frame edge must not win
    // just because it yields a bigger, but unrelated, planar point cloud.
    // The restriction is NOT applied to formal robot target selection.
    if (image_width > 0 && image_height > 0) {
      const double cx = .5 * (c.instance_bbox[0] + c.instance_bbox[2]);
      const double cy = .5 * (c.instance_bbox[1] + c.instance_bbox[3]);
      if (cx < .27 * image_width || cx > .73 * image_width ||
          cy < .10 * image_height || cy > .94 * image_height) continue;
    }
    const double width = static_cast<double>(c.instance_bbox[2] - c.instance_bbox[0] + 1);
    const double height = static_cast<double>(c.instance_bbox[3] - c.instance_bbox[1] + 1);
    const double support = 1.0 - c.outside_color_ratio;
    // Explicit same-color 3D support, not raw color component or ROI area.
    const double score = width * height * support;
    if (score > best_score || (score == best_score && best.has_value() &&
        c.production_candidate_id < candidates[*best].production_candidate_id)) {
      best = i;
      best_score = score;
    }
  }
  return best;
}

void draw_camera_panel(
  cv::Mat & canvas, const Box & box, const CameraSnapshot & camera,
  const SyncVerdict & verdict, const std::vector<PieceFacts> & pieces, const std::string & title,
  const nvwa::perception::ColorScanResult & scan, CandidateOverlay candidate_overlay,
  const std::vector<ProdCandidateFacts> & prod_candidates, bool prod_matches, OverlayMode mode,
  bool target_draw_bbox, bool target_draw_dashed, bool allow_current_3d, double target_age_s)
{
  const std::vector<ProdCandidateFacts> & prods = prod_candidates;
  draw_rect_outline(canvas, box, FAINT, 1);
  draw_text(canvas, box.x + 8, box.y - 22, title, 16, FAINT);

  // 状态码总是显示（OK 也显示）：这样"这一格是好的"是**看出来的**，
  // 而不是"没看到红字所以应该是好的"。
  {
    const int chip_w = text_width(verdict.code, 16) + 14;
    const int chip_x = std::max(box.x, box.x + box.w - chip_w - 6);
    fill_rect(canvas, chip_x, box.y + 6, chip_w, 20, PANEL);
    draw_text(canvas, chip_x + 7, box.y + 8, verdict.code, 16, sync_color(verdict), true);
  }

  // 叠加图例：默认 GEO（只画几何验证通过的），o 循环到 RAW 才看得到全部颜色命中。
  {
    const char * mode =
      candidate_overlay == CandidateOverlay::GEOMETRY_VALIDATED ? "GEO_VALIDATED"
      : candidate_overlay == CandidateOverlay::FACT_ASSOCIATED ? "FACT_ASSOC"
      : candidate_overlay == CandidateOverlay::RAW_COLOR ? "RAW_COLOR(COLOR_ONLY)"
      : "OFF";
    std::string legend = std::string("o:GEO|FACT|RAW|OFF [") + mode + "]";
    fill_rect(canvas, box.x + 6, box.y + 6, text_width(legend, 14) + 10, 19, PANEL);
    draw_text(canvas, box.x + 10, box.y + 8, legend, 14, ACCENT);
  }

  // 默认档位下"一个几何验证通过的都没有"必须明说。
  // 否则空画面会被读成"真的没有方块"，而实际情况往往是
  // "颜色命中了，但几何没通过"——两者对排查的含义完全不同。
  if (candidate_overlay == CandidateOverlay::GEOMETRY_VALIDATED && !prods.empty()) {
    bool any_validated = false;
    for (const ProdCandidateFacts & prod : prods) {
      if (prod.geometry_validated()) {
        any_validated = true;
        break;
      }
    }
    if (!any_validated) {
      const std::string notice = "NO_GEOMETRY_VALIDATED（颜色命中均未通过几何验证；按 o 切 RAW 查看）";
      const int w = text_width(notice, 14) + 10;
      fill_rect(canvas, box.x + 6, box.y + 28, w, 19, PANEL);
      draw_text(canvas, box.x + 10, box.y + 30, notice, 14, WARN);
    }
  }

  if (camera.rgb.empty()) {
    draw_text(canvas, box.x + 12, box.y + 12, "未就绪（等待图像）", 20, WARN);
    return;
  }

  // 候选叠加画在**克隆**上（原始 buffer 不被修改），再缩放进画布。
  cv::Mat overlay_source = camera.rgb.clone();
  draw_color_candidates(overlay_source, scan, pieces, candidate_overlay, mode, prods);
  cv::Mat thumbnail;
  cv::resize(overlay_source, thumbnail, cv::Size(box.w, box.h), 0.0, 0.0, cv::INTER_LINEAR);
  if (thumbnail.type() == CV_8UC3) {
    paste_into(canvas, thumbnail, box.x, box.y);
  }
  // 候选标签：画布坐标大字，画在块左上角（只画有效候选，不画红黑扫描状态/拒绝字）。
  draw_candidate_labels(
    canvas, box, scan, pieces, candidate_overlay, camera.rgb, mode, prod_candidates);

  // 模式徽标：截图里必须能一眼看出"这是哪个模式"。
  // 没有它，四张截图会长得一样，而"四个模式其实渲染同一件事"这种问题就看不出来。
  {
    const char * mode_text =
      (mode == OverlayMode::OVERVIEW) ? "OVERVIEW 总览"
      : (mode == OverlayMode::GEOMETRY) ? "GEOMETRY 几何（实测/推断分离）"
      : (mode == OverlayMode::COLOR) ? "COLOR 颜色（掩膜与分类）"
      : "LOGO 标识（PnP）";
    const int badge_w = text_width(mode_text, 16, true) + 16;
    fill_rect(canvas, box.x + box.w - badge_w - 8, box.y + box.h - 28, badge_w, 22, PANEL);
    draw_text(canvas, box.x + box.w - badge_w - 2, box.y + box.h - 26, mode_text, 16, ACCENT, true);
  }

  // 中心十字线 + 实时距离：现场最常被问的数是"我现在离物体多远"。
  // 以前只能拿卷尺量一次动一次；这里把深度图中心窗口的中位深度直接打出来，
  // 对准方块就能边挪边看数。
  {
    double center_m = 0.0;
    double ratio = 0.0;
    const bool has_depth = center_depth_m(camera.depth, center_m, ratio);
    // 固定中心准星已删除（P0-6）：它和真实目标位置没有关系，画在画面正中
    // 只会让人以为"准星指着的东西就是被追踪的目标"。中心深度保留为角落的
    // 一个小读数，只用来看相机离正前方多远，不再冒充目标标记。
    char text[96];
    Color3 color = BAD;
    if (has_depth) {
      std::snprintf(text, sizeof(text), "中心距离 %.2f m  有效 %.0f%%", center_m, ratio * 100.0);
      // 0.5~2.5 m 是 350 mm 块做几何的有效区间（docs/field_test_plan.md）。
      color = (center_m >= 0.5 && center_m <= 2.5) ? OK : WARN;
    } else {
      std::snprintf(text, sizeof(text), "中心距离 --  无有效深度");
    }
    const int w = text_width(text, 16) + 12;
    const int tx = box.x + 10;
    const int ty = box.y + 34;
    fill_rect(canvas, tx, ty, w, 24, PANEL);
    draw_text(canvas, tx + 6, ty + 2, text, 16, color);
  }

  if (mode == OverlayMode::LOGO) {
    // 本窗口目前**没有**接收 Logo/PnP 结果（没有角点、重投影点、位姿话题）。
    // 按任务书要求显式写 NOT_MEASURED —— 绝不拿颜色 bbox 的四角冒充 PnP 角点，
    // 那会让人以为"PnP 跑通了"。要看到真实 PnP，需先把 meic_logo_pnp 的角点/重投影视图接入。
    const std::string notice = "LOGO/PnP：NOT_MEASURED（本窗口未接入 PnP 角点与重投影数据）";
    const int notice_w = text_width(notice, 18, true) + 16;
    fill_rect(canvas, box.x + 10, box.y + box.h - 46, notice_w, 26, PANEL);
    draw_text(canvas, box.x + 18, box.y + box.h - 44, notice, 18, WARN, true);
  }
  // 生产候选（只读）：配对成功时画生产候选 bbox + 大字标签（#id 颜色 阶段 原因），
  // 编号与右侧生产诊断一一对应。
  // W1-R7.8.1：绘制由**状态机决策**决定，不再由 prod_matches（严格同帧）决定。
  // 原实现把"数据是否同帧"当成"能不能画"，导致 HOLD_2D 状态下框被这里挡掉——
  // 状态机说画、渲染器不画，屏幕上就是闪。prod_matches 现在只表示传感器同帧，
  // 只用来决定"允不允许用当前深度算距离"。
  if (target_draw_bbox) {
    g_renderer_draw_bbox = true;
    g_renderer_draw_dashed = target_draw_dashed;
    draw_prod_candidates(
      canvas, box, prod_candidates, camera.rgb,
      allow_current_3d ? camera.depth : cv::Mat(), target_draw_dashed, target_age_s);
  } else {
    g_renderer_draw_bbox = false;
    g_renderer_draw_dashed = false;
  }

  // 二维叠加：像素框与标签。只用 RGB 与事实，与深度/内参无关。
  if (verdict.allow_2d) {
    const double scale_x = static_cast<double>(box.w) / static_cast<double>(camera.rgb.cols);
    const double scale_y = static_cast<double>(box.h) / static_cast<double>(camera.rgb.rows);
    for (const auto & item : pieces) {
      if (!item.image_bbox_valid) {
        continue;
      }
      const Color3 color = piece_color(item);
      const int x0 = box.x + static_cast<int>(static_cast<double>(item.image_bbox[0]) * scale_x);
      const int y0 = box.y + static_cast<int>(static_cast<double>(item.image_bbox[1]) * scale_y);
      const int x1 = box.x + static_cast<int>(static_cast<double>(item.image_bbox[2]) * scale_x);
      const int y1 = box.y + static_cast<int>(static_cast<double>(item.image_bbox[3]) * scale_y);
      cv::rectangle(
        canvas,
        cv::Rect(cv::Point(std::max(box.x, x0), std::max(box.y, y0)),
                 cv::Point(std::min(box.x + box.w - 1, x1), std::min(box.y + box.h - 1, y1))),
        bgr(color), 2);
      const std::string label = piece_label(item);
      const int label_width = text_width(label, 15) + 10;
      const int top = std::max(box.y, y0 - 20);
      fill_rect(canvas, std::max(box.x, x0), top, label_width, 19, PANEL);
      draw_text(canvas, std::max(box.x, x0) + 5, top + 2, label, 15, color);
    }
  }

  // 不能画的时候，原因必须落在图上。
  if (!verdict.allow_3d && !verdict.detail.empty()) {
    const int width = text_width(verdict.detail, 15) + 14;
    fill_rect(canvas, box.x + 6, box.y + box.h - 26, width, 20, PANEL);
    draw_text(canvas, box.x + 12, box.y + box.h - 24, verdict.detail, 15, sync_color(verdict));
  }
}

namespace
{
const std::vector<PieceFacts> & empty_pieces()
{
  static const std::vector<PieceFacts> empty;
  return empty;
}

void draw_paused_banner(cv::Mat & canvas, bool paused)
{
  if (!paused) {
    return;
  }
  const std::string text = "PAUSED — 画面与事实均已冻结";
  const int width = text_width(text, 20, true) + 28;
  const int x = (canvas.cols - width) / 2;
  fill_rect(canvas, x, HEADER_H + 4, width, 30, PANEL);
  cv::rectangle(
    canvas, cv::Rect(cv::Point(x, HEADER_H + 4), cv::Point(x + width - 1, HEADER_H + 33)),
    bgr(WARN), 2);
  draw_text(canvas, x + 14, HEADER_H + 8, text, 20, WARN, true);
}

void draw_config_fallback(cv::Mat & canvas, const std::string & config_status)
{
  if (config_status == "CONFIG_OK" || config_status.empty()) {
    return;
  }
  const std::string text = config_status;  // 形如 CONFIG_FALLBACK:<reason>
  const int width = text_width(text, 15) + 20;
  fill_rect(canvas, CANVAS_W - width - PAD, HEADER_H + 6, width, 22, PANEL);
  cv::rectangle(
    canvas, cv::Rect(cv::Point(CANVAS_W - width - PAD, HEADER_H + 6),
                     cv::Point(CANVAS_W - PAD - 1, HEADER_H + 27)),
    bgr(BAD), 2);
  draw_text(canvas, CANVAS_W - width - PAD + 10, HEADER_H + 8, text, 15, BAD, true);
}
}  // namespace

bool CameraInfoFacts::valid() const
{
  // 只认"内参足以投影"这一件事。任何"用图像尺寸猜 cx/cy"的兜底都不做：
  // 那种兜底会让投影看起来正常但整体偏移几十像素，在叠加图上表现为
  // "框平移到旁边"，与真实错位无法区分。
  if (width <= 0 || height <= 0) {
    return false;
  }
  const double fx = k[0];
  const double fy = k[4];
  if (!std::isfinite(fx) || !std::isfinite(fy) || fx <= 0.0 || fy <= 0.0) {
    return false;
  }
  // cx/cy 必须是有限值。它们可以是负数（裁剪过的标定），但不能是 NaN。
  if (!std::isfinite(k[2]) || !std::isfinite(k[5])) {
    return false;
  }
  return true;
}

bool CameraInfoFacts::consistent_with(int image_width, int image_height) const
{
  if (!valid()) {
    return false;
  }
  // 仿真桥给错分辨率是常见事故：CameraInfo 说 640x480，图像来 1280x720。
  // 这时投影矩阵本身合法，但画在图上会整体缩放错 —— 必须显式判掉。
  if (width != image_width || height != image_height) {
    return false;
  }
  // cx/cy 应落在图像主点附近。允许 50% 画幅的宽容度（裁剪/ROI 标定会偏），
  // 超出就说明这组内参根本不属于这张图。
  const double margin_x = 0.5 * static_cast<double>(image_width);
  const double margin_y = 0.5 * static_cast<double>(image_height);
  if (std::abs(k[2]) > margin_x || std::abs(k[5]) > margin_y) {
    return false;
  }
  return true;
}

SyncVerdict evaluate_sync(
  const CameraSnapshot & camera, std::optional<double> fact_stamp_s,
  const DebugSyncConfig & config)
{
  auto make = [](SyncState state, std::string code, bool two_d, bool three_d,
                 std::string detail) {
      SyncVerdict verdict;
      verdict.state = state;
      verdict.code = std::move(code);
      verdict.allow_2d = two_d;
      verdict.allow_3d = three_d;
      verdict.detail = std::move(detail);
      return verdict;
    };

  auto format_delta = [](const char * label, double delta_s) {
      char buffer[96];
      std::snprintf(buffer, sizeof(buffer), "%s=%.0fms", label, delta_s * 1000.0);
      return std::string(buffer);
    };

  // ---- 1. 图像自身是否齐备 ----
  // RGB 缺失时什么都不画：此时既没有参照系，也没有"这帧是什么时候"的信息。
  if (camera.rgb.empty()) {
    return make(SyncState::NO_IMAGE, "NO_IMAGE", false, false, "");
  }
  // 深度缺失只挡三维叠加。二维像素框只用 RGB 与事实的像素坐标，
  // 挡掉它会让"深度坏了但颜色还在"这个很常见的情形完全没法调。
  if (camera.depth.empty()) {
    return make(SyncState::NO_DEPTH, "NO_DEPTH", true, false, "");
  }
  // 内参缺失同样只挡三维。
  if (!camera.info.has_value() || !camera.info->valid()) {
    return make(SyncState::NO_CAMERA_INFO, "NO_CAMERA_INFO", true, false, "");
  }

  // ---- 2. 内参与图像尺寸必须自洽 ----
  // 这一条**也**只挡三维：二维像素框用的是 RGB 自己的尺寸比例，与内参无关。
  // 但要在 detail 里说清差在哪，否则"框画歪了"会被误判成几何解错。
  std::string size_detail;
  const bool size_ok = camera.info->consistent_with(camera.rgb.cols, camera.rgb.rows);
  if (!size_ok) {
    char buffer[128];
    std::snprintf(
      buffer, sizeof(buffer), "info %dx%d vs rgb %dx%d", camera.info->width,
      camera.info->height, camera.rgb.cols, camera.rgb.rows);
    size_detail = buffer;
  }

  // ---- 3. RGB 与深度必须同一时刻（D3） ----
  //
  // 用 eps 而不是裸 `>`：两路时刻都是 double 秒，且通常由 ns 整数换算而来，
  // "恰好 60 ms"在浮点上是 60.000000000000014 ms。裸比较会把它判成超限，
  // 于是"边界上的合法帧"被随机地拒掉 —— 这种失效只在特定时刻值上出现，
  // 是最难复现的一类。eps 与 core 里其他门限判定用的是同一个量级（1e-9 s）。
  constexpr double kStampEps = 1e-9;
  if (camera.rgb_stamp.has_value() && camera.depth_stamp.has_value()) {
    const double delta = std::abs(*camera.rgb_stamp - *camera.depth_stamp);
    if (delta > config.sync_tolerance_s + kStampEps) {
      // 超了同步容差：融合本身在感知链路里就会被拒，调试窗口必须显示同一件事，
      // 否则"窗口看着对齐、行为树不动"这种最难查的偏差就出现了。
      return make(
        SyncState::RGB_DEPTH_MISMATCH, "RGB_DEPTH_MISMATCH", true, false,
        format_delta("Δ", delta) + " > " +
          std::to_string(static_cast<int>(config.sync_tolerance_s * 1000.0)) + "ms");
    }
  } else if (!camera.rgb_stamp.has_value() || !camera.depth_stamp.has_value()) {
    // 任一时刻缺失就无法证明同步。**不假设它同步**：这正是"不可观测就不给结论"。
    return make(SyncState::RGB_DEPTH_MISMATCH, "NO_STAMP", true, false, "缺 stamp");
  }

  // ---- 4. 帧名必须一致 ----
  // rgb 与 depth 来自不同话题时，frame_id 不一致意味着它们不在同一个光学系里，
  // 此时"像素对齐"是巧合而不是共识。
  if (!camera.rgb_frame.empty() && !camera.depth_frame.empty() &&
      camera.rgb_frame != camera.depth_frame)
  {
    return make(
      SyncState::FRAME_MISMATCH, "FRAME_MISMATCH", true, false,
      camera.rgb_frame + " vs " + camera.depth_frame);
  }

  // ---- 5. 事实是否够新 ----
  // 注意顺序：先判"图能不能用"，再判"事实配不配"。反过来的话，图坏了的时候
  // 会先报 STALE，把真正的原因（没有深度）盖掉。
  if (fact_stamp_s.has_value()) {
    const double delta = std::abs(*camera.rgb_stamp - *fact_stamp_s);
    if (delta > config.max_fact_age_s + kStampEps) {
      return make(
        SyncState::STALE, "STALE", true, false,
        format_delta("Δ", delta) + " > " +
          std::to_string(static_cast<int>(config.max_fact_age_s * 1000.0)) + "ms");
    }
  }

  // 到这里的结论：二维可画。
  // 三维还额外要求内参与图像尺寸自洽 —— 尺寸不符时投影会整体缩放错，
  // 而"缩放过"的叠加图比不画更有害（看起来像真实位姿）。
  if (!size_ok) {
    return make(SyncState::INFO_SIZE_MISMATCH, "INFO_SIZE_MISMATCH", true, false, size_detail);
  }
  return make(SyncState::OK, "OK", true, true, "");
}

cv::Mat render_debug_view(const DebugFrame & frame)
{
  cv::Mat canvas(CANVAS_H, CANVAS_W, CV_8UC3, bgr(BG));
  draw_header(canvas, frame);
  draw_image_area(canvas, frame);
  draw_world_panel(canvas, frame.world);
  draw_depth_area(canvas, frame.depth);
  draw_facts_panel(canvas, frame);
  return canvas;
}

cv::Mat render_debug_scene(const DebugScene & scene)
{
  // BOTH 模式用更高的画布；单相机模式**完全**沿用旧布局常量，
  // 这样旧截图与旧单测的像素位置仍然成立。
  const bool both = scene.camera_mode == CameraMode::BOTH;
  const int height = both ? CANVAS_H_BOTH : CANVAS_H;
  cv::Mat canvas(height, CANVAS_W, CV_8UC3, bgr(BG));

  // The CAMERA_ONLY bench intentionally does not publish formal facts.
  // An empty fact stream has NO timestamp against which to reject a live
  // RGB-D preview. Keep the original 250 ms age gate whenever there is
  // at least one actual formal piece/tower/world record.
  const bool has_formal_facts = !scene.facts.pieces.empty() ||
    !scene.facts.towers.empty() || !scene.facts.world.empty();
  const std::optional<double> formal_fact_stamp =
    has_formal_facts ? scene.fact_stamp : std::nullopt;

  if (!both) {
    // ---- 单相机：复用旧的四块渲染路径 ----
    // 直接沿用 draw_header / draw_world_panel / draw_facts_panel，
    // 只把"图像区"换成带门控的 draw_camera_panel。
    // 复用而不是重写：两张窗口（旧/新）显示同一批事实的方式必须完全一致。
    draw_header(canvas, scene.facts);
    draw_config_fallback(canvas, scene.config_status);
    const CameraSnapshot & camera =
      (scene.camera_mode == CameraMode::WRIST_ONLY) ? scene.wrist : scene.head;
    const SyncVerdict verdict = evaluate_sync(camera, formal_fact_stamp, scene.sync);
    // 二维框只在相机就是"事实所属相机"时才画。事实的 image_bbox 属于哪一路
    // 是**没有字段说明的**（PieceFacts 里没有 camera 字段），所以这里靠模式约定：
    // OVERVIEW 下事实来自头部相机，WRIST_ONLY 时不画框（腕部画面本来就不该
    // 套头部的像素框）。这条约定写在这里，是为了让"框画错地方"不可能发生。
    const std::vector<PieceFacts> & boxes =
      (scene.camera_mode == CameraMode::WRIST_ONLY) ? empty_pieces() : scene.facts.pieces;
    const nvwa::perception::ColorScanResult & active_scan =
      (scene.camera_mode == CameraMode::WRIST_ONLY) ? scene.wrist_scan : scene.head_scan;
    draw_camera_panel(
      canvas, RGB_BOX, camera, verdict, boxes,
      scene.camera_mode == CameraMode::WRIST_ONLY ? "腕部彩色（未叠加头部事实）" : "头部彩色 + 叠加",
      active_scan, scene.candidate_overlay, scene.prod_candidates, scene.prod_matches,
      scene.overlay, scene.target_draw_bbox, scene.target_draw_dashed,
      scene.target_allow_current_3d, scene.target_age_s);
    draw_world_panel(canvas, scene.facts.world);
    // 深度区沿用旧实现：它自己处理"空/全无效"的提示，与门控是两件事
    // （门控管"能不能叠加三维"，深度伪彩只是看一眼深度质量）。
    draw_depth_area(canvas, camera.depth);
    draw_facts_panel(canvas, scene.facts);
    draw_prod_diagnostics(canvas, FACTS_BOX, scene.prod_debug_status, scene.prod_diagnostic_lines);
    draw_unified_status(canvas, FACTS_BOX, scene.unified_status_lines);
    draw_paused_banner(canvas, scene.paused);
    return canvas;
  }

  // ---- BOTH：2x2 网格 + 底部世界状态/事件条 ----
  draw_header(canvas, scene.facts);
  draw_config_fallback(canvas, scene.config_status);

  const int grid_y = HEADER_H + 14;
  const int row2_y = grid_y + CELL_H + 34;
  const Box head_rgb{PAD, grid_y, CELL_W, CELL_H};
  const Box wrist_rgb{PAD + CELL_W + 16, grid_y, CELL_W, CELL_H};
  const Box head_depth{PAD, row2_y, CELL_W, CELL_H};
  const Box wrist_depth{PAD + CELL_W + 16, row2_y, CELL_W, CELL_H};

  const SyncVerdict head_verdict =
    evaluate_sync(scene.head, formal_fact_stamp, scene.sync);
  const SyncVerdict wrist_verdict =
    evaluate_sync(scene.wrist, formal_fact_stamp, scene.sync);

  // 只有头部画像素框（理由同上：PieceFacts 没有 camera 字段）。
  // 生产候选只属于头部：腕部不叠加生产候选（prod_matches=false）。
  draw_camera_panel(
    canvas, head_rgb, scene.head, head_verdict, scene.facts.pieces, "头部彩色 + 叠加",
    scene.head_scan, scene.candidate_overlay, scene.prod_candidates, scene.prod_matches,
    scene.overlay, scene.target_draw_bbox, scene.target_draw_dashed,
    scene.target_allow_current_3d, scene.target_age_s);
  draw_camera_panel(
    canvas, wrist_rgb, scene.wrist, wrist_verdict, empty_pieces(), "腕部彩色（不叠加头部框）",
    scene.wrist_scan, scene.candidate_overlay, {}, false, scene.overlay, false, false, false, -1.0);
  draw_depth_area_in(canvas, head_depth, scene.head.depth, head_verdict, "头部深度");
  draw_depth_area_in(canvas, wrist_depth, scene.wrist.depth, wrist_verdict, "腕部深度");

  // 底部条：世界状态表 + 事件。高度固定，避免"事实多了就把布局顶掉"。
  const int bottom_y = row2_y + CELL_H + 26;
  const int bottom_h = height - bottom_y - PAD;
  if (bottom_h > 90) {
    const Box world_bottom{PAD, bottom_y, CELL_W, bottom_h};
    const Box facts_bottom{PAD + CELL_W + 16, bottom_y, CELL_W, bottom_h};
    draw_world_panel_in(canvas, world_bottom, scene.facts.world);
    draw_facts_panel_in(canvas, facts_bottom, scene.facts);
    draw_prod_diagnostics(canvas, facts_bottom, scene.prod_debug_status, scene.prod_diagnostic_lines);
  }
  draw_paused_banner(canvas, scene.paused);
  return canvas;
}

DebugFrame synthetic_frame()
{
  const common::config::VisionConfig config =
    common::config::VisionConfig::from_yaml(std::nullopt, common::TeamColor::RED);
  core::VisionPipeline pipeline(config, common::TeamColor::RED);
  // I1：先把"机器人已经静止"这件事建立起来。0.6 s > static_before_measurement_s(0.30)，
  // 所以首帧就该出事实 —— 与真机一致（真机也是等静止够久才开始给可操作位姿）。
  pipeline.update_base_pose(common::Pose3(common::Vec3(0.0, 0.0, 0.0), 0.0, 0.0, 0.0, "odom"), 0.0);
  const double now = 0.60;

  const double heavy_edge = common::rules::FOUNDATION.max_edge_m();
  const double top_edge = common::rules::TOP.max_edge_m();

  std::vector<core::PieceCandidate> candidates;

  core::PieceCandidate heavy;
  heavy.slot_id = "transfer_01";
  heavy.points = cube_surface(common::Vec3(0.90, -0.26, heavy_edge / 2.0), heavy_edge, 0.030);
  heavy.color = common::TeamColor::RED;
  heavy.view_angle_deg = 38.0;
  heavy.top_pixels = 4200;
  heavy.stamp_s = now;
  heavy.image_bbox = std::array<int, 4>{{200, 300, 340, 440}};
  candidates.push_back(std::move(heavy));

  core::PieceCandidate top;
  top.slot_id = "transfer_02";
  top.points = visible_surfaces(common::Vec3(0.90, 0.28, top_edge / 2.0), top_edge);
  // 2D 阶段只看红像素，会先把这件判成"红"；真正的六面分类在 O_top 里做。
  top.color = common::TeamColor::RED;
  top.view_angle_deg = 30.0;
  top.top_pixels = 1500;
  top.stamp_s = now;
  top.image_bbox = std::array<int, 4>{{392, 300, 452, 360}};
  top.color_probe = mixed_top_color_probe();
  candidates.push_back(std::move(top));

  pipeline.observe_transfer(candidates, now);

  pipeline.observe_tower(
    "l1_public_1",
    stacked_tower_points(common::Vec3(1.30, 0.35, 0.0), common::rules::FIELD.l1_build_floor_z_m()), 30.0,
    now);

  const common::PerceptionSnapshot snapshot = pipeline.snapshot(now);

  DebugFrame frame;
  frame.pieces.reserve(snapshot.pieces.size());
  for (const auto & item : snapshot.pieces) {
    frame.pieces.push_back(piece_facts(item));
  }
  frame.towers.reserve(snapshot.towers.size());
  for (const auto & item : snapshot.towers) {
    frame.towers.push_back(tower_facts(item));
  }
  frame.world.reserve(snapshot.world.size());
  for (const auto & record : snapshot.world) {
    frame.world.push_back(slot_facts(record));
  }
  frame.events.reserve(snapshot.events.size());
  for (const auto & event : snapshot.events) {
    frame.events.push_back(event_facts(event));
  }

  // 合成一张彩色图（绿底 + 两块色块）与一张深度图（斜平面）。
  // 色块的位置与 PieceCandidate::image_bbox 对齐，这样叠加框正好落在色块上 ——
  // 框画歪了能一眼看出来（这也是一种自检）。
  frame.rgb = cv::Mat(480, 640, CV_8UC3, cv::Scalar(30, 70, 30));
  cv::rectangle(frame.rgb, cv::Rect(cv::Point(200, 300), cv::Point(339, 439)), cv::Scalar(34, 34, 223), cv::FILLED);
  cv::rectangle(frame.rgb, cv::Rect(cv::Point(392, 300), cv::Point(451, 359)), cv::Scalar(255, 0, 50), cv::FILLED);
  frame.depth = cv::Mat(480, 640, CV_32FC1);
  for (int row = 0; row < frame.depth.rows; ++row) {
    float * line = frame.depth.ptr<float>(row);
    const float base = 1.0F + (static_cast<float>(row) / 480.0F) * 0.6F;
    for (int column = 0; column < frame.depth.cols; ++column) {
      line[column] = base;
    }
  }

  frame.status.team = "RED";
  frame.status.backend = "cv2";
  frame.status.static_for = 0.61;
  frame.status.fps = 0.0;
  return frame;
}
}  // namespace nvwa::detector

namespace nvwa::detector
{
namespace
{
struct CameraTopics {
  std::string rgb;
  std::string depth;
  std::string info;
};

struct DebugOptions {
  bool synthetic = false;
  std::string save_path;
  std::string save_dir = "/tmp/nvwa_debug";
  // 逐帧转储：把**每一帧渲染结果**连同显示状态一起写盘，用于离线量化"闪"。
  // 再加一条规矩（见 docs/error/README.md E-47）：判断"闪不闪"必须靠逐帧像素差，
  // 不许靠眼睛描述、更不许靠推理猜根因。
  int dump_frames = 0;
  std::string dump_dir = "/tmp/nvwa_frames";
  std::string rgb_topic = "/nuwa/camera_head/rgb";
  std::string depth_topic = "/nuwa/camera_head/depth";
  CameraTopics head{"/nuwa/camera_head/rgb", "/nuwa/camera_head/depth",
                    "/nuwa/camera_head/color/camera_info"};
  CameraTopics wrist{"/nuwa/camera_wrist/rgb", "/nuwa/camera_wrist/depth",
                     "/nuwa/camera_wrist/color/camera_info"};
  std::string window = "MEIC vision debug";
  std::string backend = "cv2";
  std::string team = "RED";
  double rate_hz = 10.0;
  CameraMode camera_mode = CameraMode::HEAD_ONLY;
  OverlayMode overlay = OverlayMode::OVERVIEW;
  CandidateOverlay candidate_overlay = CandidateOverlay::OFF;  // 默认不叠加，按 o 开启
  DebugSyncConfig sync;

  bool set_mode(const std::string & text);
  bool set_overlay(const std::string & text);
};

// 颜色候选扫描器：与生产节点同一套色度判据（vision.yaml 同源）+ ImagePreprocessor::scan。
// Debug Preview 用它在**没有 ScanRequest**的情况下低频跑同一纯函数，只用于叠加，
// 不写 WorldState、不发事件、不判比赛语义。
struct CandidateScanner
{
  common::color::ChromaticityColorModel color;
  std::vector<double> roi{0.02, 0.05, 0.98, 0.95};
  int min_pixels = 60;
  std::string config_status = "CONFIG_OK";      // CONFIG_OK / CONFIG_FALLBACK
  std::string config_source;                     // vision.yaml 路径（空 = 未解析）
  // 显示过滤参数（只读调试）：抑制杂背景/纹理/细长条假框。
  // 不做面积上限——近距离方块合法占大面积，方块 vs 背景面交给 T3 深度/几何。
  int max_display = 5;
  double min_fill_ratio = 0.35;
  double max_aspect_ratio = 4.0;

  CandidateScanner()
  {
    try {
      config_source = common::config::resolve_config_path(std::nullopt);
      const common::config::VisionConfig config =
        common::config::VisionConfig::from_yaml(std::nullopt, common::TeamColor::RED);
      // 与 pipeline.cpp::VisionPipeline 构造里的 color_ 完全一致。
      common::color::ColorModelOptions options;
      options.pure_dominance = config.cameras.face.pure_dominance;
      options.mixed_low = config.cameras.face.mixed_low;
      options.mixed_high = config.cameras.face.mixed_high;
      options.min_coverage = config.cameras.face.min_coverage;
      options.min_samples = config.cameras.face.min_samples;
      options.min_sum = config.cameras.chromaticity.min_sum;
      options.red_r_min = config.cameras.chromaticity.red_r_min;
      options.red_r_minus_g_min = config.cameras.chromaticity.red_r_minus_g_min;
      options.red_r_minus_b_min = config.cameras.chromaticity.red_r_minus_b_min;
      options.blue_b_min = config.cameras.chromaticity.blue_b_min;
      options.blue_b_minus_r_min = config.cameras.chromaticity.blue_b_minus_r_min;
      options.blue_b_minus_g_min = config.cameras.chromaticity.blue_b_minus_g_min;
      color = common::color::ChromaticityColorModel(options);
      std::vector<common::color::Rgb> red_ref;
      std::vector<common::color::Rgb> blue_ref;
      for (const auto & s : config.cameras.color_calibration.red_samples) {
        red_ref.push_back(common::color::Rgb{s[0], s[1], s[2]});
      }
      for (const auto & s : config.cameras.color_calibration.blue_samples) {
        blue_ref.push_back(common::color::Rgb{s[0], s[1], s[2]});
      }
      if (!red_ref.empty() && !blue_ref.empty()) {
        color.calibrate_from_faces(red_ref, blue_ref);
      }
      roi.assign(config.cameras.roi_normalized.begin(), config.cameras.roi_normalized.end());
      min_pixels = config.cameras.min_component_pixels;
    } catch (const std::exception & error) {
      // 配置缺失时退回默认门限（与 vision.yaml 的出厂值一致），但必须**显式标记**，
      // 不能伪装成正常配置：用户改了 yaml 却看到旧阈值时能一眼发现。
      config_status = std::string("CONFIG_FALLBACK:") + error.what();
    }
  }

  core::ColorScanResult scan_bgr(
    const cv::Mat & bgr, const std::string & camera_id, double stamp_s,
    const std::string & frame_id, int max_components = 32) const
  {
    core::ColorScanResult result;
    if (bgr.empty() || bgr.type() != CV_8UC3) {
      return result;
    }
    cv::Mat rgb;
    cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
    if (!rgb.isContinuous()) {
      rgb = rgb.clone();
    }
    common::ImageFrame frame;
    frame.width = rgb.cols;
    frame.height = rgb.rows;
    frame.rgb.assign(rgb.data, rgb.data + static_cast<std::size_t>(rgb.total()) * 3U);
    frame.stamp_s = stamp_s;
    frame.frame_id = frame_id;
    const core::ImagePreprocessor preprocessor(color, roi, min_pixels, true);
    result = preprocessor.scan(frame, max_components, camera_id);
    // 显示过滤：只留块状 top-N，抑制杂背景假框（只读，不改判据/统计）。
    filter_display_candidates(result, max_display, min_fill_ratio, max_aspect_ratio);
    return result;
  }
};

DebugScene synthetic_scene(const DebugFrame & frame, const DebugOptions & options)
{
  DebugScene scene;
  scene.camera_mode = options.camera_mode;
  scene.overlay = options.overlay;
  scene.sync = options.sync;
  scene.facts = frame;
  scene.fact_stamp = 0.0;

  auto fill = [&frame](CameraSnapshot & camera, bool with_geometry) {
      camera.rgb = frame.rgb;
      camera.depth = frame.depth;
      camera.rgb_stamp = 0.0;
      camera.depth_stamp = 0.010;
      camera.rgb_frame = "camera_color_optical_frame";
      camera.depth_frame = "camera_color_optical_frame";
      if (!with_geometry || frame.rgb.empty()) {
        return;
      }
      CameraInfoFacts info;
      info.width = frame.rgb.cols;
      info.height = frame.rgb.rows;
      info.frame_id = "camera_color_optical_frame";
      info.distortion_model = "plumb_bob";
      // 640x480 的典型 D435i 彩色内参，只用于"画得出来"的演示。
      info.k = {615.0, 0.0, 320.0, 0.0, 615.0, 240.0, 0.0, 0.0, 1.0};
      info.stamp_s = 0.0;
      camera.info = info;
    };

  fill(scene.head, /*with_geometry=*/true);
  // 腕部刻意**不给内参**：真机上腕部相机经常还没标定，让它们在这里就是
  // NO_CAMERA_INFO 状态，能直接看到降级提示画得对不对。
  fill(scene.wrist, /*with_geometry=*/false);
  scene.wrist.info.reset();

  // Debug Preview：对合成 RGB 跑同一 ImagePreprocessor::scan，供候选叠加。
  const CandidateScanner scanner;
  scene.head_scan = scanner.scan_bgr(frame.rgb, "head", 0.0, "camera_color_optical_frame");
  scene.wrist_scan = scanner.scan_bgr(frame.rgb, "wrist", 0.0, "camera_color_optical_frame");
  scene.config_status = scanner.config_status;
  return scene;
}

bool DebugOptions::set_mode(const std::string & text)
{
  std::string lowered = text;
  for (char & character : lowered) {
    character = static_cast<char>(std::tolower(static_cast<unsigned char>(character)));
  }
  if (lowered == "head") {
    camera_mode = CameraMode::HEAD_ONLY;
    return true;
  }
  if (lowered == "wrist") {
    camera_mode = CameraMode::WRIST_ONLY;
    return true;
  }
  if (lowered == "both") {
    camera_mode = CameraMode::BOTH;
    return true;
  }
  return false;
}

bool DebugOptions::set_overlay(const std::string & text)
{
  std::string lowered = text;
  for (char & character : lowered) {
    character = static_cast<char>(std::tolower(static_cast<unsigned char>(character)));
  }
  if (lowered == "overview") {
    overlay = OverlayMode::OVERVIEW;
    return true;
  }
  // 另外三个模式的**枚举**已定，但绘制留到 V1/V2/V3。这里接受它们并给出提示，
  // 而不是拒绝：这样启动脚本可以先写上新参数，行为随阶段推进自动生效。
  if (lowered == "geometry") {
    overlay = OverlayMode::GEOMETRY;
    return true;
  }
  if (lowered == "color") {
    overlay = OverlayMode::COLOR;
    return true;
  }
  if (lowered == "logo") {
    overlay = OverlayMode::LOGO;
    return true;
  }
  return false;
}

class DebugNode : public rclcpp::Node
{
public:
  explicit DebugNode(const DebugOptions & options)
  : Node("meic_vision_debug"), options_(options)
  {
    using sensor_msgs::msg::CameraInfo;
    using sensor_msgs::msg::Image;
    // 头/腕两组订阅。用数组 + 循环而不是复制粘贴：两路的处理必须**完全一致**，
    // 复制粘贴迟早会出现"只给头相机加了某项检查"这种不对称。
    struct Group {
      CameraId id;
      const CameraTopics & topics;
    };
    const Group groups[] = {
      {CameraId::HEAD, options_.head}, {CameraId::WRIST, options_.wrist}};
    for (const Group & group : groups) {
      auto & slot = (group.id == CameraId::HEAD) ? head_ : wrist_;
      slot.id = group.id;
      // 图像队列 keep_last(1)：只留最新帧，避免高分辨率相机在队列里堆数 MB、
      // 回调取到旧帧（表现为"画面比实时滞后"）。CameraInfo 变化慢，keep_last(5)。
      rgb_subs_.push_back(create_subscription<Image>(
        group.topics.rgb, rclcpp::SensorDataQoS().keep_last(1),
        [this, id = group.id](Image::ConstSharedPtr message) { on_rgb(*message, id); }));
      depth_subs_.push_back(create_subscription<Image>(
        group.topics.depth, rclcpp::SensorDataQoS().keep_last(1),
        [this, id = group.id](Image::ConstSharedPtr message) { on_depth(*message, id); }));
      info_subs_.push_back(create_subscription<CameraInfo>(
        group.topics.info, rclcpp::SensorDataQoS().keep_last(5),
        [this, id = group.id](CameraInfo::ConstSharedPtr message) { on_info(*message, id); }));
    }
    blocks_sub_ = create_subscription<nvwa_interfaces::msg::BlockArray>(
      "/nuwa/vision/blocks", 10, [this](nvwa_interfaces::msg::BlockArray::ConstSharedPtr message) {
        pieces_.clear();
        pieces_.reserve(message->items.size());
        for (const auto & item : message->items) {
          pieces_.push_back(piece_facts_from_msg(item));
        }
        facts_stamp_ = now().seconds();
      });
    towers_sub_ = create_subscription<nvwa_interfaces::msg::TowerArray>(
      "/nuwa/vision/towers", 10, [this](nvwa_interfaces::msg::TowerArray::ConstSharedPtr message) {
        towers_.clear();
        towers_.reserve(message->items.size());
        for (const auto & item : message->items) {
          towers_.push_back(tower_facts_from_msg(item));
        }
        facts_stamp_ = now().seconds();
      });
    world_sub_ = create_subscription<nvwa_interfaces::msg::SlotRecordArray>(
      "/nuwa/vision/world_state", 10,
      [this](nvwa_interfaces::msg::SlotRecordArray::ConstSharedPtr message) {
        world_.clear();
        world_.reserve(message->items.size());
        for (const auto & item : message->items) {
          world_.push_back(slot_facts_from_msg(item));
        }
        facts_stamp_ = now().seconds();
      });
    events_sub_ = create_subscription<nvwa_interfaces::msg::VisionEventArray>(
      "/nuwa/vision/events", 10,
      [this](nvwa_interfaces::msg::VisionEventArray::ConstSharedPtr message) {
        events_.clear();
        events_.reserve(message->items.size());
        for (const auto & item : message->items) {
          events_.push_back(event_facts_from_msg(item));
        }
        facts_stamp_ = now().seconds();
      });
    // Unified Logo+Stone texts: read-only and independently time-expiring.
    unified_status_sub_ = create_subscription<std_msgs::msg::String>(
      "/nuwa/vision/debug/unified_status", rclcpp::QoS(2),
      [this](std_msgs::msg::String::ConstSharedPtr message) {
        unified_status_text_ = message->data;
        last_unified_status_at_ = std::chrono::steady_clock::now();
      });
    // T4：生产节点的只读调试流。只订阅、只叠加，不写任何事实。
    debug_candidates_sub_ = create_subscription<nvwa_interfaces::msg::ColorCandidateDebugArray>(
      "/nuwa/vision/debug/candidates", rclcpp::QoS(2),
      [this](nvwa_interfaces::msg::ColorCandidateDebugArray::ConstSharedPtr message) {
        prod_candidates_ = *message;
        prod_candidates_stamp_ = rclcpp::Time(message->header.stamp).seconds();
      });
    debug_diagnostics_sub_ = create_subscription<nvwa_interfaces::msg::VisionDiagnosticArray>(
      "/nuwa/vision/debug/diagnostics", rclcpp::QoS(2),
      [this](nvwa_interfaces::msg::VisionDiagnosticArray::ConstSharedPtr message) {
        prod_diagnostics_ = *message;
        prod_diagnostics_stamp_ = rclcpp::Time(message->header.stamp).seconds();
        last_diagnostic_arrival_ = std::chrono::steady_clock::now();
        // 诊断刚到，此刻它的采集帧一定还在历史里（实测偏差 0 ms，23/23）。
        // 就地钉住这一帧，后续重绘不必再回查。
        pinned_prod_frame_.image.release();
        pinned_prod_frame_.stamp = 0.0;
        pinned_prod_frame_.frame.clear();
        if (!message->header.frame_id.empty()) {
          double best_delta = 1e18;
          for (const auto & entry : head_rgb_history_) {
            if (entry.frame != message->header.frame_id || entry.image.empty()) {
              continue;
            }
            const double delta = std::abs(entry.stamp - *prod_diagnostics_stamp_);
            if (delta < best_delta) {
              best_delta = delta;
              entry.image.copyTo(pinned_prod_frame_.image);
              pinned_prod_frame_.stamp = entry.stamp;
              pinned_prod_frame_.frame = entry.frame;
            }
          }
          const double tolerance = options_.sync.sync_tolerance_s + 1e-9;
          if (best_delta > tolerance) {
            pinned_prod_frame_.image.release();
          }
        }
        // Pin depth from the SAME acquisition, not latest live depth.
        pinned_prod_depth_.image.release();
        pinned_prod_depth_.stamp = 0.0;
        pinned_prod_depth_.frame.clear();
        if (!pinned_prod_frame_.image.empty()) {
          double best_delta = 1e18;
          for (const auto & entry : head_depth_history_) {
            if (entry.frame != pinned_prod_frame_.frame || entry.image.empty()) continue;
            const double delta = std::abs(entry.stamp - pinned_prod_frame_.stamp);
            if (delta < best_delta) {
              best_delta = delta;
              entry.image.copyTo(pinned_prod_depth_.image);
              pinned_prod_depth_.stamp = entry.stamp;
              pinned_prod_depth_.frame = entry.frame;
            }
          }
          if (best_delta > options_.sync.sync_tolerance_s + 1e-9) {
            pinned_prod_depth_.image.release();
          }
        }
      });

    // 刷新定时器用**墙钟**：它是"重绘节拍"，不是任何判据的时间基准。
    // 显示出来的频率、静止时长一律取自 ROS 时钟（now()），两者不混用。
    const double period = 1.0 / std::max(1.0, options_.rate_hz);
    timer_ = create_wall_timer(
      std::chrono::duration<double>(period), [this]() { tick(); });
    started_at_ = now().seconds();
    // 必须打印**实际生效**的话题（options_.head.*），而不是遗留字段 rgb_topic。
    // 这两者在加了双相机之后就分家了：只打印旧字段会让人以为 --head-rgb 没生效，
    // 于是去排查参数解析——而真正的问题可能根本不在这里。日志骗人的代价，
    // 这个项目已经付过一次（驱动"等待话题"那次）。
    RCLCPP_INFO(
      get_logger(), "调试窗口已启动：头部 %s / %s，腕部 %s / %s（%.0f Hz）",
      options_.head.rgb.c_str(), options_.head.depth.c_str(), options_.wrist.rgb.c_str(),
      options_.wrist.depth.c_str(), options_.rate_hz);
    if (scanner_.config_status == "CONFIG_OK") {
      RCLCPP_INFO(get_logger(), "候选扫描配置：OK（%s）", scanner_.config_source.c_str());
    } else {
      RCLCPP_WARN(
        get_logger(), "候选扫描配置加载失败，退回默认门限（%s）", scanner_.config_status.c_str());
    }
  }

private:
  CameraSnapshot & snapshot_for(CameraId id)
  {
    return (id == CameraId::HEAD) ? head_ : wrist_;
  }

  void on_rgb(const sensor_msgs::msg::Image & message, CameraId id)
  {
    cv::Mat bgr_image;
    if (!image_to_bgr(message, bgr_image, warner_, now().seconds())) {
      return;
    }
    CameraSnapshot & slot = snapshot_for(id);
    // 复制一份：消息的缓冲区在处理返回后会被 DDS 回收，直接持有会是悬垂引用。
    bgr_image.copyTo(slot.rgb);
    // stamp 与 frame_id 必须与图像一起存。只存图像就等于"不知道这帧是什么时候、
    // 哪个坐标系" —— 三维叠加的正确性完全依赖这两个。
    slot.rgb_stamp = rclcpp::Time(message.header.stamp).seconds();
    slot.rgb_frame = message.header.frame_id;
    if (id == CameraId::HEAD) {
      // 只留最近 10 帧（720p 约 27 MB）：生产诊断最多滞后几百毫秒，10 帧
      // 足够覆盖；再长只是白占内存。
      HistoricRgb entry;
      entry.stamp = rclcpp::Time(message.header.stamp).seconds();
      entry.frame = message.header.frame_id;
      slot.rgb.copyTo(entry.image);
      head_rgb_history_.push_back(std::move(entry));
      while (head_rgb_history_.size() > 10) {
        head_rgb_history_.pop_front();
      }
    }
  }

  void on_depth(const sensor_msgs::msg::Image & message, CameraId id)
  {
    cv::Mat meters;
    if (!depth_to_meters(message, meters, warner_, now().seconds())) {
      return;
    }
    CameraSnapshot & slot = snapshot_for(id);
    meters.copyTo(slot.depth);
    slot.depth_stamp = rclcpp::Time(message.header.stamp).seconds();
    slot.depth_frame = message.header.frame_id;
    if (id == CameraId::HEAD) {
      HistoricDepth entry;
      entry.stamp = *slot.depth_stamp;
      entry.frame = slot.depth_frame;
      slot.depth.copyTo(entry.image);
      head_depth_history_.push_back(std::move(entry));
      while (head_depth_history_.size() > 18) head_depth_history_.pop_front();
    }
  }

  void on_info(const sensor_msgs::msg::CameraInfo & message, CameraId id)
  {
    CameraInfoFacts facts;
    facts.width = static_cast<int>(message.width);
    facts.height = static_cast<int>(message.height);
    for (std::size_t index = 0; index < 9U; ++index) {
      facts.k[index] = message.k[index];
    }
    // d 可能是空（无畸变模型）。不足 5 个时补 0 是**安全**的：系数 0 表示无畸变，
    // 而"缺失"与"无畸变"在 plumb_bob 下是同一个数学结果。但模型名会原样保留，
    // 非 plumb_bob（如 fisheye）时必须由调用方警惕 —— 见 valid() 的注释。
    for (std::size_t index = 0; index < 5U; ++index) {
      facts.d[index] = (index < message.d.size()) ? message.d[index] : 0.0;
    }
    facts.distortion_model = message.distortion_model;
    facts.frame_id = message.header.frame_id;
    facts.stamp_s = rclcpp::Time(message.header.stamp).seconds();
    snapshot_for(id).info = facts;
  }

  DebugScene build_scene(double fps)
  {
    if (paused_ && frozen_.has_value()) {
      DebugScene scene = *frozen_;
      scene.paused = true;
      return scene;
    }
    DebugScene scene;
    scene.head = head_;
    scene.wrist = wrist_;
    scene.camera_mode = options_.camera_mode;
    scene.overlay = options_.overlay;
    scene.candidate_overlay = options_.candidate_overlay;
    scene.sync = options_.sync;
    if (last_unified_status_at_ != std::chrono::steady_clock::time_point{} &&
        std::chrono::duration<double>(
          std::chrono::steady_clock::now() - last_unified_status_at_).count() < 1.5) {
      std::istringstream stream(unified_status_text_);
      std::string row;
      while (std::getline(stream, row) && scene.unified_status_lines.size() < 5) {
        scene.unified_status_lines.push_back(row);
      }
    }
    // OFF 时**不跑预览扫描**；只扫当前显示的相机；同一采集 stamp 复用缓存。
    const auto scan_start = std::chrono::steady_clock::now();
    if (options_.candidate_overlay != CandidateOverlay::OFF) {
      const auto scan_camera = [this](
                                 const CameraSnapshot & slot, const std::string & id,
                                 std::optional<double> & cached_stamp,
                                 core::ColorScanResult & cache) -> core::ColorScanResult {
        const double stamp = slot.rgb_stamp.value_or(0.0);
        if (!slot.rgb.empty() && cached_stamp.has_value() && *cached_stamp == stamp) {
          return cache;  // 同帧复用，不重复扫描
        }
        cache = scanner_.scan_bgr(slot.rgb, id, stamp, slot.rgb_frame);
        cached_stamp = stamp;
        return cache;
      };
      const bool head_active =
        options_.camera_mode == CameraMode::HEAD_ONLY || options_.camera_mode == CameraMode::BOTH;
      const bool wrist_active =
        options_.camera_mode == CameraMode::WRIST_ONLY || options_.camera_mode == CameraMode::BOTH;
      if (head_active) {
        scene.head_scan = scan_camera(head_, "head", head_scan_stamp_, head_scan_cache_);
      }
      if (wrist_active) {
        scene.wrist_scan = scan_camera(wrist_, "wrist", wrist_scan_stamp_, wrist_scan_cache_);
      }
    }
    const double scan_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - scan_start).count();
    scene.config_status = scanner_.config_status;
    scene.facts.status.scan_ms = scan_ms;
    // T4：生产诊断/候选配对（只读）。用当前相机 RGB 的采集 stamp **与 frame_id** 比对；
    // 时间或相机不符都判 STALE_OVERLAY / 不配对，绝不把头部诊断贴到腕部、旧诊断贴到新帧。
    {
      // 生产叠图必须画在**诊断所属的那一帧**上（任务书 §8.4）。
      //
      // 实测（本机，请求 2 Hz）：诊断时刻与"最新 RGB 帧"恒差 67 ms，而容差是
      // 60 ms —— 拿最新帧比对必然 STALE_OVERLAY，于是叠图永远不出现。但缓冲里
      // 总有一帧与诊断时刻差 0 ms（23/23）。所以改为：诊断到达时立刻钉住那一帧
      // （见订阅回调），重绘用它，容差**一个字不改**。
      const bool diagnostic_fresh =
        last_diagnostic_arrival_ != std::chrono::steady_clock::time_point{} &&
        std::chrono::duration<double>(
          std::chrono::steady_clock::now() - last_diagnostic_arrival_).count() <= 0.80;
      // 钉帧不能绑在"诊断是否新鲜"上。
      // 之前 pin_valid 要求 diagnostic_fresh，一旦诊断过期就退回**实时帧**，而候选
      // 坐标仍来自最后一次诊断所属的那一帧 —— 相机一动，框就在新画面上滑动，
      // 肉眼看到的就是"一直闪"。正确做法与 ByteTrack 的 max_age/lost_buffer 一致：
      // 目标在保有窗口内继续显示，并且**整帧冻结**，框与画面永远同源。
      // 窗口结束后才真正丢弃，绝不无限延长。
      const double pin_age =
        last_diagnostic_arrival_ == std::chrono::steady_clock::time_point{} ? 1e9 :
        std::chrono::duration<double>(
          std::chrono::steady_clock::now() - last_diagnostic_arrival_).count();
      // 只在诊断自己那一帧到达后的**很短窗口**内用钉帧。
      // 上一版把窗口放到 2.0 s，等于把实时画面冻成 1.25 fps 的幻灯片：
      // 诊断 1.25 Hz、窗口 2 s，画面每 800 ms 才跳一次，肉眼看就是"闪+残影"。
      // 钉帧的本意是"让框和它所属的那一帧对上"，不是"把视频停住"。
      const bool pin_valid = pin_age <= 0.10 && !pinned_prod_frame_.image.empty() &&
        prod_diagnostics_stamp_.has_value() && options_.camera_mode != CameraMode::WRIST_ONLY;
      if (pin_valid) {
        scene.head.rgb = pinned_prod_frame_.image.clone();
        scene.head.rgb_stamp = pinned_prod_frame_.stamp;
        scene.head.rgb_frame = pinned_prod_frame_.frame;
        if (!pinned_prod_depth_.image.empty() &&
            preview_quality::rgbd_pair(pinned_prod_frame_.stamp, pinned_prod_depth_.stamp,
                                      options_.sync.sync_tolerance_s)) {
          scene.head.depth = pinned_prod_depth_.image.clone();
          scene.head.depth_stamp = pinned_prod_depth_.stamp;
          scene.head.depth_frame = pinned_prod_depth_.frame;
        } else {
          // No same-time depth available: explicitly show NO_DEPTH, never a 934 ms mismatch.
          scene.head.depth.release();
          scene.head.depth_stamp.reset();
          scene.head.depth_frame.clear();
        }
      }
      const CameraSnapshot & active_cam =
        (options_.camera_mode == CameraMode::WRIST_ONLY) ? scene.wrist : scene.head;
      const double rgb_stamp = active_cam.rgb_stamp.value_or(0.0);
      scene.prod_debug_status = "NO_DEBUG";
      scene.prod_matches = false;
      scene.prod_candidates.clear();
      scene.prod_diagnostic_lines.clear();
      const bool camera_match =
        !active_cam.rgb_frame.empty() &&
        active_cam.rgb_frame == prod_diagnostics_.header.frame_id;
      if (prod_diagnostics_stamp_.has_value()) {
        const double delta = std::abs(rgb_stamp - *prod_diagnostics_stamp_);
        const bool time_match = delta <= options_.sync.sync_tolerance_s + 1e-9;
        const bool candidate_match = prod_candidates_stamp_.has_value() &&
          preview_quality::same_capture(*prod_candidates_stamp_, *prod_diagnostics_stamp_) &&
          prod_candidates_.request_id == prod_diagnostics_.request_id &&
          prod_candidates_.header.frame_id == prod_diagnostics_.header.frame_id;
        scene.prod_matches = time_match && camera_match && candidate_match && pin_valid;
        scene.prod_observation_valid = time_match && camera_match && candidate_match;
        scene.prod_debug_status = !diagnostic_fresh ? "DIAGNOSTIC_EXPIRED" :
          (!candidate_match ? "CANDIDATE_DIAGNOSTIC_MISMATCH" :
          (scene.prod_matches ? "OK" : (camera_match ? "STALE_OVERLAY" : "CAMERA_MISMATCH")));
        for (const auto & diag : prod_diagnostics_.items) {
          std::string line = diag.stage + " " + diag.status;
          if (!diag.reason.empty()) {
            line += " " + diag.reason;
          }
          if (diag.candidate_id >= 0) {
            line += " #" + std::to_string(diag.candidate_id);
          }
          scene.prod_diagnostic_lines.push_back(line);
        }
        // No candidate from a different request/frame can ever be overlaid.
        if (candidate_match && diagnostic_fresh) for (const auto & item : prod_candidates_.items) {
          ProdCandidateFacts facts;
          facts.candidate_id = item.candidate_id;
          facts.color = item.color;
          facts.bbox = item.bbox;
          facts.stage = item.stage;
          facts.reason = item.reason;
          // 几何验证结论必须原样带进 GUI：默认档位靠它决定"画不画"，
          // 面板靠它显示 MEASURED/INFERRED/单面。缺了这几个字段，
          // 界面就只能靠 bbox 猜测，而那条路已经被证明会误报。
          facts.instance_count = item.instance_count;
          facts.segment_status = item.segment_status;
          facts.geometry_status = item.geometry_status;
          facts.size_evidence = item.size_evidence;
          facts.measured_valid = item.measured_valid;
          facts.measured_long_m = item.measured_long_m;
          facts.measured_short_m = item.measured_short_m;
          facts.instance_mask = item.instance_mask;  // bbox 相对实例掩膜（P0-4 收尾）
          // P0-8：三层 bbox 与身份字段必须原样带进 GUI，否则"紧贴框"无从谈起——
          // 只剩颜色连通域 bbox 可画，实测会框住大片红色背景（431x75 px）。
          facts.instance_bbox = item.instance_bbox;
          facts.mask_present = item.mask_valid;
          facts.instance_id = item.instance_id;
          facts.production_candidate_id = item.production_candidate_id;
          facts.capture_stamp = item.capture_stamp;
          facts.expanded_roi_bbox = item.expanded_roi_bbox;
          facts.color_mask_pixels = item.color_mask_pixels;
          facts.valid_seed_pixels = item.valid_seed_pixels;
          facts.grown_pixels = item.grown_pixels;
          facts.stored_points = item.stored_points;
          facts.outside_color_pixels = item.outside_color_pixels;
          facts.growth_ratio = item.growth_ratio;
          facts.outside_color_ratio = item.outside_color_ratio;
          facts.depth_min_m = item.depth_min_m;
          facts.depth_max_m = item.depth_max_m;
          facts.depth_span_m = item.depth_span_m;
          facts.extent_m = item.extent_m;
          facts.segment_state = item.segment_state;
          facts.segment_reason = item.segment_reason;
          facts.instance_inside_roi = item.instance_inside_roi;
          facts.track_id = item.track_id;
          facts.confirmed_kind = item.confirmed_kind;
          scene.prod_candidates.push_back(facts);
        }
      }
    }
    // ---- 单目标锁定（P0-5）----
    // 现场要求：画面里同时有多个候选时只高亮**一个**，其余不画。
    // 注意这不是"只识别一个"：后端事实照旧全量维护，这里只决定画谁。
    if (highlight_only_locked_) {
      const auto best = select_confirmed_target(
        scene.prod_candidates, locked_track_id_, scene.prod_matches);
      if (best.has_value()) {
        const auto & chosen = scene.prod_candidates[*best];
        locked_track_id_ = chosen.track_id;
        std::vector<ProdCandidateFacts> only{chosen};
        scene.prod_candidates.swap(only);
      } else {
        locked_track_id_.clear();
        // A handheld geometric preview may show ONE amber candidate, but is
        // never a LOCKED target, and never receives a fabricated track_id.
        const auto preview = select_camera_only_preview(
          scene.prod_candidates, scene.prod_matches,
          scene.head.rgb.cols, scene.head.rgb.rows);
        if (preview.has_value()) {
          const ProdCandidateFacts chosen = scene.prod_candidates[*preview];
          scene.prod_candidates = {chosen};
        } else {
          scene.prod_candidates.clear();
          if (scene.prod_matches &&
              std::any_of(prod_candidates_.items.begin(), prod_candidates_.items.end(),
              [](const auto & c) {
                return c.stage == "CAMERA_ONLY_PREVIEW" || c.stage == "CAMERA_ONLY_PARTIAL";
              })) {
            scene.prod_debug_status = "NO_CENTERED_BLOCK_PREVIEW";
          }
        }
      }
      // 本地颜色扫描的框和标签一并关掉，否则画面还是"乱七八糟好多"。
      scene.candidate_overlay = CandidateOverlay::OFF;
    }

    // ---- 单目标显示状态机（W1-R7.8）----
    // 把四件事彻底分开：传感器同步（60 ms，本处不碰）、正式事实时效（250 ms，
    // 生产链负责）、二维目标显示保有（这里，1.0 s，**仅显示层**）、正式机器人事实
    // （这里完全不参与）。
    // 计时基准是"最后一次**可信目标**观测"，不是"最后一条诊断"——否则只要节点
    // 还在发诊断，即使一个目标都检测不到，旧框也能靠新诊断无限续命。
    {
      const auto now_tp = std::chrono::steady_clock::now();
      const bool exact_frame = scene.prod_matches;
      const cv::Mat & active_rgb =
        scene.camera_mode == CameraMode::WRIST_ONLY ? scene.wrist.rgb : scene.head.rgb;
      const std::string active_rgb_frame =
        scene.camera_mode == CameraMode::WRIST_ONLY
          ? scene.wrist.rgb_frame : scene.head.rgb_frame;
      // P0-2：缓存更新只看"这条诊断是否对应一次真实采集"，**不看** GUI 有没有
      // 恰好抓到 100 ms 的钉帧窗口。上一版把缓存更新绑在 exact_frame（含 pin_valid）
      // 上，GUI 定时器一错过窗口，可信目标就更新不进来，保有链条跟着断。
      // observation_valid 表示：诊断、候选与某一次真实采集对上了（60 ms 判据），
      // 与"此刻能否显示那一帧"是两件事。
      const bool observation_valid = scene.prod_matches || scene.prod_observation_valid;
      if (observation_valid && scene.prod_candidates.size() == 1U)
      {
        // 同一采集帧重复显示不得刷新 last_seen：只有 capture_stamp 变了才算新观测。
        const double capture = prod_diagnostics_stamp_.value_or(-1.0);
        if (capture < 0.0 || std::abs(capture - last_target_capture_s_) > 1e-6)
        {
          last_good_prod_ = scene.prod_candidates;
          last_target_seen_ = now_tp;
          last_target_capture_s_ = capture;
          // P1：记录**真实** frame_id 与相机模式，不再写死 "live"。
          last_target_frame_ = active_rgb_frame;
          last_target_camera_ = scene.camera_mode;
          last_target_w_ = active_rgb.cols;
          last_target_h_ = active_rgb.rows;
        }
      }

      target_display::Input input;
      input.has_target = !last_good_prod_.empty();
      input.target_age_s = (last_target_seen_ == std::chrono::steady_clock::time_point{})
        ? -1.0
        : std::chrono::duration<double>(now_tp - last_target_seen_).count();
      input.exact_frame = exact_frame;
      // 相机/图像尺寸变了，历史目标立即失效——宁可没有框，也不把 A 的框画到 B 上。
      // P1：帧 id、相机模式、图像尺寸任一不兼容，历史目标立即失效。
      // 只比宽高不够——两台相机可能尺寸相同，那样会把 A 的框画到 B 上。
      input.camera_compatible = !active_rgb.empty() &&
        active_rgb.cols == last_target_w_ && active_rgb.rows == last_target_h_ &&
        (last_target_frame_.empty() || active_rgb_frame == last_target_frame_) &&
        scene.camera_mode == last_target_camera_;
      input.location_trusted = false;
      if (input.has_target && !exact_frame && input.camera_compatible)
      {
        const auto & hist = last_good_prod_.front();
        std::array<int, 4> hist_box{{0, 0, 0, 0}};
        (void)hist.display_bbox(hist_box, 0, active_rgb.cols, active_rgb.rows);
        input.location_trusted =
          colour_support_fraction(active_rgb, hist_box, hist.color) >= 0.55;
      }

      const auto decision = target_display::decide(input);
      scene.target_draw_state = target_display::to_string(decision.state);
      // 虚线只在"明显陈旧"时才启用。
      // 验收表要求 HOLD_2D 用虚线区分，但 4 Hz 下 HOLD_2D 的龄期只有约 200 ms，
      // 与 FRESH_EXACT 交替时就会变成实线/虚线每 200 ms 翻一次 —— 那是**另一种闪**，
      // 而且是我上一轮引入的回归。这里保留虚线的语义，但只在龄期超过 0.5 s
      // （明显不是当前观测）时才真正切换样式，正常跟随时保持实线不变。
      scene.target_draw_dashed = decision.dashed && decision.target_age_s > 0.5;
      scene.target_draw_bbox = decision.draw_bbox;
      scene.target_draw_historical = decision.size_is_historical;
      scene.target_allow_current_3d = decision.allow_current_3d;
      scene.target_age_s = decision.target_age_s;

      if (decision.draw_bbox)
      {
        if (scene.prod_candidates.empty() && !last_good_prod_.empty())
        {
          scene.prod_candidates = last_good_prod_;
        }
        if (!decision.allow_current_3d)
        {
          // HOLD：历史几何不得用当前深度重算距离冒充实时三维测量
          scene.prod_matches = false;
        }
      }
      else if (!exact_frame)
      {
        scene.prod_candidates.clear();
      }
    }

    scene.facts.pieces = pieces_;
    scene.facts.towers = towers_;
    scene.facts.world = world_;
    scene.facts.events = events_;
    scene.facts.status.team = options_.team;
    scene.facts.status.backend = options_.backend;
    scene.facts.status.fps = fps;
    scene.facts.status.prod_debug = scene.prod_debug_status;
    // 单相机模式下把该路图像也放进旧字段，这样旧的渲染路径（含 render_debug_view）
    // 与新的场景渲染看到的是同一张图。
    const CameraSnapshot & active =
      (options_.camera_mode == CameraMode::WRIST_ONLY) ? scene.wrist : scene.head;
    scene.facts.rgb = active.rgb;
    scene.facts.depth = active.depth;

    // 事实的采集时刻：取**最新**一条。用最旧的话，只要有一条陈年事实，
    // 整屏都会被判 STALE，而那条事实本来只该自己标红。
    //
    // 事实结构里没有逐条的 stamp 字段（PieceFacts/TowerFacts 都不带），
    // 所以这里用"最后收到事实消息的时刻"作为近似，并**在文档里写明这是近似**。
    // 这比假装精确好：三维叠加真正需要的是"这批事实有多旧"，而这个下界足够。
    scene.fact_stamp = facts_stamp_;
    return scene;
  }

  void handle_key(int key, const DebugScene & scene, const cv::Mat & image)
  {
    if (key == 0xFF || key < 0) {
      return;
    }
    switch (key) {
      case 27:
      case 'q':
        rclcpp::shutdown();
        return;
      case '1':
        options_.camera_mode = CameraMode::HEAD_ONLY;
        return;
      case '2':
        options_.camera_mode = CameraMode::WRIST_ONLY;
        return;
      case '3':
        options_.camera_mode = CameraMode::BOTH;
        return;
      case 'o': {
        // 叠加图例：GEO(几何验证) -> FACT(与事实关联) -> RAW(全部颜色命中) -> OFF。
        // 默认从 GEO 开始：打开窗口就该看到"真的被几何验证过的目标"，
        // 而不是满屏颜色连通域。
        switch (options_.candidate_overlay) {
          case CandidateOverlay::GEOMETRY_VALIDATED:
            options_.candidate_overlay = CandidateOverlay::FACT_ASSOCIATED;
            break;
          case CandidateOverlay::FACT_ASSOCIATED:
            options_.candidate_overlay = CandidateOverlay::RAW_COLOR;
            break;
          case CandidateOverlay::RAW_COLOR:
            options_.candidate_overlay = CandidateOverlay::OFF;
            break;
          case CandidateOverlay::OFF:
            options_.candidate_overlay = CandidateOverlay::GEOMETRY_VALIDATED;
            break;
        }
        RCLCPP_INFO(get_logger(), "候选叠加：%s",
          options_.candidate_overlay == CandidateOverlay::GEOMETRY_VALIDATED ? "GEO_VALIDATED"
          : options_.candidate_overlay == CandidateOverlay::FACT_ASSOCIATED ? "FACT_ASSOC"
          : options_.candidate_overlay == CandidateOverlay::RAW_COLOR ?
          "RAW_COLOR（全部颜色命中，不是识别结果）" : "OFF");
        return;
      }
      case ' ':
        paused_ = !paused_;
        if (paused_) {
          frozen_ = scene;
          frozen_->paused = true;
          RCLCPP_INFO(get_logger(), "已暂停：图像与事实一起冻结");
        } else {
          frozen_.reset();
          RCLCPP_INFO(get_logger(), "已恢复");
        }
        return;
      case 's': {
        std::string error;
        const std::string base = join_snapshot_path();
        if (save_snapshot(base, image, scene, error)) {
          RCLCPP_INFO(get_logger(), "已截图：%s.{png,rgb.png,depth.tiff}", base.c_str());
        } else {
          RCLCPP_ERROR(get_logger(), "截图失败：%s", error.c_str());
        }
        return;
      }
      default:
        return;
    }
  }

  std::string join_snapshot_path()
  {
    ++snapshot_index_;
    const auto now_tp = std::chrono::system_clock::now();
    const std::time_t seconds = std::chrono::system_clock::to_time_t(now_tp);
    std::tm local{};
    localtime_r(&seconds, &local);
    char buffer[128];
    std::snprintf(
      buffer, sizeof(buffer), "snapshot_%03d_%02d%02d%02d", snapshot_index_,
      local.tm_hour, local.tm_min, local.tm_sec);
    return (std::filesystem::path(options_.save_dir) / buffer).string();
  }

  bool save_snapshot(
    const std::string & base, const cv::Mat & canvas, const DebugScene & scene,
    std::string & error)
  {
    std::error_code code;
    std::filesystem::create_directories(options_.save_dir, code);
    if (code) {
      error = "无法创建目录 " + options_.save_dir + "：" + code.message();
      return false;
    }
    if (!write_image(base + ".png", canvas, error)) {
      return false;
    }
    const CameraSnapshot & active =
      (options_.camera_mode == CameraMode::WRIST_ONLY) ? scene.wrist : scene.head;
    if (!active.rgb.empty()) {
      std::string ignored;
      // 原始 buffer 存失败不算整体失败：画布仍然有效，且告警已记在 error 里。
      if (!write_image(base + ".rgb.png", active.rgb, ignored)) {
        error = "原始 RGB 保存失败：" + ignored;
      }
    }
    if (!active.depth.empty() && active.depth.type() == CV_32FC1) {
      try {
        cv::imwrite(base + ".depth.tiff", active.depth);
      } catch (const cv::Exception & exception) {
        error = std::string("深度 TIFF 保存失败：") + exception.what();
      }
    }
    return true;
  }

  void tick()
  {
    try {
      const double current = now().seconds();
      ++frames_;
      double fps = 0.0;
      if (current > started_at_) {
        fps = static_cast<double>(frames_) / (current - started_at_);
      }
      DebugScene scene = build_scene(fps);
      // 生产叠图状态变化时打一行：现场最想知道的就是"为什么框没出来"。
      // 只在**变化**时打，不刷屏。
      if (scene.prod_debug_status != last_prod_status_) {
        std::string locked_text = "NO_CONFIRMED_TARGET";
        if (scene.prod_candidates.size() == 1) {
          const auto & c = scene.prod_candidates.front();
          char buffer[192];
          std::array<int, 4> shown{{0, 0, 0, 0}};
          const cv::Mat & active_rgb =
            scene.camera_mode == CameraMode::WRIST_ONLY ? scene.wrist.rgb : scene.head.rgb;
          const auto bbox_state = c.display_bbox(
            shown, 3, active_rgb.cols, active_rgb.rows);
          const int cw = c.bbox[2] - c.bbox[0] + 1;
          const int ch = c.bbox[3] - c.bbox[1] + 1;
          const int iw = c.instance_bbox[2] - c.instance_bbox[0] + 1;
          const int ih = c.instance_bbox[3] - c.instance_bbox[1] + 1;
          const int tw = shown[2] - shown[0] + 1;
          const int th = shown[3] - shown[1] + 1;
          // 尺寸只在 size_claimable() 为真时才写。DEGENERATE 的实测值虽然被算出来
          // 了，但几何不成立，把它打进日志等于制造一份假的验收记录。
          char size_text[64];
          if (c.size_claimable()) {
            std::snprintf(size_text, sizeof(size_text), "实测 %.0fx%.0fmm",
                          c.measured_long_m * 1000.0, c.measured_short_m * 1000.0);
          } else if (c.geometry_status == "DEGENERATE") {
            std::snprintf(size_text, sizeof(size_text), "几何退化不报尺寸(红色支持 %.0f%%)",
                          (1.0 - c.outside_color_ratio) * 100.0);
          } else {
            std::snprintf(size_text, sizeof(size_text), "尺寸未测出");
          }
          std::snprintf(
            buffer, sizeof(buffer),
            "%s %s(candidate=%d) 颜色=%s %s %s %s | 颜色框 %dx%d 实例框 %dx%d 展示框 %dx%d %s",
            c.confirmed_target() ? "正式确认" : "相机系几何预览", c.track_id.c_str(), c.candidate_id,
            c.color == 1 ? "红" : (c.color == 2 ? "蓝" : "未知"),
            c.geometry_status.c_str(), c.stage.c_str(), size_text, cw, ch, iw, ih, tw, th,
            ProdCandidateFacts::display_bbox_state_name(bbox_state));
          locked_text = buffer;
        }
        // 同时打出两个互不替代的量：
        //   匹配  = 严格同帧（60 ms 判据，传感器语义）
        //   显示  = 状态机决策（显示语义，保有 1.0 s）
        // 二者不再混用，框能不能画由"显示"决定。
        RCLCPP_INFO(
          get_logger(), "生产叠图 匹配=%s 显示=%s(龄%.0fms) | %s",
          scene.prod_matches ? "同帧" : "异帧", scene.target_draw_state.c_str(),
          std::max(0.0, scene.target_age_s) * 1000.0, locked_text.c_str());
        last_prod_status_ = scene.prod_debug_status;
      }
      const cv::Mat image = render_debug_scene(scene);

      if (!options_.save_path.empty()) {
        // 等几帧再存：第一帧往往还没收到任何事实，存下来是一张"全部未就绪"的图，
        // 拿去排查问题时反而误导。
        if (frames_ < 5) {
          return;
        }
        std::string error;
        if (write_image(options_.save_path, image, error)) {
          RCLCPP_INFO(get_logger(), "已保存 %s，退出", options_.save_path.c_str());
        } else {
          RCLCPP_ERROR(get_logger(), "保存失败：%s", error.c_str());
        }
        rclcpp::shutdown();
        return;
      }

      if (!display_available()) {
        if (!display_warned_) {
          display_warned_ = true;
          RCLCPP_WARN(
            get_logger(),
            "没有可用的显示（DISPLAY/WAYLAND_DISPLAY 均未设置）：画面照常渲染但无法开窗，"
            "请改用 --save <路径> 存图");
        }
        return;
      }
      // ---- 逐帧转储（量化闪烁用）----
      if (options_.dump_frames > 0 && dumped_frames_ < options_.dump_frames) {
        std::error_code dump_code;
        std::filesystem::create_directories(options_.dump_dir, dump_code);
        char name[64];
        std::snprintf(name, sizeof(name), "frame_%05d.png", dumped_frames_);
        const std::string path =
          (std::filesystem::path(options_.dump_dir) / name).string();
        if (cv::imwrite(path, image)) {
          // 同目录的 CSV 记录该帧的逻辑状态，便于与像素差对齐
          FILE * fp = std::fopen(
            (std::filesystem::path(options_.dump_dir) / "frames.csv").c_str(), "a");
          if (fp != nullptr) {
            const std::string & st = scene.target_draw_state;
            if (dumped_frames_ == 0) {
              std::fprintf(fp, "index,state,draw_bbox,dashed,matches,age_ms,candidates\n");
            }
            std::fprintf(
              fp, "%d,%s,%d,%d,%d,%.1f,%zu\n", dumped_frames_, st.c_str(),
              scene.target_draw_bbox ? 1 : 0, scene.target_draw_dashed ? 1 : 0,
              scene.prod_matches ? 1 : 0, scene.target_age_s * 1000.0,
              scene.prod_candidates.size());
            std::fclose(fp);
          }
          ++dumped_frames_;
        }
      }
      try {
        cv::imshow(options_.window, image);
        handle_key(cv::waitKey(1) & 0xFF, scene, image);
      } catch (const cv::Exception & error) {
        if (!display_warned_) {
          display_warned_ = true;
          RCLCPP_WARN(
            get_logger(), "无法打开窗口（%s）：改用 --save <路径> 存图代替", error.what());
        }
      }
    } catch (const std::exception & error) {
      // 渲染崩掉不该带走节点：窗口是排查工具，最需要它的时刻正是某处出错的时候。
      RCLCPP_ERROR(get_logger(), "渲染异常：%s", error.what());
    }
  }

  DebugOptions options_;
  CameraSnapshot head_;
  CameraSnapshot wrist_;
  CandidateScanner scanner_;
  // 预览扫描缓存：同一采集 stamp 复用结果，避免 10 Hz 刷新反复扫同一帧。
  std::optional<double> head_scan_stamp_;
  core::ColorScanResult head_scan_cache_;
  std::optional<double> wrist_scan_stamp_;
  core::ColorScanResult wrist_scan_cache_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr> rgb_subs_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr> depth_subs_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr> info_subs_;
  std::optional<double> facts_stamp_;
  bool paused_ = false;
  std::optional<DebugScene> frozen_;
  int snapshot_index_ = 0;
  std::vector<PieceFacts> pieces_;
  std::vector<TowerFacts> towers_;
  std::vector<SlotFacts> world_;
  std::vector<EventFacts> events_;
  std::size_t frames_ = 0;
  double started_at_ = 0.0;
  bool display_warned_ = false;
  ThrottledWarn warner_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr rgb_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<nvwa_interfaces::msg::BlockArray>::SharedPtr blocks_sub_;
  rclcpp::Subscription<nvwa_interfaces::msg::TowerArray>::SharedPtr towers_sub_;
  rclcpp::Subscription<nvwa_interfaces::msg::SlotRecordArray>::SharedPtr world_sub_;
  rclcpp::Subscription<nvwa_interfaces::msg::VisionEventArray>::SharedPtr events_sub_;
  rclcpp::Subscription<nvwa_interfaces::msg::ColorCandidateDebugArray>::SharedPtr debug_candidates_sub_;
  rclcpp::Subscription<nvwa_interfaces::msg::VisionDiagnosticArray>::SharedPtr debug_diagnostics_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr unified_status_sub_;
  std::string unified_status_text_;
  std::chrono::steady_clock::time_point last_unified_status_at_{};
  // T4：生产节点的候选/诊断调试流（只读），按采集 stamp 与当前帧配对。
  // 近期头部 RGB 帧（stamp + frame_id + 图像）。生产诊断以 2 Hz 到达，其 header
  // stamp 对应**某一张具体的采集帧**；要把它正确叠出来，就必须能找回那一帧。
  struct HistoricRgb {
    double stamp = 0.0;
    std::string frame;
    cv::Mat image;
  };
  std::deque<HistoricRgb> head_rgb_history_;
  struct HistoricDepth {
    double stamp = 0.0;
    std::string frame;
    cv::Mat image;
  };
  std::deque<HistoricDepth> head_depth_history_;
  HistoricDepth pinned_prod_depth_;
  std::chrono::steady_clock::time_point last_diagnostic_arrival_{};
  // 收到生产诊断时立刻在历史里回查"那一帧"并钉住，重绘一直用它，直到下一条
  // 诊断到来。不在重绘时回查：历史缓冲只有 10 帧（0.67 s），而诊断是 2 Hz
  // （0.5 s），重绘时刻回查会周期性落空，表现为 OK / STALE_OVERLAY 交替跳。
  HistoricRgb pinned_prod_frame_;
  std::string last_prod_status_;
  // 单目标锁定（P0-5）：默认只高亮一个目标。只影响画什么，不影响识别什么。
  bool highlight_only_locked_ = true;
  std::string locked_track_id_;
  // 诊断过期时用于"保留框但标 STALE"的最近一次已验证目标。它不是新事实，
  // 只是避免清屏造成的闪烁；状态文字写明诊断龄，绝不冒充当前有效锁定。
  std::vector<ProdCandidateFacts> last_good_prod_;
  // 显示状态机计时基准：最后一次**可信目标**观测（不是最后一条诊断）。
  std::chrono::steady_clock::time_point last_target_seen_{};
  std::string last_target_frame_;
  CameraMode last_target_camera_ = CameraMode::HEAD_ONLY;
  double last_target_capture_s_ = -1.0;
  int dumped_frames_ = 0;
  int last_target_w_ = 0;
  int last_target_h_ = 0;

  nvwa_interfaces::msg::ColorCandidateDebugArray prod_candidates_;
  std::optional<double> prod_candidates_stamp_;
  nvwa_interfaces::msg::VisionDiagnosticArray prod_diagnostics_;
  std::optional<double> prod_diagnostics_stamp_;
};

void init_ros_with_filtered_arguments(int argc, char ** argv)
{
  std::vector<std::string> arguments;
  arguments.emplace_back(argv[0] != nullptr ? argv[0] : "meic_vision_debug");
  for (int index = 1; index < argc; ++index) {
    if (std::string(argv[index]) == "--ros-args") {
      for (int rest = index; rest < argc; ++rest) {
        arguments.emplace_back(argv[rest]);
      }
      break;
    }
  }
  std::vector<char *> pointers;
  pointers.reserve(arguments.size());
  for (auto & argument : arguments) {
    pointers.push_back(const_cast<char *>(argument.c_str()));
  }
  const int ros_argc = static_cast<int>(pointers.size());
  rclcpp::init(ros_argc, pointers.data());
}
}  // namespace

int run_debug(int argc, char ** argv)
{
  DebugOptions options;
  for (int index = 1; index < argc; ++index) {
    const std::string argument(argv[index]);
    bool consumed = false;
    auto take_value = [&](std::string & target) {
      if (index + 1 < argc) {
        target = argv[++index];
        return true;
      }
      std::fprintf(stderr, "%s 需要一个值\n", argument.c_str());
      return false;
    };
    if (argument == "-h" || argument == "--help") {
      print_usage();
      return 0;
    } else if (argument == "--synthetic") {
      options.synthetic = true;
      consumed = true;
    } else if (argument == "--save") {
      consumed = take_value(options.save_path);
      if (!consumed) {
        return 2;
      }
    } else if (argument == "--rgb-topic") {
      consumed = take_value(options.rgb_topic);
      if (!consumed) {
        return 2;
      }
    } else if (argument == "--depth-topic") {
      consumed = take_value(options.depth_topic);
      if (!consumed) {
        return 2;
      }
    } else if (argument == "--window") {
      consumed = take_value(options.window);
      if (!consumed) {
        return 2;
      }
    } else if (argument == "--backend") {
      consumed = take_value(options.backend);
      if (!consumed) {
        return 2;
      }
    } else if (argument == "--team") {
      consumed = take_value(options.team);
      if (!consumed) {
        return 2;
      }
      for (char & character : options.team) {
        character = static_cast<char>(std::toupper(static_cast<unsigned char>(character)));
      }
    } else if (argument == "--head-rgb") {
      consumed = take_value(options.head.rgb);
      if (!consumed) {
        return 2;
      }
    } else if (argument == "--head-depth") {
      consumed = take_value(options.head.depth);
      if (!consumed) {
        return 2;
      }
    } else if (argument == "--head-info") {
      consumed = take_value(options.head.info);
      if (!consumed) {
        return 2;
      }
    } else if (argument == "--wrist-rgb") {
      consumed = take_value(options.wrist.rgb);
      if (!consumed) {
        return 2;
      }
    } else if (argument == "--wrist-depth") {
      consumed = take_value(options.wrist.depth);
      if (!consumed) {
        return 2;
      }
    } else if (argument == "--wrist-info") {
      consumed = take_value(options.wrist.info);
      if (!consumed) {
        return 2;
      }
    } else if (argument == "--mode") {
      std::string text;
      if (!take_value(text) || !options.set_mode(text)) {
        std::fprintf(stderr, "无法识别的 --mode：head / wrist / both\n");
        return 2;
      }
      consumed = true;
    } else if (argument == "--candidates") {
      // 让截图可复现：界面上按 o 切档对人方便，但自动化回归需要一个确定的入口。
      std::string text;
      if (!take_value(text)) {
        return 2;
      }
      if (text == "GEO" || text == "GEOMETRY" || text == "GEOMETRY_VALIDATED") {
        options.candidate_overlay = CandidateOverlay::GEOMETRY_VALIDATED;
      } else if (text == "FACT" || text == "FACT_ASSOCIATED") {
        options.candidate_overlay = CandidateOverlay::FACT_ASSOCIATED;
      } else if (text == "RAW" || text == "RAW_COLOR" || text == "COLOR") {
        options.candidate_overlay = CandidateOverlay::RAW_COLOR;
      } else if (text == "OFF") {
        options.candidate_overlay = CandidateOverlay::OFF;
      } else {
        std::fprintf(stderr, "无法识别的 --candidates：GEO / FACT / RAW / OFF\n");
        return 2;
      }
      consumed = true;
    } else if (argument == "--overlay") {
      std::string text;
      if (!take_value(text) || !options.set_overlay(text)) {
        std::fprintf(stderr, "无法识别的 --overlay：overview / geometry / color / logo\n");
        return 2;
      }
      consumed = true;
    } else if (argument == "--sync-ms") {
      std::string text;
      if (!take_value(text)) {
        return 2;
      }
      try {
        options.sync.sync_tolerance_s = std::stod(text) / 1000.0;
      } catch (const std::exception &) {
        std::fprintf(stderr, "--sync-ms 需要一个数字\n");
        return 2;
      }
      consumed = true;
    } else if (argument == "--fact-age-ms") {
      std::string text;
      if (!take_value(text)) {
        return 2;
      }
      try {
        options.sync.max_fact_age_s = std::stod(text) / 1000.0;
      } catch (const std::exception &) {
        std::fprintf(stderr, "--fact-age-ms 需要一个数字\n");
        return 2;
      }
      consumed = true;
    } else if (argument == "--save-dir") {
      consumed = take_value(options.save_dir);
    } else if (argument == "--dump-frames") {
      std::string text;
      if (!take_value(text)) {
        return 2;
      }
      options.dump_frames = std::atoi(text.c_str());
      consumed = true;
    } else if (argument == "--dump-dir") {
      consumed = take_value(options.dump_dir);
    } else if (argument == "--rate") {
      std::string text;
      if (!take_value(text)) {
        return 2;
      }
      try {
        options.rate_hz = std::stod(text);
      } catch (const std::exception &) {
        std::fprintf(stderr, "--rate 需要数值，实际 '%s'\n", text.c_str());
        return 2;
      }
      consumed = true;
    } else if (argument == "--ros-args") {
      // 其余 ROS 参数由 rclcpp 解析，本循环到此为止。
      break;
    } else {
      std::fprintf(stderr, "未知参数：%s（--help 查看用法）\n", argument.c_str());
      return 2;
    }
    if (!consumed) {
      return 2;
    }
  }

  if (options.synthetic) {
    DebugFrame frame;
    try {
      frame = synthetic_frame();
    } catch (const std::exception & error) {
      // 合成场景要读 vision.yaml：配置找不到是最常见的失败，必须直接给出修法，
      // 而不是抛一屏 backtrace。
      std::fprintf(
        stderr, "合成场景失败：%s\n修法：先 colcon build（让 share/ 里有 vision.yaml），"
                "或设置 MEIC_VISION_CONFIG 指向 src/action/bringup/nvwa_br_bringup/config/vision.yaml\n",
        error.what());
      return 1;
    }
    // 合成场景也要能走新布局（BOTH / 门控状态），否则"没有硬件的日子"里
    // 就完全无法验证双相机画面 —— 那是最需要验证的部分。
    const cv::Mat image = render_debug_scene(synthetic_scene(frame, options));
    if (!options.save_path.empty()) {
      std::string error;
      if (!write_image(options.save_path, image, error)) {
        std::fprintf(stderr, "保存失败：%s\n", error.c_str());
        return 1;
      }
      std::printf("已保存合成场景渲染：%s\n", options.save_path.c_str());
      return 0;
    }
    return show_loop(image, options.window, 200);
  }

  init_ros_with_filtered_arguments(argc, argv);
  // 旧参数 --rgb-topic / --depth-topic 映射到头相机三个话题上。
  // 只覆盖头相机：旧参数从来没有腕部的概念，把它们套到腕部会造成
  // "腕部订阅了头部话题"这种静默错误。
  if (options.rgb_topic != DebugOptions{}.rgb_topic) {
    options.head.rgb = options.rgb_topic;
  }
  if (options.depth_topic != DebugOptions{}.depth_topic) {
    options.head.depth = options.depth_topic;
  }
  int exit_code = 0;
  try {
    auto node = std::make_shared<DebugNode>(options);
    rclcpp::spin(node);
  } catch (const std::exception & error) {
    std::fprintf(stderr, "调试窗口异常：%s\n", error.what());
    exit_code = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return exit_code;
}
}  // namespace nvwa::detector
