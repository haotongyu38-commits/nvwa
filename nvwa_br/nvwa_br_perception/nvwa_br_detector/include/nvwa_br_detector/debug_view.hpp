// 调试窗口：一屏看清"感知看到了什么、判成了什么、卡在哪"。
//
// 它**不属于**感知链路
// --------------------
// 这是一个**独立的观察者**：订阅四类事实 + 两路图像，渲染成一张窗口。
// 它不写世界状态表、不影响任何判据、关掉之后感知完全照常。
// 做成独立可执行文件（而不是塞进 meic_vision_node）是为了让"调试代码"没有机会影响
// "事实代码" —— 这类污染在赛场上极难排查（窗口一开，判据就变，而代码看起来无关）。
//
// 四块布局（1280x760 固定画布）
// ---------------------------
//   ┌──────────────── 顶部：本队 / 2D 后端 / 静止时长 / 刷新率 / 事件数 ────────────────┐
//   ├──────────────────────────┬─────────────────────────────────────────────────────┤
//   │ 彩色 + 叠加               │ 深度伪彩（越亮越近）                                 │
//   │  · 件的像素框与标签        │                                                     │
//   ├──────────────────────────┼─────────────────────────────────────────────────────┤
//   │ 世界状态表（非 UNKNOWN）   │ 塔状态 / 事件                                        │
//   └──────────────────────────┴─────────────────────────────────────────────────────┘
//
// 无相机也能看
// ------------
// --synthetic 用演示场景（350 件 + 需翻转的 200 件 + 三层塔）**走真实链路**
// （合成点云 -> VisionPipeline -> convert）造一份完整事实，再渲染成窗口或 --save 落盘。
// 因此窗口里的标签、颜色、置信度与真机同源，不是假数据。
//
// 文字与字体
// ----------
// 面板标签是中文，而 OpenCV 自带的 Hershey 字体**不含 CJK 字形**（会用 '?' 代替），
// 系统的 OpenCV 4.10 也没有编译 opencv_contrib 的 freetype 模块。所以这里直接用系统
// FreeType 把 /usr/share/fonts/opentype/noto/NotoSansCJK 光栅化到画布上（与 Python 版
// 用的是同一个字体文件、同一个 face index）。字体或库缺失时**自动退化**成 ASCII 标签 +
// cv::putText：宁可丑，也不能因为缺字体而让最需要它的窗口打不开。
#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "nvwa_br_perception_core/preprocess.hpp"
#include "nvwa_br_detector/convert.hpp"
#include "nvwa_br_detector/handheld_preview_guard.hpp"
#include "nvwa_br_detector/preview_quality.hpp"

namespace nvwa::detector
{
// ---------------------------------------------------------------------------
// 画布几何
// ---------------------------------------------------------------------------
inline constexpr int CANVAS_W = 1280;
inline constexpr int CANVAS_H = 760;
inline constexpr int HEADER_H = 70;
inline constexpr int LEFT_W = 640;
inline constexpr int PAD = 20;
inline constexpr int RIGHT_X = PAD + LEFT_W + 16;
inline constexpr int RIGHT_W = CANVAS_W - RIGHT_X - PAD;

struct Box {
  int x = 0;
  int y = 0;
  int w = 0;
  int h = 0;
};

inline constexpr Box RGB_BOX{PAD, HEADER_H + 14, LEFT_W, 480};
inline constexpr Box WORLD_BOX{
  PAD, HEADER_H + 14 + 480 + 16, LEFT_W, CANVAS_H - (HEADER_H + 14 + 480 + 16) - PAD};
inline constexpr Box DEPTH_BOX{RIGHT_X, HEADER_H + 14, RIGHT_W, 320};
inline constexpr Box FACTS_BOX{
  RIGHT_X, HEADER_H + 14 + 320 + 16, RIGHT_W, CANVAS_H - (HEADER_H + 14 + 320 + 16) - PAD};

// ---------------------------------------------------------------------------
// 配色
// ---------------------------------------------------------------------------
struct Color3 {
  std::uint8_t r = 0;
  std::uint8_t g = 0;
  std::uint8_t b = 0;
};

inline constexpr Color3 BG{16, 20, 28};
inline constexpr Color3 PANEL{26, 33, 46};
inline constexpr Color3 FG{238, 243, 250};
inline constexpr Color3 DIM{150, 163, 184};
inline constexpr Color3 FAINT{96, 108, 130};
inline constexpr Color3 ACCENT{96, 190, 255};
inline constexpr Color3 OK{120, 225, 170};
inline constexpr Color3 WARN{255, 190, 92};
inline constexpr Color3 BAD{255, 118, 118};
inline constexpr Color3 PIECE_RED{255, 120, 120};
inline constexpr Color3 PIECE_BLUE{120, 170, 255};

cv::Scalar bgr(Color3 color);

// ---------------------------------------------------------------------------
// 一帧要画的东西
// ---------------------------------------------------------------------------
struct DebugStatus {
  std::string team = "RED";
  std::string backend = "cv2";
  std::optional<double> static_for;
  std::optional<double> fps;
  std::optional<double> scan_ms;  // 候选扫描耗时（Debug Preview，非生产感知）
  std::string prod_debug = "NO_DEBUG";  // 生产调试流配对状态 OK/STALE_OVERLAY/NO_DEBUG
};

struct DebugFrame {
  cv::Mat rgb;
  cv::Mat depth;
  std::vector<PieceFacts> pieces;
  std::vector<TowerFacts> towers;
  std::vector<SlotFacts> world;
  std::vector<EventFacts> events;
  DebugStatus status;
};

cv::Mat render_debug_view(const DebugFrame & frame);

// ---------------------------------------------------------------------------
// V0：双相机 + 时间门控
// ---------------------------------------------------------------------------
// 为什么必须先做这一层，再做任何三维叠加
// ------------------------------------
// "把方块棱线画到图像上"这件事有一个前提：**图上画的东西与图本身是同一时刻的**。
// 旧实现只 `copyTo` 图像，连 stamp 都没留，所以任何叠加都是"把某一时刻的事实贴在
// 任意一帧画面上" —— 画面看起来永远是对的，这与真实情况无关。用它排查问题会得到
// 完全错误的结论（"棱线明明对齐"）。所以先把时刻、帧名、内参保齐，把"能不能画"
// 变成一个有明确状态码的判定，三维投影才有意义。

enum class CameraId { HEAD, WRIST };

enum class CameraMode { HEAD_ONLY, WRIST_ONLY, BOTH };

enum class OverlayMode { OVERVIEW, GEOMETRY, COLOR, LOGO };

// 生产节点调试流里的单个候选（只读，来自 /nuwa/vision/debug/candidates）。
// 与本地 DEBUG_PREVIEW 扫描**分开**：生产候选带真实 stage/reason，无 mask。
struct ProdCandidateFacts {
  int candidate_id = -1;
  std::uint8_t color = 0;  // 0 UNKNOWN / 1 RED / 2 BLUE
  std::array<int, 4> bbox{{0, 0, 0, 0}};
  std::string stage;
  std::string reason;
  // ---- 几何验证（T3/T6a）----
  // 这三个字段是"这个颜色候选到底是不是一个三维物体"的唯一依据。
  // **不许**用 bbox 重叠去猜几何关系：那正是把背景横幅画成方块的根源。
  int instance_count = 0;          // 切出的可用三维实例数（0 = 只有颜色）
  std::string segment_status;      // OK / MULTIPLE_DEPTH_LAYERS / NO_SEED / NO_INSTANCE
  std::string geometry_status;     // OK / SINGLE_FACE_ONLY / NO_PLANE / DEGENERATE
  std::string size_evidence;       // NONE / PARTIAL / MEASURED / INFERRED
  double measured_long_m = 0.0;
  double measured_short_m = 0.0;
  bool measured_valid = false;
  // bbox 相对实例掩膜（行优先，1=实例像素）。空 = 无掩膜（旧数据/纯颜色候选）。
  std::vector<std::uint8_t> instance_mask;

  // ---- 三层 bbox（P0-8）----
  // bbox         原始颜色连通域：只用于"发现这里有东西"，**不能**当最终高亮框。
  //              实测它会连到红色条幅/桌面边缘，出现过 431x75 这种又宽又扁的框。
  // instance_bbox 三维实例的真实像素范围。
  // display_bbox  最终画在窗口上的紧贴框（实例掩膜外接矩形 + 少量留白）。
  std::array<int, 4> instance_bbox{{0, 0, 0, 0}};
  bool mask_present = false;  // 消息里的 mask_valid；与已有 mask_valid() 方法区分
  int instance_id = -1;
  int production_candidate_id = -1;
  double capture_stamp = 0.0;
  std::array<int, 4> expanded_roi_bbox{{0, 0, 0, 0}};
  std::size_t color_mask_pixels = 0;
  std::size_t valid_seed_pixels = 0;
  std::size_t grown_pixels = 0;
  std::size_t stored_points = 0;
  std::size_t outside_color_pixels = 0;
  double growth_ratio = 0.0;
  double outside_color_ratio = 0.0;
  double depth_min_m = 0.0;
  double depth_max_m = 0.0;
  double depth_span_m = 0.0;
  double extent_m = 0.0;
  std::string segment_state;
  std::string segment_reason;
  bool instance_inside_roi = true;
  std::string track_id;
  std::uint8_t confirmed_kind = 0;

  enum class DisplayBBoxState {
    MASK_TIGHT,
    INSTANCE_BBOX_FALLBACK,
    COLOR_BBOX_FALLBACK,
    INVALID_MASK,
  };

  static const char * display_bbox_state_name(DisplayBBoxState state)
  {
    switch (state) {
      case DisplayBBoxState::MASK_TIGHT:
        return "MASK_TIGHT";
      case DisplayBBoxState::INSTANCE_BBOX_FALLBACK:
        return "INSTANCE_BBOX_FALLBACK";
      case DisplayBBoxState::COLOR_BBOX_FALLBACK:
        return "COLOR_BBOX_FALLBACK";
      case DisplayBBoxState::INVALID_MASK:
        return "INVALID_MASK";
    }
    return "INVALID_MASK";
  }

  static bool valid_closed_bbox(const std::array<int, 4> & value)
  {
    return value[2] >= value[0] && value[3] >= value[1];
  }

  // 三层 bbox 的唯一选择入口。所有输入/输出均为闭区间 [x0,y0,x1,y1]。
  // image_width/image_height > 0 时同时把 padding 后的展示框裁到图像边界。
  DisplayBBoxState display_bbox(
    std::array<int, 4> & out, int pad_px = 3, int image_width = 0,
    int image_height = 0) const
  {
    const auto fallback = [&]() {
      if (instance_id >= 0 && valid_closed_bbox(instance_bbox)) {
        out = instance_bbox;
        return DisplayBBoxState::INSTANCE_BBOX_FALLBACK;
      }
      out = bbox;
      return DisplayBBoxState::COLOR_BBOX_FALLBACK;
    };
    const auto clip = [&](std::array<int, 4> & value) {
      if (image_width > 0) {
        value[0] = std::clamp(value[0], 0, image_width - 1);
        value[2] = std::clamp(value[2], 0, image_width - 1);
      }
      if (image_height > 0) {
        value[1] = std::clamp(value[1], 0, image_height - 1);
        value[3] = std::clamp(value[3], 0, image_height - 1);
      }
    };

    if (mask_present && !instance_mask.empty()) {
      const int w = instance_bbox[2] - instance_bbox[0] + 1;
      const int h = instance_bbox[3] - instance_bbox[1] + 1;
      if (w > 0 && h > 0 &&
          static_cast<std::size_t>(w) * static_cast<std::size_t>(h) == instance_mask.size()) {
        int min_x = w;
        int min_y = h;
        int max_x = -1;
        int max_y = -1;
        for (int y = 0; y < h; ++y) {
          const std::uint8_t * row = instance_mask.data() + static_cast<std::size_t>(y) * w;
          for (int x = 0; x < w; ++x) {
            if (row[x] == 0) {
              continue;
            }
            min_x = std::min(min_x, x);
            max_x = std::max(max_x, x);
            min_y = std::min(min_y, y);
            max_y = std::max(max_y, y);
          }
        }
        if (max_x >= min_x && max_y >= min_y) {
          const int pad = std::max(0, pad_px);
          out = {{instance_bbox[0] + min_x - pad, instance_bbox[1] + min_y - pad,
                  instance_bbox[0] + max_x + pad, instance_bbox[1] + max_y + pad}};
          clip(out);
          return DisplayBBoxState::MASK_TIGHT;
        }
      }
      (void)fallback();
      clip(out);
      return DisplayBBoxState::INVALID_MASK;
    }
    if (mask_present) {
      (void)fallback();
      clip(out);
      return DisplayBBoxState::INVALID_MASK;
    }
    const DisplayBBoxState state = fallback();
    clip(out);
    return state;
  }

  bool mask_valid() const
  {
    if (!mask_present || !valid_closed_bbox(instance_bbox)) {
      return false;
    }
    const int width = instance_bbox[2] - instance_bbox[0] + 1;
    const int height = instance_bbox[3] - instance_bbox[1] + 1;
    return width > 0 && height > 0 &&
           static_cast<std::size_t>(width) * static_cast<std::size_t>(height) ==
             instance_mask.size();
  }

  // 能否当作"已被几何验证的目标"来画。
  bool geometry_validated() const
  {
    return instance_count > 0 && (geometry_status == "OK" || geometry_status == "SINGLE_FACE_ONLY");
  }

  // 正式高亮比“有几何”更严格：必须已经进入新鲜生产事实、带真实跨帧身份与类别，
  // 且实例没有违反 ROI 不变量。SINGLE_FACE_ONLY 仍可诊断预览，但不是标准件确认。
  bool camera_only_preview_target() const
  {
    return camera_only_preview_eligible(
      stage, geometry_status, instance_count, instance_id, instance_inside_roi) &&
      valid_closed_bbox(instance_bbox);
  }

  // Bench-only GUI policy: does not turn geometry into formal Block/Tower facts.
  bool camera_only_preview_displayable() const
  {
    if (!camera_only_preview_target()) {
      return false;
    }
    // OK 与 SINGLE_FACE_ONLY 都必须能画：手持看一个面是最常见的情况，
    // 它确实是"可测该面法向与面内两条边"的合法观测。
    // 注意证据等级不同：OK 对应 size_evidence=MEASURED（多面正交，可判六自由度），
    // SINGLE_FACE_ONLY 对应 PARTIAL（只测该面的法向与面内两条边）。
    // 早先要求 SINGLE_FACE_ONLY 也必须是 MEASURED，等于把"只看得到一个面"这种
    // 最常见的现场情况整个挡在门外。
    const bool face_measured =
      (geometry_status == "OK" && size_evidence == "MEASURED") ||
      (geometry_status == "SINGLE_FACE_ONLY" && size_evidence == "PARTIAL");
    if (face_measured) {
      const preview_quality::Evidence evidence{
        measured_valid, measured_long_m, measured_short_m,
        outside_color_ratio, depth_span_m, grown_pixels};
      return preview_quality::assess(evidence) == preview_quality::Reject::NONE;
    }
    // DEGENERATE：观测到多个平面但互不正交。真机实测的典型成因是**目标正面与
    // 后方同色条幅被连成同一个实例**——两者都是红的，outside_color_ratio 只有
    // 0.052，但两块平面不成正交，于是被判退化。
    // 这种候选以前被直接丢弃，界面上只剩一块 41% 不是红色的桌面反光当目标。
    // 现在的处理是：**画框，但绝不报尺寸**（几何不成立时报尺寸就是伪造精度）。
    if (geometry_status == "DEGENERATE") {
      return grown_pixels >= 500 && outside_color_ratio <= 0.20;
    }
    return false;
  }

  // 是否允许对外声称"测到了尺寸"。DEGENERATE 不成立，必须留空。
  bool size_claimable() const
  {
    // SINGLE_FACE_ONLY 量的是"这个可见面"的两条边，可以报；跨面拼尺寸不允许，
    // 但那是 measure 阶段的职责，不在这里放行。
    const bool face =
      (geometry_status == "OK" && size_evidence == "MEASURED") ||
      (geometry_status == "SINGLE_FACE_ONLY" && size_evidence == "PARTIAL");
    return face && measured_valid;
  }

  bool confirmed_target() const
  {
    return stage == "ACCEPTED" && geometry_status == "OK" && measured_valid &&
           !track_id.empty() && confirmed_kind != 0U && instance_inside_roi;
  }
};

// 从同帧生产候选中选择唯一正式目标。previous_track_id 存在时只按真实 Track ID
// 保持粘性；否则红色优先，再按 Track ID 稳定排序，绝不按颜色框面积猜身份。
std::optional<std::size_t> select_confirmed_target(
  const std::vector<ProdCandidateFacts> & candidates, const std::string & previous_track_id,
  bool fresh);

// Strictly a preview selector: no stable ID or formal target lock is claimed.
std::optional<std::size_t> select_camera_only_preview(
  const std::vector<ProdCandidateFacts> & candidates, bool fresh,
  int image_width = 0, int image_height = 0);

// 颜色候选叠加开关（按键 o 循环）：OFF 不画；CANDIDATE 画全部颜色候选
// （标签 COLOR_CANDIDATE / DEBUG_PREVIEW，不是比赛事实）；FACT_ASSOCIATED 只画与
// PieceFact 像素框 bbox 重叠的候选（标签 FACT_OVERLAP）。
// **注意**：bbox 重叠只是"候选与事实的粗关联"，绝不代表三维几何验证成功；
// 真正的 FACE_VALIDATED 由 T3 几何接线后另起标签，禁止用 bbox 重叠冒充。
// 档位（按键 o 循环）：
//   GEOMETRY_VALIDATED（默认）—— **只画几何验证通过的目标**。这是本次整改的默认显示层：
//       背景横幅/桌面/屏幕的颜色命中不画成大框，只在诊断面板里留计数与原因。
//   FACT_ASSOCIATED          —— 只画与比赛事实关联的候选。
//   RAW_COLOR                —— 画全部颜色命中，显式标注 COLOR_ONLY / NOT_VERIFIED。
//       用于排查颜色阈值与标定，**不是**识别结果。
//   OFF                      —— 不画。
enum class CandidateOverlay { GEOMETRY_VALIDATED, FACT_ASSOCIATED, RAW_COLOR, OFF };

struct CameraInfoFacts {
  int width = 0;
  int height = 0;
  std::array<double, 9> k{};
  std::array<double, 5> d{};
  std::string distortion_model;
  std::string frame_id;
  std::optional<double> stamp_s;

  bool valid() const;
  double fx() const { return k[0]; }
  double fy() const { return k[4]; }
  double cx() const { return k[2]; }
  double cy() const { return k[5]; }

  bool consistent_with(int image_width, int image_height) const;
};

struct CameraSnapshot {
  CameraId id = CameraId::HEAD;
  cv::Mat rgb;
  cv::Mat depth;
  std::optional<CameraInfoFacts> info;
  std::optional<double> rgb_stamp;
  std::optional<double> depth_stamp;
  std::string rgb_frame;
  std::string depth_frame;
};

enum class SyncState {
  OK,
  NO_IMAGE,
  NO_DEPTH,
  NO_CAMERA_INFO,
  RGB_DEPTH_MISMATCH,
  FRAME_MISMATCH,
  INFO_SIZE_MISMATCH,
  STALE,
};

struct SyncVerdict {
  SyncState state = SyncState::NO_IMAGE;
  bool allow_2d = false;
  bool allow_3d = false;
  std::string code;
  std::string detail;
};

struct DebugSyncConfig {
  double sync_tolerance_s = 0.060;
  double max_fact_age_s = 0.250;
};

SyncVerdict evaluate_sync(
  const CameraSnapshot & camera, std::optional<double> fact_stamp_s,
  const DebugSyncConfig & config);

struct DebugScene {
  CameraSnapshot head;
  CameraSnapshot wrist;
  CameraMode camera_mode = CameraMode::HEAD_ONLY;
  OverlayMode overlay = OverlayMode::OVERVIEW;
  // 默认 GEO_VALIDATED：窗口一打开看到的就是"被几何验证过的目标"。
  // 想看全部颜色命中（排查颜色阈值）按 o 切到 RAW_COLOR。
  CandidateOverlay candidate_overlay = CandidateOverlay::GEOMETRY_VALIDATED;
  DebugFrame facts;
  DebugSyncConfig sync;
  std::optional<double> fact_stamp;
  bool paused = false;
  // 颜色候选扫描结果（Debug Preview：同一 ImagePreprocessor::scan 纯函数，
  // 无请求也跑，标 NOT_A_FACT；不写 WorldState）。
  nvwa::perception::ColorScanResult head_scan;
  nvwa::perception::ColorScanResult wrist_scan;
  // 扫描配置状态（CONFIG_OK / CONFIG_FALLBACK:...），配置加载失败必须显式可见。
  std::string config_status = "CONFIG_OK";
  // T4：生产节点只读调试流的显示内容（诊断行 + 配对状态）。
  std::vector<std::string> prod_diagnostic_lines;  // 已格式化的 "STAGE status reason"
  std::string prod_debug_status = "NO_DEBUG";      // OK / STALE_OVERLAY / NO_DEBUG
  std::vector<ProdCandidateFacts> prod_candidates; // 生产候选（无 mask，带 stage/reason）
  bool prod_matches = false;  // **严格**同帧：相机 + 时间 + 采集帧全部一致
  // 诊断/候选对应到一次真实采集（60 ms 判据成立）——与"此刻能否显示那一帧"无关。
  // 目标缓存只认它，避免 GUI 没抓到 100 ms 钉帧窗口就丢失可信观测。
  bool prod_observation_valid = false;
  // W1-R7.8：绘制决策由显示状态机独立给出，prod_matches 不再兼任"能不能画"。
  std::string target_draw_state = "NO_TARGET";  // NO_TARGET/FRESH_EXACT/HOLD_2D/HOLD_UNLOCATED/EXPIRED
  bool target_draw_dashed = false;              // HOLD_2D 用虚线，与同帧实线区分
  // 真正决定"画不画"的字段。渲染器只认它，不再看 prod_matches。
  bool target_draw_bbox = false;
  bool target_draw_historical = false;          // 画的是历史二维位置
  bool target_allow_current_3d = false;         // 是否允许用当前深度算距离
  double target_age_s = -1.0;                   // 距最后一次可信目标观测
  // Only short diagnostic texts; no additional highlighting or robot facts.
  std::vector<std::string> unified_status_lines;
};

// 在整幅 BGR 图上绘制颜色候选叠加：真实 mask 半透明填充（alpha≈0.30）+ 白轮廓 +
// 黄角点 + 青 bbox + 标签。返回绘制出的候选数。不修改 image_bgr 以外的任何状态；
// 调用方负责传入 BGR 图（cv::Mat 惯例）。
// 模式决定**画什么**（见 .cpp 里的注释）；默认 OVERVIEW 保持既有调用点的行为不变。
// prods：本帧生产候选的**几何验证结果**。默认档位（GEOMETRY_VALIDATED）
// 只画 geometry_validated() 为真的候选——背景横幅/桌面/屏幕的颜色命中不画成方块。
// prods 为空（离线回放/无调试数据）时退回"全画"，因为此时没有验证结论可用；
// 那种情况下标签会带 COLOR_ONLY，绝不冒充已验证。
int draw_color_candidates(
  cv::Mat & image_bgr, const nvwa::perception::ColorScanResult & scan,
  const std::vector<PieceFacts> & pieces, CandidateOverlay overlay,
  OverlayMode mode = OverlayMode::OVERVIEW,
  const std::vector<ProdCandidateFacts> & prods = {});

// 显示过滤（只读调试、不写世界状态、不改判据）：把颜色候选裁剪成"块状"的 top-N，
// 抑制杂背景/纹理/细长条产生的假框。候选已按面积降序，顺序保留即 top-N。
// - min_fill_ratio：bbox 填充率下限，过低 = 纹理/噪声（真实方块填充率≈1）。
// - max_aspect_ratio：长宽比上限，过大 = 细长条，不是方块。
// **不做面积上限**：近距离方块合法占据大面积，硬面积过滤会把真目标误删；
// 方块 vs 背景面（桌面/场地）的区分交给 T3 深度/几何，不在此 2D 显示层猜。
void filter_display_candidates(
  nvwa::perception::ColorScanResult & scan, int max_display = 5,
  double min_fill_ratio = 0.35, double max_aspect_ratio = 4.0);

inline constexpr int CANVAS_H_BOTH = 1000;
inline constexpr int CELL_W = (CANVAS_W - 2 * PAD - 16) / 2;
inline constexpr int CELL_H = CELL_W * 3 / 4;

cv::Mat render_debug_scene(const DebugScene & scene);

DebugFrame synthetic_frame();

int run_debug(int argc, char ** argv);
}  // namespace nvwa::detector
