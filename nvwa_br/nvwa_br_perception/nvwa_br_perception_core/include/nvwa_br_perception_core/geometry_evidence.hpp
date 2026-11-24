// 可观测几何证据：从一个三维实例的点云，提取**只由观测支持**的几何。
//
// 这个模块存在的唯一理由，是把"看起来像方块"和"有证据是方块"分开。
// 分割层（geometry_segmentation）只保证"这批点属于同一个三维物体"；
// 判定它是 350/200 mm 标准件还需要：平面、面间关系、可测边长、残差、可观测自由度。
//
// 三条硬规矩
// ----------
// 1. **只报观测到的东西**。一个面可见 = 只能测那个面的法向和它的两条可见边长度；
//    背面的棱线、被遮挡的顶面，一个都不许出现在 measured 里。
// 2. **实测与推断分开存**。measured_* 只能由点云算出；用比赛尺寸先验补出来的
//    整块几何属于 inferred_*，必须带 has_inference 标记，消费方要能拒收。
// 3. **失败要分类**。点太少 / 没有稳定平面 / 几何退化 / 尺寸不匹配 / 只见单面，
//    是五种不同的事，修法完全不同；合并成一个"不可用"等于放弃了修正的机会。
#pragma once

#include <cstddef>
#include <limits>
#include <string>
#include <vector>

#include "nvwa_facts/types.hpp"
#include "nvwa_br_perception_core/geometry_segmentation.hpp"

namespace nvwa::perception
{
namespace common = nvwa::facts;

// 一个观测到的平面。
struct PlaneEvidence {
  common::Vec3 normal;    // 单位法向，已翻向相机侧（与视线夹角 < 90°）
  common::Vec3 centroid;  // 平面内点的质心（相机光学系，米）
  std::size_t inlier_count = 0;
  double inlier_ratio = 0.0;  // 内点 / 参与拟合的点
  double rms_error_m = std::numeric_limits<double>::quiet_NaN();

  // 平面内的两条主方向上的**实测**跨度（米）。
  // 它们是"这个可见面有多大"的直接观测，不是从比赛规格推出来的。
  common::Vec3 axis_a;  // 面内长轴（单位向量）
  common::Vec3 axis_b;  // 面内短轴（单位向量，与 axis_a 正交）
  double extent_a_m = std::numeric_limits<double>::quiet_NaN();
  double extent_b_m = std::numeric_limits<double>::quiet_NaN();
  double long_edge_m = std::numeric_limits<double>::quiet_NaN();   // = max(extent_a, extent_b)
  double short_edge_m = std::numeric_limits<double>::quiet_NaN();  // = min(extent_a, extent_b)
};

enum class FaceCount {
  NONE = 0,
  ONE = 1,
  TWO = 2,
  THREE = 3,
  MORE = 4,
};

// 尺寸证据的置信程度（**不许混用**）。
enum class SizeEvidence {
  NONE,      // 没有任何可用来定尺寸的观测
  PARTIAL,   // 只有一个方向可测（典型：单面可见，只能测面内两条边）
  MEASURED,  // 三个方向都有实测支持
  INFERRED,  // 由先验补齐（例如已确认顶面法向，背面深度按 350 mm 推）
};

struct EvidenceConfig {
  // 平面内点阈值：点到此平面的距离上限。8 mm 对 350 mm 的件是"贴面"的量级，
  // 放进 20 mm 就会把相邻的另一个面也算进来（相邻面在交线附近距离为 0）。
  double plane_threshold_m = 0.008;
  std::size_t min_plane_inliers = 120;   // 少于这个点数的"平面"是噪声，不是面
  double min_inlier_ratio = 0.25;        // 内点占实例点数的下限
  int max_planes = 3;                    // 一个件最多看到三个面
  int ransac_iterations = 120;           // 固定迭代次数 + 固定随机种子 -> 结果可复现
  // 两面正交判据：|n1·n2| < 0.25（约 75°~105°）。
  // 不能要求严格 90°：真实方块有倒角、深度有噪声、装配有公差。
  double orthogonal_dot_max = 0.25;
  // 尺寸判据（**与比赛规则同源，不得为了测试放宽**）。
  double size_tolerance_m = 0.030;
  double standard_long_m = 0.350;
  double standard_short_m = 0.200;
};

// 几何证据汇总。这是"能不能认定为一个标准方块"的全部依据。
struct GeometryEvidence {
  // OK / INSUFFICIENT_DEPTH / NO_PLANE / DEGENERATE / SINGLE_FACE_ONLY / MULTI_OBJECT
  std::string status = "INSUFFICIENT_DEPTH";
  std::vector<PlaneEvidence> planes;
  FaceCount face_count = FaceCount::NONE;
  // 面与面之间近似正交的**对数**：这是"像个立体件"的最直接证据。
  int orthogonal_pairs = 0;

  // ---- 尺寸（**只有实测值放这里**）----
  double measured_long_m = std::numeric_limits<double>::quiet_NaN();
  double measured_short_m = std::numeric_limits<double>::quiet_NaN();
  // 长短边必须来自**同一个面**。分别对全部面取最大值会拼出一个"现实中不存在"
  // 的尺寸组合：侧面的长边 + 顶面的短边可能恰好凑成 350×200，于是把非标准件
  // 判成标准件。这里记录尺寸取自哪个面，便于追溯。
  int measured_plane_index = -1;
  // 若不同面给出的建议尺寸互不一致（差异超过容差），置 true：
  // 说明"尺寸"这件事本身存在竞争解释，下游不得据此下强结论。
  bool dimension_ambiguous = false;
  std::string dimension_reason;
  SizeEvidence size_evidence = SizeEvidence::NONE;
  // 与标准件尺寸的匹配结论：只表示"是否落在容差内"，能不能当比赛事实仍由语义层决定。
  bool matches_long_350 = false;
  bool matches_short_200 = false;

  // ---- 推断（必须与实测分开）----
  // 用先验补齐出来的第三维（例如只看到顶面时，高度按标准件推）。NaN = 没有推断。
  double inferred_height_m = std::numeric_limits<double>::quiet_NaN();
  bool has_inference = false;
  // 主导平面（内点最多的那个面，通常是件的顶面）的**内点集**。
  // 为什么要单独带出来：斜着看一个件时会同时看到顶面和侧面，
  // 把"两个面"的点一起交给顶面拟合，残差必然变大 -> 明明看清了却被判不合格。
  // 下游（O_box 之类）要的是顶面，这里就只给顶面。
  std::vector<common::Vec3> dominant_plane_points;

  std::string reason;   // 人读原因（进诊断/日志）
  double confidence = 0.0;  // 0~1，仅用于排序/显示，不参与可抓门控

  bool single_face_only() const { return status == "SINGLE_FACE_ONLY"; }
  bool usable() const
  {
    return status == "OK" || status == "SINGLE_FACE_ONLY";
  }
};

const char * to_string(FaceCount count);
const char * to_string(SizeEvidence evidence);

// 从单个三维实例的点云提取几何证据。
//
// 输入点必须是**同一实例、同一采集时刻**的相机系点（米）。
// 纯函数、无 ROS：RANSAC 用固定种子的线性同余，同输入必得同输出。
GeometryEvidence analyze_geometry_evidence(
  const std::vector<PixelPoint3D> & points, const EvidenceConfig & config = EvidenceConfig{});

// 只要点的版本（供离线回放/测试在没有像素信息时使用；几何结论与像素坐标无关，
// 但 GUI 需要像素坐标把结果回投到画面上，所以生产路径应保留 PixelPoint3D）。
GeometryEvidence analyze_geometry_evidence(
  const std::vector<common::Vec3> & points, const EvidenceConfig & config = EvidenceConfig{});

}  // namespace nvwa::perception
