#pragma once
// W1-R7.6: camera-only, evidence-gated vertical segmentation proposals.
// Pure C++17 and ROS-free. Never asserts a physical cube or robot fact.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

namespace nvwa::detector::bench_blob_split {

struct Decision {
  bool split = false;
  int seam_relative_y = -1;
  double valley_ratio = 1.0;
  const char* reason = "NO_VERIFIED_SEAM";
};

inline double mean_rows(const std::vector<int>& hits, int first, int last) {
  first = std::max(0, first);
  last = std::min(static_cast<int>(hits.size()) - 1, last);
  if (first > last) return 0.0;
  double sum = 0.0;
  for (int y = first; y <= last; ++y) sum += hits[static_cast<std::size_t>(y)];
  return sum / static_cast<double>(last - first + 1);
}

inline Decision find_verified_seam(const std::vector<std::uint8_t>& mask, int w, int h) {
  Decision out;
  if (w < 75 || h < 180 || h < static_cast<int>(1.55 * w) ||
      static_cast<std::size_t>(w) * static_cast<std::size_t>(h) != mask.size()) {
    out.reason = "NOT_A_TALL_VALID_MASK";
    return out;
  }
  std::vector<int> hits(static_cast<std::size_t>(h), 0);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      if (mask[static_cast<std::size_t>(y) * w + x]) ++hits[y];
    }
  }
  // Search only well inside the blob. A narrow valley has to be flanked by
  // two broad and well-supported color surfaces, on both sides.
  const int margin = std::max(55, static_cast<int>(std::round(w * .32)));
  const int lo = margin;
  const int hi = h - 1 - margin;
  if (lo >= hi) return out;
  double best = 1.0;
  int best_y = -1;
  for (int y = lo; y <= hi; ++y) {
    const double before = mean_rows(hits, y-27, y-8);
    const double after = mean_rows(hits, y+8, y+27);
    const double shoulder = std::min(before, after);
    if (shoulder < std::max(18.0, w * 0.21)) continue;
    const double valley = mean_rows(hits, y-2, y+2);
    const double ratio = valley / shoulder;
    // Keep the proposal conservative, even if the physical width suggests
    // a multi-layer object. Pixel height alone never authorizes a split.
    if (ratio < best) {
      best = ratio;
      best_y = y;
    }
  }
  out.valley_ratio = best;
  if (best_y < 0 || best > .42) return out;
  // Avoid selecting valleys on the blob boundary/noise by demanding at
  // least 500 colored pixels on both sides of the seam.
  int upper = 0, lower = 0;
  for (int y = 0; y < h; ++y) {
    if (y < best_y) upper += hits[static_cast<std::size_t>(y)];
    else lower += hits[static_cast<std::size_t>(y)];
  }
  if (upper < 500 || lower < 500) {
    out.reason = "SEAM_SIDES_TOO_SMALL";
    return out;
  }
  out.split = true;
  out.seam_relative_y = best_y;
  out.reason = "MASK_VALLEY_CONFIRMED";
  return out;
}

// Template adapter: works on the production ColorCandidate without adding
// any ROS/core dependency to this header. One-to-many candidate generation
// exists ONLY for a caller that has explicitly enabled camera-only mode.
template <class Candidate>
std::vector<Candidate> split_if_supported(const Candidate& source, Decision* decision = nullptr) {
  const auto& m = source.mask;
  const auto& b = source.component.bbox;
  Decision dec;
  if (m.width <= 0 || m.height <= 0 || m.x0 != b[0] || m.y0 != b[1] ||
      m.width != b[2]-b[0]+1 || m.height != b[3]-b[1]+1) {
    dec.reason = "MASK_BBOX_INVARIANT_FAILED";
    if (decision) *decision = dec;
    return {source};
  }
  dec = find_verified_seam(m.data, m.width, m.height);
  if (decision) *decision = dec;
  if (!dec.split) return {source};
  std::vector<Candidate> result;
  for (const std::array<int,2>& rows :
       {std::array<int,2>{{0,dec.seam_relative_y-1}},
        std::array<int,2>{{dec.seam_relative_y,m.height-1}}}) {
    int left = m.width, right = -1, top = m.height, bottom = -1;
    std::int64_t count=0, sum_x=0, sum_y=0;
    for (int y=rows[0];y<=rows[1];++y) {
      for (int x=0;x<m.width;++x) {
        if (m.data[static_cast<std::size_t>(y)*m.width+x] == 0) continue;
        left=std::min(left,x); right=std::max(right,x);
        top=std::min(top,y); bottom=std::max(bottom,y);
        ++count; sum_x += m.x0+x; sum_y += m.y0+y;
      }
    }
    if (count<500 || right-left+1<50 || bottom-top+1<50) {
      if (decision) { decision->split=false; decision->reason="CHILD_TOO_SMALL"; }
      return {source};
    }
    Candidate child=source;
    child.mask.x0=m.x0+left;
    child.mask.y0=m.y0+top;
    child.mask.width=right-left+1;
    child.mask.height=bottom-top+1;
    child.mask.data.assign(static_cast<std::size_t>(child.mask.width)*child.mask.height,0);
    for (int y=top;y<=bottom;++y) for (int x=left;x<=right;++x)
      child.mask.data[static_cast<std::size_t>(y-top)*child.mask.width+(x-left)] =
        m.data[static_cast<std::size_t>(y)*m.width+x];
    child.component.bbox={{child.mask.x0,child.mask.y0,
                            child.mask.x0+child.mask.width-1,
                            child.mask.y0+child.mask.height-1}};
    child.component.pixel_count=static_cast<int>(count);
    child.component.fill_ratio=static_cast<double>(count)/child.mask.data.size();
    child.component.centroid_px={{static_cast<double>(sum_x)/count,
                                  static_cast<double>(sum_y)/count}};
    result.push_back(std::move(child));
  }
  // Every colored source pixel must occur in exactly one child. This is
  // checked before the original component is replaced.
  std::size_t source_count=0;
  for(auto pixel:m.data) if(pixel) ++source_count;
  if (static_cast<std::size_t>(result[0].component.pixel_count+
       result[1].component.pixel_count) != source_count) {
    if (decision) { decision->split=false; decision->reason="PIXEL_CONSERVATION_FAILED"; }
    return {source};
  }
  return result;
}

} // namespace nvwa::detector::bench_blob_split
