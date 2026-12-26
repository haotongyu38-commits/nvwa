#pragma once

#include <nvwa_common/zoom128_tiles.hpp>
#include <nvwa_common/b132_observed_tower.hpp>
#include <optional>
#include <string_view>

namespace nvwa::b132 {
// Input bounds are in native RGB pixels. Include both observed layer boxes,
// or reserve room in both directions when the missing layer is unknown.
inline std::optional<zoom128::Tile> tightNativeCrop(
    const PoseBox& first, const PoseBox* second, double partner_pixels,
    int width, int height, const zoom128::Tile& original) {
  if (width < 224 || height < 224 || width > 4096 || height > 4096 ||
      original.w <= 224 || original.h != original.w ||
      !std::isfinite(partner_pixels) || partner_pixels < 0. ||
      partner_pixels > height)
    return {};
  const auto valid = [width, height](const PoseBox& box) {
    return box.x1 >= 0 && box.y1 >= 0 && box.x2 <= width && box.y2 <= height &&
      box.x2 > box.x1 && box.y2 > box.y1;
  };
  if (!valid(first) || (second && !valid(*second))) return {};
  const double left = second ? std::min(first.x1, second->x1) : first.x1;
  const double right = second ? std::max(first.x2, second->x2) : first.x2;
  const double top = second ? std::min(first.y1, second->y1) :
    std::max(0., first.y1 - partner_pixels);
  const double bottom = second ? std::max(first.y2, second->y2) :
    std::min(double(height), first.y2 + partner_pixels);
  const double span = std::max(right - left, bottom - top);
  const int margin = std::max(12, int(std::ceil(.10 * span)));
  const int side = std::max(224, int(std::ceil(span)) + 2 * margin + 2);
  if (side > std::min(width, height) || side >= original.w) return {};
  const int x = std::clamp(int(std::floor(.5 * (left + right - side))), 0, width - side);
  const int y = std::clamp(int(std::floor(.5 * (top + bottom - side))), 0, height - side);
  constexpr int decoder_margin = 5;
  if (left < x + decoder_margin || right > x + side - decoder_margin ||
      first.y1 < y + decoder_margin || first.y2 > y + side - decoder_margin ||
      (second && (second->y1 < y + decoder_margin || second->y2 > y + side - decoder_margin)) ||
      top < y || bottom > y + side)
    return {};
  return zoom128::Tile{x, y, side, side};
}
// An overlapping local mask can still pick up a different surface. Check both
// on the same native depth grid before letting the crop replace a raw layer.
template<class Depth>
bool cropDepthAgrees(const SegInstance& raw, const SegInstance& crop,
    int width, int height, double fy, Depth depth) {
  ObservationAudit audit;
  const auto reference = observeLayer(raw, 0, 0, width, height, fy, depth, audit);
  const auto candidate = observeLayer(crop, 0, 2, width, height, fy, depth, audit);
  return reference && candidate && std::abs(reference->depth - candidate->depth) <= .12;
}

// The local crop is useful for keypoints. Its lower and upper masks can
// nevertheless spill into one another. Choose one coherent pair for depth,
// never a union of differently scaled masks and never a second fit selected
// by looking at its validation score.
template<class Depth>
bool preferNativePair(const SegInstance& lower,const SegInstance& upper,
    const SegInstance& local_lower,const SegInstance& local_upper,
    int width,int height,double fy,Depth depth) {
  if(width<32||height<32||width>4096||height>4096||!(fy>0.))return false;
  const auto consistent=[&](const SegInstance& raw,const SegInstance& local){
    if(raw.box.class_id!=local.box.class_id||!(raw.box.score>=.80f&&raw.box.score<=1.f)||
       !(local.box.score>=.50f&&local.box.score<=1.f)||
       !(bboxIoU(raw.box,local.box)>=.70f))return false;
    ObservationAudit audit;
    const auto a=observeLayer(raw,0,0,width,height,fy,depth,audit);
    const auto b=observeLayer(local,0,2,width,height,fy,depth,audit,true);
    if(!a||!b||std::abs(a->depth-b->depth)>.12||a->vertical_clipped)return false;
    const int x0=int(std::min(raw.box.x1,local.box.x1)),x1=int(std::ceil(std::max(raw.box.x2,local.box.x2)));
    const int y0=int(std::min(raw.box.y1,local.box.y1)),y1=int(std::ceil(std::max(raw.box.y2,local.box.y2)));
    const int step=std::max(1,int(std::ceil(std::sqrt(double(x1-x0)*(y1-y0)/1024.))));
    int both=0,either=0;
    for(int y=y0;y<y1;y+=step)for(int x=x0;x<x1;x+=step){
      const size_t i=size_t(y)*width+x;
      both+=raw.mask[i]&&local.mask[i];either+=raw.mask[i]||local.mask[i];
    }
    return both>=48&&both>=.72*either;
  };
  if(!consistent(lower,local_lower)||!consistent(upper,local_upper))return false;
  if(lower.box.y1<=upper.box.y1||lower.box.y2<=upper.box.y2)return false;
  // Protect genuinely better, high-confidence crop detections.
  return std::min(lower.box.score,upper.box.score)>=std::min(local_lower.box.score,local_upper.box.score);
}

// A grid phase can miss the seam despite two valid independent fits.
// Retry only an inconclusive native pair, never a material or single-box veto.
inline bool retryNativeStructure(bool native_pair,std::string_view reason){
  return native_pair&&reason=="PAIR_UNKNOWN_STRUCTURE";
}

}  // namespace nvwa::b132
