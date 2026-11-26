#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace nvwa {

// Diagnostic only. No colour has task/actuation semantics.
// Pixel input is RGB from an externally verified, associated LED ROI.
enum class LedColor { Unknown, Off, Red, Yellow, Green, Cyan, Blue, Magenta, White };
enum class LedReason { Stable, Unconfirmed, InvalidRoi, Unassociated, Ambiguous,
                       InvalidStamp, Duplicate, Expired };
struct LedPixel { uint8_t r, g, b; };
struct LedConfig {
  int dark_max=35, bright_min=110, saturation_percent=55;\n  int white_max_saturation_percent=20;
  double min_color_fraction=.30, min_dominance=.90, min_dark_fraction=.95;
  std::size_t min_pixels=32;
  int min_frames=3;
  int64_t min_span_ns=100000000, ttl_ns=300000000;
};
struct LedFrame {
  std::string camera, tag_family;
  int tag_id=-1;
  int64_t stamp_ns=0;
  bool unique_association=false;
  // Must come from independent visibility/occlusion and exposure checks.
  // A projected ROI alone does not prove either flag.
  bool roi_visible=false, exposure_ok=false;
  std::vector<LedPixel> pixels;
};
struct LedObservation {
  LedColor color=LedColor::Unknown;
  LedReason reason=LedReason::Unconfirmed;
  int64_t stamp_ns=0;
  std::string camera, tag_family;
  int tag_id=-1;
  double color_fraction=0, dominance=0;
};

class LedObserver {
public:
  explicit LedObserver(LedConfig cfg={}) : cfg_(cfg) {
    if(cfg_.dark_max<0 || cfg_.bright_min>255 || cfg_.dark_max>=cfg_.bright_min ||
       cfg_.saturation_percent<1 || cfg_.saturation_percent>100 ||\n       cfg_.white_max_saturation_percent<1 || cfg_.white_max_saturation_percent>100 ||
       !(cfg_.min_color_fraction>0 && cfg_.min_color_fraction<=1) ||
       !(cfg_.min_dominance>.5 && cfg_.min_dominance<=1) ||
       !(cfg_.min_dark_fraction>.5 && cfg_.min_dark_fraction<=1) ||
       cfg_.min_pixels==0 || cfg_.min_frames<2 || cfg_.min_span_ns<=0 ||
       cfg_.ttl_ns<=cfg_.min_span_ns)
      throw std::invalid_argument("invalid LED diagnostic configuration");
  }

  // Call with ROS acquisition time and a current time from the same clock.
  // One observer per camera/target stream. Switching source clears evidence.
  LedObservation observe(const LedFrame& f, int64_t now_ns) {
    if(f.stamp_ns<=0 || now_ns<f.stamp_ns)
      return invalidate(LedReason::InvalidStamp);
    if(now_ns-f.stamp_ns>=cfg_.ttl_ns)
      return invalidate(LedReason::Expired);
    if(!f.unique_association || f.camera.empty() || f.tag_family.empty() || f.tag_id<0)
      return invalidate(LedReason::Unassociated);
    if(!f.roi_visible || !f.exposure_ok || f.pixels.size()<cfg_.min_pixels)
      return invalidate(LedReason::InvalidRoi);
    const bool same=f.camera==last_.camera && f.tag_family==last_.tag_family &&
                    f.tag_id==last_.tag_id;
    if(same && f.stamp_ns<=last_.stamp_ns)
      return invalidate(f.stamp_ns==last_.stamp_ns?LedReason::Duplicate:LedReason::InvalidStamp);
    if(!same || f.stamp_ns-last_.stamp_ns>=cfg_.ttl_ns) clearRun();

    LedObservation o;
    o.stamp_ns=f.stamp_ns; o.camera=f.camera; o.tag_family=f.tag_family; o.tag_id=f.tag_id;
    const LedColor candidate=classify(f.pixels,o);
    last_=o;
    if(candidate==LedColor::Unknown) {
      clearRun(); last_.reason=LedReason::Ambiguous; return last_;
    }
    if(candidate!=pending_) {
      clearRun(); pending_=candidate; first_ns_=f.stamp_ns;
    }
    if(hits_<cfg_.min_frames) ++hits_;
    if(hits_>=cfg_.min_frames && f.stamp_ns-first_ns_>=cfg_.min_span_ns) {
      last_.color=candidate; last_.reason=LedReason::Stable;
    }
    return last_;
  }

  LedObservation current(int64_t now_ns) {
    if(last_.stamp_ns<=0) return last_;
    if(now_ns<last_.stamp_ns) return invalidate(LedReason::InvalidStamp);
    if(now_ns-last_.stamp_ns>=cfg_.ttl_ns) return invalidate(LedReason::Expired);
    return last_;
  }
  LedObservation invalidate(LedReason reason=LedReason::InvalidRoi) {
    clearRun();
    // Keep the last acquisition identity/stamp as a replay barrier.
    last_.color=LedColor::Unknown; last_.reason=reason;
    last_.color_fraction=0; last_.dominance=0;
    return last_;
  }
private:
  void clearRun() { pending_=LedColor::Unknown; first_ns_=0; hits_=0; }

  LedColor classify(const std::vector<LedPixel>& pixels, LedObservation& o) const {
    std::array<std::size_t,6> bins{};
    std::size_t dark=0, colored=0, white=0;
    for(const auto& p:pixels) {
      const int r=p.r,g=p.g,b=p.b;
      const int hi=std::max({r,g,b}),lo=std::min({r,g,b}),delta=hi-lo;
      if(hi<=cfg_.dark_max) {++dark; continue;}
      if(hi<cfg_.bright_min)continue;
      // Bright, low-saturation pixels are a distinct white LED class.
      if(lo>=cfg_.bright_min &&
         100*delta<=cfg_.white_max_saturation_percent*hi) {++white;continue;}
      if(100*delta<cfg_.saturation_percent*hi || delta==0) continue;
      // Hue sector, centered on R/Y/G/C/B/M. Wrap red at 360 degrees.
      double h=hi==r?60.0*(g-b)/delta:
               hi==g?120.0+60.0*(b-r)/delta:240.0+60.0*(r-g)/delta;
      if(h<0) h+=360;
      const auto idx=static_cast<std::size_t>((h+30)/60)%6;
      ++bins[idx]; ++colored;
    }
    const double n=static_cast<double>(pixels.size());
    const auto winner=std::max_element(bins.begin(),bins.end());
    const std::size_t active=colored+white;
    const std::size_t dominant=std::max(white,*winner);
    o.color_fraction=active/n;
    o.dominance=active?static_cast<double>(dominant)/active:0;
    if(dark/n>=cfg_.min_dark_fraction && active==0) return LedColor::Off;
    if(o.color_fraction<cfg_.min_color_fraction || o.dominance<cfg_.min_dominance)
      return LedColor::Unknown;
    if(white>*winner)return LedColor::White;
    return static_cast<LedColor>(static_cast<int>(LedColor::Red)+
                                static_cast<int>(winner-bins.begin()));
  }
  LedConfig cfg_;
  LedObservation last_;
  LedColor pending_=LedColor::Unknown;
  int64_t first_ns_=0;
  int hits_=0;
};

} // namespace nvwa
