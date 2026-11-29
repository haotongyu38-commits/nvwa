#pragma once
#include <cstddef>

namespace nvwa {
// One dispatch per tick. Only a successful dispatch advances the cursor.
// The caller owns readiness, acquisition caches and any explicit camera pin.
class FairCameraScheduler {
public:
  template<class TryPublish>
  bool dispatch(std::size_t count, TryPublish&& try_publish) {
    if (count == 0) return false;
    const auto start = next_ % count;
    for (std::size_t offset = 0; offset < count; ++offset) {
      const auto index = (start + offset) % count;
      if (try_publish(index)) {
        next_ = (index + 1) % count;
        return true;
      }
    }
    return false;
  }
private:
  std::size_t next_ = 0;
};
}
