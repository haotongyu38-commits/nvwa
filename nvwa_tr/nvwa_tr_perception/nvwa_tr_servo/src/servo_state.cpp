#include "nvwa_tr_servo/servo_state.hpp"

namespace nvwa::servo
{
const char * state_name(ServoState state)
{
  switch (state) {
    case ServoState::kIdle: return "IDLE";
    case ServoState::kAcquiring: return "ACQUIRING";
    case ServoState::kTracking: return "TRACKING";
    case ServoState::kAligned: return "ALIGNED";
    case ServoState::kLost: return "LOST";
    case ServoState::kHorizontalOnly: return "HORIZONTAL_ONLY";
  }
  return "?";
}

bool state_is_complete(ServoState state)
{
  // 只把 kAligned 当完成。kHorizontalOnly 不是完成 —— 它的名字就是"只对了水平"。
  return state == ServoState::kAligned;
}
}  // namespace nvwa::servo
