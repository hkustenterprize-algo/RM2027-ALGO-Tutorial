#pragma once
#include "sentry_sim_pkg/posture.hpp"

namespace RM2027 {

// 跟hw1一样的规则, 几个controller都用这个
struct Sentry {
  int cooldown = 5;
  Posture cur = Posture::MOVE;
  int last_switch = 0;
  int last_req = 0;
  bool has_switched = false;

  bool valid(int t, int p) { return t >= 0 && t >= last_req && p >= 0 && p <= 2; }

  SwitchResult trySwitch(int t, Posture target) {
    last_req = t;
    if (target == cur) return SwitchResult::REJECTED_SAME_MODE;
    if (has_switched && t - last_switch < cooldown) return SwitchResult::REJECTED_COOLDOWN;

    cur = target;
    last_switch = t;
    has_switched = true;
    return SwitchResult::ACCEPTED;
  }
};

}  // namespace RM2027
