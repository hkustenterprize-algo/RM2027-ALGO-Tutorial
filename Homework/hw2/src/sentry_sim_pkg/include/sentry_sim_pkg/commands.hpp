#pragma once
#include "sentry_sim_pkg/posture.hpp"

namespace RM2027 {

struct Cmd {
  int t;
  Posture p;
};

// 作业给的6条, 每轮+20秒
class CmdList {
 public:
  Cmd next() {
    Cmd c = cmds_[idx_];
    c.t += offset_;

    idx_++;
    if (idx_ == 6) {
      idx_ = 0;
      offset_ += 20;
    }
    return c;
  }

 private:
  const Cmd cmds_[6] = {
      {0, Posture::ATTACK}, {3, Posture::DEFENSE}, {5, Posture::DEFENSE},
      {9, Posture::MOVE},   {10, Posture::MOVE},   {15, Posture::DEFENSE},
  };
  int idx_ = 0;
  int offset_ = 0;
};

}  // namespace RM2027
