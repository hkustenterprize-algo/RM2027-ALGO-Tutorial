#include "sentry_sim_pkg/sentry_state.hpp"

namespace RM2027 {

std::string postureToString(Posture pos) {
  std::string msg = "";

  switch (pos) {
  case Posture::ATTACK:
    msg = "ATTACK";
    break;
  case Posture::DEFENSE:
    msg = "DEFENSE";
    break;
  case Posture::MOVE:
    msg = "MOVE";
    break;
  }

  return msg;
}

std::string resultToString(SwitchResult result) {
  std::string msg = "";
  switch (result) {
  case SwitchResult::ACCEPTED:
    msg = "ACCEPTED";
    break;
  case SwitchResult::INVALID_TIME:
    msg = "INVALID_TIME";
    break;
  case SwitchResult::REJECTED_COOLDOWN:
    msg = "REJECTED_COOLDOWN";
    break;
  case SwitchResult::REJECTED_SAME_MODE:
    msg = "REJECTED_SAME_MODE";
    break;
  case SwitchResult::INVALID_POSTURE:
    msg = "INVALID_POSTURE";
    break;
  }

  return msg;
}
}; // namespace RM2027