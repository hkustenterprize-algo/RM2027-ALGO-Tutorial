#pragma once
#include <cstdint>
#include <string>

namespace RM2027 {

enum class Posture : int32_t { MOVE = 0, ATTACK = 1, DEFENSE = 2 };
enum class SwitchResult { ACCEPTED, REJECTED_COOLDOWN, REJECTED_SAME_MODE };

inline std::string postureName(Posture p) {
  if (p == Posture::ATTACK) return "ATTACK";
  if (p == Posture::DEFENSE) return "DEFENSE";
  return "MOVE";
}

inline std::string resultName(SwitchResult r) {
  if (r == SwitchResult::ACCEPTED) return "ACCEPTED";
  if (r == SwitchResult::REJECTED_COOLDOWN) return "REJECTED_COOLDOWN";
  return "REJECTED_SAME_MODE";
}

}  // namespace RM2027
