#pragma once
#include <cstdint>

namespace RM2027 {
enum class Posture : std::int32_t { MOVE = 0, ATTACK = 1, DEFENSE = 2 };
enum class SwitchResult { ACCEPTED, REJECTED_COOLDOWN, REJECTED_SAME_MODE };
}  // namespace RM2027