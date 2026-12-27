#ifndef SENTRY_SIM_PKG__POSTURE_HPP_
#define SENTRY_SIM_PKG__POSTURE_HPP_

#include <cstdint>

namespace RM2027
{
enum class Posture : int32_t
{
  MOVE = 0,
  ATTACK = 1,
  DEFENSE = 2,
};

enum class SwitchResult
{
  ACCEPTED,
  REJECTED_COOLDOWN,
  REJECTED_SAME_MODE,
};
}  // namespace RM2027

#endif  // SENTRY_SIM_PKG__POSTURE_HPP_