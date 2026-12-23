#pragma once
#include <string>

namespace RM2027 {

// 哨兵三种姿态（已提供）
enum class Posture { MOVE, ATTACK, DEFENSE };

// 姿态切换结果（已提供）
enum class SwitchResult {
  ACCEPTED,
  REJECTED_COOLDOWN,
  REJECTED_SAME_MODE,
  INVALID_TIME,
  INVALID_POSTURE
};

// 雷达单次识别准确度等级（规则手册 5.7.4，已提供）
enum class MarkAccuracy {
  ACCURATE,      // d < 0.8m
  SEMI_ACCURATE, // 0.8m <= d < 1.6m
  ERROR          // d >= 1.6m
};

// 哨兵姿态切换日志记录（已提供）
struct SwitchRecord {
  int time_ms;
  Posture requested;
  SwitchResult result;
  Posture current_after;
  std::string source; // "MANUAL" / "RADAR_AUTO"
  std::string description;
};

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
    msg = "REJECTED_COLLDOWN";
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
} // namespace RM2027