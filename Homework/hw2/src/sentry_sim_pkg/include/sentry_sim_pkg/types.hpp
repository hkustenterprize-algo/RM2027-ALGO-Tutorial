#pragma once
 
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <utility>
#include <vector>
#include<cstdio>

namespace RM2027
{

enum class Posture : int32_t { MOVE = 0, ATTACK = 1, DEFENSE = 2 };
enum class SwitchResult { ACCEPTED, REJECTED_COOLDOWN, REJECTED_SAME_MODE };

inline std::string PostureToString(Posture pos)
{
    switch(pos)
    {
        case Posture::MOVE: return "MOVE";
        case Posture::ATTACK: return "ATTACK";
        case Posture::DEFENSE: return "DEFENSE";
    }
    return "UNKNOWN";
}
inline std::string ResultToString(SwitchResult res)
{
    switch(res)
    {
        case SwitchResult::ACCEPTED: return "ACCEPTED";
        case SwitchResult::REJECTED_COOLDOWN: return "REJECTED_COOLDOWN";
        case SwitchResult::REJECTED_SAME_MODE: return "REJECTED_SAME_MODE";
    }
    return "UNKNOWN";
}
}