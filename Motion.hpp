#pragma once
#include "Walk.hpp"

// Reuse the live controller at a fixed sample rate for both GLB clips.
namespace motion {
constexpr int hz=120, ticks=10*hz;
inline Movement input(int tick,bool pivot) {
    if(tick<24) return {};
    if(pivot) {
        if(tick<312) return {0,1};
        if(tick<900) return {1,0};
        return {};
    }
    return tick<840 ? Movement{0,1,tick>=408} : Movement{};
}
}
