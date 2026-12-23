#pragma once

#include "HeightField.h"

#include <algorithm>
#include <cstdint>
#include <string_view>

namespace NewGenerator
{
// PlayOptions stores 55 half units per slider point. Keep the draw
// separate from the value budget, terrain choices and field outlines.
inline std::string_view FreeResourceStyle(std::uint32_t seed,int ore)
{
    if (ore<=0) return "none";
    const auto draw=CoordinateHash(0,0,seed^0x4f524546u);
    // At higher yields more maps can sustain both kinds of expansion.
    // Split the remaining probability evenly between the two emphases.
    if ((draw>>1)%11000u<3u*std::min(ore,2750)) return "both";
    return (draw&1u) ? "middle" : "outer";
}
}
