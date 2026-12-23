#pragma once

#include "HeightField.h"
#include <algorithm>
#include <cstdint>
#include <string_view>

namespace NewGenerator
{
// A road is counted once, independent of the number of player districts
// it visits. Flat pavement may take either native axis under any rotation.
inline int HighwayCapacity(const MapDomain& map,int highways)
{
    if (!highways) return 0;
    return 1+std::max(0,highways-50)*std::max(2,(map.Width()+map.Height())/110)/50;
}

inline int HighwayTarget(int span,int highways)
{
    return std::clamp(span*(12+highways*17/10)/100,9,span-7);
}

// Existing bridge and grade commitments take precedence over lane style.
inline std::string_view FreeHighwayStyle(std::uint32_t seed,int highways,int order)
{
    if (!highways) return "off";
    const auto choice=CoordinateHash(order,0,seed^0x57c01d9bu);
    if (highways<30) return "straight";
    if (highways<50) return choice&1 ? "parallel" : "straight";
    if (highways<75) return choice%3==0 ? "cross" : choice%3==1 ? "folded" : "parallel";
    return choice%3==0 ? "folded" : choice%3==1 ? "cross" : "linked";
}
}
