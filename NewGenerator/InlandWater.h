#pragma once

#include "StudioRandom.h"

namespace NewGenerator
{
// A ticket is independent of the dimensions, players, symmetry and water
// volume. Resolve geometric feasibility later, without another draw.
enum class InlandWater { None, Inland, Parallel, Single, Fork, Fan, Lake, Coast };

inline InlandWater WaterTicket(std::uint32_t seed)
{
    const double t=StudioRandom(seed,"river-family")();
    // Preserve the former single and confluence intervals. Give the
    // additional through tickets to independent courses and single rivers.
    if (t<.08) return InlandWater::Inland;
    if (t<.25) return InlandWater::Parallel;
    if (t<.43) return InlandWater::Single;
    if (t<.53) return InlandWater::Fork;
    if (t<.65) return InlandWater::Fan;
    if (t<.78) return InlandWater::Lake;
    if (t<.88) return InlandWater::Coast;
    return InlandWater::Single;
}

inline std::string_view WaterName(InlandWater ticket)
{
    constexpr std::string_view names[]{"none","inland","parallel","single","fork","fan","lake","coast"};
    return names[static_cast<int>(ticket)];
}
}
