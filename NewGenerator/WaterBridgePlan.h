#pragma once

#include "RampPlan.h"
#include "WaterPlan.h"

#include <iosfwd>

namespace NewGenerator
{
struct WaterBridgePlacement {
    const WaterBridgeShape* shape;
    Point origin;
    int datum, originalWidth, routeBefore;
    std::array<CurveConnection,2> banks;
    std::array<std::array<Point,2>,2> landings;
};

std::vector<WaterBridgePlacement> PlanWaterBridges(const HeightField& ground,WaterPlan& water,CurveRegionValues& wet,
    const CliffRules& rules,const RampPlan& ramps,int connectivity,std::uint32_t seed,
    std::ostream* surveyLog=nullptr);
void CheckWaterBridgeRoutes(const HeightField& ground,std::span<const int> wet,std::span<const RampPlacement> ramps,
    std::span<const WaterBridgePlacement> bridges);
}
