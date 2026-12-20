#pragma once

#include "WaterPlan.h"

#include <span>

namespace NewGenerator
{
WaterBody PlanSpringRiver(const HeightField& map,int width,std::uint32_t seed,Point source,Point mouth);
WaterBody PlanWindingRiver(const HeightField& boundary,int width,int water,bool surveyLongBend,
    std::uint32_t seed,int edge,int terminalLength=0);
WaterBody PlanWindingTributary(const HeightField& boundary,int width,std::uint32_t seed,
    Point inlet,Point target,std::span<const Point> trunk);
}
