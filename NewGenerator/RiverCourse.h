#pragma once

#include "WaterPlan.h"

#include <span>

namespace NewGenerator
{
// A guided reach may run between two external banks or spring on land.
// The same longitudinal walk and bank survey serve either origin.
WaterBody PlanRiverReach(const HeightField& map,int width,std::uint32_t seed,Point source,Point mouth,
    std::span<const Point> via={},int area=0);
double SpringBend(double length,int width);
WaterBody PlanSpringRiver(const HeightField& map,int width,std::uint32_t seed,Point source,Point mouth);
WaterBody PlanWindingRiver(const HeightField& boundary,int width,int water,bool surveyLongBend,
    std::uint32_t seed,int edge,int terminalLength=0);
WaterBody PlanWindingTributary(const HeightField& boundary,int width,std::uint32_t seed,
    Point inlet,Point target,std::span<const Point> trunk,std::span<const Point> via={},int area=0);
}
