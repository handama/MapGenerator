#pragma once

#include "CliffRules.h"
#include <functional>

namespace NewGenerator
{
std::pair<int,int> RampEdge(int level,int slope,int direction);

struct RampGrade {
    std::uint32_t seed{};
    double strength{};
    int MaximumGap() const;
};

// Finds a native grade along an ordered rim between two real cliff ports.
// The returned coordinates are in the same frame as the input ports.
std::optional<RampShape> GuidedRamp(const CliffRules& rules,CliffPort inlet,CliffPort outlet,
    const std::vector<Point>& guide,int quarters,double variation=0.,
    std::span<const Point> fixedLandings={},RampGrade grade={});
std::optional<RampShape> ParallelRamp(const CliffRules& rules,CliffPort inlet,CliffPort outlet,
    double variation=0.,std::span<const Point> fixedLandings={},RampGrade grade={});

// Locate a native trail strip on the existing tread, preserving both cliff sockets.
std::optional<RampShape> FitTrailGrade(const CliffRules& rules,const RampShape& slope,
    const std::function<bool(CliffPort)>& approach);

bool FitRampSurface(const HeightField& ground,int datum,RampShape& shape,Point origin={},
    std::optional<std::array<Point,2>> landings={});
}
