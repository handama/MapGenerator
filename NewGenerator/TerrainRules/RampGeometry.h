#pragma once

#include "CliffRules.h"
#include <functional>

namespace NewGenerator
{
std::pair<int,int> RampEdge(int level,int slope,int direction);
std::array<int,4> TreadCorners(int level,int slope);
int TreadPattern(const std::array<int,4>& heights,int base);
bool TraceRampTread(const CliffRules& rules,RampShape& shape);

struct RampGrade {
    std::uint32_t seed{};
    double strength{};
    int crossingWidth{};
    int MaximumGap() const;
};

// Finds a native grade along an ordered rim between two real cliff ports.
// The returned coordinates are in the same frame as the input ports.
std::optional<RampShape> GuidedRamp(const CliffRules& rules,CliffPort inlet,CliffPort outlet,
    const std::vector<Point>& guide,int quarters,double variation=0.,
    std::span<const Point> fixedLandings={},RampGrade grade={});
std::optional<RampShape> ParallelRamp(const CliffRules& rules,CliffPort inlet,CliffPort outlet,
    double variation=0.,std::span<const Point> fixedLandings={},RampGrade grade={});

// Extend the exposed lips of an existing native tread without moving its
// middle contour. The clearance query receives a cell and the bank level.
std::optional<RampShape> TerraceRamp(const CliffRules& rules,const RampShape& original,
    std::span<const Point> anchors,RampGrade grade,const std::function<bool(Point,int)>& freeTread);

bool FitRampSurface(const HeightField& ground,const CliffBackRules& backs,int datum,RampShape& shape,Point origin={},
    std::optional<std::array<Point,2>> landings={},std::optional<Point> reference={});
}
