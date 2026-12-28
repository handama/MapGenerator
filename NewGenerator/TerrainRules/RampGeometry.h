#pragma once

#include "CliffRules.h"
#include <functional>

namespace NewGenerator
{
std::pair<int,int> RampEdge(int level,int slope,int direction);
std::array<int,4> TreadCorners(int level,int slope);
int TreadPattern(const std::array<int,4>& heights,int base);
std::optional<RampFrame> MissingTread(const CliffRules& rules,Point p,
    const std::function<std::optional<std::pair<int,int>>(Point)>& neighbor);
bool TraceRampTread(const CliffRules& rules,RampShape& shape);

// Axial space between a native shoulder and the first ordinary pieces.
template<class Accept>
bool VisitRampExit(CliffPort port,Accept accept)
{
    const auto along=Direction[port.facing],across=Direction[CliffOutward(port)];
    for (int row=1;row<=CliffPortApproach;++row) for (int column=-1;column<=1;++column)
        if (!accept(port.cell+Point{row*along.x+column*across.x,row*along.y+column*across.y})) return false;
    return true;
}
inline constexpr int MaximumRampRun=56;

struct RampGrade {
    std::uint32_t seed{};
    double strength{};
    int crossingWidth{};
    int MaximumGap() const;
};

// Half depth of a four-rise tread and the native crest/toe setback.
inline constexpr int RimTreadDepth=2;
inline constexpr int RampTierClearance=2;

// Fit a continuous band of native treads to a directed portion of the
// actual cliff. A full circuit uses no end caps.
std::optional<RampShape> RimRamp(const CliffRules& rules,std::span<const RimEdge> rim,
    std::array<CliffPort,2> ports,bool circuit,std::vector<int>& stations);

// Finds a native grade along an ordered rim between two real cliff ports.
// The returned coordinates are in the same frame as the input ports.
std::optional<RampShape> GuidedRamp(const CliffRules& rules,CliffPort inlet,CliffPort outlet,
    const std::vector<Point>& guide,int quarters,double variation=0.,
    std::span<const Point> fixedLandings={},RampGrade grade={});
std::optional<RampShape> ParallelRamp(const CliffRules& rules,CliffPort inlet,CliffPort outlet,
    double variation=0.,std::span<const Point> fixedLandings={},RampGrade grade={},
    std::span<const int> stations={});

struct ClearedRamp {
    std::vector<Point> footprint;
    std::optional<std::array<CliffPort,2>> trail;
};
ClearedRamp LocateClearedRamp(const CliffRules& rules,CliffPort inlet,CliffPort outlet,
    const std::function<int(Point)>& value,std::span<const JunctionSocket> approaches);

// The cleared cells of a fixed assembly still carry their original bases.
std::optional<RampShape> RestoreRampTread(const CliffRules& rules,CliffPort inlet,CliffPort outlet,
    std::span<const Point> footprint,const std::function<int(Point)>& floor);

// Reconstruct a missing fixed grade from two real wing interfaces.
// Only cells of the missing grade supply surviving tread heights.
std::optional<RampShape> ConnectRampWings(const CliffRules& rules,CliffPort inlet,CliffPort outlet,
    const std::function<int(Point)>& treadLevel);

// Extend the exposed lips of an existing native tread without moving its
// middle contour. The clearance query receives a cell and the bank level.
std::optional<RampShape> TerraceRamp(const CliffRules& rules,const RampShape& original,
    std::span<const Point> anchors,RampGrade grade,const std::function<bool(Point,int)>& freeTread);

bool FitRampSurface(const HeightField& ground,const CliffBackRules& backs,int datum,RampShape& shape,Point origin={},
    std::optional<std::array<Point,2>> landings={},std::optional<Point> reference={},
    std::optional<Point>* conflict=nullptr);
}
