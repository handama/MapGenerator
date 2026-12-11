#pragma once

#include "CurveConnections.h"

#include <deque>
#include <span>

namespace NewGenerator
{
inline constexpr int MinimumConnectedRegionArea=50;
inline constexpr int VeryWideRampWidth=15;
inline constexpr int MaximumVeryWideRamps=2;

struct RampPlacement {
    const RampShape* shape;
    Point origin;
    int datum, outward;
    std::size_t contour;
    int first, last;
};

int RampWidth(const RampPlacement& ramp);
CurveConnection RampConnection(const RampPlacement& ramp);

struct PlannedRamp : RampPlacement {
    // Fixed terrain may replace the original interval with a different course.
    std::vector<RimEdge> replacement;
};

struct MainCliffAccess {
    Point upper, lower;
    std::size_t contour;
};

struct RampPlan {
    std::deque<RampShape> gradedShapes;
    std::vector<PlannedRamp> ramps;
    std::vector<bool> keepElevation;
    std::vector<MainCliffAccess> mainAccess;
    std::vector<ClearanceCell> clearance;
    bool preserveLongRampAllocation=false;
};

RampPlan PlanRamps(HeightField& ground, std::vector<Contour>& contours,
    const CliffRules& rules,int connectivity,int slopes,std::uint32_t seed,const std::vector<bool>& waterReserve,
    const CurveRegionValues& wet);
std::vector<MainCliffAccess> MissingMainCliffAccess(const HeightField& ground,std::span<const int> walkableLevel,
    std::span<const RampPlacement> ramps,std::span<const MainCliffAccess> links);
RampPlan ReadStraightRamps(const std::filesystem::path& path,const HeightField& ground,
    const std::vector<Contour>& guides,const CliffRules& rules);
void ReadRampMoves(const std::filesystem::path& path,int extent,const std::vector<Contour>& guides,
    std::vector<PlannedRamp>& ramps);
void ShapeRampTreads(const HeightField& ground,const std::vector<Contour>& guides,const CliffRules& rules,
    RampPlan& plan,const std::vector<bool>& waterReserve,const CurveRegionValues& wet,int wave,std::uint32_t seed);
void ConfirmRampBindings(const HeightField& ground,const std::vector<Contour>& guides,const std::vector<PlannedRamp>& ramps,
    const std::vector<bool>& waterReserve);
void BindRampPorts(const std::vector<Contour>& guides,std::vector<Contour>& contours,std::vector<PlannedRamp>& ramps);
void AttachExplicitRamps(HeightField& ground,std::vector<Contour>& guides,RampPlan& plan,
    const std::vector<bool>& waterReserve);
void MoveRampCuts(HeightField& ground,std::vector<Contour>& contours,std::vector<PlannedRamp>& ramps,int stepLength,
    const std::vector<bool>& waterReserve,CurveRegionValues* wet=nullptr,WalkConnectivity* walking=nullptr);
std::vector<Point> RampWalk(const RampPlacement& ramp);
bool RampWalkInsideLocalSize(const HeightField& ground,const RampPlacement& ramp);
}
