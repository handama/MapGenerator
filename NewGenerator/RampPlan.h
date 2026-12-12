#pragma once

#include "CurveConnections.h"

#include <deque>
#include <span>
#include <string>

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
    // Pending edit of the selected interval, applied before confirmation.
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
    // Planning goals for the final report. Never reserve their endpoints.
    std::vector<MainCliffAccess> accessTargets;
    std::vector<std::string> seatDiagnostics;
    std::vector<ClearanceCell> clearance;
    bool preserveLongRampAllocation=false;
};

RampPlan PlanRamps(HeightField& ground, std::vector<Contour>& contours,
    const CliffRules& rules,int connectivity,int slopes,std::uint32_t seed,const std::vector<bool>& waterReserve,
    const CurveRegionValues& wet);
RampPlan ReadStraightRamps(const std::filesystem::path& path,const HeightField& ground,
    const std::vector<Contour>& guides,const CliffRules& rules);
void ReadRampMoves(const std::filesystem::path& path,int extent,const std::vector<Contour>& guides,
    std::vector<PlannedRamp>& ramps);
void FinalizeRampPlan(HeightField& ground,std::vector<Contour>& contours,const CliffRules& rules,
    RampPlan& plan,const std::vector<bool>& waterReserve,int wave,std::uint32_t seed);
void ConfirmRampBindings(const HeightField& ground,const std::vector<Contour>& guides,const std::vector<PlannedRamp>& ramps,
    const std::vector<bool>& waterReserve);
void BindRampPorts(const std::vector<Contour>& guides,std::vector<Contour>& contours,std::vector<PlannedRamp>& ramps);
void AttachExplicitRamps(HeightField& ground,std::vector<Contour>& guides,RampPlan& plan,
    const std::vector<bool>& waterReserve);
std::vector<Point> RampWalk(const RampPlacement& ramp);
bool RampWalkInsideLocalSize(const HeightField& ground,const RampPlacement& ramp);
std::optional<int> RampWalkLength(const MapDomain& domain,const RampPlacement& ramp);
}
