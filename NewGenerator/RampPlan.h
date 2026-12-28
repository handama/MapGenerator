#pragma once

#include "CurveConnections.h"

#include <cmath>
#include <deque>
#include <optional>
#include <span>
#include <string>

namespace NewGenerator
{
inline constexpr int VeryWideRampWidth=15;
inline constexpr int MaximumVeryWideRamps=2;

// Subcell map coordinates. A short drag around a bend can start and
// finish in one cell without closing the entire contour.
struct SketchPoint {
    double x,y;
    Point Cell() const { return {int(std::floor(x+.5)),int(std::floor(y+.5))}; }
    bool operator==(const SketchPoint&) const = default;
};

struct RampRequest {
    Point target;
    // Native middle tread columns, excluding the two wings. Zero is
    // the narrowest opening. An omitted width lets the survey choose.
    std::optional<int> lanes;
    // Ordered samples disambiguate complementary arcs on a closed rim.
    std::vector<SketchPoint> arc{};
    bool Circuit() const { return arc.size()>=4 && arc.front()==arc.back(); }
};

struct RampPlacement {
    const RampShape* shape;
    Point origin;
    int datum, outward;
    std::size_t contour;
    int first, last;
    FixedSpace Space() const;
};

int RampWidth(const RampPlacement& ramp);
// Generated scenery has a distribution budget. Explicit brush strokes
// are limited only by their actual cliff and physical clearances.
inline bool AutomaticVeryWide(const RampPlacement& ramp) {
    return ramp.shape->course==RampShape::Course::Standard && RampWidth(ramp)>VeryWideRampWidth;
}
CurveConnection RampConnection(const RampPlacement& ramp);

struct PlannedRamp : RampPlacement {
    // Pending edit of the selected interval, applied before confirmation.
    std::vector<RimEdge> replacement;
    std::optional<std::size_t> pathNode;
};

struct MainCliffAccess {
    Point upper, lower;
    std::size_t contour;
};

struct RampPlan {
    void DeclareRamps(MapDomain& map) const;
    void RebindStraightSeats(std::span<const Contour> relief);
    std::deque<RampShape> gradedShapes, drawnShapes;
    std::vector<PlannedRamp> ramps;
    // Planning goals for the final report. Never reserve their endpoints.
    // FinalizeRampPlan may move an endpoint off a rock shadow cast by every
    // legal tail piece at a fixed ramp socket to another sample of the same
    // dry floor; ramps, ports and guides stay unchanged.
    std::vector<MainCliffAccess> accessTargets;
    std::vector<std::string> seatDiagnostics;
    std::vector<Point> clearance; // diagnostics, no prescribed surface
    bool preserveLongRampAllocation=false;
    bool preferTrail=false;
};

// One highway crossing and the corresponding ordinary openings. All
// members derive from existing straight seats on the directed rims.
struct HighwayGrade {
    std::vector<PlannedRamp> ramps;
    FixedSpace space;
};

std::vector<HighwayGrade> HighwayGrades(const HeightField& map,std::span<const Contour> rims,
    const CurveRegionValues& wet,const CliffRules& rules);

struct GradeOpening {
    RampPlacement lead;
    std::optional<RampPlacement> peer;
    FixedSpace room;
    bool Allows(const FixedSpace& contact) const {
        return contact.Fits(room) && contact.AllowsApproaches(room);
    }
};
std::map<std::size_t,std::vector<GradeOpening>> SurveyGradeFrontage(const HeightField& map,
    const std::vector<Contour>& contours,const CliffRules& rules,const CurveRegionValues& wet,
    const std::vector<bool>& reserve,const FixedSpace& held,const std::set<std::size_t>& exposed);
struct PathBridges;
RampPlan PlanRamps(HeightField& ground, std::vector<Contour>& contours,
    const CliffRules& rules,int connectivity,int slopes,std::uint32_t seed,const std::vector<bool>& waterReserve,
    const CurveRegionValues& wet,std::vector<PlannedRamp> pinned={},bool preferTrail=false,
    const PathBridges* bridges=nullptr,const FixedSpace& bankSeats={},std::span<const RampRequest> requested={},
    std::span<const std::span<const Point>> accessParcels={});
RampPlacement ProjectCrossing(const Contour& contour,std::size_t id,std::size_t edge,const RampShape& shape);
PlannedRamp PlaceCrossing(const Contour& contour,RampPlacement placement,Point offset,CurveCut window);
RampPlan ReadStraightRamps(const std::filesystem::path& path,const HeightField& ground,
    const std::vector<Contour>& guides,const CliffRules& rules);
void ReadRampMoves(const std::filesystem::path& path,int extent,const std::vector<Contour>& guides,
    std::vector<PlannedRamp>& ramps);
void FinalizeRampPlan(HeightField& ground,std::vector<Contour>& contours,const CliffRules& rules,
    RampPlan& plan,const std::vector<bool>& waterReserve,int wave,std::uint32_t seed,const CurveRegionValues& wet);
void ConfirmRampBindings(const HeightField& ground,const std::vector<Contour>& guides,const std::vector<PlannedRamp>& ramps,
    const std::vector<bool>& waterReserve);
void BindRampPorts(std::span<const Contour> guides,std::span<Contour> contours,std::vector<PlannedRamp>& ramps,
    std::span<FixedBoundaryPiece> pieces={},std::span<const Contour> sourceBanks={},std::span<Contour> banks={});
void RebindRampCuts(std::span<const Contour> guides,std::span<const Contour> rims,const FootprintAvoidance& edit,
    std::span<PlannedRamp> ramps,std::span<FixedBoundaryPiece> pieces);
void AttachPlannedRamps(HeightField& ground,std::vector<Contour>& guides,RampPlan& plan,
    const std::vector<bool>& waterReserve,
    std::span<FixedBoundaryPiece> pieces={},CurveRegionValues* wet=nullptr,const std::set<std::size_t>& freeMapEnds={},
    FootprintAvoidance* edits=nullptr);
std::vector<Point> RampWalk(const RampPlacement& ramp);
bool RampWalkInsideLocalSize(const HeightField& ground,const RampPlacement& ramp);
std::optional<int> RampWalkLength(const MapDomain& domain,const RampPlacement& ramp);
}
