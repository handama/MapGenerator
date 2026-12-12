#pragma once

#include "HeightField.h"
#include "../MapGenerator/MapGenMacroTerrain.h"

#include <functional>
#include <map>
#include <optional>
#include <span>

namespace NewGenerator
{
class WalkConnectivity;

struct CurveCut {
    int first, last;
};

std::vector<RimEdge> RimBetweenPorts(RimEdge entry,RimEdge exit,std::span<const Point> vertices);
std::vector<RimEdge> BalanceNativeGuide(std::span<const RimEdge> guide,bool horizontalFirst);
std::vector<RimEdge> OffsetNativeGuide(std::span<const RimEdge> guide,Point offset);
std::vector<RimEdge> RejoinNativeGuide(std::span<const RimEdge> guide,const Contour& reference);
std::map<Point,int> SweptArcSides(std::span<const RimEdge> before,std::span<const RimEdge> after);
using BoundaryLayerAt=std::function<int(Point)>;
bool RetainsConnectedLayer(const MapDomain& domain,int side,const BoundaryLayerAt& before,
    const std::map<Point,int>& replacement);

struct ClearanceCell {
    Point at;
    int level;
    int waterOwner=0;
};

struct CurveDisplacement {
    std::size_t contour;
    Point at;
    int depth;
};
struct FootprintAvoidance {
    std::vector<CurveDisplacement> moved;
    std::vector<Point> blocked;
    // Locks reached by an actual request, indexed by cell for lookup in the owner's plan.
    std::map<Point,int> lockedDepth;
};
// Connected cells describe one object. Its preferred side is derived
// from the original regions. Protected cells and bound ports never move.
FootprintAvoidance AvoidCurveFootprint(HeightField& ground,std::span<Contour> contours,
    std::span<const Point> cells,const std::vector<bool>& protectedCells={},CurveRegionValues* wet=nullptr);

void MakeContourRoom(HeightField& ground,std::span<Contour> contours,std::span<const ClearanceCell> footprint,
    const std::vector<bool>& protectedCells,int reach,std::optional<std::size_t> boundContour={},CurveRegionValues* wet=nullptr,
    WalkConnectivity* walking=nullptr);
void SpaceFacingCurves(HeightField& ground,std::span<Contour> contours,const std::vector<bool>& protectedCells,
    CurveRegionValues& wet,WalkConnectivity* walking=nullptr);
bool DiscardSmallLoop(const MapDomain& domain,Contour& contour,const std::vector<bool>& protectedCells,
    WalkConnectivity* walking);

struct BoundaryProfile;
struct CurveWave;

struct CurveWaveSections {
    int bent=0, complex=0;
};

struct CurveSimplicity {
    std::size_t windows=0, nearLine=0, nearCircle=0;
};

CurveSimplicity MeasureCurveSimplicity(const Contour& contour);
std::vector<MapGenMacroTerrain::Reach> MeasureMacroReaches(const Contour& contour);

struct GuideMacroFault {
    Point at;
    double length;
    bool circular;
};

std::optional<GuideMacroFault> FinalizeReliefGuide(HeightField& ground,Contour& contour,
    const std::vector<bool>& protectedCells,std::span<const CurveCut> fixedCuts,std::uint32_t seed);

inline constexpr int MaximumDiscardedLoopArea=16;
bool IsDiscardableClosedLoop(const Contour& contour);

class ContourEditor {
public:
    ContourEditor(HeightField& ground,Contour& contour,const std::vector<bool>& protectedCells,
        CurveRegionValues* wet=nullptr,WalkConnectivity* walking=nullptr);

    CurveWaveSections ShapeRuns(const CurveWave& wave,std::uint32_t seed);
    int ShapeMacroGuide(std::uint32_t seed,const std::function<bool(const RimEdge&)>& styleWindow={});
    bool ConnectCut(std::span<CurveCut> cuts,std::size_t selected,std::span<const RimEdge> fixedArc,int stepLength);
    bool MakeRoom(std::span<const ClearanceCell> footprint,int reach,bool exact=false);
    bool ShapeParallelLedge(std::uint32_t seed);
    void SmoothNarrowReturns();

private:
    int LayerAt(Point at) const;
    bool CanChange(Point at,int layer) const;
    void VaryRepeatedBends(const CurveWave& wave,std::uint32_t seed);
    int RefineSimpleRuns(std::span<const RimEdge> guide,const CurveWave& wave,double areaBalance,int targetArea);
    // Both paths cover the same edit window and share its anchors, or are closed rings.
    bool Apply(std::span<const RimEdge> oldEdges,std::span<const RimEdge> newEdges,const std::map<Point,int>& clearance={},
        bool keepsNativeRoom=false);

    HeightField& ground_;
    Contour& contour_;
    const std::vector<bool>& protectedCells_;
    CurveRegionValues* wet_;
    const BoundaryProfile& rules_;
    WalkConnectivity* walking_;
};
}
