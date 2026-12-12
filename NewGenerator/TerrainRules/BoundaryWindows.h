#pragma once

#include "../ContourSolver.h"
#include "BoundaryRules.h"

#include <functional>
#include <map>
#include <set>

namespace NewGenerator
{
class WalkConnectivity;

class NativeBoundaryChain {
public:
    NativeBoundaryChain(const NativeBoundaryChain&)=delete;
    NativeBoundaryChain& operator=(const NativeBoundaryChain&)=delete;
    std::span<const BoundaryPlacement> Pieces() const { return pieces_; }

private:
    friend class TerrainCurve;
    explicit NativeBoundaryChain(std::span<const BoundaryPlacement> pieces) : pieces_(pieces) {}
    std::span<const BoundaryPlacement> pieces_;
};

struct BoundaryFrameClaim {
    const CliffFrame* frame=nullptr;
    std::size_t contour=0;
    int side=-1;
    bool uniformApron=false;
    BoundaryFamily family=BoundaryFamily::Cliff;
    const CliffShape* shape=nullptr;
};

struct BoundaryFrames {
    std::map<Point,BoundaryFrameClaim> cells;
    std::vector<Point> pathOrder;
};
using BoundaryFrameLookup=std::function<BoundaryFrameClaim(Point)>;
using BoundaryWindowCommit=std::function<bool(const NativeBoundaryChain&)>;
using BoundaryWindowSearch=std::function<bool(std::span<const BoundaryPlacement>,const BoundaryPlacement&,
    const BoundaryWindowCommit&,const BoundaryFrameLookup&)>;
using BoundaryEdgeSupport=std::function<bool(const RimEdge&)>;

std::vector<RimEdge> TraceNativeArc(const MapDomain& domain,std::span<const RimEdge> original,
    std::span<const RimEdge> guide,std::span<const Point> footprint,const BoundaryEdgeSupport& supports,
    const std::set<Point>& retained);

bool FixedFrameSupportsEdge(const TerrainDraft& fixed,const MapDomain& domain,Point at,int facing,int neighbor);

struct ProjectedArc {
    std::vector<RimEdge> edges;
    std::map<Point,int> sweep;
};

BoundaryFrames NativeArcFrames(const MapDomain& domain,const CliffRules& rules,const BoundaryProfile& profile,
    const NativeBoundaryChain& chain);
std::optional<ProjectedArc> ProjectNativeArc(const MapDomain& domain,const TerrainDraft& fixed,
    const Contour& contour,std::size_t id,std::span<const RimEdge> original,std::span<const RimEdge> guide,
    const BoundaryFrames& incoming,const BoundaryFrameLookup& remaining,const std::set<Point>& retained);

std::set<Point> RetainedArcVertices(std::span<const RimEdge> contour,std::size_t first,std::size_t length);

std::optional<int> NearestArcSide(std::span<const RimEdge> arc,Point at);

template<class Values>
BoundarySurfaceCell ReadBoundaryCell(const HeightField& ground,const Values& wet,Point at)
{
    return {ground.Level(at),wet.empty() ? 0 : wet[ground.Index(at)]};
}

struct NativeRegionBoundary;

struct FilledBoundarySurface {
    HeightField ground;
    std::vector<int> wet, tiles;

private:
    friend class TerrainGeneration;
    static FilledBoundarySurface FillBoundarySurface(const MapDomain& domain,int baseLevel,
        std::span<const Contour> contours,std::span<const BoundaryFill> fills,
        std::span<const NativeRegionBoundary> nativeRegions,bool hasWater);
    FilledBoundarySurface(const MapDomain& domain,std::vector<int> levels);
};

struct NativeRegionBoundary {
    std::size_t contour;
    int side;
    std::vector<Contour> rims;
    std::vector<Point> cells;
};

std::vector<NativeRegionBoundary> TraceNativeRegionBoundaries(const MapDomain& domain,const CliffRules& rules,
    std::span<const Contour> contours,std::span<const BoundaryPlacement> pieces,const TerrainDraft& fixed);

bool FitBoundaryWindows(const MapDomain& ground,const CliffRules& rules,
    const TerrainDraft& fixed,std::vector<Contour>& contours,std::vector<BoundaryPlacement>& placements,
    std::span<const Point> requiredApron,std::uint32_t seed,
    const BoundaryWindowSearch& search,WalkConnectivity* walking);
}
