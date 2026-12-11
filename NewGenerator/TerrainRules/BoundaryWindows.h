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

using BoundaryWindowCommit=std::function<bool(const NativeBoundaryChain&)>;
using BoundaryWindowBlocked=std::function<bool(Point)>;
using BoundaryWindowSearch=std::function<bool(std::span<const BoundaryPlacement>,const BoundaryPlacement&,
    const BoundaryWindowCommit&,const BoundaryWindowBlocked&)>;

struct BoundaryFrameClaim {
    const CliffFrame* frame=nullptr;
    std::size_t contour=0;
    int side=-1;
    bool uniformApron=false;
};

using BoundaryFrameLookup=std::function<BoundaryFrameClaim(Point)>;
using BoundaryEdgeSupport=std::function<bool(const RimEdge&)>;
using BoundaryLayerAt=std::function<int(Point)>;

std::vector<RimEdge> TraceNativeArc(const HeightField& domain,std::span<const RimEdge> original,
    std::span<const RimEdge> guide,std::span<const Point> footprint,const BoundaryEdgeSupport& supports,
    const std::set<Point>& retained);

bool NativeBoundarySupports(const BoundaryProfile& profile,std::size_t contour,const RimEdge& edge,
    const BoundaryFrameLookup& frameAt,bool fixedHigh=false,bool fixedLow=false);

std::set<Point> RetainedArcVertices(std::span<const RimEdge> contour,std::size_t first,std::size_t length);

std::map<Point,int> SweptArcSides(std::span<const RimEdge> before,std::span<const RimEdge> after);
std::optional<int> NearestArcSide(std::span<const RimEdge> arc,Point at);

bool RetainsConnectedLayer(const HeightField& ground,int side,const BoundaryLayerAt& before,
    const std::map<Point,int>& replacement);

template<class Values>
BoundarySurfaceCell ReadBoundaryCell(const HeightField& ground,const Values& wet,Point at)
{
    return {ground.Level(at),wet.empty() ? 0 : wet[ground.Index(at)]};
}

struct FilledBoundarySurface {
    HeightField ground;
    std::vector<int> wet, tiles;
};

struct NativeRegionBoundary {
    std::size_t contour;
    int side;
    std::vector<Contour> rims;
    std::vector<Point> cells;
};

std::vector<NativeRegionBoundary> TraceNativeRegionBoundaries(const HeightField& domain,const CliffRules& rules,
    std::span<const Contour> contours,std::span<const BoundaryPlacement> pieces,const TerrainDraft& fixed,
    const std::vector<bool>& locked);

FilledBoundarySurface FillBoundarySurface(const HeightField& domain,std::span<const Contour> contours,
    std::span<const BoundaryFill> fills,std::span<const NativeRegionBoundary> nativeRegions,bool hasWater);

bool FitBoundaryWindows(const HeightField& ground,const CliffRules& rules,
    std::vector<Contour>& contours,std::vector<BoundaryPlacement>& placements,std::span<const Point> requiredApron,std::uint32_t seed,
    const BoundaryWindowSearch& search,WalkConnectivity* walking);
}
