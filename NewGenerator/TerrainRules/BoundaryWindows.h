#pragma once

#include "../ContourSolver.h"
#include "BoundaryRules.h"

#include <functional>
#include <map>
#include <set>

namespace NewGenerator
{
class WalkConnectivity;

// The physical perimeter is defined on curve vertices, independently
// of LocalSize and of any eventual surface level.
bool OnMapPerimeter(const MapDomain& domain,Point vertex);

// A native corner can link two directed open arcs when the only
// intervening edges run outside the physical map.
bool ClippedCornerJoin(MapBounds bounds,const Contour& before,const Contour& after,CliffPort exit);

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
    const CliffShape* shape=nullptr;
    const Contour* settled=nullptr; // only the rim already owned by this native frame
};

struct BoundaryFrames {
    std::map<Point,BoundaryFrameClaim> cells;
    std::vector<Point> pathOrder;
    std::array<CliffPort,2> terminals{};
    std::array<std::vector<Point>,2> edgeFrames;
};
using BoundaryFrameLookup=std::function<BoundaryFrameClaim(Point)>;
using BoundaryWindowCommit=std::function<bool(const NativeBoundaryChain&)>;
// A local exchange keeps both neighbours. Their run constraints still
// apply to the first and last native pieces of the replacement.
struct BoundaryWindow {
    std::span<const BoundaryPlacement> course;
    std::size_t first,past;
    auto Withdrawn() const { return course.subspan(first,past-first); }
};
using BoundaryWindowSearch=std::function<bool(BoundaryWindow,const BoundaryPlacement&,
    const BoundaryWindowCommit&,const BoundaryFrameLookup&)>;
using BoundaryEdgeSupport=std::function<bool(const RimEdge&)>;
// Fixed endpoints only. A positive result rules out every supported
// replacement having the reference winding at all named faces.
bool SealedFaceSeparation(const MapDomain& domain,std::span<const RimEdge> guide,
    std::span<const Point> witnesses,const BoundaryEdgeSupport& supports);
std::vector<RimEdge> JoinGuideEnds(const std::set<Point>& entries,const std::set<Point>& exits,
    const BoundaryEdgeSupport& accepts,const std::set<Point>& movable={},
    std::optional<std::size_t> maximumLength={});

// Optional incidence for free guides. An end without a slide is fixed.
// Movable vertices of another arc are yielded only when necessary.
using BorderSlides=std::array<std::map<Point,RimEdge>,2>;
struct GuideIncidence {
    const std::set<Point>& movable;
    const BorderSlides& slides;
    // Each nested cycle and retained seam has its own winding.
    // These points do not reserve cells or prescribe their surface.
    std::vector<Point> witnesses;
};

// How a guide search ended. A parity-merged label can hide the only
// arrival whose ordered crossing word matches the reference; the
// deferred exact-word refinement then runs inside the same search and
// node budget. Only FrontierExhausted proves there is no legal arc.
enum class TraceStatus { Found, FrontierExhausted, NodeBudgetExhausted, WordRefinementIncomplete };

// An editable neighbourhood exposes the unblocked ends of the guide
// as movable splice points. Materialized chains retain their actual ends.
std::vector<RimEdge> TraceNativeArc(const MapDomain& domain,std::span<const RimEdge> original,
    std::span<const RimEdge> guide,std::span<const Point> footprint,const BoundaryEdgeSupport& supports,
    const std::set<Point>& retained,const GuideIncidence* incident=nullptr,bool* capped=nullptr,
    std::size_t nodeLimit=1500000,TraceStatus* status=nullptr);

bool OwnsBoundaryFrame(const TerrainDraft& fixed,const MapDomain& domain,std::size_t contour,Point at);
bool FixedFrameSupportsEdge(const TerrainDraft& fixed,const MapDomain& domain,std::size_t contour,Point at,int facing,int neighbor);

// One record per native socket, including corner caps. Source stations
// belong to the opening guide. Projection stations belong to the current art.
struct PavingJoint {
    CliffPort port;
    std::size_t source,edge;
    bool cap=false;
};

struct NativeArcSlice {
    CliffPort entry,exit;
    std::span<const RimEdge> source,edges;
    std::vector<RimEdge> guide;
};

// A released end returns to its original guide and can find a new
// physical socket. Every interior cut is bound to the surviving art.
struct FreeTerminals {
    std::optional<CliffPort> entry,exit;
};

class PavedNativeRun {
public:
    PavedNativeRun(const CliffRules& rules,std::span<const BoundaryPlacement> pieces,
        std::vector<RimEdge> source,std::vector<RimEdge> edges,FreeTerminals ends={});
    bool Free(std::size_t joint) const {
        return (!joint && ends_.entry) || (joint==Size() && ends_.exit);
    }
    std::size_t Size() const { return joints_.size()-1; }
    const PavingJoint& Joint(std::size_t i) const { return joints_[i]; }
    std::span<const RimEdge> Edges() const { return edges_; }
    NativeArcSlice Slice(std::size_t first,std::size_t past) const;
    void Replace(const CliffRules& rules,std::size_t first,std::size_t past,
        std::span<const BoundaryPlacement> pieces,std::span<const RimEdge> edges);

private:
    std::vector<RimEdge> source_,edges_;
    std::vector<PavingJoint> joints_;
    FreeTerminals ends_;
};

struct RetainedArc {
    // All remaining edges can supply a crossing. Only a committed
    // edge or a joint currently being connected fixes its vertices.
    std::set<Point> vertices;
    std::vector<RimEdge> edges;
    // Set only when the rest of this closed contour is physical.
    std::optional<int> closingArea;

    bool Separates(const MapDomain& domain,std::span<const RimEdge> guide) const;
    bool Touches(Point vertex) const;

    void Hold(const RimEdge& edge) {
        vertices.insert(edge.Start());
        vertices.insert(edge.End());
    }
};

struct ProjectedArc {
    std::vector<RimEdge> edges;
    std::map<Point,int> sweep;
    bool PreservesRetainedTurns(std::span<const RimEdge> source,const std::array<CliffPort,2>& terminals,
        const RetainedArc& retained) const;
};

BoundaryFrames NativeArcFrames(const MapDomain& domain,const CliffRules& rules,const BoundaryProfile& profile,
    const NativeBoundaryChain& chain);
std::optional<ProjectedArc> ProjectNativeArc(const MapDomain& domain,const TerrainDraft& fixed,
    std::span<const Contour> contours,std::size_t id,std::span<const RimEdge> original,std::span<const RimEdge> guide,
    const BoundaryFrames& incoming,const BoundaryFrameLookup& remaining,const RetainedArc& retained,
    std::string* rejection=nullptr);

RetainedArc RetainArc(std::span<const RimEdge> contour,std::size_t first,std::size_t length);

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
        std::span<const NativeRegionBoundary> nativeRegions,bool hasWater,
        const std::vector<bool>* scope=nullptr);
    FilledBoundarySurface(const MapDomain& domain,std::vector<int> levels);
};

struct NativeRegionBoundary {
    std::size_t contour;
    int side;
    std::vector<Contour> rims;
    std::vector<Point> cells;
    std::vector<std::pair<Point,int>> frameSides{};
};

std::vector<NativeRegionBoundary> TraceNativeRegionBoundaries(const MapDomain& domain,const CliffRules& rules,
    std::span<const Contour> contours,std::span<const BoundaryPlacement> pieces,const TerrainDraft& fixed);

bool FitBoundaryWindows(const MapDomain& ground,const CliffRules& rules,
    const TerrainDraft& fixed,std::vector<Contour>& contours,std::vector<BoundaryPlacement>& placements,
    std::uint32_t seed,
    const BoundaryWindowSearch& search,WalkConnectivity* walking);
}
