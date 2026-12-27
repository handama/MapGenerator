#pragma once

#include "HeightField.h"
#include "TerrainRules/BoundaryRules.h"
#include "../MapGenerator/MapGenMacroTerrain.h"

#include <algorithm>
#include <cstdlib>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <span>

namespace NewGenerator
{
class WalkConnectivity;

// The midpoint of a diagonal unit step is a grid vertex. In addition
// to the endpoint cells the segment touches both other closed cells.
template<class Visit>
void VisitVertexContacts(Point from,Point to,Visit visit)
{
    if (std::abs(to.x-from.x)==1 && std::abs(to.y-from.y)==1) {
        visit(Point{from.x,to.y});
        visit(Point{to.x,from.y});
    }
}

// Visit each directed unit step, excluding the final point. A boundary
// emits a rim edge per step, a centerline emits the cell itself.
template<class Visit>
void VisitGridSteps(Point& from,int direction,int count,Visit visit)
{
    const auto step=GridStep(direction);
    for (int i=0; i<count; ++i) {
        visit(from,direction);
        from=from+step;
    }
}

template<class Visit>
void VisitGridLegs(Point from,Point to,bool horizontalFirst,Visit visit)
{
    const auto leg=[&](int direction,int count) { VisitGridSteps(from,direction,count,visit); };
    const auto horizontal=[&] { leg(to.x>=from.x ? 1 : 3,std::abs(to.x-from.x)); };
    const auto vertical=[&] { leg(to.y>=from.y ? 2 : 0,std::abs(to.y-from.y)); };
    if (horizontalFirst) { horizontal(); vertical(); }
    else { vertical(); horizontal(); }
}

constexpr int DirectedAreaTerm(Point a,Point b) { return a.x*b.y-a.y*b.x; }

inline int TwiceDirectedArea(std::span<const RimEdge> edges)
{
    int area=0;
    for (const auto& edge : edges) area+=DirectedAreaTerm(edge.Start(),edge.End());
    return area;
}

// Coordinates are doubled relative to cell centers. The boundary includes
// every edge midpoint, so clipped multi-lane exits use the actual center seam.
class DomainOutline {
public:
    explicit DomainOutline(const MapDomain& domain);
    std::optional<std::pair<double,double>> Areas(std::span<const Point> line,Point enter,Point leave) const;

private:
    std::map<Point,long long> prefix_;
    long long area8_=0;
};

struct CurveCut {
    int first, last;
};

// A through piece consumes an interior contact. An open terminal
// cannot supply an original arm on its outside.
inline bool HasThroughArms(const Contour& curve,std::size_t station) {
    const auto size=curve.Edges().size();
    return station<size && (curve.closed || (station>0 && station+1<size));
}

std::pair<RimEdge,RimEdge> ProjectInsertionEnds(const Contour& curve,int station,std::span<const RimEdge> replacement,
    std::optional<CurveCut> window={});
std::vector<RimEdge> RimBetweenPorts(RimEdge entry,RimEdge exit,std::span<const Point> vertices);
std::vector<RimEdge> BalanceNativeGuide(std::span<const RimEdge> guide,bool horizontalFirst);
std::vector<RimEdge> OffsetNativeGuide(std::span<const RimEdge> guide,Point offset);
std::size_t ProjectGuideVertex(std::span<const RimEdge> rim,Point p,std::size_t first,std::size_t last);
std::size_t ProjectGuideVertex(std::span<const Point> vertices,Point p);
std::vector<RimEdge> AttachNativeGuide(std::span<const RimEdge> source,Point first,Point last);
bool ContinuousGuide(const std::vector<RimEdge>& edges,bool closed);
std::vector<RimEdge> ProjectGuideEnds(std::span<const RimEdge> source,Point first,Point last);
std::vector<RimEdge> RejoinNativeGuide(std::span<const RimEdge> guide,const Contour& reference);
// When an open end moves, close the affected area only along the
// actual map perimeter. No part of this closure is a visible rim.
std::optional<std::map<Point,int>> SweptArcSides(const MapDomain& domain,
    std::span<const RimEdge> before,std::span<const RimEdge> after,
    const std::function<bool(Point)>& occupiedEnd={});
std::map<Point,int> SweptArcSides(std::span<const RimEdge> before,std::span<const RimEdge> after);
// Signed intersection with a ray from the centre of one cell to the left.
// Endpoints lie on integer vertices, so the ray never touches a vertex.
inline int RayCrossing(RimEdge edge,Point p)
{
    const auto a=edge.Start(),b=edge.End();
    return a.x==b.x && a.x<=p.x && std::min(a.y,b.y)==p.y ? a.y-b.y : 0;
}
inline int ArcWinding(std::span<const RimEdge> edges,Point p)
{
    int winding=0;
    for (auto edge : edges) winding+=RayCrossing(edge,p);
    return winding;
}
// Disjoint cuts from cell interiors to the left. Within one row,
// place them at successively greater fractional y in increasing x.
// Reversing a vertical step changes both order and sign.
class FaceCuts {
public:
    using Word=std::vector<int>;
    explicit FaceCuts(std::span<const Point> points);
    template<class Visit>
    void Cross(Point a,Point b,Visit visit) const {
        if (a.y==b.y || points_.empty()) return;
        // For a two-leg tip transfer the vertical leg is at a.x.
        const auto row=[](Point p){return p.y;};
        auto begin=std::ranges::lower_bound(points_,std::min(a.y,b.y),{},row);
        auto end=std::lower_bound(begin,points_.end(),std::max(a.y,b.y),
            [](Point p,int y){return p.y<y;});
        if (a.y<b.y) {
            for (auto i=begin;i!=end;++i) if (a.x<=i->x)
                visit(-int(i-points_.begin()+1));
        } else {
            while (end!=begin) {
                --end;
                if (a.x<=end->x) visit(int(end-points_.begin()+1));
            }
        }
    }
    void Append(Word& word,Point a,Point b) const;
    void Append(Word& word,std::span<const RimEdge> arc) const;
    std::size_t Count() const { return points_.size(); }
    Point Mark(int symbol) const { return points_.at(std::abs(symbol)-1); }

private:
    std::vector<Point> points_;
};

// Retain only points named by the reduced difference between two
// fixed-end routes. A common approach does not add a new constraint.
std::vector<Point> ChangedFacePoints(std::span<const RimEdge> source,std::span<const RimEdge> route,
    std::span<const Point> marks);
// Compare an attachment with its complete source interval, including
// the portions trimmed when either socket moved. A joined pair has no
// exposed route, so its new ends are supplied separately.
bool PreservesFacePoints(std::span<const RimEdge> source,std::span<const RimEdge> route,
    Point a,Point b,std::span<const Point> marks);
// A seat may reshape its source curve, but cannot consume the last
// support of a separate, enclosed face that it has no authority to edit.
bool PreservesEnclosedFaces(std::span<const Contour> curves,std::size_t source,const FixedSpace& seat);
bool PreservesEnclosedFaces(std::span<const Contour> curves,std::size_t source,const std::map<Point,int>& sweep);
// Outside its declared cut an ordinary edge must be able to separate
// two sides without splitting the continuous body of the fixture.
bool LeavesOrdinaryArcs(const Contour& curve,CurveCut cut,const FixedSpace& seat);
// Connectivity is tested on the geometric difference of two boundaries.
// The membership query reads the incident region of the original guide.
using RegionContains=std::function<bool(Point)>;
bool RetainsConnection(const MapDomain& domain,const RegionContains& inside,
    const std::set<Point>& sweep,int datum);

// New supporting curves and edits to existing curves need the same
// two native faces around the actual occupied cells.
template<class Visit>
void VisitClearanceVicinity(const MapDomain& ground,Point p,Visit visit,int faces=2)
{
    for (int y=-faces; y<=faces; ++y) for (int x=-faces; x<=faces; ++x) {
        const auto q=p+Point{x,y};
        if (std::abs(x)+std::abs(y)<=faces && ground.Contains(q)) visit(q);
    }
}

// Remove one four-connected component, in stable traversal order.
std::vector<Point> TakeFootprintComponent(std::set<Point>& remaining);

// Expand a combined footprint over its exposed sides only. A held
// face on a different medium stops propagation at its actual location.
std::set<Point> ExposedClearance(const MapDomain& map,std::span<const Point> footprint,int reach,int owner);

// Split an object's outline at its actual directed interface. Neither
// the envelope nor the cut assigns a material or elevation to a cell.
using RimSet=std::vector<Contour>;
struct RimSides {
    RimSet left,right;
};
RimSides SplitEnvelope(const MapDomain& map,const RimSet& envelope,RimEdge wall);
void AppendRims(RimSet& into,RimSet rims);
bool ReconnectRims(const MapDomain& map,RimSet& rims,const RimSet& opening,bool insideOnRight);

// An anchor names a real side of an original curve. A through cut
// carries its opposite arm. A region contact can meet any incident rim.
struct ArcAnchor {
    enum Kind { Region, Arm, Through };
    std::size_t curve;
    int side;
    Kind kind=Arm;
    std::optional<RimEdge> root{};
    // Present only on the native portion of a through insertion.
    // An ordinary arc never gains access to another fixture's body.
    std::optional<std::array<CliffPort,2>> sockets{};
    auto operator<=>(const ArcAnchor&) const = default;
};

struct CurveFootprint {
    std::vector<Point> body;
    std::optional<ArcAnchor> anchor{};
    std::optional<FixtureId> fixture{};
};
using CurveFootprints=std::vector<CurveFootprint>;

// Extend an incident side to meet each line of a crossing. No target
// station or new terrain value is supplied by the owner of the lines.
CurveFootprints ReachCrossing(std::span<const Contour> rims,ArcAnchor source,
    std::span<const std::vector<Point>> lines,const RegionContains& inside,const RegionContains& free);

// Gather a whole exposure at its originating arm. Adjacent arms
// may use a shared footprint without merging their identities.
std::vector<Point>& ContactArea(CurveFootprints& areas,ArcAnchor contact);

// The side comes from the directed crossing itself, including a
// level bank. No request may substitute its own surface for that side.
ArcAnchor CrossingArm(std::span<const Contour> rims,std::size_t index,std::size_t edge,Point contact,
    ArcAnchor::Kind kind=ArcAnchor::Arm);
std::optional<ArcAnchor> FindArm(std::span<const Contour> rims,RimEdge edge,int side);

void ExposeBoundaryContacts(const MapDomain& map,std::span<const Contour> rims,
    const std::vector<bool>& locked,std::span<const CurveFootprint> cells,CurveFootprints& seams);

struct CurveDisplacement {
    std::size_t contour;
    Point at;
    int depth;
};
struct FootprintAvoidance {
    std::vector<CurveDisplacement> moved;
    // IDs refer to the input followed by the new rings in split order.
    // Only an unbound owner compacts retired IDs at publication.
    std::vector<std::size_t> splitFrom,retired;
    // Pairs of original owners sharing the same edited outline.
    std::vector<std::pair<std::size_t,std::size_t>> joined;
    // Directed changes along the map perimeter belong to the original
    // closed region. They never enter the visible arcs or native ports.
    std::map<std::size_t,std::vector<RimEdge>> perimeter;
    // Reassign directed edges between adjacent boundaries, including
    // fixed dividers. Each entry uses the owners of its original arc.
    struct SeamExchange { std::vector<RimEdge> before,after; };
    std::map<std::size_t,SeamExchange> seams;
    std::vector<Point> blocked;
    // Locks reached by an actual request, indexed by cell for lookup in the owner's plan.
    std::map<Point,int> lockedDepth;
};
// The owner can rejoin perimeter changes for these source arcs.
// Only unbound collections may open a ring on first contact. Each
// exposed end requires a matching directed change on the perimeter.
std::set<std::size_t> MapEnds(std::span<const Contour> rims);

// Survey the faces displaced beyond the requesting object. Only
// geometric dependencies are collected. No rim, owner or cell changes.
CurveFootprints DisplacedArcs(const HeightField& ground,std::span<const Contour> contours,
    std::span<const CurveFootprint> cells,const CurveRegionValues* wet,std::span<const CurveFootprint> faces);

// Each attachment is resolved once for the complete object or through cut.
FootprintAvoidance AvoidObstacles(HeightField& ground,std::vector<Contour>& contours,
    std::span<const CurveFootprint> cells,const std::vector<bool>& protectedCells={},CurveRegionValues* wet=nullptr,
    std::span<const CurveFootprint> faces={},const std::set<std::size_t>& freeMapEnds={});
// A fixed view already has bound indices and cannot publish new rings.
// Sliding requires explicit ownership of the exposed perimeter. An
// attached arc must transfer that delta to its original closed region.
FootprintAvoidance AvoidObstacles(HeightField& ground,std::span<Contour> contours,
    std::span<const CurveFootprint> cells,const std::vector<bool>& protectedCells={},CurveRegionValues* wet=nullptr,
    std::span<const CurveFootprint> faces={},const std::set<std::size_t>& freeMapEnds={});

// Connected cells describe one object. Its preferred side is derived
// from the original regions. Protected cells and bound ports never move.
FootprintAvoidance AvoidCurveFootprint(HeightField& ground,std::vector<Contour>& contours,
    std::span<const Point> cells,const std::vector<bool>& protectedCells={},CurveRegionValues* wet=nullptr);

void MakeContourRoom(HeightField& ground,std::span<Contour> contours,std::span<const CurveFootprint> footprint,
    const std::vector<bool>& protectedCells,int reach,std::optional<std::size_t> boundContour={},CurveRegionValues* wet=nullptr,
    WalkConnectivity* walking=nullptr);
void SpaceFacingCurves(HeightField& ground,std::span<Contour> contours,const std::vector<bool>& protectedCells,
    CurveRegionValues& wet,std::span<const CurveWave> styles,WalkConnectivity* walking,CurveCrossings crossings);
// Geometry only. Includes pockets closed by the actual map perimeter.
std::optional<Contour> SmallLoopRim(const MapDomain& domain,const Contour& contour);
bool DiscardSmallLoop(const MapDomain& domain,Contour& contour,const std::vector<bool>& protectedCells,
    WalkConnectivity* walking,CurveCrossings crossings={});

struct BoundaryProfile;
struct CurveWave;

struct CurveWaveSections {
    int bent=0, complex=0;
};

struct CurveSimplicity {
    std::size_t windows=0, nearLine=0, nearCircle=0;
};

CurveSimplicity MeasureCurveSimplicity(const Contour& contour);
std::vector<MapGenMacroTerrain::Reach> MeasureMacroReaches(const Contour& contour,bool wholeGuide=false,
    MapGenMacroTerrain::ReachStarts starts=MapGenMacroTerrain::ReachStarts::Disjoint);

void ShapeParallelLedges(HeightField& ground,std::span<Contour> contours,
    const std::vector<bool>& protectedCells,std::uint32_t seed);

struct GuideMacroFault {
    Point at;
    double length;
    bool circular;
};

std::optional<GuideMacroFault> FinalizeReliefGuide(HeightField& ground,Contour& contour,
    const std::vector<bool>& protectedCells,std::span<const CurveCut> fixedCuts,std::uint32_t seed,
    std::span<const Contour> relief,std::span<const Contour> banks);

inline constexpr int MaximumDiscardedLoopArea=16;
bool IsDiscardableClosedLoop(const Contour& contour);
std::vector<Point> SmallCurveReturn(const Contour& curve,std::size_t first,std::size_t last);

// Only a complete, editable collection can exchange edges across
// separate outlines. A fixed view keeps its existing bindings.
struct ContourSweep {
    std::span<Contour> owners;
    std::vector<RimEdge>* exposed=nullptr;
    std::vector<std::size_t> joined;
    std::vector<Contour> fragments;
    std::vector<Point> returns;
    bool clearanceOnly=false;
};

// The obstacle is indivisible. The side is relative to this oriented
// arc, not a property of any cell inside the footprint.
struct RimObstacle {
    std::span<const Point> footprint;
    int side;
};

class ContourEditor {
public:
    ContourEditor(HeightField& ground,Contour& contour,const std::vector<bool>& protectedCells,
        CurveRegionValues* wet=nullptr,WalkConnectivity* walking=nullptr,CurveCrossings crossings={});

    CurveWaveSections ShapeRuns(const CurveWave& wave,std::uint32_t seed);
    int ShapeMacroGuide(std::uint32_t seed,const std::function<bool(const RimEdge&)>& styleWindow={},
        bool wholeGuide=false,const std::vector<bool>* faceLocks=nullptr);
    bool ConnectCut(std::span<CurveCut> cuts,std::size_t selected,std::span<const RimEdge> fixedArc,int stepLength);
    bool MakeRoom(RimObstacle obstacle,int reach,ContourSweep* sweep=nullptr);
    bool ShapeParallelLedge(std::uint32_t seed);
    void SmoothNarrowReturns();

private:
    bool ShiftLoop(RimObstacle obstacle,std::span<const Contour> neighbours);
    int LayerAt(Point at) const;
    bool CanChange(Point at,int layer,const std::vector<bool>* locks=nullptr) const;
    void VaryRepeatedBends(const CurveWave& wave,std::uint32_t seed);
    int RefineSimpleRuns(std::span<const RimEdge> guide,const CurveWave& wave,double areaBalance,int targetArea);
    // The two rims enclose the edit, completed at free ends by the map perimeter.
    bool Apply(std::span<const RimEdge> oldEdges,std::span<const RimEdge> newEdges,RimObstacle clearance={},
        bool keepsNativeRoom=false,std::span<const RimEdge> perimeter={});

    HeightField& ground_;
    Contour& contour_;
    const std::vector<bool>& protectedCells_;
    CurveRegionValues* wet_;
    const BoundaryProfile& rules_;
    WalkConnectivity* walking_;
    CurveCrossings crossings_;
    std::vector<RimEdge> contacts_;
    void TrackContacts(std::span<const RimEdge> edges);
};
}
