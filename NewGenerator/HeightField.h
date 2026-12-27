#pragma once

#include "../MapGenerator/MapLocalSize.h"

#include <array>
#include <compare>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <map>
#include <optional>
#include <span>
#include <set>
#include <string_view>
#include <utility>
#include <vector>

namespace NewGenerator
{
struct Point {
    int x, y;
    auto operator<=>(const Point&) const = default;
};

constexpr Point operator+(Point a, Point b) { return {a.x+b.x, a.y+b.y}; }
constexpr Point operator-(Point a, Point b) { return {a.x-b.x, a.y-b.y}; }
inline constexpr std::array<Point,4> Direction{{{0,-1},{1,0},{0,1},{-1,0}}};
// Keep the existing N,E,S,W keys. The next four keys are NE,SE,SW,NW.
// Opposite directions differ by bit 1 in either group.
constexpr int FacingFromOctant(int octant) { return octant/2+4*(octant%2); }
constexpr Point GridStep(int facing)
{
    return facing<4 ? Direction[facing] : Direction[facing-4]+Direction[(facing-3)%4];
}

// A winding number is undefined if a segment passes through the
// witness, including the case where the witness is a half-cell seam.
constexpr bool OnClosedSegment(Point a,Point b,Point witness)
{
    const auto u=a-witness,v=b-witness;
    return u.x*v.y==u.y*v.x && u.x*v.x+u.y*v.y<=0;
}

// Signed crossing of the positive horizontal ray. Coordinates may be
// grid points or doubled seam positions, provided all three use the same units.
constexpr int WindingStep(Point a,Point b,Point center)
{
    const auto u=a-center,v=b-center;
    const auto cross=u.x*v.y-u.y*v.x;
    if (u.y<=0 && v.y>0 && cross>0) return 1;
    if (u.y>0 && v.y<=0 && cross<0) return -1;
    return 0;
}

// Signed lengths on two grid legs a + first*u + second*v = b.
// A half-integral intersection cannot anchor a native cell.
inline std::optional<std::pair<int,int>> GridLegLengths(Point a,Point u,Point b,Point v)
{
    const auto cross=[](Point p,Point q) { return p.x*q.y-p.y*q.x; };
    const int det=cross(u,v), first=cross(b-a,v), second=cross(u,b-a);
    if (!det || first%det || second%det) return {};
    return std::pair{first/det,second/det};
}

// Width of a supported terrace or a clear lane beside its exposed edge.
inline constexpr int MinimumPlateauSection=6;
inline constexpr int MinimumMainPlateauArea=96;
inline constexpr int MinimumConnectedRegionArea=50;
std::uint32_t CoordinateHash(int x,int y,std::uint32_t salt);

struct Contour;
struct RegionGuide;
class ContourEditor;

// Action on planning geometry. k is always relative to the representative,
// never to its rounded neighbour. Cells, seam vertices and foundation corners
// have different origins even when the group preserves the integer lattice.
struct MapSymmetry {
    enum class Transform { None, MirrorXY, MirrorSum, MirrorX, MirrorY, Center, Rotate };
    Transform transform=Transform::None;
    int order=1,sum=0;
    Point center{};
    struct Front {
        Point inside,goal;
        int next,low,entrances;
        bool hill;
        std::size_t basin=0;
        // Number of distinct approaches in a circuit of this face.
        // Zero keeps one incidence for every outside front.
        int accessOrder=0;
        // A terminal hollow stays on its own shelf, outside the circuit.
        int terminalOf=-1;
        // The nearest planned parent of this boundary family.
        int enclosing=-1;
        int place=-1;
        // Optional surveyed landing district around goal. Long narrow
        // stems carry the wall but cannot host independent entrances.
        double approachRadius=0.;
    };
    std::vector<Front> fronts;
    int riverOrder=0; // open banks and their bridge groups
    // Equal tributaries exchange about the downstream axis. The dry
    // sectors can still rotate independently of that reflection.
    Point riverAxis{};
    bool Reverses(std::size_t waterRegion) const {
        return Reflection() || (waterRegion && riverAxis!=Point{});
    }
    std::pair<double,double> ProjectRim(double x,double y,std::size_t waterRegion,int step) const;
    Point RimImage(Point p,std::size_t waterRegion,int step) const;
    // A previously chosen crossing splits the incident rim into ordered
    // intervals. Addresses survive edits to ordinary edges before it.
    struct Approach {
        std::size_t contour;
        Point high;
        int outward;
        std::size_t next;
    };
    std::vector<Approach> approaches;
    // An open terrace ends at two fixed sockets and has no closed
    // interior witness. Its directed terminals survive ordinary edits.
    static constexpr int OpenCircuit=-2;
    static constexpr int FrameCircuit=-3;
    int frameOrder=0;
    std::set<std::pair<Point,Point>> circuitEnds;
    int circuitOrder=0;
    int AccessOrder(int front) const {
        if (front==OpenCircuit) return circuitOrder;
        if (front==FrameCircuit) return frameOrder;
        const int count=front<0 ? 0 : fronts.at(front).accessOrder;
        return count ? count : order;
    }
    std::vector<int> Fronts(std::span<const Contour> rims) const;
    void LinkThroughBanks(const std::map<int,const Contour*>& banks);
    bool Enabled() const { return order>1; }
    bool Exact() const { return 4%order==0; }
    bool Reflection() const { return Enabled() && transform!=Transform::Center && transform!=Transform::Rotate; }
    std::string_view Name() const;
    std::pair<double,double> Project(double x,double y,int k=1) const;
    Point Map(Point p,int k=1) const;
    Point Plot(Point p,int k=1) const;
    Point Foundation(Point p,int width,int height,int k=1) const;
    int Facing(int direction,int k=1) const;
    bool SameApproach(Point direction,Point peer,int k=1) const;
    std::vector<std::size_t> RimPeers(std::span<const Contour> rims) const;
    Contour Image(const Contour& ring,int k=1) const;
    std::vector<Contour> Images(std::span<const Contour> rings,int k=1) const;
    // Common inter-cliff terraces must keep a walk circuit around center.
    int descentLevels=0;
};

struct CurveRegionSource {
    int value;
    std::span<const Contour> rims;
};

// Derived intersection index. A query crosses the original rings and
// the successive differences of directed arcs. No cell owns a value.
class CurveRegionValues {
public:
    CurveRegionValues() = default;
    CurveRegionValues(int extent,std::span<const CurveRegionSource> regions,int background=0);
    bool empty() const { return !rows_; }
    std::size_t size() const { return static_cast<std::size_t>(extent_)*extent_; }
    int operator[](std::size_t index) const;

private:
    friend class ContourEditor;
    void Exchange(const Contour& rim,bool bank,const std::map<int,std::vector<int>>& crossings);
    struct RegionCrossings {
        int value;
        std::vector<int> x;
    };
    using Rows=std::vector<std::vector<RegionCrossings>>;
    struct ArcCrossings {
        int left,right;
        std::vector<int> x;
    };
    int extent_=0,background_=0;
    std::shared_ptr<const Rows> rows_;
    std::map<int,std::vector<ArcCrossings>> arcs_;
};

struct FixedSpace;
struct FixedFixture;
struct CurveRecord;
class FixturePlanes;

struct CurveId {
    enum Family { Boundary, Path };
    Family family;
    std::size_t index;
    auto operator<=>(const CurveId&) const = default;
};

// Identity is independent of coordinates and of the current contour index.
// An unsplit intersection is owned by the pair of original route ids.
struct FixtureId {
    enum Kind { Crossing, Support, Bridge, Junction, Ramp, PathNode, WaterBridge, IslandHead, ReturnGrade };
    Kind kind;
    std::size_t source, part=0;
    std::string_view Name() const;
    auto operator<=>(const FixtureId&) const = default;
};

// A map and its planning drafts see the complete list of declarations.
// A write detaches only the draft being edited. No process-wide state.
class FixtureObstacles;
struct SocketJoin;
struct SocketKey;
// The physical diamond, independent of the mutable curves and of LocalSize.
struct MapBounds {
    int width,height;
    std::pair<int,int> AxisRange(int lane) const;
    bool Contains(Point at) const;
    MapGenConnections::MapDiamond Diamond() const { return {width,height}; }
    bool PerimeterCell(Point at) const { return Diamond().PerimeterCell(at.x,at.y); }
};

class FixtureLayout {
public:
    FixtureLayout()=default;
    explicit FixtureLayout(MapBounds bounds);
    using Entries=std::map<FixtureId,FixedFixture>;
    using Curves=std::map<CurveId,CurveRecord>;
    // Geometry lives on the directed guides. These two indexes share
    // one transaction. No pointers into a resizable guide container.
    const Curves& Lines() const;
    const FixturePlanes& Strips() const;
    void Connect(Curves curves);
    void RequireContact(const SocketKey& socket,Point at);
    void SaveLinks(const std::filesystem::path& directory,std::string_view stage) const;
    const Entries& Items() const;
    const FixedSpace& All() const;
    const FixtureObstacles& Obstacles() const;
    bool Joined(const SocketJoin& contact) const;
    // While cutting the road graph, proposals on the uncut axes
    // are the objects being replaced, not extra existing bodies.
    const FixedSpace& Established() const;
    FixedSpace GroundSpace() const;
    void Set(FixtureId id,FixedSpace space);
    void Erase(FixtureId id);
    void Erase(FixtureId::Kind kind);
    void Save(const std::filesystem::path& file) const;
private:
    friend class TerrainGeneration;
    void CommitJoins(std::span<const SocketJoin> contacts);
    struct Data;
    const FixedSpace& Collect(bool includeSites) const;
    Data& Write();
    std::shared_ptr<Data> data_;
};

class MapDomain {
public:
    static constexpr int Outside = -1;
    MapDomain(int width, int height);
    FixtureLayout fixtures;
    MapSymmetry symmetry;
    void ProtectFootprints(FixtureId::Kind kind,std::vector<bool>& occupied) const;
    const FixtureLayout::Curves& Curves() const { return fixtures.Lines(); }
    MapBounds Bounds() const { return bounds_; }
    int Width() const { return bounds_.width; }
    int Height() const { return bounds_.height; }
    int Extent() const { return extent_; }
    // Inclusive X range for a fixed Y, equivalently Y for a fixed X.
    std::pair<int,int> AxisRange(int lane) const;
    bool Contains(Point at) const;
    MapGenConnections::LocalSizeRect LocalSize() const { return {3,5,Width()-6,Height()-11}; }
    int MainlandArea() const {
        const auto local=LocalSize();
        return std::max(400,(2*local.width-1)*local.height/28);
    }
    bool InsideLocalSize(Point at,int level,int slope=0) const;
    bool FitsInteriorShelf(Point at,int base,int top,int margin=MinimumPlateauSection) const;
    std::size_t Index(Point at) const;

private:
    MapBounds bounds_;
    int extent_;
};

// Destinations for choosing entrances. They neither constrain the
// actual route nor supply a terrain value to the paving stages.
struct TravelGoal { Point from,to; bool shortcut=false; };

class HeightField : public MapDomain {
public:
    using MapDomain::MapDomain;
    std::vector<TravelGoal> trips;
    std::vector<Point> residences; // potential home shelves, never fixed waypoints
    HeightField(int width,int height,int base) : MapDomain(width,height),baseLevel_(base) {}
    int BaseLevel() const { return baseLevel_; }
    int Level(Point at) const;
    bool HasFilledLevels() const { return !filledLevels_.empty(); }

private:
    friend class ContourEditor;
    friend std::vector<Contour> DescribeRegionLevels(const std::vector<RegionGuide>& regions,HeightField& view);
    friend HeightField ReadHeightField(const std::filesystem::path& path,std::vector<RegionGuide>& regions);
    friend struct FilledBoundarySurface;
    void UseRegionLevels(CurveRegionValues levels);
    void UseFilledLevels(std::vector<int> levels);
    int baseLevel_=0;
    std::vector<int> filledLevels_;
    CurveRegionValues regionLevels_;
};

// The high or dry side is on the right. A hole reverses the winding
// while preserving the side of the reference cell.
struct RimEdge {
    Point high;
    int outward;
    Point Low() const { return high + Direction[outward]; }
    bool InMap(const MapDomain& map) const { return map.Contains(high) && map.Contains(Low()); }
    Point Start() const;
    Point End() const;
    auto operator<=>(const RimEdge&) const = default;
};

struct CurveConnection;

struct Contour {
    Contour(int datum,bool loop,std::vector<RimEdge> course,std::size_t owner=0,int rise=-1)
        : low(datum),closed(loop),waterRegion(owner),heightStep(rise<0 ? (owner ? 0 : 4) : rise),edges_(std::move(course)) {}
    int low;
    bool closed;
    std::size_t waterRegion;
    int heightStep;
    const std::vector<RimEdge>& Edges() const { return edges_; }

private:
    friend class ContourEditor;
    friend class TerrainCurve;
    friend void BindCurveConnections(std::span<const Contour>,std::span<Contour>,std::span<CurveConnection>);
    std::vector<RimEdge> edges_;
};

void RejoinVisibleArcs(const MapDomain& domain,Contour& rim,std::span<const Contour> arcs,
    const std::set<RimEdge>& seams={});

struct RegionGuide {
    std::size_t parent;
    int heightDifference;
    std::vector<Contour> rims;
    std::size_t sourceCount=1;
    std::size_t source=0;
};

struct RegionSpan {
    int y, first, past;
};

bool SeparatedExits(const MapDomain& map,const Contour& rim,int minimum);
void VaryDiagonalRuns(std::span<RegionSpan> rows,std::uint32_t seed,const std::function<bool(Point)>& allowed={});
int RegionArea(const MapDomain& map,std::span<const RegionSpan> spans);
std::optional<Point> RoomCentre(std::span<const RegionSpan> rows,Point aim,int minimum);
struct PlateauLimits {
    int target,tolerance,spacing;
    bool largeMassif;
    int Capacity() const { return target+tolerance; }
};
PlateauLimits DryPlateauLimits(const MapDomain& map,int density,std::uint32_t seed,int waterArea);

std::vector<RegionSpan> UnionRegionSpans(std::vector<RegionSpan> spans);
bool Covers(std::span<const RegionSpan> spans,Point at);
bool Covers(std::span<const Contour> rims,Point at);
bool RegionSpansMeet(std::span<const RegionSpan> a,std::span<const RegionSpan> b);
std::vector<Contour> OutlineRegionSpans(std::span<const RegionSpan> spans,bool insideOnRight);

// Keep the original region ids stable across a sequence of unions.
// Compact only once, then rebind external owners through the returned map.
bool PreferPlateauMerge(Point center,std::uint32_t seed);
struct PlateauUnion {
    std::vector<RegionSpan> footprint;
    int added;
};
std::optional<PlateauUnion> MergePlateaus(const MapDomain& map,std::vector<RegionGuide>& regions,
    std::vector<std::size_t>& absorbed,std::span<const std::size_t> joins,
    std::vector<RegionSpan> footprint,int minimum,int budget,bool retainLongArcs=true);
inline std::size_t RegionRoot(std::span<const std::size_t> absorbed,std::size_t id)
{
    while (absorbed[id]) id=absorbed[id];
    return id;
}
void AbsorbRegionSource(std::vector<RegionGuide>& regions,std::vector<std::size_t>& absorbed,
    std::size_t base,std::size_t other);
std::vector<std::size_t> CompactRegions(std::vector<RegionGuide>& regions,std::span<const std::size_t> absorbed);

// The water on a shelf belongs to the underlying structural footprint
// but cannot supply dry land. A reach above two drops covers both tiers.
struct WaterCoverage {
    int area=0,base=0,second=0,third=0;
    void Add(int height,int cells) {
        area+=cells;
        if (height>=4) base+=cells;
        if (height>=8) second+=cells;
        if (height>=12) third+=cells;
    }
};

// Areas are cumulative. Each raised tier contributes its footprint
// even below the next tier. Keep the score in tenths of a cell.
struct ReliefCoverage {
    static constexpr bool UsesWeightedTarget(int density) { return density>=85; }
    int land=0,base=0,second=0,third=0;
    ReliefCoverage Dry(WaterCoverage wet) const {
        return {land,base-wet.base,second-wet.second,third-wet.third};
    }
    int Score() const { return 10*base+7*(second+third); }
    // At density 100 the weighted footprint must cover half the land.
    // Round the remaining first-tier budget up to a whole cell.
    int Deficit(int density) const {
        const auto missing=1LL*land*density-20LL*Score();
        return missing>0 ? int((missing+199)/200) : 0;
    }
};
ReliefCoverage MeasureRelief(const MapDomain& domain,std::span<const RegionGuide> regions,int waterArea);

struct ContactPlanner {
    using Spans=std::vector<RegionSpan>;
    struct Face { std::vector<Contour> rims; int next; };
    using Available=std::function<bool(Point)>;
    using Influence=std::function<double(Point)>;
    // A shared waterfront is one decision for the complete set of
    // related faces. The contact planner alone can amend water ownership.
    std::function<void(std::span<Face>,double,const Available&,const Influence&)> coast;
    std::function<bool(RimEdge)> shared;
    std::function<Spans()> envelope;
    Spans clearings;
    // A home may sit entirely on a high shelf. Bridge landings and
    // their intervening turns must stay at the planned bank level.
    Spans lowApproaches;
    // Sampled from the external banks of the current river union.
    // These are geometry references, never protected walking routes.
    std::vector<Point> riverBanks;
    bool coastalBelt=false;
    // A complete dry side supported by the surveyed sea, including
    // any inner water holes. No second cliff owns these same edges.
    bool raisedIsland=false;
    std::function<WaterCoverage()> waterCoverage;
    std::function<std::vector<RegionGuide>(const Spans&,const Spans&,int,const Available&)> intersect;
    explicit operator bool() const { return bool(intersect); }
    std::vector<RegionGuide> operator()(const Spans& region,const Spans& core={},int budget=0,
        const Available& open={}) const {
        return intersect(region,core,budget,open);
    }
};
struct FreeComposition;
std::vector<RegionGuide> PlanDryGuides(HeightField& boundary,int density,std::uint32_t seed,
    int waterArea=0,std::vector<RegionGuide> initial={},const ContactPlanner& contacts={},
    FreeComposition* composition=nullptr);
// Continuous preferences supplement ordinary relief noise. They never
// define a rim, a terrain value or a mandatory walk.
using LandformPreference=std::function<double(Point)>;
std::vector<RegionSpan> SelectAnchoredPlateau(const HeightField& domain,std::span<const RegionSpan> required,
    Point low,Point high,std::uint32_t seed,std::span<const Contour> parent={},int inset=6,int target=0,
    const std::function<bool(Point)>& allowed={},const LandformPreference& preference={},int maximum=0);
std::vector<Contour> PlanLandformRims(Point center,int width,int height,std::uint32_t seed,bool depression);
std::vector<Contour> PlanCentralRims(const MapDomain& map,int area,int margin,std::uint32_t seed,bool depression,
    std::span<const Point> arms={},const LandformPreference& bankDistance={});
std::vector<Contour> PlanLakeRims(Point center,int width,int height,std::uint32_t seed);
std::vector<Contour> PlanBroadLakeRims(const HeightField& boundary,Point center,int span,int area,int openSide,
    std::uint32_t seed,const std::function<bool(Point)>& allowed={},const LandformPreference& preference={});
std::vector<RegionSpan> RegionInterior(const std::vector<Contour>& rims,int extent);
// Intersect complete intervals with the map outline. The connected
// components keep diagonal contacts separate, in original sweep order.
std::vector<RegionSpan> MapInterior(const MapDomain& map,const std::vector<Contour>& rims);
std::vector<std::vector<RegionSpan>> RegionComponents(std::span<const RegionSpan> rows,
    std::span<const RimEdge> dividers={});
bool ConnectedInLocalSize(const MapDomain& map,const std::vector<Contour>& rims,int datum);
std::vector<Contour> MapRims(const MapDomain& map);
std::vector<Contour> ExpandRegionRims(const MapDomain& map,const std::vector<Contour>& rims,
    int reach,bool square=true);
std::vector<Contour> OrderRegionRims(std::vector<RimEdge> edges);
// Closed directed outlines, with holes wound opposite to their shell.
// Operands need not share an orientation. Only their edges participate.
enum class RimOperation { Join, Subtract, Intersect };
std::vector<Contour> CombineRegionRims(std::span<const Contour> a,std::span<const Contour> b,
    RimOperation operation,bool insideOnRight=true);
std::optional<std::vector<Contour>> TryOrderRegionRims(std::vector<RimEdge> edges);
std::vector<Contour> ClipContourToMap(const MapDomain& boundary,const Contour& rim,std::size_t waterRegion=0);
std::vector<Contour> OutlineCellRegion(std::span<const Point> geometry,bool insideOnRight);
std::vector<Contour> DescribeRegionLevels(const std::vector<RegionGuide>& regions,HeightField& view);
HeightField ReadHeightField(const std::filesystem::path& path,std::vector<RegionGuide>& regions);
}
