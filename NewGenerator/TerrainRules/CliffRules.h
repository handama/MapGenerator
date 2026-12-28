#pragma once

#include "../HeightField.h"
#include "../../MapGenerator/MapGenWoodBridges.h"
#include "../../MapGenerator/MapGenHillSurface.h"

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <optional>
#include <map>
#include <span>
#include <set>

namespace NewGenerator
{
inline constexpr int MaximumBoundaryDirectionLength=6;
inline constexpr int MaximumShoreOffsetRun=2;
inline constexpr int CliffPortApproach=3;
// Wet cells between the two end caps of a native waterfall.
inline constexpr int MinimumDropChannel=2,MaximumDropChannel=20;
// Outward rows measured from the high wing of the fixed ramp.
inline constexpr std::array RampWingWidths{5,5,3};
// Larger user strokes are constructed directly on the chosen rim.
inline constexpr int CachedStraightRampLanes=9;

enum class BoundaryFamily { Cliff, Shore, WaterCliff, Highway, Trail, Count };
enum class GuideFit { Natural, Follow };

struct PathMaterials {
    bool highway=false, trail=false;
};

struct PathProfile {
    BoundaryFamily family;
    const char* name;
    int lanes, directions;
    bool allowsRepeatedArt;
    GuideFit fit;
    int cellsPerBend=0;
};

struct CliffPort {
    static constexpr int Center=0; // centerline socket, no adjacent regions
    Point cell;
    int facing, side;
    auto operator<=>(const CliffPort&) const = default;
};

constexpr CliffPort Across(CliffPort port)
{
    return {port.cell+GridStep(port.facing),port.facing^2,port.side};
}

// A diagonal step can leave the physical diamond from a cell
// whose four cardinal neighbours are all still in the map.
inline bool ExitsMap(MapBounds bounds,CliffPort port)
{
    return bounds.Contains(port.cell) && !bounds.Contains(Across(port).cell);
}

inline CliffPort At(CliffPort port, Point origin)
{
    port.cell=port.cell+origin;
    return port;
}

template<class Visit>
void VisitCrossSection(Point center,Point step,int width,Visit visit)
{
    for (int lane=-width/2; lane<=width/2; ++lane)
        visit(center+Point{-lane*step.y,lane*step.x});
}

inline bool VisibleCrossSection(const MapDomain& domain,CliffPort port,int width)
{
    bool visible=false;
    VisitCrossSection(port.cell,GridStep(port.facing),width,[&](Point p) {
        visible=visible || domain.Contains(p);
    });
    return visible;
}

int CliffSide(int outward);
int CliffOutward(CliffPort port);

// Native interfaces sit halfway between two cells. Length is kept in
// half-cell units until checking the complete grid intervals of a run.
constexpr Point InterfacePoint(CliffPort port)
{
    return Point{2*port.cell.x,2*port.cell.y}+GridStep(port.facing);
}

// Exclusive projection limits. An unobstructed view has limit zero.
// Only a rock back can hide a landing at the second limit.
struct FrameCeiling {
    std::uint8_t visible=0,cliffBack=0;
    static void Lower(std::uint8_t& ceiling,int z) {
        if (!ceiling || ceiling>z) ceiling=static_cast<std::uint8_t>(z);
    }
};

struct CliffFrame {
    Point offset;
    std::uint8_t subTile, elevation, slope, terrain;
    std::uint8_t dryNeighborFaces=0;
    bool operator==(const CliffFrame&) const = default;
    bool CoversDrySide(int side) const { return dryNeighborFaces&(1u<<side); }
};

inline bool WetShoreFrame(const CliffFrame& frame) { return frame.terrain==9 || frame.terrain==10; }
inline bool IsWalkableBoundaryFrame(const CliffFrame& frame) { return frame.terrain==14 && !frame.slope; }

// Fixed images have native mouths, but never enter the ordinary adjacency index.
struct PathMouth {
    CliffPort seam;
    BoundaryFamily family;
    int elevation=0;
};

// One physical component of a fixed trail crossing. A rising component
// carries just one height step. A landing component may turn on a shelf.
struct TrailComponent {
    int tile;
    std::array<CliffPort,2> ports; // low to high, reversible for a flat shelf
    std::vector<CliffFrame> frames;
    int rise;
};

struct PathFixture {
    int tile;
    std::vector<PathMouth> ports;
    std::vector<CliffFrame> frames;
    std::optional<Point> center;
    bool exitsMap=false;
    // A composite grade has one owner and two public mouths, but the
    // frames within the fixed footprint can belong to different TMPs.
    std::map<Point,int> componentTiles{};
    int TileAt(Point offset) const { return componentTiles.empty() ? tile : componentTiles.at(offset); }
    bool IsSpan() const { return frames.empty() && center.has_value(); }
    bool IsGrade() const { return ports.size()==2 && ports.front().elevation!=ports.back().elevation; }
    bool IsStop() const { return ports.size()==1 && !IsSpan(); }
    Point Anchor() const {
        if (center) return *center;
        const auto first=ports.front().seam;
        const auto u=GridStep(first.facing);
        for (const auto& port : ports) {
            const auto other=port.seam;
            const auto lengths=GridLegLengths(first.cell,u,other.cell,GridStep(other.facing));
            if (lengths) return first.cell+Point{lengths->first*u.x,lengths->first*u.y};
        }
        return first.cell;
    }
    bool Connects(std::size_t a,std::size_t b) const {
        return a!=b && a<ports.size() && b<ports.size();
    }
};

struct NativeAnchorPreference {
    int spacing;
    unsigned samplePercent;
};

struct NativeCornerStyle {
    int pair=0, width=0;
    bool cap=false;
};

struct NativeBeachApron {
    std::span<const Point> minimum;
    std::span<const Point> extension;
};

struct CliffShape {
    std::array<CliffPort,2> ports;
    std::vector<CliffFrame> frames;
    std::vector<int> tileVariants;
    std::optional<NativeAnchorPreference> anchorPreference;
    bool lateralOffset=false;
    std::vector<Point> boundaryTrace;
    NativeCornerStyle corner;
    NativeBeachApron beach;
    BoundaryFamily family=BoundaryFamily::Cliff;
    bool DirectExit(MapBounds bounds,Point origin,CliffPort port) const {
        return ExitsMap(bounds,port) &&
            std::ranges::find(frames,port.cell-origin,&CliffFrame::offset)!=frames.end();
    }
    // Only an actual frame of the terminal image can reach the edge.
    // Its socket may point along the map or already be outside.
    std::optional<Point> EdgeContact(MapBounds bounds,Point origin,Point socket) const {
        std::optional<Point> hit;
        const auto distance=[&](Point p) { return std::abs(p.x-socket.x)+std::abs(p.y-socket.y); };
        for (const auto& frame : frames) {
            const auto p=origin+frame.offset;
            if (bounds.PerimeterCell(p) && (!hit || distance(p)<distance(*hit))) hit=p;
        }
        return hit;
    }
    // A continuing image must still carry both sockets.
    int portWidth=0;
    bool VisiblePorts(const MapDomain& domain,Point origin) const {
        if (!portWidth) return true;
        for (const auto& port : ports)
            if (!VisibleCrossSection(domain,At(port,origin),portWidth)) return false;
        return true;
    }
};

template<class Add>
void FollowNativeTrace(const CliffShape& shape,int entry,Point origin,Add add)
{
    for (std::size_t i=1; i+1<shape.boundaryTrace.size(); ++i) {
        const auto& sample=shape.boundaryTrace[entry ? shape.boundaryTrace.size()-1-i : i];
        add(Point{2*origin.x,2*origin.y}+sample);
    }
    add(InterfacePoint(At(shape.ports[entry^1],origin)));
}

inline unsigned FrontApron(const CliffShape& shape)
{
    unsigned sides=0;
    for (const auto port : shape.ports) if (port.side==1) sides|=1u<<CliffOutward(port);
    return sides;
}

int SideOfCliff(const CliffShape& shape,Point origin,Point cell);

struct CliffTurn {
    std::size_t shape;
    int entry;
};

struct RampFrame {
    Point offset;
    int tile;
    std::uint8_t subTile, elevation, slope;
    bool wing=false;
    std::uint8_t terrain=13;
    bool operator==(const RampFrame&) const = default;
};

// CellClass::Recalc_Attributes, in evaluation order. Each cell is
// evaluated at its own height, including treads and the first diagonal.
// A sample may be outside LocalSize and need not be a rock subcell.
inline constexpr Point BackProbe{2,2};
inline constexpr std::array<Point,6> BackProbes{{{0,-1},{-1,0},BackProbe,{1,1},{-1,1},{1,-1}}};
inline constexpr int CliffOcclusionRise=4;
inline constexpr bool CastsCliffShadow(int floor,int high)
{
    return floor!=MapDomain::Outside && high>=floor+CliffOcclusionRise;
}
struct RampShape {
    std::array<CliffPort,2> ports;
    std::vector<RampFrame> frames;
    Point upperLanding, lowerLanding;
    int LandingDistance() const {
        const auto d=upperLanding-lowerLanding;
        return std::abs(d.x)+std::abs(d.y);
    }
    int lanes=0;
    int turn=0;
    int stagger=0;
    int wave=0;
    std::vector<Point> reserve;
    std::vector<Point> walk;
    std::vector<Point> treadLine;
    // A drawn course has its own ordered footprint. The seam of a
    // complete circuit mates with itself and has no exposed cliff wings.
    enum class Course { Standard, Arc, Circuit } course=Course::Standard;
    bool Circuit() const { return course==Course::Circuit; }
    // A grade spanning several road strips keeps the two outside
    // shoulders. At internal partitions the adjacent tread is the mate.
    std::array<bool,2> joined{};
    // Flat ground required by exposed edges of the native tread, in local coordinates.
    std::vector<std::pair<Point,int>> treadClearance{};
    // PathEnd identifies a mouth by the address of its immutable strip.
    // Changing the surrounding shoulders must preserve that identity.
    std::shared_ptr<const PathFixture> passage;
};

struct RampWing {
    // All coordinates are relative to the external cliff port. The +2
    // center can be on the separate R6/R9 half of a split wing.
    std::vector<RampFrame> frames;
    Point center;
};

struct BridgeHeadShape {
    MapGenWoodBridges::Head native;
    bool paved;
    std::vector<RampFrame> frames;
    int Tile() const { return frames.front().tile; }
    // As on the ordinary rear cliff, the two exposed corners use the
    // same native art on land and water. There is no mirrored front row.
    bool NeutralBank() const { return native.dx<0 || native.dy<0; }
    bool WetBank() const { return native.slot!=MapGenWoodBridges::CanonicalSlot(native.slot); }
    bool FitsBank(bool wet) const { return NeutralBank() || WetBank()==wet; }
};

struct WaterBridgeShape {
    int tile;
    Point crossing, alongBank;
    std::array<std::array<CliffPort,2>,2> ports;
    std::vector<CliffFrame> frames;

    Point Offset(int lane,int depth) const {
        return {crossing.x*depth+alongBank.x*lane,crossing.y*depth+alongBank.y*lane};
    }
    int Depth(Point offset) const { return crossing.x*offset.x+crossing.y*offset.y; }
};

struct JunctionSocket {
    CliffPort port;
    BoundaryFamily family;
    int level;
};

struct JunctionShape {
    int direction, width, depth;
    std::vector<RampFrame> frames;
    std::vector<JunctionSocket> sockets;
    // Location of the three-way vertex within a transition footprint.
    Point vertex{};
    bool leading=false;
    // Pair of sockets joined by an uninterrupted native silhouette.
    std::optional<std::array<int,2>> traceSockets{};
    // Physical channel including both lip faces. The end caps stay on land.
    std::set<Point> channel{};
};

enum class Cover { Clear,Dark,Gravel,Beach,Pavement };
struct FloorStyle {
    int plain=-1,transition=-1;
    bool buildable=false; // plain and all reachable LAT masks
    bool Active() const { return plain>=0 && transition>=0; }
    int Tile(int mask) const { return mask ? transition+mask : plain; }
    bool Owns(int tile) const { return Active() && (tile==plain || (tile>=transition && tile<transition+16)); }
};

struct WaterImage {
    int tile;
    std::vector<CliffFrame> frames;
};

struct DetailImage {
    enum Kind { TrailMark, Reef };
    Kind kind;
    int slot,tile;
    Point size;
    std::vector<CliffFrame> frames;
};

// Attributes of a single native subcell, independent of the chosen placement.
struct NativeSurface {
    int terrain=-1, slope=0;
    // TMP terrain codes are not the LandType indices. The temperate
    // [Clear] (0,13), [Road] (11,12) and [Rough] (14) allow building.
    bool BuildableGround() const {
        return !slope && (terrain==0 || (terrain>=11 && terrain<=14));
    }
    bool Wheel() const {
        // Other traversable materials need not be buildable.
        return (terrain>=0 && terrain<=6) || (terrain>=11 && terrain<=14);
    }
};

struct CliffBackRules {
    enum class Overlay : std::uint8_t { Tile, OwnLand, Mineral };
    std::array<Overlay,256> overlays{};
    bool enabled=true; // standard rulesmd.ini, also used by art-only fixtures
    static CliffBackRules Load(const std::filesystem::path& path);
    static constexpr bool Susceptible(int terrain) {
        // Clear, Ice, Water and Beach. These are TMP TileType codes.
        return (terrain>=0 && terrain<=4) || terrain==9 || terrain==10 || terrain==13;
    }
    bool Converts(int terrain,std::uint8_t overlay=255) const {
        if (!enabled) return false;
        if (overlays[overlay]!=Overlay::Tile) return overlays[overlay]==Overlay::OwnLand;
        return Susceptible(terrain);
    }
};

template<class HeightAt>
std::optional<Point> CliffShadow(Point p,int floor,bool susceptible,const HeightAt& heightAt)
{
    if (!susceptible || floor==MapDomain::Outside) return {};
    for (const auto d : BackProbes)
        if (CastsCliffShadow(floor,heightAt(p+d))) return p+d;
    return {};
}

class CliffRules {
public:
    using RadarPixels=std::array<std::uint8_t,6>;
    RadarPixels Radar(int tile,int sub) const {
        const auto it=radar_.find({tile,sub});
        return it==radar_.end() ? RadarPixels{} : it->second;
    }
    NativeSurface Surface(int tile,int sub) const;
    static CliffRules Load(const std::filesystem::path& theaterIni,const std::filesystem::path& tiles,bool ramps,
        bool water=false,bool junctions=true,PathMaterials materials={});
    const CliffShape& Shape(std::size_t index) const { return shapes_.at(index); }
    std::size_t ShapeCount() const { return shapes_.size(); }
    const std::vector<std::size_t>& WindowAnchors(BoundaryFamily family) const { return windowAnchors_[static_cast<int>(family)]; }
    const std::vector<RampShape>& Ramps(int outward) const { return ramps_[outward]; }
    const RampShape* CompactTrailSeat(const RampShape& slope,int outward) const;
    const RampShape& PathRamp(BoundaryFamily family,int outward) const;
    std::span<const RampShape> PathRamps() const { return passages_; }
    const RampWing& Wing(CliffPort port) const { return wings_[PortIndex(port)]; }
    int TreadTile(int slope) const { return slope ? treadBase_+slope-1 : 0; }
    std::span<const PathFixture> PathFixtures() const { return fixtures_; }
    // Cross-section offsets common to every native mouth in this direction.
    // No template identity or candidate order is exposed.
    std::span<const Point> CrossSection(BoundaryFamily family,Point step) const {
        return crossSections_.at({family,step});
    }
    // Minimum distance from the intersection of two outgoing rays to
    // the seam cell on the first ray. This is a material dimension only.
    int TurnReach(BoundaryFamily family,Point first,Point second) const {
        const auto it=turnReach_.find({family,first,second});
        return it==turnReach_.end() ? 0 : it->second;
    }
    // Upper bound on the gap between consecutive visible frame
    // cells of a connected path, including diamond clipping. Missing
    // means the catalogue has no certified projection for this test.
    std::optional<int> ContactStep(BoundaryFamily family) const {
        return contactStep_[static_cast<int>(family)];
    }
    static const PathProfile& Highway();
    static const PathProfile& Trail();
    static const PathProfile* Material(BoundaryFamily family);
    const CliffShape* DecodeShape(int tile) const;
    // A single transverse row on ordinary relief. These do not enter
    // the flat curve index or imply a four-step cliff fixture.
    const CliffShape* DecodeGradeRow(int tile) const;
    int GradedTile(int flat,int slope) const;
    const PathFixture* DecodeFixture(int tile) const;
    bool BuildableRoad(int tile,int sub) const;
    const TrailComponent* DecodeTrailComponent(int tile) const;
    std::span<const DetailImage> Details() const { return details_; }
    const DetailImage* Detail(int tile) const {
        const auto found=std::ranges::find(details_,tile,&DetailImage::tile);
        return found==details_.end() ? nullptr : &*found;
    }
    const FloorStyle& Style(Cover material) const { return styles_[static_cast<int>(material)]; }
    Cover MaterialOf(int tile) const {
        for (int id=1;id<int(styles_.size());++id) if (styles_[id].Owns(tile)) return Cover(id);
        return Cover::Clear;
    }
    int WaterTile() const { return waterTile_; }
    std::span<const WaterImage> WaterImages(int width) const { return waterImages_.at(width-1); }
    int BeachTile() const { return beachTile_; }
    // A dry, flat non-clear tile which preserves access through final LAT.
    const CliffBackRules& CliffBacks() const { return backs_; }
    int BackAccessTile() const { return backAccessTile_; }
    bool IsWaterFrame(int tile,int sub) const { return waterFrames_.contains({tile,sub}); }
    bool MatchesLowFace(int tile,int sub,bool wet) const {
        return IsWaterFrame(tile,sub)==wet || neutralFrames_.contains({tile,sub});
    }
    bool IsFlatGround(int tile,int sub) const {
        if (!sub && (!tile || tile==beachTile_ || flatTransitions_.contains(tile))) return true;
        const auto* image=Detail(tile);
        return image && image->kind==DetailImage::TrailMark && Surface(tile,sub).Wheel();
    }
    const std::vector<JunctionShape>& Transitions() const { return transitions_; }
    // Player-placed low caps omit the high vertex used by a new
    // three-way junction. Keep their socket origins distinct.
    std::span<const JunctionShape> LowTransitions() const { return lowTransitions_; }
    std::span<const std::vector<RampFrame>> SupportImages() const { return supportImages_; }
    const std::vector<JunctionShape>& Waterfalls() const { return waterfalls_; }
    std::span<const RampFrame> BridgePier(bool alongX) const { return bridgePiers_[alongX]; }
    struct PierArt {
        std::span<const RampFrame> frames;
        int intactSide; // +/-1 for a terminal, zero for a submerged wreck
    };
    PierArt DamagedPier(bool alongX,int tile) const;
    std::span<const RampFrame> WreckPier(bool alongX,int variant) const { return wreckPiers_[alongX][variant]; }
    std::span<const BridgeHeadShape> BridgeHeads() const { return bridgeHeads_; }
    const std::vector<WaterBridgeShape>& WaterBridges() const { return waterBridges_; }

private:
    // Native connections may only be enumerated by the curve that owns the arc.
    friend class TerrainCurve;
    friend class TrailGradeSolver;
    const std::vector<CliffTurn>& Entering(CliffPort port,BoundaryFamily family) const { return entering_[static_cast<int>(family)][PortIndex(port)]; }
    const std::vector<CliffTurn>& Leaving(CliffPort port,BoundaryFamily family) const { return leaving_[static_cast<int>(family)][PortIndex(port)]; }
    static int PortIndex(CliffPort port) { return (port.side==CliffPort::Center ? 8 : 4*(port.side-1))+port.facing; }
    std::map<std::pair<int,int>,RadarPixels> radar_;
    std::array<FloorStyle,5> styles_{};
    std::vector<DetailImage> details_;
    std::vector<CliffShape> shapes_;
    std::map<int,CliffShape> gradeRows_;
    std::map<std::pair<int,int>,int> gradedTiles_;
    std::vector<PathFixture> fixtures_;
    std::vector<PathFixture> retainedRoads_;
    std::map<std::pair<BoundaryFamily,Point>,std::vector<Point>> crossSections_;
    std::map<std::tuple<BoundaryFamily,Point,Point>,int> turnReach_;
    static constexpr int Families=static_cast<int>(BoundaryFamily::Count);
    std::array<std::optional<int>,Families> contactStep_;
    std::array<std::vector<std::size_t>,Families> windowAnchors_;
    std::array<std::array<std::vector<CliffTurn>,16>,Families> entering_, leaving_;
    std::array<std::vector<RampShape>,4> ramps_;
    std::array<RampWing,8> wings_;
    std::vector<RampShape> passages_;
    std::vector<TrailComponent> trailComponents_;
    std::vector<WaterBridgeShape> waterBridges_;
    std::array<std::vector<RampFrame>,2> bridgePiers_;
    std::array<std::array<std::vector<RampFrame>,2>,2> wreckPiers_;
    std::vector<BridgeHeadShape> bridgeHeads_;
    std::vector<JunctionShape> waterfalls_,transitions_,lowTransitions_;
    std::vector<std::vector<RampFrame>> supportImages_;
    std::map<std::pair<int,int>,NativeSurface> surfaces_;
    std::set<int> flatTransitions_;
    std::array<std::vector<WaterImage>,2> waterImages_;
    std::set<std::pair<int,int>> waterFrames_,neutralFrames_;
    CliffBackRules backs_;
    int treadBase_=0, waterTile_=0, beachTile_=0, backAccessTile_=0;
};

namespace detail
{
template<class Catalog>
concept PublicNativePortIndex = requires(const Catalog& catalog,CliffPort port,BoundaryFamily family) {
    catalog.Entering(port,family);
} || requires(const Catalog& catalog,CliffPort port,BoundaryFamily family) {
    catalog.Leaving(port,family);
};
}

static_assert(!detail::PublicNativePortIndex<CliffRules>,"Native port search belongs to TerrainCurve");
}
