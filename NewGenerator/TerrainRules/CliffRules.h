#pragma once

#include "../HeightField.h"

#include <cstdint>
#include <optional>
#include <span>

namespace NewGenerator
{
inline constexpr int MaximumBoundaryDirectionLength=6;
inline constexpr int MaximumShoreOffsetRun=2;
inline constexpr int MinimumRampSpacing=10;
inline constexpr int CliffPortApproach=3;

enum class BoundaryFamily { Cliff, Shore, WaterCliff, Count };

struct CliffPort {
    Point cell;
    int facing, side;
    auto operator<=>(const CliffPort&) const = default;
};

inline CliffPort Across(CliffPort port)
{
    return {port.cell+Direction[port.facing],port.facing^2,port.side};
}

inline CliffPort At(CliffPort port, Point origin)
{
    port.cell=port.cell+origin;
    return port;
}

int CliffSide(int outward);
int CliffOutward(CliffPort port);

// Native interfaces sit halfway between two cells. Length is kept in
// half-cell units until checking the complete grid intervals of a run.
inline Point InterfacePoint(CliffPort port)
{
    return Point{2*port.cell.x,2*port.cell.y}+Direction[port.facing];
}

struct CliffFrame {
    Point offset;
    std::uint8_t subTile, elevation, slope, terrain;
    std::uint8_t dryNeighborFaces=0;
    bool operator==(const CliffFrame&) const = default;
    bool CoversDrySide(int side) const { return dryNeighborFaces&(1u<<side); }
};

inline bool WetShoreFrame(const CliffFrame& frame) { return frame.terrain==9 || frame.terrain==10; }
inline bool IsWalkableBoundaryFrame(const CliffFrame& frame) { return frame.terrain==14 && !frame.slope; }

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
};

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

struct RampShape {
    std::array<CliffPort,2> ports;
    std::vector<RampFrame> frames;
    Point upperLanding, lowerLanding;
    int lanes=0;
    int turn=0;
    int stagger=0;
    int wave=0;
    std::vector<Point> reserve;
    std::vector<Point> walk;
    std::vector<Point> treadLine;
    // Flat ground required by exposed edges of the native tread, in local coordinates.
    std::vector<std::pair<Point,int>> treadClearance{};
};

struct RampWing {
    // All coordinates are relative to the external cliff port. The +2
    // center can be on the separate R6/R9 half of a split wing.
    std::vector<RampFrame> frames;
    Point center;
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
};

class CliffRules {
public:
    static CliffRules Load(const std::filesystem::path& theaterIni,const std::filesystem::path& tiles,bool ramps,
        bool water=false,bool junctions=true);
    const CliffShape& Shape(std::size_t index) const { return shapes_.at(index); }
    const std::vector<std::size_t>& WindowAnchors(BoundaryFamily family) const { return windowAnchors_[static_cast<int>(family)]; }
    const std::vector<RampShape>& Ramps(int outward) const { return ramps_[outward]; }
    const RampWing& Wing(CliffPort port) const { return wings_[PortIndex(port)]; }
    int TreadTile(int slope) const { return slope ? treadBase_+slope-1 : 0; }
    int WaterTile() const { return waterTile_; }
    int BeachTile() const { return beachTile_; }
    const std::vector<JunctionShape>& Transitions() const { return transitions_; }
    const std::vector<JunctionShape>& Waterfalls() const { return waterfalls_; }
    const std::vector<WaterBridgeShape>& WaterBridges() const { return waterBridges_; }

private:
    // Native connections may only be enumerated by the curve that owns the arc.
    friend class TerrainCurve;
    const std::vector<CliffTurn>& Entering(CliffPort port,BoundaryFamily family) const { return entering_[static_cast<int>(family)][PortIndex(port)]; }
    const std::vector<CliffTurn>& Leaving(CliffPort port,BoundaryFamily family) const { return leaving_[static_cast<int>(family)][PortIndex(port)]; }
    static int PortIndex(CliffPort port) { return 4*(port.side-1)+port.facing; }
    std::vector<CliffShape> shapes_;
    static constexpr int Families=static_cast<int>(BoundaryFamily::Count);
    std::array<std::vector<std::size_t>,Families> windowAnchors_;
    std::array<std::array<std::vector<CliffTurn>,8>,Families> entering_, leaving_;
    std::array<std::vector<RampShape>,4> ramps_;
    std::array<RampWing,8> wings_;
    std::vector<WaterBridgeShape> waterBridges_;
    std::vector<JunctionShape> waterfalls_,transitions_;
    int treadBase_=0, waterTile_=0, beachTile_=0;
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
