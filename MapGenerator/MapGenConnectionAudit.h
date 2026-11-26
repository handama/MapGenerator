#pragma once

#include "MapGenConnections.h"
#include "MapGenHighwayGeometry.h"
#include "MapGenRoadConnections.h"
#include <algorithm>
#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

namespace MapGenWoodBridges { struct Head; }

// No editor or generator state: the same snapshot is used by the generator,
// the command-line checker and transaction preflight. Coordinates are map X/Y.
namespace MapGenConnections
{
    enum class Kind { Ground, Cliff, Shore, Ramp, Waterfall, Water, HighBridge, WoodBridge = HighBridge, WaterCliff, WaterBridge };
    enum class Domain { Cliff, Shore, WaterfallBody };
    struct Port { int x=0,y=0,dir=0,side=1,datum=0; Domain domain=Domain::Cliff; bool highway=false; };
    struct Frame { int x=0,y=0,sub=0,z=0,ramp=0,terrain=0; };
    struct Shape {
        int tile=0,slot=0,family=-1,width=0,height=0;
        Kind kind=Kind::Ground;
        std::vector<Frame> frames;
        std::vector<Port> ports;
        bool pavedBridge=false;
        bool straightPavement=false;
    };
    struct Cell {
        int tile=0,sub=0,level=0,ramp=0;
        bool locked=false,sand=false,waterfallPlane=false;
        int overlay=-1,overlayData=0;
        bool builtIsland=false;
        // Set only when the sea lane is the sole reservation. An elevated
        // deck may overfly the cell while preserving its water surface.
        bool reservedSeaLane=false;
        // A reserved wheel route can continue under a raised deck. Its
        // ground still cannot be replaced by head, ramp or shoulder art.
        bool reservedLandRoute=false;
    };
    using XY=std::pair<int,int>;

    // Trial snapshots change cell values much more often than coordinates.
    // Keep the original X/Y iteration order, copy cells as one contiguous
    // block and share the coordinate index until the set of cells changes.
    // Sparse and hand-authored snapshots can still use binary lookup.
    class TerrainCells {
    public:
        using Entry = std::pair<XY, Cell>;
        using Entries = std::vector<Entry>;
        using iterator = Entries::iterator;
        using const_iterator = Entries::const_iterator;

        iterator begin() { return entries_.begin(); }
        iterator end() { return entries_.end(); }
        const_iterator begin() const { return entries_.begin(); }
        const_iterator end() const { return entries_.end(); }
        auto rbegin() const { return entries_.rbegin(); }
        size_t size() const { return entries_.size(); }
        bool empty() const { return entries_.empty(); }

        iterator find(XY at) { return begin() + FindIndex(at); }
        const_iterator find(XY at) const { return begin() + FindIndex(at); }
        size_t count(XY at) const { return FindIndex(at) != size(); }
        const_iterator lower_bound(XY at) const {
            return std::lower_bound(begin(), end(), at, [](const Entry& cell, XY key) { return cell.first < key; });
        }
        Cell& at(XY key) { return entries_.at(FindIndex(key)).second; }
        const Cell& at(XY key) const { return entries_.at(FindIndex(key)).second; }
        Cell& operator[](XY key) {
            const auto existing = find(key);
            return existing == end() ? emplace(key, {}).first->second : existing->second;
        }

        // Bulk capture and crops supply unique coordinates. A fixture that
        // edits coordinates may use the ordinary insertion interface.
        void Assign(Entries entries);
        void clear() { entries_.clear(); index_.reset(); }
        std::pair<iterator, bool> emplace(XY key, Cell cell) {
            const auto offset = lower_bound(key) - begin();
            const auto position = begin() + offset;
            if (position != end() && position->first == key) return {position, false};
            index_.reset();
            return {entries_.insert(position, {key, cell}), true};
        }
        std::pair<iterator, bool> insert(const Entry& entry) { return emplace(entry.first, entry.second); }
        size_t erase(XY at) {
            const auto item = find(at);
            if (item == end()) return 0;
            entries_.erase(item);
            index_.reset();
            return 1;
        }
        template<typename Predicate>
        void EraseIf(Predicate remove) {
            const auto last = std::remove_if(begin(), end(), remove);
            if (last == end()) return;
            entries_.erase(last, end());
            BuildIndex();
        }

    private:
        struct CoordinateIndex {
            int left = 0, top = 0;
            unsigned width = 0, height = 0;
            std::vector<int> slots;
        };

        size_t FindIndex(XY at) const {
            if (index_) {
                // Unsigned offsets also reject coordinates below the bounds.
                const unsigned x = static_cast<unsigned>(at.first) - index_->left;
                const unsigned y = static_cast<unsigned>(at.second) - index_->top;
                if (x >= index_->width || y >= index_->height) return size();
                const int found = index_->slots[x + index_->width * y];
                return found < 0 ? size() : static_cast<size_t>(found);
            }
            const auto item = lower_bound(at);
            return item != end() && item->first == at ? static_cast<size_t>(item - begin()) : size();
        }
        void BuildIndex();

        Entries entries_;
        std::shared_ptr<const CoordinateIndex> index_;
    };

    // Drafts and crops share theatre art. The uncommon write path is used
    // when loading a catalogue or changing art in a fixture.
    class ShapeCatalogue {
        using Shapes = std::map<int, Shape>;
    public:
        using const_iterator = Shapes::const_iterator;
        auto begin() const { return Read().begin(); }
        auto end() const { return Read().end(); }
        auto rbegin() const { return Read().rbegin(); }
        auto find(int tile) const { return Read().find(tile); }
        auto count(int tile) const { return Read().count(tile); }
        bool contains(int tile) const { return count(tile) != 0; }
        auto size() const { return Read().size(); }
        bool empty() const { return Read().empty(); }
        const Shape& at(int tile) const { return Read().at(tile); }
        Shape& operator[](int tile) { return Write()[tile]; }
        void clear() { shapes_.reset(); }
        void emplace(int tile, const Shape& shape) { Write().emplace(tile, shape); }
    private:
        const Shapes& Read() const {
            static const Shapes empty;
            return shapes_ ? *shapes_ : empty;
        }
        Shapes& Write() {
            if (!shapes_) shapes_ = std::make_shared<Shapes>();
            else if (shapes_.use_count() != 1) shapes_ = std::make_shared<Shapes>(*shapes_);
            return *shapes_;
        }
        std::shared_ptr<Shapes> shapes_;
    };

    using SurfaceRamps=std::map<std::pair<int,int>,int>;
    using SurfaceTerrains=std::map<std::pair<int,int>,int>;
    struct Snapshot {
        TerrainCells cells;
        ShapeCatalogue shapes;
        // Ordinary ground vertices with eight-way image ports.
        ShapeCatalogue roadShapes;
        std::shared_ptr<const SurfaceRamps> surfaceRamps;
        std::shared_ptr<const SurfaceTerrains> surfaceTerrains;
        std::vector<std::vector<XY>> foundations;
        std::vector<XY> bridgeRepairHuts;
        std::shared_ptr<const std::set<XY>> terrainObjects;
        std::vector<uint8_t> wheelBlockedOverlays;
        // The default is the temperate fixture rules; live captures use their loaded INI.
        unsigned wheelLandMask = 0xFA3;
        int beachTile=0,baseLevel=0;
        // The physical map diamond, retained when checking a cropped draft.
        int mapWidth = 0, mapHeight = 0;
    };
    int WaterFillTile(const Snapshot& scene);
    bool IsWetSurface(const Snapshot& scene, const Cell& cell);
    // Component labels align with the cells' iteration order. Zero is dry.
    std::vector<int> LabelWaterSurface(const Snapshot& scene, int datum);
    bool IsDryIslandCell(const Snapshot& scene, const Cell& cell);
    struct IslandCoast {
        int dryCells = 0;
        int edges = 0;
        int cliffEdges = 0;

        bool FitsRaisedCoast(int minimumLand) const { return cliffEdges * 2 > edges && dryCells >= minimumLand; }
    };
    IslandCoast MeasureIslandCoast(const Snapshot& scene, XY crest);
    Snapshot Crop(const Snapshot& scene, int left, int top, int right, int bottom);
    struct Placement { int x=0,y=0,tile=0,datum=0; bool complete=true; };
    struct CliffRampParts {
        std::vector<Placement> flanks;
        int treadTile = -1;
        std::vector<Frame> tread;
    };
    CliffRampParts NativeCliffRamp(int flankBase, int treadBase, int slope, int lanes);
    enum class CliffTurn { SouthWest, NorthWest, NorthEast };
    struct CornerRampParts {
        std::vector<Placement> flanks;
        std::vector<Frame> tread;
    };
    CornerRampParts NativeCornerRamp(int flankBase, CliffTurn turn, XY elbow, int width, int depth);
    // The ground collar of occupied native shore subframes at their own level.
    // Covered filler in a fitted raised island keeps its native clear tile.
    // Roads are returned so relief preserves their grade. The road audit
    // already permits them here only at actual bridge landings.
    enum class ShoreApronUse { Paint, PreserveGrade };
    std::map<XY, int> ShoreBeachCells(const Snapshot& scene, const std::vector<Placement>* pieces = nullptr,
                                   std::map<XY, int>* rampObstructions = nullptr,
                                   ShoreApronUse use = ShoreApronUse::Paint);
    // Clockwise from north. The shore can meet a slope above its base level.
    std::pair<int, int> RampEdgeLevels(int level, int ramp, int direction);
    bool HasUnpaintedHeightEdge(const Snapshot& scene, XY at);

    constexpr int BridgeViewDistance = 7;

    // Terrain height at (x+n,y+n) covers the target once it reaches level+2n.
    // HeightAt returns -1 for cells outside the map or the audited window.
    template<typename HeightAt>
    bool BridgeViewBlocked(XY at, int level, const HeightAt& heightAt, XY* obstruction = nullptr)
    {
        for (int n = 1; n <= BridgeViewDistance; ++n) {
            const XY next{at.first + n, at.second + n};
            if (heightAt(next) < level + 2 * n) continue;
            if (obstruction) *obstruction = next;
            return true;
        }
        return false;
    }

    bool BridgeViewBlocked(const Snapshot& scene, XY at, int level, XY* obstruction = nullptr);
    std::map<XY, int> BridgeViewHeightLimits(const Snapshot& scene);

    // Cells that need an apron between an ordinary cliff and a shore, keyed
    // by the plane of the relevant face. The planner and the audit use the
    // same footprint, including the lower plane in front of a visible face.
    template<typename Visit>
    void ForEachDryCliffApronCell(const Shape& shape, const Placement& piece, Visit visit)
    {
        if (!piece.complete || shape.kind != Kind::Cliff) return;
        constexpr int dx[]{0, 1, 0, -1}, dy[]{-1, 0, 1, 0};
        int front = 0;
        for (const auto& port : shape.ports)
            if (port.domain == Domain::Cliff && port.side == 1)
                front |= 1 << (port.dir % 2 ? 2 : 1);
        for (const auto& frame : shape.frames)
            for (int dir = 0; dir < 4; ++dir)
            {
                const XY at{piece.x + frame.x + dx[dir], piece.y + frame.y + dy[dir]};
                visit(at, piece.datum + frame.z);
                if (frame.z != 0 && (front & (1 << dir))) visit(at, piece.datum);
            }
    }
    // The dry subframe of a native shore cannot border bare water at its
    // own level. Both the shore planner and the checker use these neighbors.
    template<typename Visit>
    void ForEachDryShoreNeighbor(const Shape& shape, const Placement& piece, Visit visit)
    {
        if (!piece.complete || shape.kind != Kind::Shore) return;
        constexpr int dx[]{0,1,0,-1}, dy[]{-1,0,1,0};
        for (const auto& frame : shape.frames) if (frame.terrain == 14)
            for (int dir = 0; dir < 4; ++dir)
                visit(XY{piece.x + frame.x + dx[dir], piece.y + frame.y + dy[dir]}, piece.datum + frame.z);
    }
    std::vector<MapGenRoads::BridgeLanding> RoadBridgeLandings(const Snapshot& scene);
    struct BridgeRepairEnd {
        XY center;
        int level, outward;
        XY At(int row, int lane) const;
    };
    BridgeRepairEnd LowBridgeRepairEnd(XY center, int level, int overlay);
    BridgeRepairEnd WoodBridgeRepairEnd(const Placement& head, const MapGenWoodBridges::Head& facing);
    std::vector<BridgeRepairEnd> BridgeRepairEnds(const Snapshot& scene);
    std::vector<std::array<BridgeRepairEnd, 2>> BridgeRepairSpans(const Snapshot& scene);
    std::array<XY, 12> BridgeRepairHutSites(const BridgeRepairEnd& end);
    std::set<XY> BridgeRepairObstacles(const Snapshot& scene);
    bool BridgeRepairHutGround(const Snapshot& scene, XY at);
    // Return each reachable site's route back to one of the three last deck cells.
    std::vector<std::vector<XY>> BridgeRepairHutPaths(const Snapshot& scene, const BridgeRepairEnd& end,
        const std::vector<XY>& sites, const std::set<XY>& occupied);
    std::vector<XY> BridgeRepairHutPath(const Snapshot& scene, const BridgeRepairEnd& end,
        XY site, const std::set<XY>& occupied);
    struct Audit;
    void AuditBridgeRepairHuts(const Snapshot& scene, Audit& audit);
    struct Issue {
        std::string code;
        int x=0,y=0,tile=-1,otherTile=-1,expected=0,actual=0,piece=-1;
        bool hard=true;
    };
    struct Audit {
        std::vector<Placement> pieces;
        std::vector<Issue> issues;
        int ports=0,borderPorts=0,matchedPorts=0;
        int HardErrors() const;
        int Count(const char* code) const;
        std::string Json() const;
    };
    struct HighwayDivision {
        int smaller = 0, larger = 0, bends = 0;
        std::vector<XY> centerline;
        int cliffRise = 0;
        bool Balanced() const {
            return smaller > 0 && 10LL * smaller >= 3LL * (smaller + larger);
        }
    };
    // Count the two physical map areas separated by a continuous centerline.
    // Water belongs to the area on its side, including water beneath bridges.
    HighwayDivision MeasureHighwayDivision(const Snapshot& scene, const std::vector<XY>& centerline, int bends);
    HighwayDivision FindBalancedHighway(const Snapshot& scene, bool requireCliff = false);
    std::vector<MapGenHighways::HighwayRun> HighwayCenterlineRuns(const Snapshot& scene);
    Issue HighwaySpacingIssue(const Snapshot& scene);
    struct CliffStyleRun {
        XY at;
        double length, limit;
        bool repeatedGeometry;
        bool repeatedCorners = false;
        bool repeatedPattern = false;
        double directionPenalty = 0;
    };
    // Trace complete native port chains, including wet/dry transitions and
    // shared backs. Direction, consecutive geometry and repeating motifs
    // are measured independently of the texture variants.
    std::vector<CliffStyleRun> CliffStyleRuns(const Snapshot& scene, const Audit& audit);
    void AuditCliffStyle(const Snapshot& scene, Audit& audit);
    struct ShoreStyleRun {
        XY at;
        double length, limit;
        bool repeatedGeometry, repeatedCorners = false, repeatedDirection = false;
        double directionPenalty = 0;
    };
    std::vector<ShoreStyleRun> ShoreStyleRuns(const Snapshot& scene, const Audit& audit);
    void AuditShoreStyle(const Snapshot& scene, Audit& audit);
    std::vector<std::vector<Placement>> ClosedNativeShoreRings(const Snapshot& scene, const Audit& audit);
    enum class RepairScope { All, Cliffs, Shores };
    struct RepairResult {
        Audit before,after;
        int accepted=0,rejected=0,candidates=0;
        bool budgetExhausted=false;
    };
    // End caps each expose one cliff port and two shore ports at different
    // datums. Body ports enforce 1 + optional/repeated 2/3 + 4 assembly.
    std::vector<Port> PortsFor(Kind kind,int slot,int family=-1);
    // Back faces and filler corners are shared. Visible wet/dry faces need
    // a native transition; a water face cannot meet an ordinary earth ramp.
    int CliffMaterial(const Shape& shape,const Port& port);
    bool CompatibleCliffPorts(const Shape& a,const Port& pa,const Shape& b,const Port& pb);
    bool CompatibleShorePorts(const Shape& a, const Port& pa, const Shape& b, const Port& pb);
    // A lower shore can terminate against specific high frames of a back wall.
    bool ShoreCanEndAtBack(const Shape& shape, const Placement& wall, const Port& shore);
    Audit Check(const Snapshot& scene);
    bool RefitIslandRampShore(Snapshot& scene, const Audit& before, unsigned seed);
    std::vector<Placement> IslandShelfBend(const Snapshot& scene, int shoreBase, int straightSlot,
        Port first, int length, int offset);
    // A small flat remnant below native back faces belongs to their low plane.
    // Returns -1 for an open/ambiguous component; optionally returns its cells.
    int EnclosedCliffGroundPlane(const Snapshot& scene,XY at,std::vector<XY>* enclosed=nullptr);
    // Bare flat ground enclosed by water/wet shore frames has no dry island coast.
    // Bounded conservative search leaves shores, ramps, cliffs and edges alone.
    struct WaterGroundResidue { int waterLevel; std::vector<XY> cells; };
    std::vector<WaterGroundResidue> UnsupportedWaterGround(const Snapshot& scene, bool clippedOnly = false);
    int ClearUnsupportedWaterGround(Snapshot& scene,const Audit* known=nullptr);
    int FillUnbankedWaterPockets(Snapshot& scene, const Audit& known);
    std::vector<std::vector<Placement>> UnsupportedShoreIslands(const Snapshot& scene,const Audit& audit);
    int FillUnsupportedShoreIslands(Snapshot& scene,const Audit* known=nullptr);
    // Complete pond rings stranded in the sea, or a land-facing shore branch
    // trapped between back cliffs. Keep legal islands and real ponds intact.
    struct ShoreArtifact {std::vector<Placement> pieces;std::vector<XY> ground;bool water=false;};
    std::vector<ShoreArtifact> MisplacedShoreComponents(const Snapshot& scene,const Audit& audit);
    int RepairMisplacedShoreComponents(Snapshot& scene,const Audit* known=nullptr);
    // Stage land behind fully dry shore frames; preserve reef images and locks.
    int FillShoreLandSides(Snapshot& scene,const Audit* known=nullptr);
    // Restore isolated sand on the wet side; never erase a shore or reef TMP.
    int ClearShoreWaterSides(Snapshot& scene,const Audit* known=nullptr);
    // Every changed structural image must be complete and have no hard issue.
    // A reduction in the total error count does not waive a broken new join.
    bool CloseDryCliffSeam(Snapshot& scene, Audit& audit, int datum, bool allowMapExit = false);
    bool ClosesChangedImages(const Snapshot& before,const Snapshot& after,const Audit& audit);
    bool PreservesHardConstraints(const Snapshot& before,const Snapshot& after,const Audit& prior,const Audit& next);
    // Both snapshots include the surrounding map. Original cells outside the
    // selection are locked in both, so ports can be checked across the seam.
    bool ValidateSelectionTerrain(const Snapshot& before, const Snapshot& after, Issue& failure);
    bool OnlyAddsLand(const Snapshot& before,const Snapshot& after);
    // Flat terrain at the same datum as open water needs a native shore,
    // except where the back of a cliff already covers the ground.
    bool TouchesOrdinaryWater(const Snapshot& scene, XY at, int level);
    bool ExposedGroundTouchesWater(const Snapshot& scene, XY at, const Cell& ground);
    inline bool RoadNeedsShoreSetback(int roadLevel, int shoreLevel, bool paved)
    {
        return !paved || roadLevel < shoreLevel + 4;
    }
    bool PreservesShoreCoverage(const Snapshot& before, const Snapshot& after, const std::set<XY>& edited);
    void AuditShoreCoverage(const Snapshot& scene, Audit& audit);
    bool OutsideMap(const Snapshot& scene, XY at);
    bool PavedBridgeLeavesMap(const Snapshot& scene, XY end, bool alongX, int outward, int datum);
    bool StageElevatedDeck(Snapshot& trial, XY first, bool alongX, int length, int datum, bool paved,
                           bool openFirst = false, bool openLast = false);
    int RepairUnbankedMapEdge(Snapshot& scene);
    // Generation and state replays carry the water-cliff island footprint.
    constexpr uint8_t WaterCliffIslandMark = 16;
    constexpr bool IsBuiltIslandMark(int decoration) {
        return (decoration & WaterCliffIslandMark) || (decoration & 3) == 3;
    }
    void AuditIslandShoreCell(const Snapshot& scene, XY at, const Cell& ground, Audit& audit);
    // Native rock frames cover flat clear ground one or two diagonal cells behind.
    bool IsCliffBackCovered(const Snapshot& scene,XY at);
    // Parents in the land component rooted at an anchor, including the origin
    // itself. Every edge has two matching surface vertices.
    std::map<XY, XY> LandRouteParents(const Snapshot& scene, XY origin,
                                     const std::set<XY>& occupied = {});
    // Project bridge overlays into flat travel surfaces. The terrain below
    // the deck keeps its original material and height.
    std::map<XY, Cell> OverlayBridgeTravelSurfaces(const Snapshot& scene);
    // Shortest travel in cells between two landings. Returns -1 when no
    // route exists within maxSteps and -2 for missing walkable landings.
    // A negative limit searches the whole reachable area.
    int LandTravelDistance(const Snapshot& scene, const std::vector<XY>& from,
                           const std::vector<XY>& to, const std::set<XY>& occupied, int maxSteps = -1,
                           const std::map<XY, Cell>& bridgeDecks = {});
    // The terrain beneath an elevated bridge and the deck above it are
    // separate wheel surfaces. Keep both when measuring island connections.
    class WheelNetwork {
    public:
        explicit WheelNetwork(const Snapshot& scene, const std::set<XY>& occupied = {}, bool keepTravelEdges = false);
        int Component(XY at) const;

        struct RouteTree {
            std::vector<int> distance;
            std::vector<int> parent;
        };
        RouteTree RoutesFrom(XY origin) const;
        int DistanceAt(const RouteTree& routes, XY at) const;
        void ReserveRoute(const RouteTree& routes, XY target, std::set<XY>& reserved) const;
    private:
        std::map<XY, int> components_;
        std::map<XY, int> nodesAt_;
        std::vector<XY> nodePositions_;
        std::vector<std::vector<int>> neighbors_;
    };
    // A bank must stand on its own. The area survey uses the terrain under
    // bridge overlays and excludes the native heads and shallow crossings.
    class BridgeBankAreas {
    public:
        static constexpr int Minimum = 100;
        explicit BridgeBankAreas(const Snapshot& scene, const std::function<bool(XY)>& usable = {});
        int Component(XY at) const;
        size_t ComponentCount() const { return sizes_.size(); }
        int Area(XY at) const;
        bool Supports(XY at) const { return Area(at) >= Minimum; }
        bool SupportsWoodBridge(XY at) const;
    private:
        std::map<XY, int> components_;
        std::vector<bool> builtIslands_;
        std::vector<int> sizes_;
    };
    bool PreservesLandAccess(const Snapshot& before,const Snapshot& after);
    // A patch may use every walkable cell on its edge as an exit. Failure
    // even with those exits means a previously reachable upper cell is lost.
    struct LandAccessWindow {
        int left, top, right, bottom;
        bool Contains(XY at) const;
        bool Edge(XY at) const;
    };
    std::set<XY> ReachableUpperGround(const Snapshot& scene);
    bool PreservesLocalLandAccess(const Snapshot& before, const Snapshot& after,
                                  const std::set<XY>& reachableUpperGround, LandAccessWindow window);
    // A placement preflight rejects all effective-cell collisions. Only cells
    // owned by explicitly removed complete pieces may be reused.
    bool StageReplacement(const Snapshot& scene,const std::vector<Placement>& removed,
                          const std::vector<Placement>& added,Snapshot& staged);
    // Finite, deterministic transactions. Accept only a strict hard-error
    // decrease, with no increase in any other hard constraint category.
    RepairResult Repair(Snapshot& scene,int candidateBudget=128,int commitBudget=8,RepairScope scope=RepairScope::All);
    RepairResult RepairRegionWindows(Snapshot& scene, int candidateBudget, int commitBudget, RepairScope scope);
}
