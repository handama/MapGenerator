#pragma once

#include "MapGenConnections.h"
#include "MapLocalSize.h"

namespace MapGenMacroContour { struct NativeSite; }
#include "MapGenHighwayGeometry.h"
#include "MapGenRoadConnections.h"
#include <algorithm>
#include <array>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <iosfwd>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <set>
#include <string>
#include <tuple>
#include <vector>

namespace MapGenWoodBridges { struct Head; }

// No editor or generator state: the same snapshot is used by the generator,
// the command-line checker and transaction preflight. Coordinates are map X/Y.
namespace MapGenConnections
{
    enum class Kind { Ground, Cliff, Shore, Ramp, Waterfall, Water, HighBridge, WoodBridge = HighBridge, WaterCliff, WaterBridge };
    constexpr bool IsCliffFace(Kind kind) { return kind == Kind::Cliff || kind == Kind::WaterCliff; }
    constexpr bool IsCliffStructure(Kind kind) { return IsCliffFace(kind) || kind == Kind::Ramp; }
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
        bool snowShoreArt=false; // SHORE41/42 share ports across theaters, but depict different coastlines.
    };
    // W23–W28 join cliff and shore ports. Only the spans between fixed
    // junctions, ramps, bridgeheads and falls belong to the contour pass.
    inline bool IsOrdinaryContour(const Shape& shape) {
        return shape.kind == Kind::Cliff || shape.kind == Kind::Shore
            || (shape.kind == Kind::WaterCliff && shape.slot <= 22);
    }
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
        // Only a native image matching the reserved socket may use this cell.
        bool reservedTerrainPort=false;
    };
    using XY=std::pair<int,int>;

    struct TerrainReservations {
        std::set<XY> frames;
        // An elevated deck protects all three ground lanes during structural
        // work. Surface painters may still finish a bare floor at its grade.
        std::set<XY> elevatedDeckFloor;
        std::map<XY,std::vector<std::pair<int,Port>>> sockets;
        // While grading and stamping, keep the complete footprint of each
        // available ramp return clear of other layers and structures.
        std::map<XY,int> rampApproach;
        bool FixedFrame(XY at) const { return frames.count(at) || elevatedDeckFloor.count(at); }
        bool Contains(XY at) const { return FixedFrame(at) || sockets.count(at) || rampApproach.count(at); }
        bool AllowsDeckFloorArt(XY at) const {
            return elevatedDeckFloor.count(at) && !frames.count(at) && !sockets.count(at) && !rampApproach.count(at);
        }
    };

    // Trial snapshots change cell values much more often than coordinates.
    // Keep the original X/Y iteration order, copy cells as one contiguous
    // block and share the coordinate index until the set of cells changes.
    // Sparse and hand-authored snapshots can still use binary lookup.
    class TerrainCells {
        struct CoordinateIndex;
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
        class CoordinateLayout {
            friend class TerrainCells;
            std::shared_ptr<const CoordinateIndex> index_;
        };
        CoordinateLayout Layout() const { CoordinateLayout layout; layout.index_ = index_; return layout; }
        bool SharesLayoutWith(const TerrainCells& other) const {
            return index_ && index_ == other.index_ && size() == other.size();
        }
        struct Extent { int left, top, right, bottom; };
        std::optional<Extent> IndexedExtent() const {
            if (!index_) return {};
            return Extent{index_->left,index_->top,index_->left+static_cast<int>(index_->width-1),
                index_->top+static_cast<int>(index_->height-1)};
        }
        // The caller retains the map's original X/Y order. Coordinate
        // changes go through Assign or the insertion and erase methods.
        void AssignInLayout(Entries entries, const CoordinateLayout& layout) {
            entries_ = std::move(entries);
            index_ = layout.index_;
        }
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
                const int found = index_->slots[y + index_->height * x];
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
        const_iterator find(int tile) const {
            const auto index = static_cast<unsigned>(tile);
            if (storage_ && index < storage_->byTile.size()) return storage_->byTile[index];
            return Read().find(tile);
        }
        size_t count(int tile) const { return find(tile) == end() ? 0 : 1; }
        bool contains(int tile) const { return count(tile) != 0; }
        auto size() const { return Read().size(); }
        bool empty() const { return Read().empty(); }
        bool SharesStorageWith(const ShapeCatalogue& other) const { return storage_ == other.storage_; }
        const Shape& at(int tile) const {
            const auto found = find(tile);
            if (found == end()) throw std::out_of_range("terrain shape");
            return found->second;
        }
        Shape& operator[](int tile) {
            auto& storage = Write();
            const auto [entry, inserted] = storage.shapes.try_emplace(tile);
            if (inserted) storage.Index(entry);
            return entry->second;
        }
        void clear() { storage_.reset(); }
        void emplace(int tile, const Shape& shape) {
            auto& storage = Write();
            const auto [entry, inserted] = storage.shapes.emplace(tile, shape);
            if (inserted) storage.Index(entry);
        }
    private:
        struct Storage {
            Shapes shapes;
            std::vector<const_iterator> byTile;
            Storage() = default;
            Storage(const Storage& other) : shapes(other.shapes), byTile(other.byTile.size(), shapes.end()) {
                for (auto entry = shapes.begin(); entry != shapes.end(); ++entry)
                    Index(entry);
            }
            void Index(const_iterator entry) {
                // Preserve ordered iteration and stable node addresses. The
                // native catalogue's small tile IDs also get direct lookup.
                constexpr unsigned indexedTiles = 4096;
                const auto tile = static_cast<unsigned>(entry->first);
                if (tile >= indexedTiles) return;
                if (tile >= byTile.size()) byTile.resize(tile + 1, shapes.end());
                byTile[tile] = entry;
            }
        };
        const Shapes& Read() const {
            static const Shapes empty;
            return storage_ ? storage_->shapes : empty;
        }
        Storage& Write() {
            if (!storage_) storage_ = std::make_shared<Storage>();
            else if (storage_.use_count() != 1) storage_ = std::make_shared<Storage>(*storage_);
            return *storage_;
        }
        std::shared_ptr<Storage> storage_;
    };

    class SurfaceMetadata {
        using Values = std::map<XY,int>;
        static constexpr unsigned CommonTileLimit = 4096, CommonFrameLimit = 16;
    public:
        SurfaceMetadata() = default;
        SurfaceMetadata(std::initializer_list<Values::value_type> entries) : values_(entries) {}
        auto begin() const { return values_.begin(); }
        auto end() const { return values_.end(); }
        int& operator[](XY at) {
            common_.clear();
            return values_[at];
        }
        void IndexCommonFrames() {
            unsigned size = 0;
            for (const auto& [at,value] : values_)
                if (static_cast<unsigned>(at.first) < CommonTileLimit && static_cast<unsigned>(at.second) < CommonFrameLimit)
                    size = (std::max)(size,static_cast<unsigned>(at.first)+1);
            common_.assign(size,{});
            for (const auto& [at,value] : values_) {
                if (static_cast<unsigned>(at.first) >= size || static_cast<unsigned>(at.second) >= CommonFrameLimit) continue;
                common_[at.first][at.second] = value >= 0 && value <= 255 ? static_cast<uint16_t>(value+1) : ReadSparse;
            }
        }
        int Read(int tile, int frame, int missing = -1) const {
            if (static_cast<unsigned>(tile) < common_.size() && static_cast<unsigned>(frame) < CommonFrameLimit) {
                const auto value = common_[tile][frame];
                if (value != ReadSparse) return value ? value-1 : missing;
            }
            const auto found = values_.find({tile,frame});
            return found == values_.end() ? missing : found->second;
        }
    private:
        // Shared and immutable after a theatre load. Native terrain uses
        // small tile/frame numbers. Keep sparse entries for sentinels and
        // large or hand-authored images, and preserve ordered iteration.
        static constexpr uint16_t ReadSparse = 257;
        Values values_;
        std::vector<std::array<uint16_t,CommonFrameLimit>> common_;
    };
    using SurfaceRamps = SurfaceMetadata;
    using SurfaceTerrains = SurfaceMetadata;
    struct Snapshot {
        TerrainCells cells;
        ShapeCatalogue shapes;
        // Ordinary ground vertices with eight-way image ports.
        ShapeCatalogue roadShapes;
        std::shared_ptr<const SurfaceRamps> surfaceRamps;
        std::shared_ptr<const SurfaceTerrains> surfaceTerrains;
        std::vector<std::vector<XY>> foundations;
        std::vector<XY> bridgeRepairHuts;
        std::set<XY> scenicHighwayDecks;
        std::vector<XY> startingPoints;
        std::shared_ptr<const std::set<XY>> terrainObjects;
        std::shared_ptr<const TerrainReservations> terrainReservations;
        std::vector<uint8_t> wheelBlockedOverlays;
        // The default is the temperate fixture rules; live captures use their loaded INI.
        unsigned wheelLandMask = 0xFA3;
        uint32_t pierSeed = 0;
        int beachTile=0,baseLevel=0;
        // The physical map diamond, retained when checking a cropped draft.
        int mapWidth = 0, mapHeight = 0;
        LocalSizeRect localSize;
    };
    inline bool InsideLocalSize(const Snapshot& scene, XY at, const Cell& cell) {
        return !scene.localSize.Defined() || scene.localSize.Contains(scene.mapWidth, at, cell.level, cell.ramp);
    }
    int WaterFillTile(const Snapshot& scene);
    bool IsWetSurface(const Snapshot& scene, const Cell& cell);
    // Component labels align with the cells' iteration order. Zero is dry.
    std::vector<int> LabelWaterSurface(const Snapshot& scene, int datum);
    bool IsDryIslandCell(const Snapshot& scene, const Cell& cell);
    struct IslandCoast {
        int dryCells = 0;
        int edges = 0;
        int cliffEdges = 0;
        int wetCliffEdges = 0;
        int dryCliffFeet = 0;

        bool FitsRaisedCoast(int minimumLand) const {
            // A mixed coast may keep its dry cliff well back from open
            // water. Count both real materials on the connected island;
            // a short isolated transition alone is not a raised coast.
            const bool mixed = wetCliffEdges >= 6 && dryCliffFeet >= 6;
            return dryCells >= minimumLand && (cliffEdges*2 > edges || mixed);
        }
    };
    IslandCoast MeasureIslandCoast(const Snapshot& scene, XY crest);
    Snapshot Crop(const Snapshot& scene, int left, int top, int right, int bottom);
    struct Placement { int x=0,y=0,tile=0,datum=0; bool complete=true; };
    void ReserveTerrainImage(TerrainReservations& reservations, const Shape& shape, const Placement& image);
    bool RespectsTerrainSocket(const TerrainReservations& reservations, const ShapeCatalogue& shapes,
        XY at, const Placement& image);
    // The native tile/subtile, frame heights and ports identify every cliff
    // image from a terrain plan, a live capture or a packed map.
    std::optional<Placement> CliffOwnerAt(const Snapshot& scene, XY at);
    inline bool CanGradeTerrain(const Cell& cell, bool replanTravel) {
        return cell.overlay < 0 && !cell.waterfallPlane && (!cell.locked || (replanTravel && cell.reservedLandRoute));
    }
    struct CliffRampParts {
        std::vector<Placement> flanks;
        int treadTile = -1;
        std::vector<Frame> tread;
    };
    CliffRampParts NativeCliffRamp(int flankBase, int treadBase, int slope, int lanes, int stagger = 0,
        int treadOffset = 0, bool middleTurn = false, uint32_t windingSeed = 0);
    // Index pairs in the supplied native images, joined by the actual +2 grade.
    std::vector<std::pair<size_t,size_t>> NativeRampPairs(const Snapshot& scene,
        const std::vector<Placement>& images, int datum);
    // Ordinary surface cells that carry a proven grade between native flanks.
    std::set<XY> NativeRampTreadCells(const Snapshot& scene);
    // Doubled coordinates, including the original ports and real +2 centers.
    std::vector<std::vector<XY>> NativeRampTreadPaths(const Snapshot& scene, const std::vector<Placement>& images);
    enum class CliffTurn { SouthWest, NorthWest, NorthEast };
    struct CornerRampParts {
        std::vector<Placement> flanks;
        std::vector<Frame> tread;
    };
    CornerRampParts NativeCornerRamp(int flankBase, CliffTurn turn, XY elbow, int width, int depth);
    // A return joins differently handed wings whose exterior cliff ports
    // face the same way. The ordinary grade between them turns back around.
    CornerRampParts NativeReturnRamp(const Snapshot& scene, int flankBase, int outward, int separation,
        int reach, int stagger, uint32_t seed, bool highInside);
    // A series of guide points specifies the course of the +2 surface.
    // The guide's first and last legs determine the native wing directions.
    CornerRampParts NativeGuidedRamp(const Snapshot& scene, int flankBase, const std::vector<XY>& guide,
        bool highOnLeft);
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
    bool IsUnpaintedHeightEdge(const Snapshot& scene, const Cell& first, const Cell& second);

    constexpr int TerrainViewDistance = 7;
    constexpr int StartingViewRadius = 2;

    template<typename Visit>
    void ForEachStartingViewCell(XY center, const Visit& visit)
    {
        for (int dy = -StartingViewRadius; dy <= StartingViewRadius; ++dy)
            for (int dx = -StartingViewRadius; dx <= StartingViewRadius; ++dx)
                visit(XY{center.first + dx, center.second + dy});
    }

    // Terrain height at (x+n,y+n) covers the target once it reaches level+2n.
    // HeightAt returns -1 for cells outside the map or the audited window.
    template<typename HeightAt>
    bool TerrainViewBlocked(XY at, int level, const HeightAt& heightAt, XY* obstruction = nullptr)
    {
        for (int n = 1; n <= TerrainViewDistance; ++n) {
            const XY next{at.first + n, at.second + n};
            if (heightAt(next) < level + 2 * n) continue;
            if (obstruction) *obstruction = next;
            return true;
        }
        return false;
    }

    bool TerrainViewBlocked(const Snapshot& scene, XY at, int level, XY* obstruction = nullptr);
    bool StartingViewBlocked(const Snapshot& scene, XY center, XY* hidden = nullptr);
    bool HighBridgeObjectAt(const Snapshot& scene, XY at);
    template<typename Visit>
    void ForEachTerrainViewHeightLimit(XY at, int level, int maximum, const Visit& visit)
    {
        for (int n = 1; n <= TerrainViewDistance && level + 2*n <= maximum; ++n)
            visit({at.first+n,at.second+n},level+2*n-1);
    }
    void ForEachTerrainViewHeightLimit(XY at, int level, const std::function<void(XY,int)>& visit);
    void ForEachBridgeDeckCell(XY at, const Cell& cell, const ShapeCatalogue& shapes,
        const std::function<void(XY,int)>& visit);
    std::map<XY, int> TerrainViewHeightLimits(const Snapshot& scene);

    // Cells that need an apron between an ordinary cliff and a shore, keyed
    // by the plane of the relevant face. The planner and the audit use the
    // same footprint, including the lower plane in front of a visible face.
    template<typename Visit>
    void ForEachDryCliffApronFace(const Shape& shape, const Placement& piece, Visit visit)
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
                const XY face{piece.x + frame.x, piece.y + frame.y};
                const XY at{face.first + dx[dir], face.second + dy[dir]};
                visit(face, at, piece.datum + frame.z);
                if (frame.z != 0 && (front & (1 << dir))) visit(face, at, piece.datum);
            }
    }
    template<typename Visit>
    void ForEachDryCliffApronCell(const Shape& shape, const Placement& piece, Visit visit)
    {
        ForEachDryCliffApronFace(shape,piece,[&](XY,XY at,int level) { visit(at,level); });
    }
    // The dry subframe of a native shore cannot border bare water at its
    // own level. Both the shore planner and the checker use these neighbors.
    template<typename Visit>
    void ForEachDryShoreFace(const Shape& shape, const Placement& piece, Visit visit)
    {
        if (!piece.complete || shape.kind != Kind::Shore) return;
        constexpr int dx[]{0,1,0,-1}, dy[]{-1,0,1,0};
        for (const auto& frame : shape.frames) if (frame.terrain == 14)
            for (int dir = 0; dir < 4; ++dir)
                visit(XY{piece.x + frame.x, piece.y + frame.y},
                    XY{piece.x + frame.x + dx[dir], piece.y + frame.y + dy[dir]}, piece.datum + frame.z);
    }
    template<typename Visit>
    void ForEachDryShoreNeighbor(const Shape& shape, const Placement& piece, Visit visit)
    {
        ForEachDryShoreFace(shape,piece,[&](XY,XY at,int level) { visit(at,level); });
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
    inline constexpr int PavedLowBridgeMinimumSaving = 15;
    struct PavedLowBridgeTravel {
        int crossing = -1;
        // Negative means no alternative within the range that could make
        // this span redundant. A farther route needn't be searched.
        int nearbyDetour = -1;
        bool WorthBuilding() const {
            return crossing >= 0 && (nearbyDetour < 0 || nearbyDetour-crossing >= PavedLowBridgeMinimumSaving);
        }
    };
    PavedLowBridgeTravel MeasurePavedLowBridge(const Snapshot& scene, XY first, XY last);
    std::set<XY> ElevatedBridgeRelayFloors(const Snapshot& scene);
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
        double length=0;
    };
    struct Audit {
        std::vector<Placement> pieces;
        std::vector<Issue> issues;
        int ports=0,borderPorts=0,matchedPorts=0;
        int HardErrors() const;
        int Count(const char* code) const;
        std::string Json() const;
    };
    // Prepared from the same immutable terrain as the route survey. Accepted
    // route drafts still go through the complete native terrain audit.
    struct PavementAuditInputs {
        std::vector<XY> roads;
        std::vector<MapGenRoads::BridgeLanding> landings;
        std::vector<BridgeRepairEnd> endpoints;
        bool eligible = false;
    };
    PavementAuditInputs SurveyPavementAudit(const Snapshot& scene);
    Issue PavedBendSpacingOnDraft(const Snapshot& original, const Snapshot& draft, const PavementAuditInputs& inputs,
        const std::map<XY,Cell>& paving);
    bool NativeCliffRampsSpaced(const Snapshot& scene, const Audit& audit, int datum,
        int minimumSpacing, const std::vector<Placement>& changed = {}, std::array<XY,2>* conflict = nullptr);
    bool PendingDryRampOpeningsSpaced(const Snapshot& scene, int datum, int minimumSpacing,
        const std::vector<Placement>& changed);
    bool NewNativeCliffRampsSpaced(const Snapshot& original, const Snapshot& draft, const Audit& audit,
        int minimumSpacing, std::array<XY,2>* conflict = nullptr);
    void AuditCliffRampSpacing(const Snapshot& scene, Audit& audit);
    struct NativeStraightStrip { int narrow = 0, wide = 0, dx = 0, dy = 0; };
    NativeStraightStrip StraightStrip(Kind kind, int slot);
    bool RepeatsWideStripArt(const Snapshot& scene, const Placement& piece);
    bool ReframeNativeStrip(Snapshot& draft, std::initializer_list<Placement> from,
                            std::initializer_list<Placement> to, bool preservesReservation = false);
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
    std::vector<std::vector<XY>> HighwayNetworks(const Snapshot& scene);
    inline int ShortHighwayBranchLimit(const Snapshot& scene) { return (scene.mapWidth+scene.mapHeight)/20; }
    struct HighwaySideRoad { XY junction; int remainingPorts; std::vector<XY> approach; };
    std::vector<HighwaySideRoad> ShortHighwaySideRoads(const Snapshot& scene, int reach);
    struct HighwayLoopArm {
        XY first, last;
        int firstPorts, lastPorts, perimeter;
        std::vector<XY> interior;
    };
    std::vector<HighwayLoopArm> ShortHighwayLoopArms(const Snapshot& scene);
    std::vector<MapGenHighways::HighwayRun> HighwayCenterlineRuns(const Snapshot& scene);
    Issue HighwaySpacingIssue(const Snapshot& scene, std::array<MapGenHighways::HighwayRun,2>* conflict = nullptr);
    using CliffShoulderPair = std::tuple<XY, XY, uint8_t>;
    struct CliffStyleRun {
        XY at;
        double length, limit;
        bool repeatedGeometry;
        bool repeatedCorners = false;
        bool repeatedPattern = false;
        double directionPenalty = 0;
        bool horizontalWetRepeat = false;
        bool horizontalDryRepeat = false;
        bool acrossRamps = false;
        // Every editable wall piece in the joined direction. The warning
        // still has one location, while fitting can use either ramp flank.
        std::vector<XY> rampFlanks;
        bool broadHeading = false;
        bool mediumHeading = false;
        // Sorted end anchors and native corner kind. A patch can remove a
        // close pair while accidentally forming a different pair at a join.
        std::optional<CliffShoulderPair> adjacentShoulders = std::nullopt;
    };
    // Trace complete native port chains, including wet/dry transitions and
    // shared backs. Direction, consecutive geometry and repeating motifs
    // are measured independently of the texture variants.
    std::vector<CliffStyleRun> CliffStyleRuns(const Snapshot& scene, const Audit& audit);
    std::vector<CliffStyleRun> CliffStyleRuns(const Snapshot& scene);
    struct CliffFloorPocket { XY anchor; int area; };
    std::optional<CliffFloorPocket> TinyEnclosedCliffFloor(const Snapshot& scene, XY at);
    // Reuse scores between terrain trials using the same native art catalogue.
    // The current audit still determines the complete chains and their order.
    class CliffStyleScorer {
    public:
        explicit CliffStyleScorer(bool publishedLimits = false) : publishedLimits_(publishedLimits) {}
        std::vector<CliffStyleRun> Score(const Snapshot& scene, const Audit& audit);
    private:
        using PieceKey = std::tuple<int,int,int,int>;
        struct Chain {
            std::vector<std::pair<PieceKey, uint8_t>> pieces;
            std::vector<std::pair<double,double>> line;
            std::vector<CliffStyleRun> runs;
            size_t lastSeen = 0;
            bool closed = false;
        };
        std::map<PieceKey, Chain> chains_;
        size_t revision_ = 0;
        bool publishedLimits_;
    };
    void AuditCliffStyle(const Snapshot& scene, Audit& audit);
    void AuditMacroTerrain(const Snapshot& scene, Audit& audit);
    struct ShoreStyleRun {
        XY at;
        double length, limit;
        bool repeatedGeometry, repeatedCorners = false, repeatedDirection = false;
        double directionPenalty = 0;
        bool narrowReturn = false;
    };
    std::vector<ShoreStyleRun> ShoreStyleRuns(const Snapshot& scene, const Audit& audit, bool published = false);
    inline constexpr int WaterShoreDirectionLimit = 6;
    enum class NativeDirectionKind { NativeShore, NativeWetCliff, ExposedEdge, Cliff };
    struct NativeDirectionStep {
        Placement piece;
        int enterPort, exitPort;
        bool replaceable;
        XY from{},to{}; // Half-cell coordinates on a cliff or its +2 tread.
    };
    struct NativeDirectionRun {
        // Endpoints are doubled map coordinates, with cell centres at even coordinates.
        XY start, end, at;
        int datum;
        double length; // Cliff cell count or physical shoreline span.
        NativeDirectionKind kind;
        std::vector<NativeDirectionStep> steps;
    };
    // Distinguish wet and dry images in a native cliff run. Ordinary
    // shoreline measurements stop at a wet cliff or its transition.
    inline bool IncludesWetCliff(const Snapshot& scene,const NativeDirectionRun& run) {
        return std::any_of(run.steps.begin(),run.steps.end(),[&](const NativeDirectionStep& step) {
            return scene.shapes.at(step.piece.tile).kind==Kind::WaterCliff;
        });
    }
    std::vector<NativeDirectionRun> WaterShoreDirectionRuns(const Snapshot& scene, const Audit& audit,
        bool includeExposedEdges = true);
    using RampFlankPairs=std::set<std::array<int,6>>;
    // Complete native wall and ramp images used by the contour tracer.
    // This inventory also includes split ramp halves without a cliff port.
    Audit SurveyCliffContourImages(const Snapshot& scene);
    std::vector<NativeDirectionRun> CliffDirectionRuns(const Snapshot& scene,const Audit& audit,
        RampFlankPairs* crossings=nullptr);
    std::optional<XY> FirstOverlongNewRamp(const Snapshot& original,const Snapshot& draft,
        const std::vector<NativeDirectionRun>& runs);
    const NativeDirectionRun* FirstNewNativeDirection(const std::vector<NativeDirectionRun>& before,
        const std::vector<NativeDirectionRun>& after);
    inline bool PreservesNativeDirections(const std::vector<NativeDirectionRun>& before,const std::vector<NativeDirectionRun>& after) {
        return FirstNewNativeDirection(before,after) == nullptr;
    }
    enum class DirectionRule { Required, Preferred };
    void AuditCliffDirection(const Snapshot& scene,Audit& audit,DirectionRule rule=DirectionRule::Required);
    void AuditWaterShoreDirection(const Snapshot& scene,Audit& audit,DirectionRule rule=DirectionRule::Required);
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
    struct CliffReturnFootprint {
        XY end, adjacent;
        std::vector<Placement> partners;
    };
    std::vector<CliffReturnFootprint> SurveyCliffReturnFootprints(const ShapeCatalogue& shapes,
        const std::vector<Placement>& pieces);
    bool HasLockedCliffPortConflict(const Snapshot& scene,const Audit& before,const Audit& draft);
    bool NewCliffPartsHaveRoom(const Snapshot& before,const Snapshot& scene,const std::vector<Placement>& parts);
    bool CompatibleShorePorts(const Shape& a, const Port& pa, const Shape& b, const Port& pb);
    // A lower shore can terminate against specific high frames of a back wall.
    bool ShoreCanEndAtBack(const Shape& shape, const Placement& wall, const Port& shore);
    Audit Check(const Snapshot& scene);
    // Ordered pairs of actual dry shore and neighbouring cliff frames
    // from a verified, committed local reconstruction.
    using DryApronContacts=std::set<std::pair<XY,XY>>;
    Audit CheckWithApronEvidence(const Snapshot& scene, const DryApronContacts& contacts);
    std::vector<Placement> InventoryNativeImages(const Snapshot& scene);
    void WriteNativeContourPaths(std::ostream& out, const Snapshot& scene, const Audit& audit);
    // Offline training records use native endpoint tangents and accepted local
    // footprints; style thresholds for generated maps do not select the sample.
    void WriteCorpusContours(std::ostream& out, const Snapshot& scene, const Audit& audit, bool snow);
    // Sparse, non-overlapping planning sites on the actual native chain, including ramps.
    std::vector<MapGenMacroContour::NativeSite> MacroContourSites(const Snapshot& scene, const Audit& audit, Domain domain,
        double waveDetail = 0.);
    struct ContourPatch {
        enum class Side { Wet, Dry, Upper, Lower } side;
        int middleLevel; // Relative to the map datum, between the old and new planes.
        std::vector<XY> cells;
    };
    void RecordContourPatches(const Snapshot& before,const Snapshot& after,Domain domain,std::vector<ContourPatch>& patches);
    Issue ContourPatchRegression(const Snapshot& scene,const std::vector<ContourPatch>& patches);
    std::set<std::tuple<int,int,int>> UnmatchedCliffPorts(const Snapshot& scene);
    bool HasHardTerrainIssues(const Snapshot& scene);
    bool RefitIslandRampShore(Snapshot& scene, const Audit& before, unsigned seed);
    bool RefitConstructionShore(Snapshot& scene, Audit& audit, unsigned seed);
    std::vector<Placement> IslandShelfBend(const Snapshot& scene, int shoreBase, int straightSlot,
        Port first, int length, int offset);
    // A small flat remnant below native back faces belongs to their low plane.
    // Returns -1 for an open/ambiguous component; optionally returns its cells.
    int EnclosedCliffGroundPlane(const Snapshot& scene,XY at,std::vector<XY>* enclosed=nullptr);
    int FillCliffCrestPockets(Snapshot& scene,const Audit& audit,bool allowWaterfallApron=false);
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
    struct ShoreArtifact {
        std::vector<Placement> pieces;
        std::vector<XY> ground;
        bool water = false;
        std::vector<Placement> cliffTransitions;
    };
    std::vector<ShoreArtifact> MisplacedShoreComponents(const Snapshot& scene);
    std::vector<ShoreArtifact> MisplacedShoreComponents(const Snapshot& scene,const Audit& audit);
    // Ordered complete shore and cliff images, plus the starting cells for
    // the sand-apron search. Rebuild only edited image anchors on a draft
    // that has the same physical cells as the reference.
    struct ShoreTopologyInventory {
        std::vector<Placement> images;
        std::vector<XY> sand;
    };
    ShoreTopologyInventory SurveyShoreTopology(const Snapshot& scene, const Audit* known = nullptr);
    ShoreTopologyInventory UpdateShoreTopology(const Snapshot& before, const Snapshot& draft,
        const ShoreTopologyInventory& original, const std::map<XY,Cell>& edited);
    std::vector<ShoreArtifact> MisplacedShoreComponents(const Snapshot& scene,const ShoreTopologyInventory& inventory);
    int RepairMisplacedShoreComponents(Snapshot& scene,const Audit* known=nullptr);
    // Reclaim a disconnected splice only if both native ends are behind
    // cliff backs and the adjoining shore remains complete.
    int RetireBackedShoreSplices(Snapshot& scene, const Audit& audit,
        const std::set<XY>& fixedShoreFrames, const std::set<XY>& exposedShoreFrames,
        std::set<XY>* retiredFrames = nullptr);
    // Stage land behind fully dry shore frames; preserve reef images and locks.
    int FillShoreLandSides(Snapshot& scene,const Audit* known=nullptr);
    // Restore isolated sand on the wet side; never erase a shore or reef TMP.
    int ClearShoreWaterSides(Snapshot& scene,const Audit* known=nullptr);
    // Every changed structural image must be complete and have no hard issue.
    // A reduction in the total error count does not waive a broken new join.
    bool CloseDryCliffSeam(Snapshot& scene, Audit& audit, int datum, bool allowMapExit = false,
        const std::function<bool(Snapshot&, Audit&)>& fitCoast = {});
    // If the highest ramp frames need a middle terrace, the caller must
    // complete the lower wall on the same draft before the search accepts it.
    using CompleteCliffTerrace = std::function<bool(Snapshot&, Audit&, const std::vector<XY>&)>;
    using CliffRimDistance = std::function<int(XY)>;
    bool JoinDryCliffPorts(Snapshot& scene, Audit& audit, int datum, MicroCliffEnd first, MicroCliffEnd last,
        const CompleteCliffTerrace& completeTerrace = {}, int reach = 8, const CliffRimDistance& rimDistance = {});
    bool ClosesChangedImages(const Snapshot& before,const Snapshot& after,const Audit& audit);
    bool PreservesHardConstraints(const Snapshot& before,const Snapshot& after,const Audit& prior,const Audit& next);
    bool PreservesCliffDraft(const Snapshot& before, const Snapshot& after, const Audit& prior, bool closeCliff);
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
    bool PavedScenicBridgeLeavesMap(const Snapshot& scene, XY end, bool alongX, int outward, int datum);
    bool OpenScenicBridgeWater(const Snapshot& scene, XY row, bool alongX, int datum, bool undrawnGap = false);
    struct ScenicBridgeEnd { bool alongX; int outward, datum; };
    std::optional<ScenicBridgeEnd> ScenicBridgeEndAt(const Snapshot& scene, XY at);
    std::map<XY, Cell> FitPavedPierAt(const Snapshot& scene, const Shape& pier, XY center, bool alongX, int datum,
        bool allowSeaLaneBypass = false);
    bool StageElevatedDeck(Snapshot& trial, XY first, bool alongX, int length, int datum, bool paved,
        bool openFirst = false, bool openLast = false, int* paintedLength = nullptr);
    bool StageDecorativeElevatedDeck(Snapshot& trial, XY first, bool alongX, int length, int datum);
    int RepairUnbankedMapEdge(Snapshot& scene);
    // Generation and state replays carry the fitted native island edges.
    constexpr uint8_t LakeIslandShoreMark = 4;
    constexpr uint8_t WaterCliffIslandMark = 16;
    constexpr bool IsBuiltIslandMark(int decoration) {
        return (decoration & (LakeIslandShoreMark | WaterCliffIslandMark)) || (decoration & 3) == 3;
    }
    void AuditIslandShoreCell(const Snapshot& scene, XY at, const Cell& ground, Audit& audit);
    // Native rock frames cover flat clear ground one or two diagonal cells behind.
    bool IsCliffBackCovered(const Snapshot& scene,XY at);
    // The checker and shoreline construction use the same oriented TMP edge.
    // Direction order is north, east, south, west in map coordinates.
    bool ShoreWaterFaces(const Shape& shape, const Frame& frame, int direction);
    // Parents in the land component rooted at an anchor, including the origin
    // itself. Every edge has two matching surface vertices.
    std::map<XY, XY> LandRouteParents(const Snapshot& scene, XY origin,
                                     const std::set<XY>& occupied = {});
    // Candidate starts on high ground must reach a dry landing four levels below.
    std::set<XY> StartingCrestsWithDescent(const Snapshot& scene, const std::set<XY>& occupied);
    // Project intact and broken bridges as complete flat travel surfaces.
    // The terrain below the deck keeps its original material and height.
    std::map<XY, Cell> OverlayBridgeTravelSurfaces(const Snapshot& scene);
    // Shortest travel in cells between two landings. Returns -1 when no
    // route exists within maxSteps and -2 for missing walkable landings.
    // A negative limit searches the whole reachable area.
    int LandTravelDistance(const Snapshot& scene, const std::vector<XY>& from,
                           const std::vector<XY>& to, const std::set<XY>& occupied, int maxSteps = -1,
                           const std::map<XY, Cell>& bridgeDecks = {});
    std::map<XY, int> LandTravelDistances(const Snapshot& scene, XY from,
        const std::set<XY>& occupied, int maxSteps, const std::map<XY, Cell>& bridgeDecks = {});
    // A positive result proves a wheel route using just the supplied
    // ground footprint. Land and rock checks still read the whole scene.
    bool GroundRouteInFootprint(const Snapshot& scene,const std::map<XY,Cell>& footprint,
        XY from,XY to,const std::set<XY>& occupied);
    // The terrain beneath an elevated bridge and the deck above it are
    // separate wheel surfaces. Keep both when measuring island connections.
    class WheelNetwork {
    public:
        explicit WheelNetwork(const Snapshot& scene, const std::set<XY>& occupied = {}, bool keepTravelEdges = false,
                              bool includeRepairableBridges = true);
        int Component(XY at) const;
        // Road readback needs the deck even where the lower surface is
        // also passable. Component still reports the lower surface first.
        int DeckComponent(XY at) const;

        struct RouteTree {
            std::vector<int> distance;
            std::vector<int> parent;
        };
        RouteTree RoutesFrom(XY origin, const std::set<XY>& preferAvoid = {}) const;
        RouteTree RoutesFromAny(const std::set<XY>& origins) const;
        int DistanceAt(const RouteTree& routes, XY at) const;
        void ReserveRoute(const RouteTree& routes, XY target, std::set<XY>& reserved) const;
    private:
        static int At(const std::vector<std::pair<XY,int>>& table, XY at);
        std::vector<std::pair<XY,int>> components_;
        std::vector<std::pair<XY,int>> deckComponents_;
        std::vector<std::pair<XY,int>> nodesAt_;
        std::vector<XY> nodePositions_;
        std::vector<size_t> neighborOffsets_;
        std::vector<int> neighbors_;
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
        void ReserveRoutes(const Snapshot& scene, const std::vector<XY>& origins, const std::vector<XY>& destinations,
                           std::set<XY>& reserved) const;
    private:
        std::map<XY, int> components_;
        std::vector<bool> builtIslands_;
        std::vector<int> sizes_;
    };
    bool PreservesLandAccess(const Snapshot& before, const Snapshot& after, std::optional<XY>* lostUpperGround = nullptr);
    // A witness from the last failed whole-map proof is valid until the
    // original scene changes. The draft is a crop with the same cells.
    bool StillLosesUpperGround(const Snapshot& before, const Snapshot& draft, XY witness);
    // A patch may use every walkable cell on its edge as an exit. Failure
    // even with those exits means a previously reachable upper cell is lost.
    struct LandAccessWindow {
        int left, top, right, bottom;
        bool Contains(XY at) const;
        bool Edge(XY at) const;
    };
    struct ScenicBridgeSpan {
        bool alongX;
        int line, first, last;
        bool operator==(const ScenicBridgeSpan& other) const {
            return std::tie(alongX,line,first,last) == std::tie(other.alongX,other.line,other.first,other.last);
        }
    };
    std::vector<ScenicBridgeSpan> SurveyScenicBridgeSpans(const Snapshot& scene);
    LandAccessWindow IncludeScenicBridgeSpans(const std::vector<ScenicBridgeSpan>& spans,LandAccessWindow window);
    enum class LocalLandAccess { Preserved, Broken, NeedsWholeMap };
    // Both scenes must include the edit window plus five cells of original
    // context, or the actual map edge where it falls within that margin.
    LocalLandAccess CheckLocalLandAccess(const Snapshot& before, const Snapshot& after, LandAccessWindow edited);
    bool PreservesLandAccess(const Snapshot& before, const Snapshot& after, LandAccessWindow edited);
    std::set<XY> ReachableUpperGround(const Snapshot& scene);
    // Reuse the reachable upper ground of an unchanged reference snapshot
    // across alternatives in the same transaction.
    bool PreservesPreparedLandAccess(const Snapshot& before, const Snapshot& after,
        const std::set<XY>& reachableBefore, std::optional<XY>* lostUpperGround = nullptr);
    bool PreservesLocalLandAccess(const Snapshot& before, const Snapshot& after,
                                  const std::set<XY>& reachableUpperGround, LandAccessWindow window);
    // A placement preflight rejects all effective-cell collisions. Only cells
    // owned by explicitly removed complete pieces may be reused.
    bool StageReplacement(const Snapshot& scene,const std::vector<Placement>& removed,
                          const std::vector<Placement>& added,Snapshot& staged);
    // Preflight all native images before writing to an already private draft.
    bool StageAdditionalImages(Snapshot& draft, const std::vector<Placement>& added);
    // Opens the same whole native owners for a road grade, shoulder or
    // bridgehead. The editable copy releases only provisional travel cells.
    // The caller must prove the finished terrain and wheel access.
    bool StageCliffConstructionCut(Snapshot& baseline, const std::set<XY>& footprint, Snapshot& cleared,
        std::set<int>& datums, bool replanTravel, std::optional<int> cutDatum = {});
    // Finite, deterministic transactions. Accept only a strict hard-error
    // decrease, with no increase in any other hard constraint category.
    RepairResult Repair(Snapshot& scene,int candidateBudget=128,int commitBudget=8,RepairScope scope=RepairScope::All,
        bool proveWaterfallApron = false, const Audit* initialAudit = nullptr);
    RepairResult RepairHighwayGradeJoints(Snapshot& scene,int candidateBudget,int commitBudget,const Audit& initialAudit);
    class RegionRepairMemo;
    std::shared_ptr<RegionRepairMemo> MakeRegionRepairMemo();
    RepairResult RepairRegionWindows(Snapshot& scene, int candidateBudget, int commitBudget, RepairScope scope,
        bool proveWaterfallApron = false, RegionRepairMemo* memo = nullptr);
}
