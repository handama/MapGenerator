#pragma once

#include "PathCurve.h"
#include "TerrainRules/WalkConnectivity.h"
#include "../MapGenerator/MapGenRoadConnections.h"
#include <deque>

namespace NewGenerator
{
struct RampPlacement;

struct DeckFrame {
    std::uint8_t type,frame;
};

// Ordered in increasing map coordinates. Direction belongs to the
// route reference, not the bridge or its physical lane numbers.
struct BridgeSpan {
    Point first,last;
    int level;
    bool paved=true;
    bool elevated=false;
    // Both sockets on a head accept one and the same kind of cliff.
    std::array<std::optional<BoundaryFamily>,2> headFamily{};
    void SetHead(int row,bool wet) {
        headFamily[row!=0]=wet ? BoundaryFamily::WaterCliff : BoundaryFamily::Cliff;
    }
    bool WetHead(int row) const { return headFamily[row!=0]==BoundaryFamily::WaterCliff; }
    int exitSide=-1; // physical side, never the route's traversal direction
    std::vector<int> piers;
    // The first and last damaged overlay rows of a permanent sea gap.
    // Its two approaches are physical stubs, never a travel edge.
    std::optional<std::pair<int,int>> scenic;
    std::optional<std::pair<int,int>> SeaGap(const MapDomain& map,const PathSurface& surface) const;
    bool Repairable() const { return exitSide<0 && !scenic; }
    bool PlanPiers(const MapDomain& map,const PathSurface& surface,const PathCurve& section,
        const CliffRules& rules,const FixedSpace* reserved=nullptr,std::uint32_t seed=0);
    static constexpr int PierNear=5,PierFar=6,MinimumPierLength=13;
    // Historical maps may contain longer intact wood. Reading their
    // native art does not authorize those lengths on a generated map.
    bool NativeExtent() const;
    bool ValidExtent() const { return (paved || Length()+1<=MaximumWoodRows) && NativeExtent(); }
    FixedTerrainPiece Pier(const CliffRules& rules,int row) const;
    // Derive the real banks, direction and open side from the intact
    // road. No boundary or map cell has been changed at this point.
    static BridgeSpan FromPath(const PathCurve& line,int first,const MapDomain& map);
    static FixedSpace HeadSpace(const CliffRules& rules,RimEdge face,int datum,bool paved,bool wet);
    static FixedSpace HeadSpace(const CliffRules& rules,RimEdge face,int datum,bool paved,const PathSurface& surface) {
        return HeadSpace(rules,face,datum,paved,surface(face.Low()).waterOwner!=0);
    }
    bool Open(int row) const { return exitSide>=0 && row==(exitSide ? Length() : 0); }
    int StartRow() const { return Open(0) ? 0 : -1; }
    int EndRow() const { return Open(Length()) ? Length() : Length()+1; }
    // Native abutments carry the first and last two high rows.
    static constexpr int MaximumGroundRows=32;
    static constexpr int MaximumWoodRows=29; // both outer rows, including raised heads
    static constexpr int GroundRows(bool paved) { return paved ? MaximumGroundRows : MaximumWoodRows; }
    static constexpr int HeadDepth=2;
    static constexpr int MinimumHighLength=2*HeadDepth; // two heads and one overlay
    static constexpr int MaximumHighLength=MapGenWoodBridges::MaxOverlayCells+2*HeadDepth-1;
    static constexpr int SingleSpan(int openEnds) { return MaximumHighLength-openEnds*HeadDepth; }
    static bool OverWater(const TerrainPlan& terrain,std::span<const Point> line,CurveCut cut);
    int DeckFirst() const { return elevated && !Open(0) ? HeadDepth : 0; }
    int DeckPast() const { return Length()+1-(elevated && !Open(Length()) ? HeadDepth : 0); }
    // Native, undamaged art only. The deck plane skips the raised pier row.
    std::optional<DeckFrame> Deck(int row,int lane) const;
    int Floor() const { return level-(elevated ? 4 : 0); }
    bool LaneIntersects(int lane,const auto& contains) const {
        for (int i=DeckFirst(); i<DeckPast(); ++i)
            if (contains(At(i,lane))) return true;
        return false;
    }
    MapGenRoads::BridgeLanding Landing(int station) const;
    FixedSpace Space(const CliffRules& rules,const MapDomain& domain,const PathSurface& surface,
        const PathFixture* passage=nullptr) const;
    FixedSpace Declaration(const CliffRules& rules,const MapDomain& domain,const PathSurface& surface,
        const PathFixture* passage=nullptr) const;
    static bool LowBankFits(const MapDomain& map,Point landing,Point step) {
        bool fits=true;
        const auto& shore=ProfileFor(BoundaryFamily::Shore);
        VisitCrossSection(landing+step,step,2*MapGenWoodBridges::RoadHalfWidth+1,[&](Point p) {
            if (!map.Contains(p-step) || !shore.CoversEdge(map.Contains(p),map.Contains(p+step))) fits=false;
        });
        return fits;
    }
    // A wet station carries the native overlay width even on a narrow path.
    static bool DeclareCrossing(FixedSpace& space,const MapDomain& map,const CurveRegionValues& wet,Point at,Point step) {
        if (wet.empty() || !map.Contains(at) || !wet[map.Index(at)]) return false;
        VisitCrossSection(at,step,2*MapGenWoodBridges::RoadHalfWidth+1,[&](Point p) {
            if (map.Contains(p)) space.Occupy(p);
        });
        return true;
    }
    static std::vector<RimEdge> HeadWall(RimEdge bank);
    template<class Visit>
    static void VisitHeadLanding(RimEdge bank,Visit visit) {
        const auto step=Direction[bank.outward];
        VisitCrossSection(bank.high-step,step,3,visit);
    }
    // Inclusive bank-to-bank distance in steps, allowing for the
    // actual native depth of both heads and the intervening contacts.
    static int RequiredSpan(const CliffRules& rules,RimEdge first,RimEdge last,
        int datum,bool paved,const PathSurface& surface,int contacts);
    static int RequiredSpan(const CliffRules& rules,RimEdge first,RimEdge last,
        int datum,bool paved,std::array<int,2> owners);
    static void ReserveHead(FixedSpace& space,RimEdge bank,const FixedTerrainPiece& head);
    static std::optional<FixedTerrainPiece> HeadAt(const CliffRules& rules,RimEdge bank,int datum,bool paved,bool wet);
    FixedTerrainPiece Head(const CliffRules& rules,int row) const;
    PathFixture Passage(Point offset={}) const;
    bool Accepts(int station,CliffPort socket,int elevation) const;
    bool AlongX() const { return first.y==last.y; }
    int Length() const { return last.x-first.x+last.y-first.y; }
    Point At(int station,int lane=0) const {
        return first+(AlongX() ? Point{station,lane} : Point{lane,station});
    }
    std::optional<Point> Overlap(const BridgeSpan& other) const;
    bool CrowdsApproachView(const MapDomain& domain,const SocketRoom& room) const;
    bool CrowdsBankTurn(const MapDomain& domain,const PathSurface& surface) const;
    void Attach(LocalWalkGraph& graph) const;
    std::pair<LocalWalkGraph::Trip,LocalWalkGraph::Trip> Measure(LocalWalkGraph& graph) const;
    auto operator<=>(const BridgeSpan&) const = default;
};

constexpr int RequiredBridgeSaving(bool paved,bool elevated)
{
    return paved ? 15 : elevated ? 30 : 20;
}

constexpr bool BridgeBenefit(LocalWalkGraph::Trip before,LocalWalkGraph::Trip after,bool paved=true,bool elevated=false)
{
    using Status=LocalWalkGraph::Status;
    const int saved=before.length-after.length;
    return after.status==Status::Reached && (before.status==Status::Disconnected
        || (before.status==Status::Reached && saved>=RequiredBridgeSaving(paved,elevated)));
}

struct PathBridge {
    BridgeSpan span;
    PathFixture passage;
    std::vector<PathIntersection> banks;
    std::size_t node;
    bool optional=false;
    // A local service stops at this fixture. It is not a bridge socket.
    std::array<std::optional<PathEnd>,2> nearby{};
    std::vector<int> waters;
    std::array<std::string,2> unserved{};
    // Retained across graph cuts and the service / route ordering.
    std::optional<FixtureId> fixture{};
    std::optional<std::size_t> firstHead{};
    // The bank planner publishes a complete family as one traffic edge
    // per sector. Repairs and functional gaps must keep that equivalence.
    std::size_t symmetryGroup=0;
    std::vector<FixedBoundaryPiece> ProjectHeads(const CliffRules& rules,std::span<const Contour> rims) const;
    void FitApproaches(const PathCurve& part,const CliffRules& rules,const MapDomain& domain,const PathSurface& surface,
        std::span<const Contour> rims,
        const std::vector<bool>& locked,const std::function<bool(const FixedSpace&)>& fits);
    // The declaration of a selected span includes its movable channel
    // crossings. A bare BridgeSpan only describes the physical structure.
    FixedSpace Declaration(const CliffRules& rules,const MapDomain& map,const PathSurface& surface) const;
    bool BindGroundBanks(std::span<const PathIntersection> reach,const PathSurface& surface);
    bool Direct(int row) const;
    bool FitsSurface(const MapDomain& domain,const CliffRules& rules,std::span<const MapCell> cells) const;
};

struct PathPassage {
    PathIntersection hit;
    std::variant<PlannedRamp,PathBridge> piece;
    std::string conflict;
    // Frozen head arcs travel with the passage while route sections are split.
    std::vector<FixedBoundaryPiece> heads;
};

enum class TravelStage { Planning, PlanningAdvisory, AsBuilt, AsBuiltAdvisory };
constexpr bool PlanningTravel(TravelStage stage) {
    return stage==TravelStage::Planning || stage==TravelStage::PlanningAdvisory;
}

// A transient view of a physical crossing and its current users. During
// planning the same uncut span may already carry several original routes.
struct BridgeTravel {
    const PathBridge* crossing;
    std::vector<RouteTrip> routes;
    std::string Check(const LocalWalkGraph& baseline,std::span<const BridgeTravel> network,
        TravelStage stage,std::ostream* log,std::string_view survey,std::ostream* benefit=nullptr) const;
};

struct PathBridges {
    // Stamps in the path graph borrow stable mouths for the lifetime of the plan.
    std::deque<PathBridge> spans;
    void BindSeaGaps(const MapDomain& map,const PathSurface& actual,const std::filesystem::path& directory);
    void ProtectSeaGaps(const MapDomain& map,std::vector<bool>& cells) const;
    void PlanIslandLinks(const HeightField& map,WaterPlan& water,const CurveRegionValues& wet,
        int connectivity,const std::filesystem::path& directory);
    void Declare(MapDomain& map,const CliffRules& rules,const PathSurface& surface,std::size_t first=0);
    std::vector<BridgeTravel> TravelNetwork(const MapDomain& domain,const PathGraph& paths) const;
    std::vector<FixedBoundaryPiece> heads;
    std::vector<FixedTerrainPiece> piers;
    void AppendHeads(PathBridge& bridge,std::vector<FixedBoundaryPiece> pieces);
    void InsertHeads(PathBridge& bridge,const CliffRules& rules,std::vector<FixedBoundaryPiece> pieces);
    void DeclareClearance(const HeightField& ground,const PathSurface& surface,
        const std::vector<bool>& locks,std::span<const Contour> rims,const std::set<Point>& occupied,
    CurveFootprints& seams) const;
    void Protect(const MapDomain& map,std::vector<bool>& cells) const;
    void CheckChannels(const MapDomain& domain,const CliffRules& rules,std::span<const MapCell> cells) const;
    void SaveHeads(const std::filesystem::path& file) const;
    void BindHeadStations(std::span<const Contour> relief,std::span<const Contour> shores={});
    static std::optional<PathBridge> ProposeExit(const MapDomain& map,const PathSurface& surface,
        std::span<const PathIntersection> reach,const PathCurve& section,const CliffRules& rules,std::string* conflict);
    static std::optional<PathBridge> Propose(const MapDomain& map,const PathSurface& surface,
        std::span<const PathIntersection> interval,const PathCurve& section,
        const CliffRules& rules,bool optional=false,std::string* conflict=nullptr,
        std::span<const MapCell> committed={});
    void ConfirmSpans(const HeightField& ground,const CurveRegionValues& wet,std::span<const Contour> rims,
        std::span<const Contour> shores) const;
    void CheckTravel(const PathGraph& paths,const LocalWalkGraph& baseline,TravelStage stage,
        const std::filesystem::path& file) const;
    void Save(const std::filesystem::path& file) const;
};

using BridgeLayer=std::map<Point,DeckFrame>;
BridgeLayer StageGroundBridges(const PathBridges& plan,const MapDomain& domain,
    std::vector<std::uint8_t>& overhead,std::vector<FrameCeiling>& limits,
    const std::filesystem::path& directory,std::size_t first=0);
void CheckLanding(const MapGenRoads::BridgeLanding& landing,const MapDomain& domain,
    const CliffRules& rules,std::span<const MapCell> cells);
struct BridgeDamage {
    Point begin,end;
    bool elevated,paved,broken;
    int exitSide=-1; // missing tail to the physical boundary, in increasing coordinates
    auto operator<=>(const BridgeDamage&) const = default;
};
// A supplied span limits discovery to its own anchor. The reader still
// recovers both ends, supports and the entire deck from the actual cells.
std::vector<BridgeSpan> ReadBridgeSpans(const MapDomain& domain,const CliffRules& rules,
    std::span<const MapCell> cells,std::vector<BridgeDamage>* damage=nullptr,const BridgeSpan* only=nullptr);
std::vector<BridgeSpan> ReadIntactSpans(const MapDomain& domain,const CliffRules& rules,
    std::span<const MapCell> cells,const BridgeSpan* only=nullptr);
void CheckGroundBridges(const MapDomain& domain,const CliffRules& rules,std::span<const MapCell> cells,
    const PathGraph& paths,const PathBridges& plan,std::span<const RampPlacement> ramps,std::span<const int> walkable,
    const std::filesystem::path& file,bool requireTravel=true,std::span<const std::uint8_t> slopes={});
}
