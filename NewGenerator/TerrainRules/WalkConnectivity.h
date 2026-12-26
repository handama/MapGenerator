#pragma once

#include "../WaterBridgePlan.h"

#include <map>
#include <optional>
#include <set>

namespace NewGenerator
{
struct TerrainDraft;
struct BoundarySurfaceCell;
struct MapCell;

int MinimumClearLevel(const MapDomain& domain,const CliffRules& rules,std::span<const MapCell> cells,Point p);
// First height hit that converts an otherwise traversable land cell to Rock.
std::optional<Point> CoveringCliff(const MapDomain& domain,const CliffRules& rules,
    std::span<const MapCell> cells,Point p);
bool CoveredClear(const MapDomain& domain,const CliffRules& rules,std::span<const MapCell> cells,Point p);
void ExcludeCliffBacks(const MapDomain& domain,const CliffRules& rules,std::span<const MapCell> cells,
    std::span<int> walkable);
void PlaceBackAccess(const MapDomain& domain,const CliffRules& rules,std::span<MapCell> cells,
    std::span<const Point> openings,const std::filesystem::path& stages);

struct WalkRejection {
    Point first, last;
    std::string_view reason;
};

// A crossing is a relation between two sets of possible entrances
// inside a geometric window. None of its cells is an occupied frame.
struct WalkWindow {
    std::vector<int> source,interior,target;
    bool Trace(const class LocalWalkGraph& graph,std::vector<int>& certificate,
        std::span<const int> blocked={}) const;
};

// Captured from the temporary walk graph before a rejected proposal is undone.
// Each cut is a lost former walk contact from WalkRegions::LostContacts; level
// and shadow fields explain how the proposal changed its walkability.
struct WalkCutLevel {
    Point at;
    int beforeLevel=MapDomain::Outside, afterLevel=MapDomain::Outside;
    bool proposalChanged=false;
};

struct WalkLostEdge {
    Point a, b;
    int aBefore=MapDomain::Outside, bBefore=MapDomain::Outside;
    int aAfter=MapDomain::Outside, bAfter=MapDomain::Outside;
};

struct PassageOriginSite {
    Point at;
    int beforeLevel=MapDomain::Outside, afterLevel=MapDomain::Outside, floor=MapDomain::Outside;
    bool direct=false, shadow=false;
    std::string category; // walk-before, walk-after, direct, shadow, level-change, unwalked
};

struct PassageOriginSnapshot {
    std::size_t area=0;
    Point center{}; int floor=MapDomain::Outside;
    std::size_t deepestCount=0, sitesCount=0;
    int beforeSize=0, afterSize=0, beforeComponent=-1, afterComponent=-1;
    Point beforeWitness{}, afterWitness{};
    bool beforeSplit=false, afterSplit=false;
    std::vector<PassageOriginSite> sites;
};

struct WalkPassageEvidence {
    Point first{}, last{};
    std::string reason;
    std::string rejectionKind;
    std::vector<WalkCutLevel> cuts;
    std::vector<WalkCutLevel> changed;
    std::vector<WalkLostEdge> lostEdges;
    // Unchanged cells hidden behind a settled frame. Restoring any one
    // of these contacts would reconnect a circuit broken by this edit.
    std::vector<Point> shadowGaps;
    // First actual height hit while the rejected proposal is still
    // applied. A neighbouring tile alone is not evidence that it blocks.
    std::map<Point,Point> coveredBy;
    std::vector<PassageOriginSnapshot> origins;
    long long firstAreaIndex=-1, lastAreaIndex=-1;
    bool firstAreaHadSize=false, lastAreaHadSize=false;
    // Nearby ramp/landing reachability rows: {from,to,connectedBefore,connectedAfter,levelBeforeA/B,levelAfterA/B}
    struct LandingPair { Point from,to; bool before=false,after=false; int fromBefore=MapDomain::Outside,toBefore=MapDomain::Outside,fromAfter=MapDomain::Outside,toAfter=MapDomain::Outside; };
    std::vector<LandingPair> landingPairs;
};

class LocalWalkGraph {
public:
    struct Step {
        int peer, length=1;
        int fromLevel=MapDomain::Outside, toLevel=MapDomain::Outside;

        bool Open(int from,int to) const {
            if (fromLevel!=MapDomain::Outside) return from==fromLevel && to==toLevel;
            return from!=MapDomain::Outside && from==to;
        }
    };

    LocalWalkGraph(const HeightField& ground,const CurveRegionValues& wet,std::span<const RampPlacement> ramps);
    LocalWalkGraph(const MapDomain& domain,std::span<const int> walkable,std::span<const RampPlacement> ramps,
        std::span<const std::uint8_t> slopes={});

    // Actual surface contacts are checked on their shared edge. A source
    // may leave a structure without opening it to traffic from the ground.
    struct Contact {
        int level=MapDomain::Outside, slope=0;
        bool sourceOnly=false;
    };
    LocalWalkGraph(const MapDomain& domain,std::span<const Contact> surface);

    const MapDomain& Domain() const { return domain_; }
    std::size_t Size() const { return neighbors_.size(); }
    int Index(Point at) const { return static_cast<int>(domain_.Index(at)); }
    int Level(int index) const;
    int PlayableLevel(Point at,int level) const;
    void SetLevel(Point at,int level);
    void Connect(Point from,int fromLevel,Point to,int toLevel,int length);
    void RestrictToAxis(std::vector<Point> deck,int level,bool alongX);
    void Attach(const WaterBridgePlacement& bridge);
    // Physical supports occupy the lower floor even when an elevated
    // deck provides a separate, non-local edge between the two banks.
    void ExcludeFoundations(std::vector<Point> footprint);
    static int GroundLevel(BoundarySurfaceCell cell);
    static int FrameLevel(const CliffFrame& frame,int datum);

    template<class Visit> bool VisitSteps(int at,const Visit& visit) const {
        for (const int peer : neighbors_[at]) if (peer>=0 && visit(Step{peer})) return true;
        for (int i=crossings_[at]; i>=0; i=links_[i].next) if (visit(links_[i].step)) return true;
        return false;
    }

    template<class Visit> bool VisitOpenSteps(int at,const Visit& visit) const {
        const int from=Level(at);
        return VisitSteps(at,[&](Step step) { return step.Open(from,Level(step.peer)) && visit(step); });
    }

    struct Regions {
        std::vector<std::size_t> label; // zero is unwalkable
        std::vector<std::pair<int,std::size_t>> flats; // representative and size
    };
    // Omitted vertices cannot serve as a bypass in the underlying land graph.
    Regions Components(std::span<const Point> omitted={}) const;
    bool AllowsRemoval(std::span<const Point> sites) const;
    bool TryRemove(std::span<const Point> sites);
    bool TryBlock(Point at);
    // Trace is a replaceable witness, never an occupancy reservation.
    bool TerraceCircuit(int level,std::vector<int>& trace,std::span<const int> floors={},
        std::span<const int> blocked={},std::vector<Point>* gaps=nullptr,
        std::vector<int>* absence=nullptr) const;

    enum class Status { Reached, Disconnected, Blocked, Limited };
    struct Trip {
        Status status;
        int length;
    };
    Trip Measure(Point first,Point last,int limit=-1);
    std::vector<int> Distances(Point start,int unreachable) const;
    std::vector<int> DistancesFrom(std::span<const Point> starts,int unreachable) const;
    // Optional landmark rows must be full distances on the same immutable,
    // reciprocal graph. They only tighten a single-destination lower bound.
    int Distance(std::span<const Point> starts,std::span<const Point> goals,int limit=-1,std::span<const int> blocked={},
        std::vector<int>* trace=nullptr,int floor=MapDomain::Outside,std::span<const int> originalFloor={},
        std::span<const std::vector<int>> landmarks={});

private:
    friend class WalkConnectivity;
    friend class WalkRegions;
    struct Guides {
        HeightField land;
        CurveRegionValues water;
        FixturePlanes frames;
        int At(Point at,int index) const;
    };
    LocalWalkGraph(const MapDomain& domain,std::span<const RampPlacement> ramps);
    void ApplyPavingContact(Point at,int level);

    MapDomain domain_;
    std::optional<Guides> guides_;
    // Available only to the paving transaction after key frames lock.
    std::map<int,int> paving_;
    // Filled terrain and imported walk tests use the actual contacts.
    std::vector<int> actual_;
    std::vector<std::array<int,4>> neighbors_;
    // Most cells have only the four grid neighbours. Store extra links
    // sparsely so a bridge survey can copy just the actual crossings.
    struct Link { Step step; int next; };
    std::vector<int> crossings_;
    std::vector<Link> links_;
    bool gridMetric_=true,reciprocal_=true;
    void AddLink(int at,Step step) {
        links_.push_back({step,crossings_[at]});
        crossings_[at]=int(links_.size())-1;
    }
    std::vector<int> distances_,parents_;
    std::vector<std::uint32_t> reached_;
    std::uint32_t traversal_=0;
};

// Exact connectivity for an undirected walk with fixed step topology.
// Only component labels and links survive a refresh. Planning supplies
// dry-region ids, paving supplies the post-lock walk contacts.
class WalkRegions {
public:
    explicit WalkRegions(const MapDomain& map);
    void Invalidate(Point at);
    std::size_t Refresh(const MapDomain& map,std::span<const int> regions,const std::vector<bool>& occupied);
    std::size_t Refresh(const LocalWalkGraph& walk);
    bool Connected(Point first,Point last);
    // Explain a rejected walk before undoing it. Only the changed contacts
    // and the component labels incident to them are needed.
    std::vector<Point> LostContacts(const LocalWalkGraph& graph,const std::map<Point,int>& previous,
        Point first,Point last);

    // Keep the reachable extent of a place, independently of a route or
    // of the survival of any particular sample. Register before Refresh.
    struct Population {
        int component=-1, size=0;
        Point witness{};
        bool split=false;
        std::vector<Point> otherMajor;
    };
    std::size_t Observe(std::span<const Point> sites,int floor=MapDomain::Outside);
    std::vector<Population> DominantComponents();
    std::vector<int> AreaSites(std::size_t area) const;

private:
    struct Sector {
        bool dirty=true,relink=true;
        std::vector<std::pair<int,LocalWalkGraph::Step>> exits;
        std::vector<std::pair<int,int>> joins;
        struct Share { std::size_t area; Population local; };
        struct Site { std::size_t area; int index,floor; };
        std::vector<Site> observed;
        std::vector<Share> shares;
    };
    int extent_,side_,stride_;
    std::vector<int> local_,parent_;
    std::vector<Sector> sectors_;
    std::size_t areaCount_=0;
    bool pending_=true;
    int Component(int index);
    int SectorOf(Point at) const { return (at.y/side_)*stride_+at.x/side_; }
    template<class Read,class Visit>
    std::size_t Update(const MapDomain& map,Read read,Visit visit);
};

// A route is competitive if it stays on its original shelf and reaches
// the next landing before or at the best competing exit. After grading,
// the original floor identifies the shelf, while actual slope corners
// still decide whether consecutive steps meet.
struct ShelfTransfer {
    Point first,last;
    int floor,initial,limit;
    int Length(LocalWalkGraph& graph,std::span<const int> blocked={},std::vector<int>* trace=nullptr,
        std::span<const int> originalFloor={}) const {
        return graph.Distance({&first,1},{&last,1},limit,blocked,trace,floor,originalFloor);
    }
};

struct ConnectivityReport {
    std::size_t components=0, majorComponents=0, disconnected=0, unavailable=0;
    std::optional<MainCliffAccess> firstFailure;
};

ConnectivityReport ReportConnectivity(const LocalWalkGraph& graph,
    std::span<const MainCliffAccess> targets,const std::filesystem::path& stages,
    std::span<const std::uint8_t> slopes={});

// Fixed structures may require a landing or a route, never a chosen walk trace.
class WalkConnectivity {
public:
    // Keep Height independent of walkability. Water, rough frames, and
    // treads represented by condensed steps all contribute to sampling.
    struct Contact {
        int walk,height;
        bool susceptible,ordinary;
        // Consecutive windows of a folded curve can sweep the same
        // cell in opposite directions before the curve closes.
        struct Sweep {
            std::size_t contour=0;
            int winding=0,baseWalk=MapDomain::Outside,baseHeight=MapDomain::Outside;
            bool operator==(const Sweep&) const=default;
        } sweep;
        Contact(int level=MapDomain::Outside)
            : walk(level),height(level),susceptible(level!=MapDomain::Outside),ordinary(susceptible) {}
        Contact(int walk,int terrain,int elevation);
        bool operator==(const Contact&) const=default;
    };
    using Changes=std::map<Point,Contact>;

    WalkConnectivity(const HeightField& ground,const CurveRegionValues& wet,const TerrainDraft& fixed,
        std::span<const RampPlacement> ramps,
        std::span<const WaterBridgePlacement> bridges={},const CliffRules* rules=nullptr);
    bool Active() const;
    // A proposal for the free guide only. No cell is claimed or reserved.
    std::span<const Point> ApproachRoom(Point landing) const;
    std::span<const Point> Entrances() const;
    static Contact FrameContact(const CliffFrame& frame,int datum) {
        return {LocalWalkGraph::FrameLevel(frame,datum),frame.terrain,datum+frame.elevation};
    }
    void AddGroundChange(Changes& proposed,Point at,BoundarySurfaceCell cell) const;
    void AddArcChange(Changes& proposed,Point at,BoundarySurfaceCell cell,std::size_t contour,int side) const;
    // Keep only those material changes needed by the accepted walk graph.
    std::vector<Point> SelectBackAccess();
    // Optional inspection of a *single* rejected proposal, before undo.
    // The labels here come from a full traversal, independent of WalkRegions.
    struct WalkSample {
        Point at;
        int before,after,raw,height;
        std::size_t component,first,last;
    };
    std::optional<WalkRejection> Accept(const Changes& proposed,Changes& previous,
        std::vector<Point>* cut=nullptr,WalkPassageEvidence* evidence=nullptr,
        std::vector<WalkSample>* samples=nullptr);
    void Undo(const Changes& previous);
    void Report(std::ostream& output,bool statistics=false) const;
    // Read-only state check of every necessary passage, landing, terrace
    // circuit, direct transfer and bridge route. Unlike Accept it applies no
    // proposal and records no rejection counters; callers use it to describe
    // the committed state at a transaction checkpoint.
    struct StateRow {
        std::string_view kind;
        std::size_t id=0;
        Point first{}, last{};
        bool reachable=true;
        std::string_view reason;
    };
    std::vector<StateRow> Inspect();
    // Number of bank pairs disconnected even when every mutable cell
    // can take any playable level and every crossing is open.
    // A retained frame must still be unwalkable before shadow projection.
    // A surface hidden only by a neighbour can reopen during the edit.
    std::size_t OptimisticFailures(std::span<const Point> blocked,
        std::span<const Point> retained={}) const;
    // Stable identity of a witness point: the origin area that owns it.
    // Diagnostic lookup only; it never affects reachability or acceptance.
    std::optional<std::size_t> OriginId(Point at) const;
    std::optional<std::size_t> PassageId(Point first,Point last) const;
    std::vector<ShelfTransfer> Transfers() const { return {transfers_.begin(),transfers_.end()}; }

private:
    Changes contacts_; // sparse differences from the guide, after fixture lock
    bool heightCheck_=true,allowBackAccess_=false;
    Contact GuideContact(Point at) const;
    Contact Raw(Point at) const;
    std::optional<Point> Shadow(Point at,const Contact& cell) const;
    bool CanSurface(Point at,const Contact& cell) const;
    std::optional<Point> Detached(std::size_t i,const WalkRegions::Population& live);
    void Apply(const Changes& changes,Changes* previous,std::map<Point,int>* displaced);
    std::optional<LocalWalkGraph> graph_;
    std::optional<WalkRegions> regions_;
    const TerrainDraft& fixed_;
    std::vector<WaterBridgeRoute> bridgeRoutes_;
    std::vector<WalkRejection> bridgeIssuesAtStart_;
    struct Origin { Point center; int floor; std::vector<Point> deepest; };
    std::vector<Origin> origins_;
    std::map<Point,std::vector<Point>> approachRoom_;
    std::vector<std::pair<std::size_t,std::size_t>> passages_;
    // A reachability certificate only avoids redundant distance queries.
    // It has no footprint. Editing any of its cells invalidates the cache.
    struct Transfer : ShelfTransfer {
        std::vector<int> certificate;
        bool dirty=true;
    };
    std::vector<Transfer> transfers_;
    void BindTransfers(const HeightField& ground,std::span<const RampPlacement> ramps);
    struct Circuit {
        int level=0;
        std::vector<int> members;
        bool dirty=false;
        // A failed traversal can certify all winding increments by
        // vertex labels. The live graph may subsequently lose vertices
        // or temporarily acquire new ones, including on undo.
        std::vector<int> turns;
        std::set<int> added;
        bool ProvesNoCircuit(const LocalWalkGraph& graph,std::span<const Point> gaps);
    };
    std::vector<Circuit> circuits_;
    std::size_t circuitTraversals_=0,circuitProofs_=0;
    struct Crossing {
        std::size_t window;
        std::vector<int> certificate;
        bool dirty=false;
    };
    std::vector<Crossing> crossings_;
    std::size_t transferRejections_=0;
    std::size_t passageRejections_=0;
    std::size_t bridgeChecks_=0, bridgeRejections_=0;
};
}
