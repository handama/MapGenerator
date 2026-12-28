#pragma once

#include "TerrainRules/BoundaryRules.h"
#include "WaterPlan.h"
#include <map>
#include <variant>
#include <functional>

namespace NewGenerator
{
struct CurveCut;
struct MapCell;
struct FootprintAvoidance;
struct PathBridge;
struct WaterBridgePlacement;
struct PathPassage;
struct PathBridges;
struct RampPlan;
struct RampPlacement;
struct PathIntersection;
struct BridgeTravel;
using PathSurface=std::function<BoundarySurfaceCell(Point)>;

// The center can leave the diamond one row before the last visible lane.
struct PathEnd {
    Point terminal;
    CliffPort socket; // ordinary side of the seam
    const PathFixture* fixed=nullptr;
    std::size_t port=0;
    Point Origin() const { return terminal-fixed->ports.at(port).seam.cell; }
    CliffPort Mouth() const { return At(fixed->ports.at(port).seam,Origin()); }
    BoundaryFamily Material() const { return fixed->ports.at(port).family; }
    int Datum(int level) const { return fixed ? level-fixed->ports.at(port).elevation : level; }
    bool IsStop() const { return fixed && fixed->IsStop(); }
    // A shared landing has no intermediate edge on which to turn.
    bool AcceptsContact(Point landing,Point towardFixture) const {
        return !fixed || socket.cell!=landing || GridStep(socket.facing)==towardFixture;
    }
    // When a fixed ray leaves the axis, project the minimum bend
    // onto it. An offset still needs a transverse leg back to the
    // axis before the second contact. This is a station preference.
    bool CrowdsTurn(Point landing,Point towardFixture,const CliffRules& rules) const {
        if (!fixed) return false;
        const auto axis=GridStep(socket.facing);
        const Point forward=Point{}-towardFixture;
        const auto legs=GridLegLengths(socket.cell,Point{}-axis,landing,forward);
        if (!legs || legs->first<0 || legs->second<0) return false;
        const int bend=rules.TurnReach(Material(),axis,forward);
        const int finish=rules.TurnReach(Material(),forward,axis);
        const int across=std::abs(axis.x*forward.y-axis.y*forward.x);
        const int miss=std::max(0,bend-legs->first);
        if (!miss) return legs->second<finish;
        const int along=axis.x*towardFixture.x+axis.y*towardFixture.y;
        const auto offset=axis-Point{along*towardFixture.x,along*towardFixture.y};
        const auto returning=towardFixture-offset;
        const int recovery=rules.TurnReach(Material(),forward,returning);
        return legs->second<miss*(along+across)+recovery;
    }
    Point GroundContact() const { return IsStop() ? socket.cell : terminal; }
    bool operator==(const PathEnd&) const = default;
    static PathEnd AtBoundary(const MapDomain& domain,CliffPort socket,const CliffShape& shape,Point origin);
    static PathEnd ToBoundary(const MapDomain& domain,Point start,int facing,int lanes);
    static std::optional<PathEnd> Stop(const MapDomain& domain,std::span<const PathFixture> terminals,
        BoundaryFamily family,CliffPort anchor,const std::function<bool(Point)>& available,std::optional<int> gap={});
};

struct PathDensity {
    std::optional<int> highways,trails;
    int players=4,walking=0;
    int Highways() const { return highways.value_or(0); }
    int Trails() const { return trails.value_or(0); }
};

struct DistrictLink {
    int source,count,cells;
    Point center;
    std::array<CliffPort,2> ends{};
    bool straight=false;
};

struct DrawnRoad {
    bool highway;
    std::vector<Point> guide;
};

bool FollowsGridAxes(std::span<const Point> guide);
void ProjectDrawnRoads(const MapDomain& domain,std::span<DrawnRoad> roads);

// One continuous in-map part of an editable stroke. At a cut, retain
// the outward step even when the stroke bends on the last visible cell.
struct DrawnReach {
    std::vector<Point> stations;
    std::array<std::optional<Point>,2> outward;
};

struct PathDemand {
    std::variant<std::filesystem::path,DistrictLink,DrawnReach> source;
    PathProfile profile;
    bool access=false; // walking goals, no promised road between them
};

void AppendDrawnDemands(const MapDomain& domain,std::span<const DrawnRoad> roads,
    std::vector<PathDemand>& demands);

struct PathSection {
    std::size_t id;
    std::array<PathEnd,2> ends;
    int level;
    PathProfile profile;
    std::array<std::size_t,2> nodes;
    std::optional<int> finishLevel; // distinct demand before structural cuts
    int EndLevel(int end) const { return end ? finishLevel.value_or(level) : level; }
};

// Physical connectivity is derived from paired mouths. Node identifiers
// and neighboring walkable cells are not evidence of a transit.
struct PathIncidence {
    explicit PathIncidence(std::span<const PathSection> sections);
    struct Tip { std::size_t section; int end; };
    const PathSection& Section(std::size_t id) const { return *sections_.at(id); }
    std::map<std::pair<CliffPort,std::size_t>,Tip> moves;
    std::vector<int> connected,sameMaterial;
private:
    std::map<std::size_t,const PathSection*> sections_;
};

struct RouteTrip {
    std::size_t route;
    std::array<Point,2> goals;
    std::size_t order; // directed station before cuts, reference order afterwards
    bool reverse; // enters at the last physical mouth
    bool drawn=false;
};

// first is measured from this route's own start, in its travel direction.
// Opposing routes can name the same physical guide with different stations.
struct PathUse {
    std::size_t section;
    bool reverse=false;
    std::size_t first=0;
    int Begin() const { return int(reverse); }
    int End() const { return Begin()^1; }
};

using PathRoute=std::vector<PathUse>;

struct PathStamp {
    std::size_t node;
    const PathFixture* shape;
    Point origin;
    int level;
};

using PathTraces=std::map<std::size_t,std::vector<Point>>;

// Consecutive stations on one directed path. Positions use the
// original guide, so a later cut can still refer to either arm.
struct PathRun {
    enum Form { Land, LowBridge, HighBridge };
    Form form=Land;
    int level=0;
    bool operator==(const PathRun&) const = default;
};

class PathIntervals {
public:
    explicit PathIntervals(int size=0,PathRun initial={});
    int Size() const { return size_; }
    PathRun At(int station) const;
    void Set(CurveCut cut,PathRun run);
    CurveCut Range(int station) const;
    void Anchor(CurveCut cut,PathRun run);
    bool AnchorGrade(std::span<const Point> line,Point upper,Point lower);
    std::optional<int> NextLand(int from,int direction) const;
    bool AllowsDeck(int first,int last) const;
    PathIntervals Slice(CurveCut cut) const;
    const auto& Starts() const { return starts_; }
    const auto& Anchors() const { return anchors_; }
    // One source per low run. An elevated reach has independent
    // faces at its two physical ends. Zero means a dry cliff.
    int Channel(int at) const { return channels_.at(At(at).form==PathRun::LowBridge ? Range(at).first : at); }
    void BindChannel(int at,int owner) {
        const auto kind=At(at).form;
        if (kind==PathRun::Land || (kind==PathRun::LowBridge && !owner)) throw std::logic_error("missing water source");
        if (!channels_.emplace(at,owner).second) throw std::logic_error("bridge face already assigned");
    }
    const auto& Piers() const { return piers_; }
    void AddPier(int station) {
        if (At(station).form!=PathRun::HighBridge) throw std::logic_error("support outside its deck");
        piers_.insert(station);
    }
private:
    int size_;
    std::map<int,PathRun> starts_;
    std::set<int> anchors_,piers_;
    std::map<int,int> channels_;
};

// Only the directed guide exists before paving.
class PathCurve {
public:
    std::size_t Id() const { return id_; }
    PathSection Section() const { return {id_,ends_,level_,profile_,nodes_,finishLevel_}; }
    std::span<const Point> Guide() const { return guide_; }
    void VisitFootprint(const CliffRules& rules,const std::function<void(Point)>& visit,
        std::span<const Point> interval={}) const;
    std::optional<int> Project(CliffPort ray) const;
    std::array<Point,2> TravelGoals(const MapDomain& domain) const;
    const std::array<PathEnd,2>& Ends() const { return ends_; }
    CliffPort Entry() const { return ends_[0].socket; }
    CliffPort Exit() const { return ends_[1].socket; }
    const PathProfile& Profile() const { return profile_; }
    const std::array<int,2>& RetainedBalance() const { return retainedBalance_; }
    int Level() const { return level_; }
    int EndLevel(int end) const { return end ? finishLevel_.value_or(level_) : level_; }
    bool Closed() const { return closed_; }
    bool HasFixtures() const { return ends_[0].fixed || ends_[1].fixed; }
    bool StraightAxis(int first,int last) const;
    bool AllowsSupport() const { return allowSupport_; }
    const PathIntervals& Intervals() const { return intervals_; }
    bool Movable(int end) const { return !closed_ && !ends_[end].fixed && exits_[end].movable; }
    // Before projection this is an intention. On a resolved guide the
    // actual end interval is authoritative, even over a dry bank.
    bool PrefersHighExit(int end) const {
        if (intervals_.Size()) return !ends_[end].fixed &&
            intervals_.At(end ? intervals_.Size()-1 : 0).form==PathRun::HighBridge;
        return exits_[end].preferred;
    }
    bool CarriesDeck(std::span<const Point> reach) const {
        return !underpasses_.empty() && std::ranges::any_of(reach,[&](Point p){return underpasses_.contains(p);});
    }
    bool LevelOnly() const { return levelOnly_; }
    int Range() const { return range_; }
    std::span<const Point> Excluded() const { return excluded_; }

private:
    friend class PathGraph;
    static std::vector<Point> OpenGuide(CliffPort start,CliffPort finish);
    void Through(const PathCurve& carrier);
    void KeepGuide(std::size_t first,std::size_t past);
    void SetShoreStop(int end,const PathEnd& stop,int level);
    void ReadTerminalLevels(const HeightField& domain) {
        // After projection the two ends belong to the road intervals.
        if (intervals_.Size()) return;
        const auto at=[&](const PathEnd& tip) {
            return domain.Level(tip.GroundContact());
        };
        if (!ends_[0].fixed || ends_[0].IsStop()) level_=at(ends_[0]);
        if (!ends_[1].fixed || ends_[1].IsStop()) finishLevel_=at(ends_[1]);
    }
    static PathCurve ReadDemand(const MapDomain& domain,std::size_t id,const PathDemand& demand,
        std::span<const PathFixture> fixtures,std::optional<std::size_t>& target);
    PathCurve(std::size_t id,const PathProfile& profile)
        : id_(id),source_(id),nodes_{2*id,2*id+1},profile_(profile) {}
    std::size_t id_,source_,first_=0;
    // Part of the original guide inside a junction, up to its anchor.
    std::array<std::size_t,2> inset_{};
    std::array<std::size_t,2> nodes_;
    PathProfile profile_;
    std::array<PathEnd,2> ends_{};
    // Centreline credit on the far side of each retained editor seam.
    std::array<int,2> retainedBalance_{};
    struct ExitBinding {
        bool preferred=false;
        bool movable=false; // belongs to this end, even after splitting a route
    };
    std::array<ExitBinding,2> exits_{};
    PathIntervals intervals_;
    std::optional<Point> shortcut_; // down-going contact of a surveyed dry crossing
    std::set<Point> underpasses_;
    std::array<std::string,2> reasons_{};
    std::vector<Point> guide_;
    std::vector<Point> excluded_;
    std::optional<std::size_t> via_;
    bool closed_=false,levelOnly_=false,allowSupport_=false;
    bool drawn_:1=false,clipStops_:1=false;
    int level_=0, range_=2;
    std::optional<int> finishLevel_;
};

RampPlacement RoadGrade(const PathCurve& path,int station,const CliffRules& rules);

struct BridgeIsland {
    std::size_t a,b;
    FixtureId Heads() const { return {FixtureId::IslandHead,a,b}; }
    std::set<FixtureId> spans;
};
using BridgeIslands=std::map<Point,BridgeIsland>;

class PathGraph {
public:
    // The retained images already own the far half of each interface.
    static PathGraph BetweenSockets(MapDomain& map,const PathProfile& profile,int level,
        std::array<CliffPort,2> mouths,std::vector<Point> guide,std::array<int,2> retained,
        std::optional<PathEnd> exit={});
    void ReserveBankSeats(const TerrainPlan& terrain,const PathBridges& bridges,
        const std::set<Point>& clearance,const CliffRules& rules,std::vector<bool>& reserve,FixedSpace& seats,
        const std::filesystem::path& directory) const;
    void PlanWoodBridges(TerrainPlan& terrain,const RampPlan& ramps,std::span<const WaterBridgePlacement> waterBridges,
        PathBridges& bridges,const std::set<Point>& clearance,const CliffRules& rules,int density,std::uint32_t seed,
        const std::filesystem::path& directory);
    void ServeIslandLinks(TerrainPlan& terrain,PathBridges& bridges,std::set<Point>& clearance,
        const CliffRules& rules);
    void PlanTrails(TerrainPlan& terrain,RampPlan& ramps,std::span<const WaterBridgePlacement> waterBridges,
        PathBridges& bridges,std::set<Point>& clearance,const CliffRules& rules,int density,int wave,std::uint32_t seed,
        const std::filesystem::path& directory);
    bool CanJoinTrail(const HeightField& domain,const PathCurve& host,int station,Point start,
        std::span<const PathFixture> fixtures,CurveCut& occupied) const;
    void PlanHighways(const TerrainPlan& terrain,const CliffRules& rules,int density,std::uint32_t seed,
        const std::filesystem::path& directory,RampPlan* plan=nullptr,std::span<const Point> upperRoute={},
        std::span<const Point> crossings={},std::span<const std::pair<Point,Point>> chords={},int districtStride=1);
    static PathMaterials Materials(std::span<const PathDemand> demands);
    static PathGraph Plan(const HeightField& domain,std::span<const PathDemand> demands,
        std::span<const PathFixture> terminals);
    std::optional<TerrainPlan> PlanSupports(const TerrainPlan& landscape,const CliffRules& rules,const std::filesystem::path& directory,PlateauLimits limits,int remaining,std::uint32_t seed) const;
    PathBridges PlanElevated(TerrainPlan& landscape,BridgeIslands& islands,const CliffRules& rules,
        const std::filesystem::path& directory,std::uint32_t seed);
    std::vector<PathPassage> PlanAccess(TerrainPlan& landscape,const RampPlan& ramps,PathBridges& spans,const PathBridges& elevated,
        const CliffRules& rules,const std::filesystem::path& directory);
    void FinishContacts(TerrainPlan& landscape,RampPlan& ramps,PathBridges& spans,
        const PathBridges& elevated,std::span<PathPassage> pending,const CliffRules& rules,
        const std::filesystem::path& directory);
    std::span<const PathBridge* const> AccessLinks() const { return accessLinks_; }
    void BindAccess(std::size_t request,PathBridge& link,class LocalWalkGraph& ground,const CliffRules& rules,
        std::vector<bool>* occupied=nullptr);
    std::span<const PathCurve> AccessRequests() const { return access_; }
    bool HasUnpairedAccess() const { return !unpaired_.empty(); }
    void PlanSupplement(MapDomain& domain,const LocalWalkGraph& terrain,std::span<const MapCell> cells,std::span<const int> wet,
        const std::vector<bool>& reserved,
        std::span<const Contour> rims,PathBridges& spans,const CliffRules& rules,const std::filesystem::path& directory);
    void PlanWaterExits(const HeightField& ground,const CurveRegionValues& wet,const CliffRules& rules,
        const std::filesystem::path& directory);
    void BindStreetEnds(const TerrainPlan& terrain,std::span<const PathFixture> fixtures,bool drawn);
    void PlanJunctionSites(HeightField& domain,std::span<const PathFixture> fixtures,
        const std::filesystem::path& directory);
    void CheckRoadSpace(const TerrainPlan& terrain,const CliffRules& rules,
        const std::filesystem::path& directory) const;
    void DeclareSites(HeightField& domain) const;
    void PlanIntervals(const TerrainPlan& terrain,const CliffRules& rules,
        const std::filesystem::path& directory,std::uint32_t seed);
    BridgeIslands PlanBridgeIslands(TerrainPlan& landscape,const RampPlan& plan,
        const CliffRules& rules,const std::filesystem::path& directory,std::uint32_t seed);
    void ProjectJunctions(const TerrainPlan& landscape,const BridgeIslands& islands,const PathBridges& elevated,const CliffRules& rules,const std::filesystem::path& directory);
    void PlanLinks();
    void ClearJunctions(TerrainPlan& landscape,const RampPlan& plan,const PathBridges& elevated,
        const CliffRules& rules,const std::filesystem::path& directory);
    bool DrawnNode(std::size_t node) const;
    bool HasNewRoutes() const { return originals_.size()<routes_.size(); }
    bool HasProposals() const { return !proposals_.empty(); }
    void AttachBranches(const MapDomain& domain,std::span<const PathFixture> fixtures);
    bool Withdraw(std::size_t route);
    std::vector<RouteTrip> PassageGoals(const MapDomain& domain,std::size_t node,bool drawnOnly=false) const;
    void Confirm(const HeightField& ground,std::span<const MapCell> committed={}) const;
    std::vector<PathStamp> FixedNodes(std::size_t firstSection=0) const;
    void DeclareNodes(MapDomain& map) const;
    std::span<const PathRoute> Routes() const { return routes_; }
    void Save(const MapDomain& domain,const std::filesystem::path& directory,const std::string& prefix) const;
    std::set<Point> OpenShoulders(const MapDomain& ground,const CliffRules& rules) const;
    std::span<const PathCurve> Sections() const { return sections_; }
    // Paving binds the native ends without rewriting a confirmed guide.
    void RecordPaving(std::span<const PathSection> sections);
    std::span<const PathSection> PavedSections() const { return paved_; }
    bool HasFixtures() const;
    void SavePathSections(const MapDomain& domain,const std::filesystem::path& directory,const std::string& prefix,
        std::span<const PathSection> sections,std::span<const PathRoute> routes,const PathTraces& traces) const;

private:
    friend std::set<Point> PreparePathClearance(PathGraph&,TerrainPlan&,RampPlan&,PathBridges&,std::span<PathPassage>,const PathBridges&,const CliffRules&,const std::filesystem::path&,bool);
    // The same bank may have many straight crossings. Pick one per
    // island pair, with the two landings on each island priced together.
    struct IslandRoads {
        struct Leg { Point from,to; std::vector<Point> guide; };
        int density=0;
        std::uint32_t seed=0;
        std::vector<int> order;
        std::vector<Leg> legs;
        std::vector<std::vector<Leg>> runs;
        std::set<Point> throughDecks;
        std::map<Point,bool> demand;
        std::vector<PathCurve> local;
        std::vector<Point> spokes;
        Point hub{};
        bool Wants(Point at) const;
        void RequestCircuit(const WaterPlan& water);
        bool FitHub(const TerrainPlan& terrain,const CliffRules& rules,const std::set<Point>& clearance,
            std::span<const BankApproach> sites,std::span<const PathBridge* const> bridges,
            std::map<std::pair<int,int>,std::size_t>& selected);
        void Fit(const TerrainPlan& terrain,const CliffRules& rules,const std::set<Point>& clearance,
            std::span<const BankApproach> sites,std::span<const PathBridge* const> bridges,
            std::vector<std::vector<std::size_t>>& groups,
            const std::function<bool(std::size_t,std::size_t)>& conflict,
            const std::function<bool(std::span<const std::size_t>)>& connects);
    } islandRoads_;
    static std::optional<PathCurve> BankArm(const TerrainPlan& terrain,const PathBridge& link,
        std::size_t side,const FixedSpace& other,const std::set<Point>& clearance,const CliffRules& rules);
    void AlignDrawnCrossings(const TerrainPlan& terrain);
    bool BindJunction(const MapDomain& map,std::span<PathCurve> arms,std::span<const PathFixture> fixtures) const;
    void AddBankArm(TerrainPlan& terrain,PathCurve& arm,PathBridge& link,
        std::set<Point>& clearance,const CliffRules& rules);
    struct BankContact { std::size_t section; Point at; int end; };
    std::vector<BankContact> BankContacts(const PathCurve& arm) const;
    bool NeedsBankContact(const TerrainPlan& terrain) const;
    bool JoinBankArm(TerrainPlan& terrain,const PathCurve& arm,std::size_t node,
        std::set<Point>& clearance,const CliffRules& rules);
    bool BindIslandRoads(TerrainPlan& terrain,PathBridges& bridges,std::set<Point>& clearance,const CliffRules& rules);
    struct WoodSurvey;
    WoodSurvey SurveyWood(const TerrainPlan& terrain,const std::set<Point>& clearance,
        const CliffRules& rules,const std::filesystem::path& directory) const;
    void SurveyAccess(MapDomain& ground,const LocalWalkGraph& terrain,const PathSurface& surface,std::span<const Contour> rims,
        std::vector<BridgeTravel> network,PathBridges& spans,const CliffRules& rules,
        const std::filesystem::path& directory,std::span<const MapCell> cells={},std::vector<bool> occupied={});
    void VisitPathEdges(std::span<const PathCurve> sections,const MapDomain& ground,const PathSurface& surface,
        const std::function<void(const PathCurve&,std::size_t,Point,Point)>& visit) const;
    std::vector<PathIntersection> Intersections(std::span<const PathCurve> sections,const MapDomain& ground,
        const PathSurface& surface,std::span<const Contour> rims) const;
    std::vector<PathPassage> ProposePassages(std::span<const PathIntersection> hits,
        const MapDomain& domain,const PathSurface& surface,std::span<const Contour> rims,
        const CliffRules& rules,const std::vector<bool>& locked,const PathBridges& elevated) const;
    std::vector<PathPassage> RebindPassages(std::span<const PathPassage> pending) const;
    std::pair<std::size_t,std::size_t> InsertPassage(std::size_t section,const PathFixture& image,Point origin,int datum);
    static std::optional<Point> CommonEnd(std::span<const Point> a,std::span<const Point> b,Point start);
    struct Proposal {
        std::size_t target;
        // A new external demand, or an existing route which continues across.
        std::variant<PathCurve,std::size_t> incoming;
        std::optional<Point> contact{};
        std::size_t common=0;
    };
    struct Change {
        std::size_t target;
        Point goal;
        std::string result;
        std::optional<Point> origin;
        const PathFixture* candidate=nullptr;
        int first=-1,last=-1;
        std::optional<std::size_t> other{};
        int otherFirst=-1,otherLast=-1;
        std::optional<Point> overlap{};
        bool applied=false;
    };
    struct BendSpace {
        const HeightField& map;
        const CurveRegionValues& wet;
        const CliffRules& rules;
        std::map<Point,std::size_t> near;
        BendSpace(const HeightField& ground,const CurveRegionValues& water,const CliffRules& catalog,
            std::span<const PathCurve> routes);
        void Refresh(std::span<const PathCurve> routes);
        void Aim(const PathCurve& line,Point shift,CurveCut reach,std::span<CurveCut> bends,bool join=false) const;
    };
    struct ContactSpace {
        Point at,origin;
        const PathFixture* shape;
        std::set<Point> footprint;
        std::optional<std::size_t> upper{};
        int level=0;
        FixedSpace Space() const;
    };
    // The original route ids survive section cuts. A layered crossing
    // consumes no junction; its lower road still claims its own lanes.
    std::map<std::pair<std::size_t,std::size_t>,ContactSpace> sites_;
    const ContactSpace* Site(std::size_t a,std::size_t b) const;
    void SaveIntervals(const std::filesystem::path& file) const;
    void VisitNodeCells(std::span<const PathStamp> stamps,
        const std::function<void(std::size_t,Point,int,bool)>& add) const;
    std::optional<ContactSpace> ContactOf(const PathCurve& line,const PathCurve& other,
        std::span<const PathFixture> fixtures) const;
    static constexpr int MergeDistance=8;
    static std::vector<Point> ShiftLeg(std::span<const Point> line,int first,int last,Point from,Point to);
    std::size_t Slot(std::size_t id) const;
    const PathCurve& OriginalOf(const PathCurve& part) const {
        return part.source_<originals_.size() ? originals_[part.source_] : sharedHighways_.at(part.source_);
    }
    const PathCurve& Part(std::size_t id) const { return sections_[Slot(id)]; }
    PathCurve& Part(std::size_t id) { return sections_[Slot(id)]; }
    const PathCurve* Locate(std::size_t target,std::optional<Point> contact) const;
    std::size_t Split(std::size_t target,std::size_t id,CurveCut cut,std::size_t node,
        std::span<const PathEnd> joins,std::optional<PathUse> shared={});
    Change ShareSection(const MapDomain& domain,const PathCurve& line,const PathCurve& incoming,
        std::array<Point,2> limits,std::span<const PathFixture> fixtures);
    Change InsertJunction(const MapDomain& domain,Proposal& proposal,std::span<const PathFixture> fixtures);
    std::size_t nextNode_=0;
    std::vector<PathCurve> sections_;
    std::vector<PathSection> paved_;
    // Keep the uncut guides and per-demand constraints independently of
    // entity ownership, so releasing a user never requires replanning.
    std::vector<PathCurve> originals_,access_;
    // Intact itineraries of highways already split at both banks
    // before the single physical deck enters the interval survey.
    std::map<std::size_t,PathCurve> sharedHighways_;
    std::set<RimEdge> bridgeHeads_;
    void ClearBankApproaches(HeightField& ground,CurveRegionValues& wet,std::vector<RegionGuide>& regions,
        std::vector<Contour>& relief,WaterPlan& water,const FixedSpace& references,const std::filesystem::path& directory) const;
    void SeparateAtWater(std::size_t route,Point at,const HeightField& domain,
        const CurveRegionValues& wet,const CliffRules& rules,std::ofstream& log);
    // Elevation changes are keyed by the original route and station.
    // Actual range on the working ramp plan, including an empty
    // range when the crossing is shared by the whole group.
    struct GradePeers { std::size_t first,count; };
    std::map<std::pair<Point,int>,GradePeers> gradePeers_;
    // A coordinated route traverses the same ordered boundaries as its
    // next image. A mirror can retain or reverse station order.
    // Deck choices refer to the original down-going stations only.
    // A surveyed deck is a choice on an individual route. Only a
    // nontrivial map action also requires a corresponding return route.
    std::map<std::size_t,std::set<Point>> highwayDecks_;
    struct ReturnRoute { std::size_t partner; bool reversed=true; };
    std::map<std::size_t,ReturnRoute> returns_;
    using GradeKey=std::pair<Point,int>;
    std::map<GradeKey,GradeKey> partners_;
    void RelatePassages(std::span<PathPassage> crossings,const TerrainPlan& terrain);
    std::map<std::pair<std::size_t,std::size_t>,int> grades_;
    void ReadPlanes(const PathCurve& line,const HeightField& domain,const CurveRegionValues& wet,
        std::span<const Contour> rims,const std::set<Point>& axis);
    std::vector<BridgeTravel> RequiredTravel(const MapDomain& domain,std::span<const PathPassage> requests,
        std::vector<RampPlacement>& ramps) const;
    int StationLevel(const PathCurve& part,std::size_t station) const;
    std::vector<const PathBridge*> accessLinks_;
    std::vector<std::size_t> unpaired_; // no pair of banks on the original guide
    struct Service { PathBridge* link; int side; };
    std::map<std::size_t,Service> services_;
    void ReleaseService(std::size_t route);
    std::map<std::size_t,DistrictLink> districts_;
    std::vector<PathRoute> routes_;
    std::vector<Proposal> proposals_;
    std::vector<Change> changes_;
};

// Faces crossed on the original directed arcs, in section order.
// Several faces can meet at one station on a diagonal.
struct PathIntersection {
    std::size_t section,station,contour,edge;
    Point from,to;
    int fromLevel,toLevel,fromOwner,toOwner;
    bool fixedBank=false;
};
std::span<const PathIntersection> BankInterval(std::span<const PathIntersection> hits);
bool PlotNeedsLevelRoad(const PathCurve& path,const PathIntervals& plan,int station,int level,
    const WaterPlan& water,const CliffRules& rules);
void ProjectPathStations(const PathCurve& path,PathIntervals& plan,const TerrainPlan& terrain,
    const CliffRules& rules,FixedSpace& occupied,std::uint32_t seed);
bool PlannedDeck(const PathCurve& path,std::span<const PathIntersection> reach);
bool NeedsElevatedSpan(const PathCurve& path,std::span<const PathIntersection> interval);
bool ShortBankGap(const PathCurve& path,std::span<const PathIntersection> interval);
bool PreferBridge(std::span<const PathIntersection> interval,std::uint32_t seed);
void SavePathIntersections(const std::filesystem::path& directory,std::span<const PathIntersection> crossings,
    const char* file="path-intersections.tsv");
void SavePassageBindings(const std::filesystem::path& directory,std::span<const PathIntersection> crossings,
    const RampPlan& plan);
void SavePathClearance(const std::filesystem::path& directory,const std::set<Point>& footprint,
    const FootprintAvoidance& edit,const std::map<Point,std::string>& owners,std::span<const CurveFootprint> faces,
    const HeightField& ground,const CurveRegionValues& wet,std::span<const Contour> original);

std::set<Point> PreparePathClearance(PathGraph& path,TerrainPlan& landscape,
    RampPlan& plan,PathBridges& spans,
    std::span<PathPassage> pending,const PathBridges& elevated,const CliffRules& rules,const std::filesystem::path& directory,
    bool requireBenefit=true);

void SaveConnectionPorts(const std::filesystem::path& file,const RampPlan& plan,const PathBridges& spans);
void VerifyPath(const MapDomain& domain,const CliffRules& rules,std::span<const MapCell> decoded,
    const PathGraph& paths,const std::filesystem::path& directory,std::span<const RampPlacement> ramps,
    std::span<const std::uint8_t> slopes={});
}
