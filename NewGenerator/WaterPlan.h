#pragma once

#include "CurveConnections.h"
#include "StartPlan.h"
#include <algorithm>
#include <set>

namespace NewGenerator
{
enum class WaterKind { River, Lake, Coast };
enum class WaterLayout { Inland, BroadLake, Inlet, Coastal, FourCorners, Archipelago, Continent, TeamContinent };
std::string_view LayoutName(WaterLayout layout);

struct RiverBankWidth {
    Point at;
    int width;
};

struct WaterBody {
    WaterKind kind;
    std::vector<Point> course;
    std::vector<Contour> rims;
    std::vector<std::vector<Point>> tributaries;
    std::vector<std::vector<Point>> joinedRivers;
    std::vector<RiverBankWidth> bankWidths;
    bool containsLake=false;
    std::vector<Point> lakeMouths={};
    int level=0;
    std::size_t system=0;
    // Basin provenance for constrained island ranges. A structure
    // using the whole water body is tested on its actual remainder.
    std::vector<Contour> lakeBasins{};
    // Sea lobes before the channel union. A shared water owner never
    // extends the buildable sea up a river or tributary.
    std::vector<Contour> seaBasins{};
    // An automatic outlet can slide once along its original opening.
    // Keep its provenance after binding. A sample beyond LocalSize is
    // still a guide there, but does not force an isolated water cell.
    struct Outlet {
        Point lip;
        enum State { Free, Placed, Bound } state=Free;
    };
    std::map<Point,Outlet> openMouths{};
    // An exchangeable pair of outlets has no preferred upstream
    // end. A single drop would change the two terminal roles.
    bool reversible=false;
    bool equalHeadwaters=false;
    bool CarriesReach(std::span<const RegionSpan> part,std::optional<Point> released={}) const;
    void BindOutlets(const std::set<Point>& pending={}) {
        for (auto& [end,outlet] : openMouths)
            if (!pending.contains(end)) outlet.state=Outlet::Bound;
    }
    // A river generated into a lake targets the receiving region.
    // The surveyed end lies inside it. It is not a fixed junction.
    bool EndsInBasin(Point at) const {
        return std::find(lakeMouths.begin(),lakeMouths.end(),at)!=lakeMouths.end()
            && Covers(lakeBasins,at);
    }
    bool HoldsEndpoint(const MapDomain& map,Point at) const {
        if (std::find(lakeMouths.begin(),lakeMouths.end(),at)!=lakeMouths.end())
            return !Covers(lakeBasins,at);
        const auto found=openMouths.find(at);
        return found==openMouths.end() || found->second.state!=Outlet::Bound || map.InsideLocalSize(at,level);
    }
};

struct PrimaryIsland {
    Point center;
    int players,target,area;
    std::vector<Contour> rims;
    std::optional<WaterBody> spring;
    int chord=0;
    int relayPeer=0;  // one-based image of a bridge relay, zero for an original coast
};

struct IslandSurvey {
    std::size_t host;
    Point center;
    int width,height,budget,target,area,raised;
    const char* result;
};

struct LakeIsland {
    std::size_t host, relief, bank, firstJunction, junctions;
    int level, area, raised;
    Contour rim;
};

// Survey clearance of a native shore, dry beach and usable bank.
inline constexpr int ShoreClearance=6;
// Includes the maximum lateral correction before paving.
int PlayableBankRoom();

struct BankApproach {
    Point a,b;
    int from,to,length,slack=0;
    // Travel from each home on a bank to its dry landing. A neutral
    // island uses its common inland anchor. Empty at geometric survey.
    std::array<std::vector<int>,2> access{};
    // Two dry rows for the beach, two for the native mouth, two for
    // the flat bank. The three-lane axis needs one spare row either side.
    static constexpr int Apron=ShoreClearance,HalfWidth=2,Setback=2;
    bool Overlaps(Point first,Point last,int margin) const;
};

struct WaterPlan {
    static std::set<Point> ExposedApron(const MapDomain& domain,const FixedSpace& space);
    static std::map<FixtureId,std::set<Point>> ExposedAprons(const MapDomain& domain);
    std::vector<WaterBody> regions;
    // Indices into regions. A single central body maps to itself.
    std::vector<std::vector<std::size_t>> basinGroups;
    std::vector<Contour> shores;
    // Explicit external claims only. Surveyed basins and samples
    // never become a second set of reservations on the tile grid.
    std::set<Point> anchors;
    std::vector<RegionSpan> SurveyExtent(const MapDomain& map) const;
    std::vector<bool> FixtureLocks(const MapDomain& map) const;
    // Sparse attachment points on the current directed faces.
    std::set<Point> RetainedEndpoints(const MapDomain& domain) const;
    std::map<Point,std::size_t> junctionOwner;
    std::vector<bool> GuideLocks(const MapDomain& ground) const;
    WaterLayout layout=WaterLayout::Inland;
    int target=0, area=0;
    std::vector<BoundaryJunction> junctions;
    void DeclareContacts(MapDomain& map,const CliffRules& rules) const;
    std::set<RimEdge> sharedEdges;
    std::set<RimEdge> SharedBanks(const MapDomain& map,std::span<const RegionGuide> relief,
        std::span<const std::size_t> absorbed={}) const;
    // Original dry rims of divided waterfall islands. The ports cut
    // each rim into a high bank and a low bank on the next revision.
    std::vector<Contour> dropIslands;
    std::vector<PrimaryIsland> primary;
    StartPlan settlement;
    std::vector<BankApproach> approaches;
    void SurveyApproaches(const HeightField& map);
    // Components are labelled from the directed dry faces at bridge
    // planning. No ground is stamped, locked or painted by a reach test.
    CurveRegionValues islandGroups;
    bool independentCoasts=false;
    int startArea=0;
    // Locations where a full growth envelope did not fit. Constrain
    // discretionary guide variation only, never native piece selection.
    std::vector<RegionSpan> compactStarts;
    std::vector<RegionSpan> GrowthRoom(const MapDomain& map,std::span<const RegionGuide> terraces,int cliffDensity);
    // Which original mainland lies at either end of a proposed crossing?
    bool ChangesIsland(std::span<const Point> line,int first,int last) const;
    static constexpr int FullConnectivity=80;
    bool AllowsLink(const MapDomain& map,Point a,Point b) const {
        if (islandGroups.empty()) return true;
        if (!map.Contains(a) || !map.Contains(b)) return false;
        const auto x=islandGroups[map.Index(a)],y=islandGroups[map.Index(b)];
        return x && x==y;
    }
    std::vector<LakeIsland> islands;
    std::vector<IslandSurvey> islandSurvey;
    bool enforceDesignTargets=true;
    // Geometry reviews can retain separate reaches. The directed rims
    // and the actual ports of every reach are still mandatory.
    bool requireContinuity=true;
    void CheckConnections(const HeightField& map,const char* context) const;
    // During structural planning the shared edges own the cut, with
    // no transition frames, approach locks or native ports yet.
    bool openContacts=false;
    // A support can move either end of an unfinished bank. Only
    // those owners carry an outstanding reach check to final binding.
    std::set<int> pendingBankReach;
    // Upper and lower river owners only. The section is derived from
    // their current common rim; neither bank has a native seat yet.
    std::vector<std::pair<std::size_t,std::size_t>> drops;
    std::vector<RimEdge> DropLine(std::size_t upper,std::size_t lower) const;
    void CheckDropIslands(const MapDomain& map,std::span<const int> wet) const;
    std::vector<Contour> GuideArcs(std::vector<Contour> guides) const;
    std::vector<FixedSeam> BoundarySeams() const;
};

// A planning transaction owns one set of directed boundaries, their
// region queries and the declarations on this map. A draft is published
// as a unit. Source banks are provenance, never a second active layout.
struct TerrainPlan {
    HeightField levels;
    std::vector<RegionGuide> regions;
    std::vector<Contour> relief;
    WaterPlan water;
    CurveRegionValues wet;
    std::vector<RimEdge> relayBanks;
    std::vector<Contour> sourceBanks;

    // The common editor addresses a local copy, relief first. Refresh
    // it only from the current owner after publishing an edit.
    std::vector<Contour> Boundaries() const {
        auto rims=relief;
        rims.insert(rims.end(),water.shores.begin(),water.shores.end());
        return rims;
    }
};

// Add one original, unsplit body through the common shape and shoreline checks.
std::optional<Point> TransitionConflict(const WaterPlan& water,const FixedSpace& space,
    std::set<std::size_t>* affected=nullptr);
int PlanBody(const HeightField& boundary,WaterPlan& plan,WaterBody region,
    std::span<const RegionSpan> clearings={});
void CloseNarrowGaps(const MapDomain& map,std::vector<Contour>& rims);
enum class TributarySource { MapEdge, Spring };
std::optional<WaterBody> JoinTributary(const HeightField& map,const WaterBody& river,
    WaterBody branch,int branchWidth,int areaLimit,TributarySource source=TributarySource::MapEdge);
std::vector<PrimaryIsland> AllocateIslandSpace(const HeightField& map,const StartPlan& schedule,
    int target,int allowance,std::uint32_t seed);
WaterPlan PlanIslandSea(const HeightField& map,WaterLayout layout,int water,int players,int area,
    int connectivity,std::uint32_t seed);
int StartingEnvelope(int area);
std::pair<int,int> SizeForStarts(bool islands,int count,int area,int water,std::uint32_t seed);
struct RegionalPlan;
WaterPlan PlanWaterGuides(const HeightField& boundary,int density,int cliffDensity,std::uint32_t seed,
    StartPlan& settlement,int area,RegionalPlan& drawing,int highways=0);
WaterPlan PlanWaterGuides(const HeightField& boundary,int density,int cliffDensity,std::uint32_t seed,
    std::span<const StartPlan::Slot> homes={});
CurveRegionValues DescribeWaterOwners(const MapDomain& ground,const WaterPlan& plan);
bool WaterBodyConnected(const HeightField& map,const WaterBody& body);
std::vector<RegionSpan> ChannelReturns(const MapDomain& map,const WaterBody& body,
    const std::vector<RegionSpan>& removed,const std::vector<bool>& locks);
// Generated water exits that would lose the entire original opening
// to an object and its required dry face.
std::set<Point> CoveredWaterOutlets(const MapDomain& map,const WaterPlan& water,
    const CurveRegionValues& wet,const std::set<Point>& footprint);
// Bind an entire bank return to the incident side of this basin.
// A flat attachment requires an actual shore, including for an island.
std::optional<ArcAnchor> BankSide(std::span<const Contour> rims,std::size_t basin,int side);

// A branch may slide only on the parent reach to which it is already
// attached. An unbound generated mouth can move within its original
// opening on the same map edge. All other endpoints stay fixed.
// An edit that can carry the old outlet supplies its return faces.
// Supply the original footprint to distinguish the required dry face
// from the second row where the retained side can still reach the rim.
void ProjectWaterJoins(const MapDomain& ground,WaterPlan& water,const CurveRegionValues& wet,
    const std::set<Point>& occupied,const std::vector<bool>& locks={},
    CurveFootprints* returns=nullptr,std::span<const CurveFootprint> footprint={},
    std::span<const Contour> incident={});
void ProtectWaterEndpoints(const MapDomain& ground,const WaterPlan& plan,std::vector<bool>& locks);
void RejoinRegionEdits(const HeightField& ground,std::vector<RegionGuide>& regions,WaterPlan& water,
    std::span<const Contour> original,std::span<const Contour> edited,const FootprintAvoidance& edit);
// During joint planning, keep every source addressable until the
// caller publishes all pending unions and reindexes island references.
void RejoinRegionEdits(const HeightField& ground,std::vector<RegionGuide>& regions,WaterPlan& water,
    std::span<const Contour> original,std::span<const Contour> edited,const FootprintAvoidance& edit,
    std::vector<std::size_t>& absorbed);
void RejoinBankEdits(const HeightField& ground,WaterPlan& plan,std::span<Contour> banks);
bool FinalizeBankGuides(HeightField& ground,WaterPlan& plan,CurveRegionValues& wet,
    const std::vector<bool>& locks);
void RebuildWaterGuides(const HeightField& boundary,WaterPlan& water);
void ShapeLandings(const HeightField& map,WaterPlan& water,std::span<const Point> anchors);
void CheckWaterRegions(const HeightField& ground,std::span<const int> levels,const std::vector<int>& wet);

// One forest of complete crossing groups. Use the same coast identities
// for initial geometric approaches and for the later physical deck survey.
CurveRegionValues IslandBankValues(const MapDomain& map,const WaterPlan& plan);
void CenterIslandCrossing(const MapSymmetry& action,Point& first,Point& last);
std::vector<std::vector<std::size_t>> SelectIslandCrossings(const MapDomain& map,const WaterPlan& plan,
    std::span<const BankApproach> choices,const std::function<bool(std::size_t,std::size_t)>& conflict={},
    const std::function<bool(std::span<const std::size_t>)>& connects={});
}
