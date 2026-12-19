#pragma once

#include "CurveConnections.h"
#include <algorithm>
#include <set>

namespace NewGenerator
{
enum class WaterKind { River, Lake, Coast };
enum class WaterLayout { Inland, BroadLake, Inlet, Coastal, FourCorners };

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

struct WaterPlan {
    static std::set<Point> ExposedApron(const MapDomain& domain,const FixedSpace& space);
    static std::map<FixtureId,std::set<Point>> ExposedAprons(const MapDomain& domain);
    std::vector<WaterBody> regions;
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
int PlanBody(const HeightField& boundary,WaterPlan& plan,WaterBody region);
WaterPlan PlanWaterGuides(const HeightField& boundary,int density,int cliffDensity,std::uint32_t seed);
CurveRegionValues DescribeWaterOwners(const HeightField& ground,const WaterPlan& plan);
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
void CheckWaterRegions(const HeightField& ground,std::span<const int> levels,const std::vector<int>& wet);
}
