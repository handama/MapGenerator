#pragma once

#include "WaterPlan.h"
#include <functional>
#include <string>
#include <variant>

namespace NewGenerator
{
using WallSpace=std::function<FixedSpace(int outward)>;
struct BasinSection;
void PlanDropIslands(const HeightField& map,WaterPlan& water,std::span<const RegionGuide> regions,std::uint32_t seed);
std::vector<RegionGuide> PlanWaterfalls(const HeightField& domain,WaterPlan& water,const CliffRules& rules,
    int density,std::uint32_t seed,const WallSpace& projected,const BasinSection* basin=nullptr,std::vector<Contour>* valleys=nullptr);
inline std::vector<RegionGuide> PlanWaterfalls(const HeightField& domain,WaterPlan& water,const CliffRules& rules,
    int density,std::uint32_t seed,const FixedSpace& reserved={},const BasinSection* basin=nullptr,std::vector<Contour>* valleys=nullptr)
{
    return PlanWaterfalls(domain,water,rules,density,seed,[&](int){return reserved;},basin,valleys);
}
// A water/land transition is tentative until the road fixtures have
// claimed their footprints. A waterfall has its own fixed rise.
bool MovableContact(const BoundaryJunction& joint,const CliffRules& rules);
void BindSeatClearance(const HeightField& map,const WaterPlan& water,const CurveRegionValues& owners,
    const std::set<Point>& exposure,std::span<const Contour> rims,
    const std::set<Point>& flat,CurveFootprints& faces);

// Whole components which can retreat after cutting a bank around fixed
// intervals. Other components, including all reachable tips, must rejoin.
RimSet IsolatedBankReturns(const MapDomain& map,const WaterBody& body,const RimSet& original,
    const RimSet& free,const std::vector<RegionSpan>& contacts,const std::vector<bool>& pins);

// A route interval can carry an ordinary crossing, a channel or an
// overhang. Edits act on complete directed envelopes. The incoming
// wall partitions its physical footprint at the actual native seam.
class GuideAvoidance {
public:
    explicit GuideAvoidance(const MapDomain& domain) : domain_(domain) {}
    void Passage(RimSet envelope,int datum,int channel=0);
    void FlatFixture(RimSet envelope,int datum);
    void Overhang(RimSet envelope,int ceiling);
    void Wall(const FixedSeam& seam,const RimSet& envelope);
    void Project(const FixedSpace& fixture);
    void Apply(TerrainPlan& landscape) const;

private:
    const MapDomain& domain_;
    std::map<std::pair<int,int>,RimSet> routes_;
    std::map<int,RimSet> channels_;
    std::set<std::pair<Point,int>> landings_;
    RimSides Tier(int top) const;
    void FollowTerraces(TerrainPlan& landscape) const;
    void FollowShores(TerrainPlan& landscape,const std::vector<RimSet>& prior) const;
};
void DeclareRoadApproaches(FixedSpace& space,const MapDomain& domain,const WaterPlan& water,const FixturePlanes& strips);
bool CutsWaterConnection(const TerrainPlan& plan,std::span<const RegionSpan> required);
bool KeepsInletsConnected(const HeightField& map,const WaterPlan& water,const CurveRegionValues& wet,
    std::span<const RegionSpan> required,const FixedSpace& fixtures);
bool ClearsRetainedBanks(const HeightField& map,const WaterPlan& water,const CurveRegionValues& wet,
    const CliffRules& rules,const FixedTerrainPiece& piece,std::span<const RimEdge> retained,
    const FixedSpace* fixtures=nullptr);
// Materialize the surviving vertices of the joined regions only
// after the earlier fixtures have claimed their real footprints.
std::vector<Contour> BindBankContacts(HeightField& map,WaterPlan& water,std::vector<RegionGuide>& regions,
    const CliffRules& rules,const FixedSpace& required,std::span<const RimEdge> retained,
    std::span<const Contour> sourceBanks,const std::filesystem::path& directory={});
std::vector<Contour> ProjectBankContacts(HeightField& map,WaterPlan& water,std::vector<RegionGuide>& regions,
    const CliffRules& rules,const FixedSpace& required,std::span<const RimEdge> retained,
    std::span<const Contour> sourceBanks);
// The source indices of directed faces refer to the current water
// arcs. The same edit can also reach the inland side of a bank.
std::optional<Point> ProjectBankFootprint(HeightField& ground,WaterPlan& water,
    std::vector<RegionGuide>& regions,std::vector<std::size_t>& absorbed,CurveRegionValues& owners,
    std::span<const CurveFootprint> objects,const std::vector<bool>& locks,std::span<const CurveFootprint> faces);
struct IslandSpace {
    std::vector<RegionSpan> room;
    int budget=0;
    bool Contains(Point p) const;
    void KeepBankFaces(const MapDomain& map,const WaterBody& body);
    void FitWindow(const MapDomain& map,std::span<const RegionSpan> core,Point& low,Point& high,std::uint32_t seed) const;
};
// Decorative basins retain their geographic scope. A required
// structure can claim any water whose remaining channels stay joined.
enum class IslandRange { Lakes, LakesAndSea, ConnectedWater };
IslandSpace IslandRoom(const HeightField& map,const WaterPlan& water,std::size_t id,IslandRange range,
    const std::set<RimEdge>& retained={});
int IslandSpan(int area);
inline constexpr int SmallIslandArea=150;
int CompactIslandArea(int share,std::uint32_t rank);
int CompactIslandTarget(int width,int height,int share,int draw);
struct RaisedPlateau {
    std::size_t region;
    std::vector<RegionSpan> added;
};
struct PlateauWindow {
    Point low{},high{};
    std::span<const RimEdge> retained{};
    std::span<const Point> dryFoot{};
    const FixedSpace* fixtures=nullptr;
    bool requiredContact=false;
    std::span<const RegionSpan> lowerAccess{};
};
// Reach the existing dry side of the specified water owner from
// an object that has no dry cell of its own.
std::vector<RegionSpan> DryBankReturn(const HeightField& map,const WaterPlan& water,
    const std::vector<RegionSpan>& required,std::size_t owner);
// A rejected proposal leaves the original regions and budgets intact.
using PlateauProposal=std::variant<RaisedPlateau,std::string>;
PlateauProposal AddPlateau(const HeightField& map,WaterPlan& water,const CliffRules& rules,
    std::vector<RegionGuide>& regions,std::vector<std::size_t>& absorbed,std::vector<Contour>& originalBanks,
    std::vector<RegionSpan> footprint,const std::vector<RegionSpan>& required,int datum,int budget,
    PlateauWindow window={});
const char* AddIsland(const HeightField& map,WaterPlan& water,const CliffRules& rules,
    std::vector<RegionGuide>& relief,std::vector<Contour>& originalBanks,std::size_t id,
    std::vector<RegionSpan> island,std::vector<RegionSpan> high,int budget,int raisedBudget);
// Keep only high components meeting the given anchors and, if
// specified, the other connected strip.
std::vector<RegionSpan> AttachedHigh(const MapDomain& map,const std::vector<RegionSpan>& high,
    const std::vector<RegionSpan>& anchors,const std::vector<RegionSpan>& strip={});
void FitPlateau(std::vector<RegionSpan>& area,std::span<const RegionSpan> required,std::vector<RegionSpan> low);
bool ShapeIslandGuide(const HeightField& map,std::vector<RegionSpan>& island,Point start,Point end,
    std::uint32_t seed,const std::vector<bool>& locked={},const RegionContains& allowed={});
void RegisterLakeObjectives(const HeightField& map,WaterPlan& water,
    std::span<const RegionGuide> relief,std::span<const Contour> originalBanks);
void PlanLakeIslands(const HeightField& map,WaterPlan& water,const CliffRules& rules,
    std::vector<RegionGuide>& relief,std::vector<Contour>& originalBanks,int density,std::uint32_t seed);
bool PlanIslandBase(const HeightField& map,WaterPlan& water,std::vector<RegionGuide>& regions);
ContactPlanner PlanContacts(const HeightField& map,WaterPlan& water,const CliffRules& rules,
    std::span<const RegionGuide> terraces={},int cliffDensity=0);
std::vector<RegionGuide> IntersectPlateau(const HeightField& map,WaterPlan& water,const CliffRules& rules,
    const std::vector<RegionSpan>& footprint,const std::vector<RegionSpan>& core,int budget,
    const std::vector<RegionSpan>& required={},std::string* reason=nullptr,
    const FixedSpace* fixtures=nullptr);
std::vector<Contour> BindRegionGuides(const MapDomain& map,WaterPlan& water,
    const std::vector<Contour>& original,std::span<const Contour> banks);
std::vector<Contour> ReliefArcs(std::vector<Contour> relief,const WaterPlan& water);
void SaveJunctions(const std::filesystem::path& directory,const MapDomain& map,std::span<const BoundaryJunction> junctions);
}
