#pragma once

#include "CurveConnections.h"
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
    // Basin coverage before river union. A shared water id alone does not
    // authorize an island on the trunk, a tributary or a coastal inlet.
    std::vector<RegionSpan> lakeBasins{};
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
    std::vector<WaterBody> regions;
    std::vector<Contour> shores;
    std::vector<bool> reserve;
    std::vector<bool> structureReserve;
    std::vector<bool> protectedSurface;
    WaterLayout layout=WaterLayout::Inland;
    int target=0, area=0;
    std::vector<BoundaryJunction> junctions;
    std::set<RimEdge> sharedEdges;
    std::vector<int> lakeBudgets;
    std::vector<LakeIsland> islands;
    std::vector<IslandSurvey> islandSurvey;
};

// Add one original, unsplit body through the common shape and shoreline checks.
int PlanBody(const HeightField& boundary,WaterPlan& plan,WaterBody region);
WaterPlan PlanWaterGuides(const HeightField& boundary,int density,int cliffDensity,std::uint32_t seed);
CurveRegionValues DescribeWaterOwners(const HeightField& ground,const WaterPlan& plan);
void RebuildWaterGuides(const HeightField& boundary,WaterPlan& water);
void CheckWaterRegions(const HeightField& ground,std::span<const int> levels,const std::vector<int>& wet);
}
