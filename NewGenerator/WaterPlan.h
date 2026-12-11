#pragma once

#include "HeightField.h"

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
};

struct WaterPlan {
    std::vector<WaterBody> regions;
    std::vector<Contour> shores;
    std::vector<bool> reserve;
    std::vector<bool> structureReserve;
    std::vector<bool> protectedSurface;
    WaterLayout layout=WaterLayout::Inland;
    int target=0, area=0;
};

WaterPlan PlanWaterGuides(const HeightField& boundary,int density,int cliffDensity,std::uint32_t seed);
CurveRegionValues DescribeWaterOwners(const HeightField& ground,const WaterPlan& plan);
void CheckWaterRegions(const HeightField& ground,const WaterPlan& plan,const std::vector<int>& wet);
}
