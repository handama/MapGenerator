#pragma once

#include "WaterPlan.h"

namespace NewGenerator
{
std::vector<RegionGuide> PlanWaterfalls(const HeightField& domain,WaterPlan& water,const CliffRules& rules,
    int density,std::uint32_t seed);
void PlanLakeIslands(const HeightField& map,WaterPlan& water,const CliffRules& rules,
    std::vector<RegionGuide>& relief,std::vector<Contour>& originalBanks,int density,std::uint32_t seed);
ContactPlanner PlanContacts(const HeightField& map,WaterPlan& water,const CliffRules& rules);
std::vector<Contour> ReliefArcs(std::vector<Contour> relief,const WaterPlan& water);
void SaveJunctions(const std::filesystem::path& directory,std::span<const BoundaryJunction> junctions);
}
