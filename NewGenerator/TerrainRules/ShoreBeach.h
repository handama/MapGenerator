#pragma once

#include "../ContourSolver.h"

namespace NewGenerator
{
struct ShoreBeachPlan {
    std::vector<BeachStation> stations;
    std::optional<std::size_t> blockedContour;
    std::optional<Point> blockedAt;
};

bool HasFlatApron(const HeightField& ground,const CliffRules& rules,const TerrainDraft& draft,Point at,int level);
std::vector<Point> NativeBeachArea(const CliffShape& shape);
bool NativeBeachAllows(const CliffShape& shape,Point offset);
ShoreBeachPlan PaintShoreBeach(const HeightField& ground,const CliffRules& rules,
    const std::vector<Contour>& contours,const std::vector<BoundaryPlacement>& placements,
    std::span<const WaterBridgePlacement> bridges,TerrainDraft& draft,std::uint32_t seed);
}
