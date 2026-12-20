#pragma once

#include "WaterPlan.h"
#include "TerrainRules/BoundaryRules.h"

namespace NewGenerator
{
// Geographic land and travel connectivity are independent partitions.
// Each required coast is represented by its largest walkable component.
struct BankNetwork {
    using Rows=std::vector<RegionSpan>;
    std::vector<Rows> land;
    std::vector<int> group;
    static BankNetwork Survey(const MapDomain& map,const WaterPlan& water,
        const std::function<BoundarySurfaceCell(Point)>& surface);
    std::vector<std::vector<Point>> Interiors(const MapDomain& map) const;
    std::vector<std::size_t> Representatives(const MapDomain& map,std::span<const std::size_t> labels) const;
    std::size_t Check(const MapDomain& map,std::span<const std::size_t> labels,
        const std::filesystem::path& report) const;
};
}
