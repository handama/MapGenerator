#pragma once

#include "WaterPlan.h"

namespace NewGenerator
{
// Preview colours are part of the legacy on-disk format.
inline constexpr std::array<std::string_view,6> TerrainPreviewPalette{
    "#236a95","#abcfa0","#dfd7af","#dcb482","#c28566","#95583c"
};
inline constexpr auto TerrainDropColor="#73ffff";

struct TerrainSketch {
    std::vector<Point> ramps;
    struct Road {
        bool highway;
        std::vector<Point> guide;
    };
    std::vector<Road> roads;
};

// The import boundary owns the source geometry. No pixels or palette
// classifications are available to planning, native selection or fill.
struct TerrainDesign {
    HeightField domain;
    std::vector<RegionGuide> regions;
    WaterPlan water;
    std::vector<Point> starts;
    int players;
    bool preview;
    TerrainSketch sketch;
};

TerrainDesign ReadTerrainSvg(const std::filesystem::path& file,const std::filesystem::path& stages={});
void WriteTerrainSvg(const std::filesystem::path& file,const HeightField& domain,
    std::span<const RegionGuide> regions,const WaterPlan& water,std::span<const StartPlan::Slot> seats,
    const TerrainSketch* sketch=nullptr);
}
