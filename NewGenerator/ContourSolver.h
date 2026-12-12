#pragma once

#include "WaterBridgePlan.h"
#include "TerrainRules/BoundaryRules.h"
#include "TerrainRules/WalkConnectivity.h"

#include <span>

namespace NewGenerator
{
struct BoundaryPlacement {
    Point origin;
    std::size_t shape, contour;
    int datum, tile;
    int entry;
};

struct MapCell {
    int tile=0;
    std::uint8_t subTile=0, elevation=0, slope=0;
};

struct TerrainDraft {
    std::vector<MapCell> cells;
    std::vector<bool> keyFrames, clearLandings, walkableFrames;
    std::vector<bool> supportsShoreApron;
    std::span<const BoundaryJunction> junctions{};
};

struct BeachStation {
    std::size_t contour;
    Point inner;
    std::optional<Point> outer;
    int width;
};

struct CurveWaveReport {
    int strength, bentSections, complexSections;
    double minimumMultiplier=1., maximumMultiplier=1.;
};

struct PavingPlan {
    std::vector<MapCell> cells;
    std::vector<Contour> contours;
    std::vector<RampPlacement> ramps;
    std::vector<WaterBridgePlacement> bridges;
    std::vector<BoundaryPlacement> placements;
    std::vector<int> wet;
    std::vector<BeachStation> beach;
    std::vector<CurveWaveReport> wave;
};

struct GenerationOptions;

class TerrainGeneration {
public:
    static void Generate(GenerationOptions& settings,const std::filesystem::path& executable,const char*& stage);

private:
    struct NativePaving {
        std::vector<Contour> contours;
        std::vector<BoundaryPlacement> placements;
        std::vector<BoundaryFill> fills;
        std::vector<RampPlacement> ramps;
        std::vector<WaterBridgePlacement> bridges;
        std::vector<CurveWaveReport> wave;
    };

    static TerrainDraft StageKeyTerrain(const MapDomain& ground,const std::vector<PlannedRamp>& ramps,
        std::span<const WaterBridgePlacement> bridges,std::span<const BoundaryJunction> junctions={});
    static NativePaving SolveContours(const HeightField& ground,const std::vector<Contour>& guides,const CliffRules& rules,
        const RampPlan& plan,std::span<const WaterBridgePlacement> bridges,const TerrainDraft& fixed,
        const WaterPlan& water,const CurveRegionValues& wet,int wave,std::uint32_t seed,const std::filesystem::path& stages);
    static PavingPlan CloseAndFillTerrain(const MapDomain& domain,int baseLevel,std::span<const int> waterLevels,
        const CliffRules& rules,const TerrainDraft& fixed,
        NativePaving paved,std::uint32_t seed,const std::filesystem::path& stages);
    static void CheckRampLandings(const MapDomain& ground,const std::vector<MapCell>& cells,
        const std::vector<RampPlacement>& ramps,int beachTile);
};
bool NativeBoundaryRunFits(const CliffRules& rules,const Contour& contour,std::span<const BoundaryPlacement> pieces);
bool NativeBoundaryMacroFits(const CliffRules& rules,std::span<const BoundaryPlacement> pieces);
}
