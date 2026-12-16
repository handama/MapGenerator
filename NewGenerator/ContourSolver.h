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
    std::uint8_t overlay=255, overlayData=0;
};

struct TerrainDraft {
    std::vector<MapCell> cells;
    std::vector<bool> keyFrames, clearLandings, walkableFrames;
    // Occupying a cell does not imply a native face can close an edge.
    std::vector<bool> supportsShoreApron,boundaryFrames;
    std::span<const BoundaryJunction> junctions{};
    // These flat surface claims cannot share a native shore apron.
    // A walkable landing alone can, so clearLandings is insufficient.
    // Flexible shoulders must stay on dry ground. The first sand row
    // can occupy them if the unfixed terminal has lateral alternatives.
    enum class ApronConflict : std::uint8_t { None, Face, FaceOrCorner, Flexible };
    std::vector<ApronConflict> excludesApron{};
    // Only the walkable elevation is required. Dry native frames are allowed.
    struct Landing { Point at; int level; std::optional<Point> destination; };
    std::vector<Landing> walkLandings{};
    std::span<const FixedBoundaryPiece> through{};
    // Bottom elevation of an occupied upper layer. A lower native
    // footprint may share the cell only if its entire height fits.
    std::vector<std::uint8_t> overhead{};
    std::vector<CurveCrossing> crossings{};
    // Exclusive upper limit for the actual native subcell facing
    // a visible fixture. Zero denotes an unobstructed projection.
    std::vector<FrameCeiling> viewCeiling{};

    bool Occupied(std::size_t index,int top) const {
        return keyFrames[index] || clearLandings[index]
            || (!overhead.empty() && overhead[index] && top>=overhead[index]);
    }

    bool HoldsSurface(std::size_t index) const {
        return clearLandings[index] || (keyFrames[index] && !boundaryFrames[index]);
    }

    // Used after region closure. Standalone frames have a native
    // material but no stored owner. Compare the filled result across
    // the whole piece, taking its first subcell as the reference.
    bool SupportsFixedFrame(const MapDomain& map,Point at,BoundarySurfaceCell surface,const auto& owners) const
    {
        const auto index=map.Index(at);
        if (!keyFrames[index] || boundaryFrames[index]) return true;
        // A raised frame can be above its foot. The closed surface
        // carries the base of the whole piece, never the deck itself.
        const auto* mount=map.fixtures.All().MountAt(at);
        if (surface.level!=(mount ? mount->datum : cells[index].elevation)) return false;
        if (!mount || !mount->onWater) return !surface.waterOwner;
        return surface.waterOwner && !owners.empty() &&
            surface.waterOwner==owners[map.Index(mount->origin+mount->frames.front().offset)];
    }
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

class PathGraph;
struct PathSection;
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
        std::span<const WaterBridgePlacement> bridges,std::span<const BoundaryJunction> junctions={},
        const PathGraph* path=nullptr,std::span<const FixedBoundaryPiece> through={},std::size_t firstSection=0,
        std::span<const FixedTerrainPiece> standalone={});
    static void PlaceFixedTerrain(const TerrainDraft& reserved,std::span<MapCell> cells);
    static NativePaving SolveContours(const HeightField& ground,const std::vector<Contour>& guides,const CliffRules& rules,
        const RampPlan& plan,std::span<const WaterBridgePlacement> bridges,const TerrainDraft& fixed,
        const WaterPlan& water,const CurveRegionValues& wet,int wave,std::uint32_t seed,const std::filesystem::path& stages);
    static PavingPlan CloseAndFillTerrain(const MapDomain& domain,int baseLevel,std::span<const int> waterLevels,
        const CliffRules& rules,const TerrainDraft& fixed,
        NativePaving paved,std::uint32_t seed,const std::filesystem::path& stages);
    static void RecordNativeMates(MapDomain& domain,CurveId::Family family,const CliffRules& rules,
        std::span<const BoundaryPlacement> placements);
    static std::vector<PathSection> PavePaths(MapDomain& domain,const CliffRules& rules,const TerrainDraft& fixed,
        const PathGraph& path,std::vector<MapCell>& cells,std::uint32_t seed,const std::filesystem::path& stages,
        std::size_t firstSection=0,std::string_view stage="pave-roads");
    static void CheckRampLandings(const MapDomain& ground,const std::vector<MapCell>& cells,
        const std::vector<RampPlacement>& ramps,const CliffRules& rules);
};
bool NativeBoundaryRunFits(const CliffRules& rules,const Contour& contour,std::span<const BoundaryPlacement> pieces);
bool NativeBoundaryMacroFits(const CliffRules& rules,std::span<const BoundaryPlacement> pieces);
}
