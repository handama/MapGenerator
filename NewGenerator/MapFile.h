#pragma once

#include "HeightField.h"

namespace NewGenerator
{
class CliffRules;
struct MapCell;
struct WaterPlan;
struct BeachStation;
struct RampPlacement;
struct WaterBridgePlacement;
struct PavingPlan;
struct BoundaryJunction;

void SaveYrm(const std::filesystem::path& path,const MapDomain& ground,const std::vector<MapCell>& cells,
    std::uint32_t seed);
std::filesystem::path YrmCandidate(const std::filesystem::path& destination);
void VerifyYrm(const std::filesystem::path& path,const MapDomain& ground,
    const std::vector<MapCell>& cells);
void SaveMapState(const std::filesystem::path& path,const MapDomain& ground,std::span<const MapCell> cells);
void SaveLevelView(const std::filesystem::path& path,const HeightField& ground);
void SaveContours(const std::filesystem::path& path,const std::vector<Contour>& contours);
void SaveReliefPlan(const std::filesystem::path& path,const HeightField& domain,std::span<const RegionGuide> regions);
void SaveWaterPlan(const std::filesystem::path& path,const WaterPlan& plan);
void SaveWaterSurface(const std::filesystem::path& path,const HeightField& ground,const std::vector<int>& wet,
    std::span<const MapCell> cells);
void SaveWaterSurface(const std::filesystem::path& path,const HeightField& ground,const CurveRegionValues& wet);
void SaveBeachWidths(const std::filesystem::path& path,const std::vector<BeachStation>& beach);
void SaveRamps(const std::filesystem::path& path,const std::vector<RampPlacement>& ramps);
void SaveWaterBridges(const std::filesystem::path& path,std::span<const WaterBridgePlacement> bridges);
void SaveRampCourses(const std::filesystem::path& path,const std::vector<RampPlacement>& ramps);
void SavePavingOwners(const std::filesystem::path& path,const HeightField& ground,const CliffRules& rules,
    const PavingPlan& paving,std::span<const BoundaryJunction> junctions);
}
