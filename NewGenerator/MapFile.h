#pragma once

#include "HeightField.h"

namespace NewGenerator
{
class CliffRules;
struct MapCell;
struct RepairHut;
struct MapObjects;
struct WaterPlan;
struct BankApproach;
struct BeachStation;
struct RampPlacement;
struct WaterBridgePlacement;
struct PavingPlan;
struct BoundaryJunction;
struct FixedBoundaryPiece;

void SaveYrm(const std::filesystem::path& path,const MapDomain& ground,const std::vector<MapCell>& cells,
    std::uint32_t seed,std::span<const RepairHut> huts,const MapObjects& objects);
std::filesystem::path YrmCandidate(const std::filesystem::path& destination);
std::vector<MapCell> VerifyYrm(const std::filesystem::path& path,const MapDomain& ground,
    const std::vector<MapCell>& cells,std::vector<Point>& huts,const CliffRules& rules,MapObjects& objects);
void SaveMapState(const std::filesystem::path& path,const MapDomain& ground,std::span<const MapCell> cells);
void SaveLevelView(const std::filesystem::path& path,const HeightField& ground);
void SaveContours(const std::filesystem::path& path,const std::vector<Contour>& contours);
void SaveReliefPlan(const std::filesystem::path& path,const HeightField& domain,std::span<const RegionGuide> regions);
void SaveWaterPlan(const std::filesystem::path& path,const WaterPlan& plan);
void SaveBankSurvey(const std::filesystem::path& path,const WaterPlan& plan,std::span<const BankApproach> choices);
void SaveShoreOwners(const std::filesystem::path& path,const WaterPlan& plan);
void SaveWaterSurface(const std::filesystem::path& path,const HeightField& ground,const std::vector<int>& wet,
    std::span<const MapCell> cells);
void SaveWaterSurface(const std::filesystem::path& path,const HeightField& ground,const CurveRegionValues& wet);
void SaveBeachWidths(const std::filesystem::path& path,const std::vector<BeachStation>& beach);
void SaveRamps(const std::filesystem::path& path,const std::vector<RampPlacement>& ramps);
void SaveWaterBridges(const std::filesystem::path& path,std::span<const WaterBridgePlacement> bridges);
void SaveRampCourses(const std::filesystem::path& path,const std::vector<RampPlacement>& ramps);
void SavePavingOwners(const std::filesystem::path& path,const HeightField& ground,const CliffRules& rules,
    const PavingPlan& paving,std::span<const BoundaryJunction> junctions,std::span<const FixedBoundaryPiece> through);
}
