#pragma once

#include "../ContourSolver.h"

namespace NewGenerator
{
struct RepairHut;
struct ServiceSpace;
struct PathBridges;

// Declare mutable ground in the structural plan. The declaration contains
// exclusions and material rules, never a painted grid of target elevations.
class OrdinarySurface {
public:
    static void JoinRoadGrades(const MapDomain& domain,const CliffRules& rules,
        std::span<const MapCell> before,std::span<MapCell> cells);
    static OrdinarySurface DeclareRelief(const MapDomain& domain,int density,int wave,std::uint32_t seed,
        const std::filesystem::path& directory);
    void CommitRelief(const MapDomain& domain,const CliffRules& rules,const TerrainDraft& fixed,
        const PavingPlan& paving,const PathGraph* paths,const PathBridges& bridges,
        const ServiceSpace& space,std::span<const RepairHut> huts,std::span<const int> owner,
        std::vector<MapCell>& cells,std::vector<int>& walkable,const std::filesystem::path& directory);
    std::span<const std::uint8_t> Slopes() const { return slopes_; }
    void ProtectEdits(const MapDomain& domain,std::vector<bool>& excluded) const {
        for (const auto& edit : edits_) excluded[domain.Index(edit.at)]=true;
    }
    void VerifyRelief(const MapDomain& domain,const CliffRules& rules,std::span<const MapCell> decoded) const;
private:
    int density_=0,wave_=0;
    std::uint32_t seed_=0;
    std::vector<bool> excluded_;
    std::vector<std::uint8_t> slopes_;
    struct Edit { Point at; MapCell before,after; };
    std::vector<Edit> edits_;
};
}
