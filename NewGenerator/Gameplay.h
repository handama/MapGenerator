#pragma once

#include "ContourSolver.h"
#include "BridgeService.h"
#include "WaterPlan.h"
#include "MapObjects.h"
#include "GameplayLayout.h"

namespace NewGenerator
{
std::string_view PrepareLighting(MapObjects& scene,const PlayOptions& options,std::span<const MapCell> cells,
    std::uint32_t seed,const std::filesystem::path& stages);

// Ownership after the structural commit. Only prospective footprints and
// objects are reserved. Reachability is a predicate, never a painted route.
class PlayableMap {
public:
    PlayableMap(const MapDomain& map,const CliffRules& art,const TerrainDraft& locks,
        const PavingPlan& terrain,const PathBridges& links,const WaterPlan& coast,ServiceSpace& service,
        std::span<const RepairHut> huts,std::vector<MapCell>& surface,std::vector<int>& access,
        std::uint32_t random,const std::filesystem::path& directory);

    const GameplayLayout* layout=nullptr;
    int excessMineralValue=0;
    std::vector<std::string> mineralReceipts;
    std::size_t excessFacilities=0;
    void FinishSurface();
    std::string_view SetLighting(const PlayOptions& options);
    void ApplyBridgeWear(std::span<const RepairHut> huts,std::span<const std::uint8_t> slopes,const PathGraph* paths=nullptr);
    void VerifyWear(std::span<const BridgeDamage> decoded,std::span<const std::uint8_t> slopes) const;
    using AccessCosts=std::vector<std::vector<int>>;
    void AllocateEconomy(const PlayOptions& options,AccessCosts vacant);
    void AuditEconomy(const MapObjects& actual,std::span<const MapCell> decoded,std::span<const std::uint8_t> slopes) const;
    AccessCosts ChooseStarts(const PlayOptions& options,int connectivity);
    void CheckBacks(std::span<const MapCell> decoded) const;
    void CheckStarts(const MapObjects& actual,std::span<const MapCell> decoded,std::span<const std::uint8_t> slopes) const;
    const MapObjects& Objects() const { return objects; }
    struct Plot { Point center; int radius,level,rise; std::uint32_t seed; };
    std::vector<Plot> LandformSites() const;
    std::size_t PlaceDetails();
    void DressSurface(const PlayOptions& options);
    void ScatterNature(const PlayOptions& options,std::span<const std::uint8_t> slopes);
    void VerifyDetails(std::span<const MapCell> decoded) const;


private:
    friend class TerrainGeneration;
    friend MapObjects FinishSelection(const MapDomain&,const CliffRules&,const PlayOptions&,
        const std::vector<bool>&,std::vector<MapCell>&,std::uint32_t);
    const MapDomain& domain;
    const CliffRules& rules;
    const TerrainDraft& fixed;
    const PavingPlan& paving;
    const PathBridges& bridges;
    const WaterPlan& hydrology;
    ServiceSpace& space;
    std::vector<MapCell>& cells;
    std::vector<int>& walkable;
    const std::uint32_t seed;
    const std::filesystem::path stages;
    MapObjects objects;
    int baseFloor=0;
    std::vector<int> owner;
    struct Field {
        unsigned players;
        bool home,gems;
        std::vector<Point> ore,pillars;
        int value;
        std::vector<Point> growth;
        int island=0;
        unsigned sharing=0;
        Point center{};
        int turn=0,stride=1;
        bool publicGems=false;
        const GameplayObject* request=nullptr;
    };
    struct Facility { std::size_t type; unsigned players; Point door; int island; const GameplayObject* request=nullptr; };
    std::vector<Field> fields;
    struct BankContest {
        std::array<std::vector<Point>,2> sides;
        std::vector<Point> cells;
    };
    std::vector<BankContest> publicBanks;
    std::vector<int> preGradeFloor;
    std::vector<Facility> facilities;
    std::vector<BridgeDamage> damage;
    LocalWalkGraph Traffic(std::span<const std::uint8_t> slopes,std::span<const BridgeDamage> changes) const;
    std::vector<std::vector<int>> PlayerDistances(std::span<const std::uint8_t> slopes={}) const;
    std::vector<int> UnownedIslands() const;
    std::vector<Point> potentialLots;
    std::vector<std::pair<Point,int>> potentialMines;
    void ProtectStartingViews();
    struct GrowthPlan { int limit; std::vector<Point> exterior; };
    GrowthPlan GrowthLimit(const AccessCosts& costs,std::span<const int> until,int area,const PlayOptions& options);
    struct HomeRoom { int cells=0,margin=0,anchors=0; };
    HomeRoom HomeMineralRoom(int budget) const;
    bool MineralGround(Point p,std::size_t i) const;
    void CommitFacility(Point at,Facility facility);
    void PlaceRequestedFacilities(const AccessCosts& distance);
    std::vector<Field> SurveyFields(const AccessCosts* distance) const;
    std::vector<Field> RequestedFields(const AccessCosts& distance);
    void CreditFields(std::span<const Field> requested);
    void WriteFields(const std::set<Point>& publicGold);
    void PlaceFields(int budget,const AccessCosts& distance,std::vector<Field> requested);
    void ReserveLakeTechnology(const AccessCosts& distance);
    void PlaceFacilities(const std::vector<std::vector<int>>& distance);
    bool KeepsApproaches(LocalWalkGraph& graph,std::span<const Point> removed={},
        std::set<int>* dependency=nullptr) const;
    void Block(Point at);
    LocalWalkGraph Walking(std::span<const std::uint8_t> slopes={}) const;
    bool Visible(Point at,int level) const;
    void ProtectView(Point at,int level);
    enum class StartSurface : std::uint8_t { Excluded, Flat, Road };
    std::vector<bool> occupied,gradedFrames;
    // Keep late landforms locked against grading and structural details.
    // Only surface vegetation may share their unobstructed interior.
    std::vector<bool> landformFloor;
    std::vector<StartSurface> startSurface;
    LocalWalkGraph::Regions beforeNature;
    void CheckRegionalAccess(std::span<const std::uint8_t> slopes) const;
    struct Detail { const DetailImage* image; Point origin; int gap; };
    std::vector<Detail> details;

    // Only the ecology survey reads the entire physical map in selection
    // mode. Placement passes enumerate the granted cells in map order.
    std::span<const Point> selection;
    template<class Visit> void EachMapCell(const Visit& visit) const {
        for (int y=1; y<domain.Extent(); ++y) {
            const auto [lo,hi]=domain.AxisRange(y);
            for (int x=lo; x<=hi; ++x) visit(Point{x,y},domain.Index({x,y}));
        }
    }
    template<class Visit> void Each(const Visit& visit) const {
        if (selection.empty()) return EachMapCell(visit);
        for (auto p : selection) visit(p,domain.Index(p));
    }
    bool FreeFlat(Point at,int level) const;
    void Reserve(Point at);
};
}
