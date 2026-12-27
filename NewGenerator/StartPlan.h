#pragma once

#include "HeightField.h"
#include "InlandWater.h"
#include <functional>
#include "../MapGenerator/MapGenControls.h"

namespace NewGenerator
{
enum class WaterLayout;

// Terrain access and permission to connect separate coasts are different
// obligations. At the boundary (50) we require the main floors, while the
// legacy team rule starts strictly above it. Only at 80 may a bridge
// change the relation between independent teams on different islands.
struct Connectivity {
    static constexpr int MainLand=50,Full=80;
    static constexpr bool Main(int value) { return value>=MainLand; }
    static constexpr bool Teams(int value) { return value>MainLand; }
    static constexpr int Extras(int value) { return std::max(0,value-MainLand-1); }
};

// A team identifies a resource budget. A coast identifies the land a
// player may start on. A link identifies which coasts can share bridges.
// In particular, free players on different islands have team zero.
struct StartPlan {
    struct Slot { Point target; int team,island; int preferredLevel=-1; bool fixed=false; };
    struct Coast { Point site; int population,team,link,preferredTeam=0; };
    MapGenControls::StartDistribution mode=MapGenControls::StartDistribution::Random;
    int roll=-1,connectivity=0;
    bool byIsland=false;
    std::vector<Slot> slots;
    std::vector<Coast> coasts;
    enum class Formation { Free, AxesCorners, File, Ranks, Stagger, Bow, Ends, Paired, Opposed };
    Formation formation=Formation::Free;
    bool longitudinal=false; // Sector zero lies on the negative short side.
    InlandWater drainage=InlandWater::None;
    std::string_view FormationName() const;
    std::string_view Name() const;
    bool JoinsIslands() const;
    int RequiredGroup(std::size_t player) const;
};

// Largest concentric disk on one available shelf, capped at limit.
// The planning query sees only dry room in the directed region survey.
// The assignment query sees the actual visible buildable shelves.
std::vector<int> StartingRoom(const MapDomain& map,std::span<const Point> candidates,
    int limit,const std::function<int(Point)>& shelf);

MapSymmetry SelectSymmetry(const MapDomain& map,WaterLayout layout,int players,std::uint32_t seed,int area=800);
StartPlan PlanSettlements(const MapDomain& map,WaterLayout layout,int players,int area,
    int connectivity,std::uint32_t seed);
}
