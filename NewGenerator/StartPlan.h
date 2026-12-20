#pragma once

#include "HeightField.h"
#include "../MapGenerator/MapGenControls.h"

namespace NewGenerator
{
enum class WaterLayout;

// A team identifies a resource budget. A coast identifies the land a
// player may start on. A link identifies which coasts can share bridges.
// In particular, free players on different islands have team zero.
struct StartPlan {
    struct Slot { Point target; int team,island; };
    struct Coast { Point site; int population,team,link,preferredTeam=0; };
    MapGenControls::StartDistribution mode=MapGenControls::StartDistribution::Random;
    int roll=-1,connectivity=0;
    bool byIsland=false;
    std::vector<Slot> slots;
    std::vector<Coast> coasts;
    std::string_view Name() const;
    bool JoinsIslands() const;
    int RequiredGroup(std::size_t player,bool wet) const;
};

MapSymmetry SelectSymmetry(const MapDomain& map,WaterLayout layout,int players,std::uint32_t seed);
StartPlan PlanSettlements(const MapDomain& map,WaterLayout layout,int players,int area,
    int connectivity,std::uint32_t seed);
}
