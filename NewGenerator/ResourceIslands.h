#pragma once

#include "ContourSolver.h"
#include "WaterPlan.h"

#include <algorithm>
#include <span>

namespace NewGenerator
{
// Offshore IDs are one-based. A lake can share a water owner with a
// river or sea, so only islands in its retained basin are lake targets.
inline int LakeHost(const WaterPlan& water,int id)
{
    if (!id) return 0;
    const auto& island=water.islands.at(id-1);
    const auto& body=water.regions.at(island.host-1);
    const bool lake=body.kind==WaterKind::Lake || (!body.lakeBasins.empty() &&
        Covers(body.lakeBasins,island.rim.Edges().front().high));
    return lake ? int(island.host) : 0;
}

// A route to any flat surface makes this a land objective, even if a
// cliff cuts off the prospective building. Ignore a passing high deck.
inline bool IslandLanding(std::size_t i,std::span<const MapCell> surface,std::span<const int> walk,
    const auto& routes,int unreachable)
{
    return walk[i]==surface[i].elevation && !surface[i].slope &&
        std::ranges::any_of(routes,[&](const auto& route){return route[i]!=unreachable;});
}
}
