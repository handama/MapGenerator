#pragma once

#include "HeightField.h"
#include <optional>

namespace NewGenerator
{
struct WaterBody;

// All distances are in map cells except bend (signed percent of the
// short map dimension). A resolved recipe can be edited and replayed.
struct BasinRecipe {
    bool alongX;
    int setback, bend, throat, lip;
    int crossing=33;  // percent of the upper reach measured from the lip
    bool bankHomes=true;
    int bypasses=1;
    int poolRadius=0,barRadius=0;
    static BasinRecipe Read(const std::filesystem::path& path);
    void Save(const std::filesystem::path& path) const;
    static std::optional<BasinRecipe> Choose(const HeightField& map,int area,int players,
        int connectivity,int cliffs,std::uint32_t seed,bool requested);
    Point Axis() const { return alongX ? Point{1,0} : Point{0,1}; }
};

// The two ends of a single surveyed corridor drain towards the same
// station. These are witnesses, never fixture locations.
struct BasinSection {
    Point sink;
    std::array<Point,2> inlets;
    std::vector<RegionSpan> clearings;
    std::optional<std::array<Point,2>> upstream;
};

BasinSection DrawBasin(const HeightField& map,const BasinRecipe& recipe,
    int target,std::uint32_t seed,WaterBody& channel);
}
