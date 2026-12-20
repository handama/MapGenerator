#pragma once

#include "../HeightField.h"
#include "../../MapGenerator/MapGenOre.h"
#include <string_view>

namespace NewGenerator
{
// Integer units preserve exact per-player credits for any nonempty
// subset of up to eight players, including three-way contests.
inline constexpr int ScoreUnits=840; // lcm(1,...,8)
inline constexpr int SharedRouteTolerance=8;

struct TechType {
    std::string_view name;
    int width,height,score;
    bool unique;
    std::array<Point,4> Entrances(Point p) const {
        const int x=(width-1)/2,y=(height-1)/2;
        return {p+Point{-1,y},p+Point{width,y},p+Point{x,-1},p+Point{x,height}};
    }
    std::vector<Point> Foundation(Point p) const {
        std::vector<Point> ground;
        for (int x=0;x<width;++x) for (int y=0;y<height;++y) ground.push_back(p+Point{x,y});
        return ground;
    }
};
struct StartPlot;
struct IslandInterest {
    unsigned players=0;
    double nearest=0,spread=0;
};
IslandInterest IslandContenders(std::span<const StartPlot> starts,const TechType& type,Point at);

// TEMPERATE, rulesmd [AI] NeutralTechBuildings and artmd Foundation.
inline constexpr std::array<TechType,7> TechTypes{{
    {"CAMACH",3,3,10,true},{"CAOUTP",4,3,3,false},{"CATHOSP",6,4,8,true},
    {"CAAIRP",3,3,6,true},{"CAOILD",2,2,6,false},{"CASLAB",3,3,8,true},{"CAPOWR",2,2,4,false}
}};

constexpr int MineralPrice(bool gems) { return gems ? 50 : 25; }
constexpr int MineralTile(bool gems,std::uint32_t hash) { return (gems ? 27 : 102)+hash%12; }
constexpr bool IsDeposit(int overlay) {
    const auto kind=MapGenOre::OverlayKind(overlay);
    return kind==MapGenOre::Kind::Ore || kind==MapGenOre::Kind::Gems;
}
inline int MineralFrame(Point p,const auto& occupied)
{
    int neighbors=0;
    for (int dx=-1;dx<=1;++dx) for (int dy=-1;dy<=1;++dy)
        if (occupied(p+Point{dx,dy})) ++neighbors;
    return MapGenOre::SmoothData(neighbors);
}
}
