#pragma once

#include "../HeightField.h"
#include "../../MapGenerator/MapGenOre.h"
#include <algorithm>
#include <cstdlib>
#include <string_view>

namespace NewGenerator
{
// Integer units preserve exact per-player credits for any nonempty
// subset of up to eight players, including three-way contests.
inline constexpr int ScoreUnits=840; // lcm(1,...,8)
inline constexpr int SharedRouteTolerance=8;
inline constexpr int MaxSharedBuildings=4;

struct TechType {
    std::string_view name;
    int width,height,score;
    bool unique;
    Point CentralOffset2(Point p,int sum) const {
        return {2*p.x+width-1-sum,2*p.y+height-1-sum};
    }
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
inline bool SharedAxis(Point d,MapSymmetry::Transform transform)
{
    using T=MapSymmetry::Transform;
    switch (transform) {
    case T::MirrorX: return std::abs(d.x)<=1;
    case T::MirrorY: return std::abs(d.y)<=1;
    case T::MirrorXY: return std::abs(d.x-d.y)<=1;
    case T::MirrorSum: return std::abs(d.x+d.y)<=1;
    default: return std::max(std::abs(d.x),std::abs(d.y))<=1;
    }
}
// Doubled coordinates retain half-cell centres. Only a compact, balanced
// cluster may represent one shared objective without matching each type.
inline bool CentralCluster(std::span<const Point> offsets)
{
    const int count=int(offsets.size());
    if (count<2 || count>MaxSharedBuildings) return false;
    Point total{};
    for (auto p : offsets) {
        if (std::max(std::abs(p.x),std::abs(p.y))>10) return false;
        total=total+p;
    }
    return std::max(std::abs(total.x),std::abs(total.y))<=2*count;
}
struct StartPlot;
struct IslandInterest {
    unsigned players=0;
    double nearest=0,spread=0;
};
IslandInterest IslandContenders(std::span<const StartPlot> starts,const TechType& type,Point at,const MapDomain& map);

// TEMPERATE, rulesmd [AI] NeutralTechBuildings and artmd Foundation.
inline constexpr std::array<TechType,7> TechTypes{{
    {"CAMACH",3,3,10,true},{"CAOUTP",4,3,3,true},{"CATHOSP",6,4,8,true},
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
