#pragma once

#include "StartPlan.h"

namespace NewGenerator
{
struct WaterPlan;

// A place is a part of the landscape seen by one or more players.
// The image of a place is a role, not a geometric transform. A shared
// place occurs once, including when its two ends serve different uses.
struct RegionalPlan {
    struct Place {
        std::string_view kind;
        unsigned players;
        int next;
        Point inside,front;
        int parent,step;
        int entrances;
        std::size_t basin=0;
        int accessOrder=0;
        // An open bank can occupy an existing waterfall terrace.
        // Its named reach already owns the relief guide.
        std::size_t reach=0;
    };
    struct Station {
        int place;
        Point at;
        double width;
    };
    std::string_view arrangement;
    std::vector<Place> places;
    std::vector<Station> stations;
    // One extra connection above the ground network. Each witness names
    // a face to visit, not a fixed centre line or a prescribed bridge.
    std::vector<Point> upperRoute;
    std::vector<TravelGoal> trips;
    struct Home { StartPlan::Slot slot; int place,level; };
    std::vector<Home> seats;
    std::vector<RegionGuide> shelves;
    std::vector<RegionSpan> foreland;
    // A plot reserves space against boundary art. It paints no cells
    // and leaves ordinary level paths usable inside its perimeter.
    std::vector<RegionSpan> plots;
    void PlanNeighbourhoods(const HeightField& map,WaterPlan& water,
        std::vector<RegionGuide>& terraces,int density,std::uint32_t seed);
    void Insert(std::vector<RegionGuide>& terraces,MapSymmetry& action);
    void Save(const std::filesystem::path& stages) const;
};

// Negotiate the water, relief and seating as a single drawing. If the
// space cannot support a composition, no part of that drawing is claimed.
bool ComposeInland(const HeightField& map,StartPlan& settlement,int area,int density,
    std::uint32_t seed,WaterPlan& water,RegionalPlan& drawing,int highways);

}
