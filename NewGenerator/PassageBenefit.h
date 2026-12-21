#pragma once

#include "TerrainRules/WalkConnectivity.h"
#include <algorithm>
#include <limits>
#include <map>

namespace NewGenerator
{
// A candidate can join two places that could not meet, or shorten a trip
// already possible around a bay. Never add "infinite distance" to a score.
// Lower keys sort first, after physical and required-connectivity tests.
struct PassageCost {
    struct Saving {
        int added=0, change=0, approach=0;
        auto operator<=>(const Saving&) const = default;
    };
    // Several proposals in an orbit can improve the very same trip.
    // Charge only its best new route, independently for each traveller.
    Saving rank;
    std::vector<Saving> entries;
    void Offer(std::size_t trip,Saving incoming) {
        if (entries.size()<=trip) entries.resize(trip+1);
        auto& old=entries[trip];
        if (incoming>=old) return;
        rank.added+=incoming.added-old.added;
        rank.change+=incoming.change-old.change;
        rank.approach+=incoming.approach-old.approach;
        old=incoming;
    }
    void Include(const PassageCost& other) {
        for (std::size_t i=0;i<other.entries.size();++i) Offer(i,other.entries[i]);
    }
};

// Distances on the pre-opening terrain, through already available crossings.
// Each destination is surveyed once. No predecessor or chosen walk is kept.
class PassageBenefit {
    static constexpr int unreachable=std::numeric_limits<int>::max()/4;
    struct Trip {
        const std::vector<int>& from;
        const std::vector<int>& to;
        int before;
    };
    std::map<Point,std::vector<int>> fields;
    std::vector<Trip> trips;
    const MapDomain& map;
public:
    PassageBenefit(const LocalWalkGraph& ground,std::span<const TravelGoal> goals,bool secondary=true) : map(ground.Domain()) {
        const auto field=[&](Point p)->const auto& {
            auto [it,fresh]=fields.try_emplace(p);
            if (fresh) it->second=ground.Distances(p,unreachable);
            return it->second;
        };
        const auto usable=[&](Point p) {
            return map.Contains(p) && ground.Level(ground.Index(p))!=MapDomain::Outside;
        };
        for (auto [a,b,shortcut] : goals) if ((secondary || !shortcut) && usable(a) && usable(b)) {
            const auto& from=field(a);
            trips.push_back({from,field(b),from[ground.Index(b)]});
        }
    }

    PassageCost Via(Point a,Point b,int length) const {
        PassageCost cost;
        if (!map.Contains(a) || !map.Contains(b)) return cost;
        const auto x=map.Index(a),y=map.Index(b);
        for (std::size_t i=0;i<trips.size();++i) {
            const auto& trip=trips[i];
            const int via=length+std::min(trip.from[x]+trip.to[y],trip.from[y]+trip.to[x]);
            if (via>=trip.before) continue;
            if (trip.before==unreachable) cost.Offer(i,{-1,0,via});
            else cost.Offer(i,{0,via-trip.before,0});
        }
        return cost;
    }
};
}
