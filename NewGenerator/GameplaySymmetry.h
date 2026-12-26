#pragma once

#include "HeightField.h"
#include "../MapGenerator/MapGenControls.h"

#include <algorithm>
#include <array>
#include <cstdlib>
#include <limits>
#include <stdexcept>

namespace NewGenerator
{
// A second foundation must leave the first one's two-cell bypass collar free.
inline bool IndependentFoundations(Point p,Point q,int width,int height)
{
    const auto d=p-q;
    return std::abs(d.x)>=width+2 || std::abs(d.y)>=height+2;
}

// Slots are team-major. In free-for-all each player is a team of one,
// even though the scenario stores zero as every player's team number.
struct PlayerOrbits {
    int order,members;

    PlayerOrbits(const MapDomain& map,int players)
        : order(players>1 && map.symmetry.Enabled() ? map.symmetry.order : 1),
          members(players/order)
    {
        if (members*order!=players)
            throw std::logic_error("unequal player groups in a symmetric formation");
    }
    int Slot(int member,int turn) const { return member+turn*members; }
    unsigned Rotate(unsigned mask,int turn) const
    {
        if (!turn) return mask;
        const int n=members*order,shift=members*turn;
        return ((mask<<shift)|(mask>>(n-shift)))&((1u<<n)-1);
    }
};

// Compare distances between the same pair of slots around an orbit.
// For each separation the true spread is between max(lo)-min(hi)
// and max(hi)-min(lo). Only the trips still able to set an extreme
// need a shortest-path query.
class OrbitTripBounds {
public:
    struct Interval { int lo,hi; };
    template<class Estimate>
    OrbitTripBounds(int order,Estimate estimate) : order_(order)
    {
        if (order<0 || order>MapGenControls::MaximumPlayers) throw std::logic_error("invalid start orbit");
        for (int step=1;step<=order/2;++step) {
            auto& band=bands_[step-1];
            band.count=step*2==order ? step : order;
            for (int i=0;i<band.count;++i) {
                const auto bounds=estimate(i,(i+step)%order);
                band.trips[i]=bounds;
                band.minHi=std::min(band.minHi,bounds.hi);
                band.maxLo=std::max(band.maxLo,bounds.lo);
            }
            lower_=std::max(lower_,band.maxLo-band.minHi);
        }
    }
    int Lower() const { return lower_; }

    template<class Distance>
    int Measure(int abandon,Distance distance)
    {
        // Examine the separation with the strongest evidence first.
        // Every pass either proves the answer or resolves one interval.
        while (lower_<=abandon) {
            int step=0,index=0,priority=std::numeric_limits<int>::min();
            for (int s=1;s<=order_/2;++s) {
                const auto& band=bands_[s-1];
                if (band.maxLo-band.minHi<=priority) continue;
                int near=0,far=0;
                for (int i=1;i<band.count;++i) {
                    if (band.trips[i].lo<band.trips[near].lo) near=i;
                    if (band.trips[i].hi>band.trips[far].hi) far=i;
                }
                const int minLo=band.trips[near].lo,maxHi=band.trips[far].hi;
                if (maxHi-minLo<=lower_) continue;
                step=s;
                priority=band.maxLo-band.minHi;
                index=band.minHi-minLo>maxHi-band.maxLo ? near : far;
            }
            if (!step) break;
            auto& band=bands_[step-1];
            const int d=distance(index,(index+step)%order_);
            if (d<band.trips[index].lo || d>band.trips[index].hi)
                throw std::logic_error("inconsistent start distance bounds");
            band.trips[index]={d,d};
            band.minHi=std::min(band.minHi,d);
            band.maxLo=std::max(band.maxLo,d);
            lower_=std::max(lower_,band.maxLo-band.minHi);
        }
        return lower_;
    }
private:
    struct Band {
        int count=0,minHi=std::numeric_limits<int>::max(),maxLo=0;
        std::array<Interval,MapGenControls::MaximumPlayers> trips{};
    };
    int order_,lower_=0;
    std::array<Band,MapGenControls::MaximumPlayers/2> bands_;
};
}
