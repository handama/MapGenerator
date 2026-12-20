#pragma once

#include "HeightField.h"

#include <cstdlib>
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
}
