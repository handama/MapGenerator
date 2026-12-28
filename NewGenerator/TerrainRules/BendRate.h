#pragma once

#include "CliffRules.h"

namespace NewGenerator
{
// A rate applies to a whole through run, not to the individual gap
// between two turns. Length is counted in full centreline cells.
struct BendRate {
    int minimum=0;
    // Centreline cells left after charging bends on the two continuations.
    std::array<int,2> ends{};
    std::optional<int> straightCells;
    // A continuation not yet priced can only extend the visible run
    // touching that end. Losing the centre seam starts a new run.
    std::array<bool,2> deferred{};
    // An elbow or a short offset beside a side junction is assessed
    // from the actual corner locations by the independent road audit.
    bool sideJunction=false;

    bool FitsVisible(int cells,int bends,bool fromEntry,bool toExit) const {
        return (fromEntry && deferred[0]) || (toExit && deferred[1]) ||
            (sideJunction && bends<=2) || Fits(cells,bends);
    }

    bool AllowsTurns(int bends) const {
        return !straightCells || (sideJunction && bends<=2) || Fits(*straightCells+ends[0]+ends[1],bends);
    }

    bool Fits(int cells,int bends) const {
        return cells>=minimum*bends;
    }

    // Order in the empty rectilinear plane. Fixed headings and
    // the displacement constrain the number of quarter turns. A suffix
    // with no opposing headings has exactly its Manhattan length; only
    // a reversal on an axis can pay an outstanding length deficit.
    std::pair<int,int> Required(int cells,int bends,CliffPort current,CliffPort goal) const {
        const auto u=GridStep(current.facing^2),v=GridStep(goal.facing^2);
        const auto d=InterfacePoint(goal)-InterfacePoint(current);
        const auto dot=[&](Point p){return p.x*d.x+p.y*d.y;};
        const int direct=cells+(std::abs(d.x)+std::abs(d.y))/2;
        const auto need=[&](int total) {
            return std::pair{total,std::max(0,total*minimum-direct)};
        };
        if (u==v) {
            const int across=u.x*d.y-u.y*d.x;
            const int turns=across ? 2 : 0;
            if (dot(u)>=0 && Fits(direct,bends+turns)) return need(bends+turns);
            return need(bends+4);
        }
        if (u==Point{}-v) return need(bends+2);
        if (dot(u)>=0 && dot(v)>=0 && Fits(direct,bends+1)) return need(bends+1);
        return need(bends+3);
    }
};
}
