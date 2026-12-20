#pragma once

#include "../HeightField.h"
#include <algorithm>
#include <span>

namespace NewGenerator
{
// A local sufficient condition for deleting a set of passable vertices.
// Every external neighbour must remain in one component of the collar.
// Paths need no persistent labels or reservations. The same proof applies
// to a foundation, a raised or sunken landform, a tree, a rock or a reef.
// Enumerate real outgoing edges. In particular a cell next to a bridge
// lane cannot necessarily enter it from the side.
template<class Neighbors>
bool HasBypass(std::span<const Point> footprint,Neighbors neighbors,int margin=2)
{
    if (footprint.empty()) return true;
    Point lo=footprint.front(),hi=lo;
    for (auto p : footprint) {
        lo.x=std::min(lo.x,p.x); lo.y=std::min(lo.y,p.y);
        hi.x=std::max(hi.x,p.x); hi.y=std::max(hi.y,p.y);
    }
    lo=lo-Point{margin,margin};
    hi=hi+Point{margin,margin};
    const auto index=[&](Point p) { return p.x-lo.x+(hi.x-lo.x+1)*(p.y-lo.y); };
    enum State : std::uint8_t { Unknown, Closed, Reached };
    std::vector<State> state(index(hi)+1,Unknown);
    for (auto p : footprint) state[index(p)]=Closed;
    const auto inside=[&](Point p) {
        return p.x>=lo.x && p.y>=lo.y && p.x<=hi.x && p.y<=hi.y;
    };
    std::vector<Point> contacts;
    bool distant=false;
    for (auto p : footprint) neighbors(p,[&](Point q) {
        if (!inside(q)) distant=true;
        else if (state[index(q)]!=Closed) contacts.push_back(q);
    });
    // A nonlocal endpoint needs a proof outside this collar.
    if (distant || contacts.empty()) return false;
    if (contacts.size()==1) return true;
    std::vector<Point> pending{contacts.front()};
    state[index(pending.front())]=Reached;
    for (std::size_t i=0;i<pending.size();++i) neighbors(pending[i],[&](Point q) {
        if (!inside(q) || state[index(q)]!=Unknown) return;
        state[index(q)]=Reached;
        pending.push_back(q);
    });
    return std::ranges::all_of(contacts,[&](Point q) { return state[index(q)]==Reached; });
}
}
