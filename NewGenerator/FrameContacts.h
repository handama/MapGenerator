#pragma once

#include "HeightField.h"

namespace NewGenerator
{
// A square corner tangent to the diamond has two invisible sides. It
// splits a visible rim even though there is no room for a landing at the
// frame. Its rotated copy may lie a row inside the frame. Trim only the
// isolated tip, with a complete inward corner and no adjacent frontage.
// The first dry neighbour on the low side must also clear the frame,
// otherwise ExposeBoundaryContacts splits it again at final clearance.
inline std::vector<Point> TangentFrameTips(const MapDomain& map,const auto& high)
{
    std::vector<Point> tips;
    for (int y=1;y<map.Extent();++y) {
        const auto [first,last]=map.AxisRange(y);
        if (last<=first) continue;
        for (int x:{first,last}) {
            const Point p{x,y};
            if (!high(p)) continue;
            for (int k=0;k<4;++k) {
                const auto a=Direction[k],b=Direction[(k+1)%4];
                if (map.Contains(p-a) || map.Contains(p-b)) continue;
                if (map.Contains(p+a-b) && map.Contains(p+b-a) && !high(p+a-b) && !high(p+b-a) &&
                    high(p+a) && high(p+b) && high(p+a+b) && high(p+a+a) && high(p+b+b)) {
                    tips.push_back(p);
                    tips.push_back(p+a);
                    tips.push_back(p+b);
                }
                break;
            }
        }
    }
    return tips;
}

// A first-tier shelf may have an uninterrupted lip just outside LocalSize
// and two separated playable shoulders. Continue the minimum section
// between those shoulders, only along an existing, unbroken outer strip.
// The whole section and its images must fit the terrain survey together.
inline std::vector<Point> PlayableFrameSkirts(const MapDomain& map,const auto& high,const auto& support)
{
    const auto live=[&](Point p){return map.InsideLocalSize(p,4);};
    std::vector<Point> added;
    const auto& action=map.symmetry;
    if (!live(action.center) || !action.Exact()) return added;
    for (int k=0;k<4;++k) {
        const Point a=Direction[k],b=Direction[(k+1)%4],t=a-b;
        Point p=action.center;
        while (live(p-a-b)) p=p-a-b;
        if (live(p-a)) p=p-a;
        while (live(p-t)) p=p-t;
        bool shoulder=false,gap=false;
        std::vector<Point> fill;
        for (;live(p);p=p+t) {
            // Two adjacent diagonals visit both parities of the frame.
            if (!high(p-a-b) || !high(p-b)) {
                shoulder=false;
                gap=false;
                fill.clear();
                continue;
            }
            bool full=true;
            auto q=p;
            for (int depth=0;depth<MinimumPlateauSection;++depth) {
                if (!high(q)) {
                    full=false;
                    if (shoulder) fill.push_back(q);
                    gap|=depth<2;
                }
                q=q+(depth%2 ? b : a);
            }
            if (!full) continue;
            if (shoulder && gap) {
                const auto size=added.size();
                bool fits=true;
                for (auto at:fill) {
                    for (int i=0;i<action.order;++i) {
                        const auto image=action.Map(at,i);
                        if (high(image)) continue;
                        if (!support(image)) {fits=false; break;}
                        added.push_back(image);
                    }
                    if (!fits) {added.resize(size);break;}
                }
            }
            shoulder=true;
            gap=false;
            fill.clear();
        }
    }
    return added;
}
}
