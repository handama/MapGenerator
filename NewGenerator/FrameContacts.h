#pragma once

#include "HeightField.h"

namespace NewGenerator
{
inline bool IsolatedSquareCorner(const MapDomain& map,Point p,Point a,Point b,const auto& high)
{
    return map.Contains(p+a-b) && map.Contains(p+b-a) && !high(p+a-b) && !high(p+b-a)
        && high(p+a) && high(p+b) && high(p+a+b) && high(p+a+a) && high(p+b+b);
}

// A square corner tangent to the diamond has two invisible sides. It
// splits a visible rim even though there is no room for a landing at the
// frame. Its rotated copy may lie a row inside the frame. Trim only the
// isolated tip, with a complete inward corner and no adjacent frontage.
// The first dry neighbour on the low side must also clear the frame,
// otherwise ExposeBoundaryContacts splits it again at final clearance.
inline std::vector<Point> TangentFrameTips(const MapDomain& map,const auto& high,bool isolatedOnly=false)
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
                // The exposed ends of two different lips can meet at
                // one vertex. Open their low notch through the border,
                // including its images on the longer diagonal.
                if (!isolatedOnly && map.Contains(p+a-b) && high(p+a-b) && !high(p+a) && !high(p+a+a+b)) {
                    for (int i=0;i<map.symmetry.order;++i) for (auto at:{p,p+a-b}) {
                        const auto q=map.symmetry.Map(at,i);
                        if (map.Contains(q) && high(q)) tips.push_back(q);
                    }
                }
                if (IsolatedSquareCorner(map,p,a,b,high)) {
                    tips.push_back(p);
                    tips.push_back(p+a);
                    tips.push_back(p+b);
                }
                break;
            }
        }
    }
    if (isolatedOnly) return tips;
    // A short edge interval meeting the vertex of the diamond may
    // otherwise slide onto another side after a turn. Keep only the
    // common lip within the corner, leaving the interior shoulders free.
    const auto& action=map.symmetry;
    if (action.Exact() && action.Enabled()) {
        constexpr int corner=2*MinimumPlateauSection;
        // A corner has to see the already retracted tangent on its
        // peer. Otherwise the extra diagonal can keep a one-cell spur
        // with two new arc ends after that tangent has disappeared.
        const std::set<Point> retired(tips.begin(),tips.end());
        const auto remains=[&](Point p){return high(p) && !retired.contains(p);};
        const auto check=[&](Point p) {
            if (!high(p)) return;
            for (int k=1;k<action.order;++k) {
                const auto q=action.Map(p,k);
                if (map.Contains(q) ? remains(q) : std::ranges::any_of(Direction,
                    [&](Point d){return map.Contains(q+d) && remains(q+d);})) continue;
                tips.push_back(p);
                break;
            }
        };
        for (int y=1;y<map.Extent();++y) {
            const auto [first,last]=map.AxisRange(y);
            if (y<=corner || y>=map.Extent()-corner) {
                for (int x=first;x<=last;++x) check({x,y});
            } else {
                for (int x=first;x<=std::min(last,corner);++x) check({x,y});
                for (int x=std::max(first,map.Extent()-corner);x<=last;++x) check({x,y});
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
        // Both alternating diagonals must carry the same visible lip.
        // The uninterrupted outer strip may be several rows back, as
        // the projection of the high side is farther from the frame.
        const auto cell=[&](Point q,int depth) {
            const int odd=depth%2!=0;
            const int rows=(depth-odd)/2;
            return q+Point{(a.x+b.x)*rows,(a.y+b.y)*rows}+(odd ? a : Point{});
        };
        std::vector<Point> span;
        for (;live(p);p=p+t) {
            const bool shoulder=high(p) && high(p+a);
            if (!span.empty()) span.push_back(p);
            if (!shoulder) continue;
            if (span.size()>2) {
                // Keep the two shoulders connected through their own
                // existing strip. Never bridge independent shelves, even
                // where their hidden portions approach within one cell.
                for (int top=-2; ;top-=2) {
                    if (std::ranges::any_of(span,[&](Point q){return !map.Contains(cell(q,top));})) break;
                    const auto strip=[&](Point q){return high(cell(q,top)) && high(cell(q,top+1));};
                    if (!strip(span.front()) || !strip(span.back())) break;
                    if (!std::ranges::all_of(span,strip)) continue;
                    // Carry the whole section to full-width shoulders
                    // where they exist. A one-cell join can be cut apart
                    // again by the mandatory width of a native cliff.
                    const auto anchor=[&](Point p,Point step) {
                        for (auto edge=p;live(edge) && strip(edge);edge=edge+step) {
                            int depth=top+2;
                            while (depth<MinimumPlateauSection && high(cell(edge,depth))) ++depth;
                            if (depth==MinimumPlateauSection) return edge;
                        }
                        return p;
                    };
                    const auto begin=anchor(span.front(),b-a),end=anchor(span.back(),a-b);
                    const auto size=added.size();
                    bool fits=true;
                    for (auto q=begin+t;q!=end && fits;q=q+t) {
                        for (int depth=top+2;depth<MinimumPlateauSection && fits;++depth) {
                            const auto at=cell(q,depth);
                            if (high(at)) continue;
                            for (int i=0;i<action.order;++i) {
                                const auto image=action.Map(at,i);
                                if (high(image)) continue;
                                if (!support(image)) {fits=false; break;}
                                added.push_back(image);
                            }
                        }
                    }
                    if (!fits) added.resize(size);
                    break;
                }
            }
            span.assign(1,p);
        }
    }
    return added;
}
}
