#pragma once

#include "HeightField.h"

namespace NewGenerator
{
inline bool IsolatedSquareCorner(const MapDomain& map,Point p,Point a,Point b,const auto& high)
{
    return map.Contains(p+a-b) && map.Contains(p+b-a) && !high(p+a-b) && !high(p+b-a)
        && high(p+a) && high(p+b) && high(p+a+b) && high(p+a+a) && high(p+b+b);
}

// A diagonal of the physical frame can be one station longer on its
// opposite side. A narrow tangent may therefore split an open shelf
// on just some turns. Retract its two outer rows only when the rotated
// lip stops short and the entire inner ledge is present on every turn.
inline std::vector<Point> UnevenFrameContacts(const MapDomain& map,const MapSymmetry& action,
    const auto& high)
{
    std::vector<Point> retired;
    if (!action.Enabled() || !action.Exact()) return retired;
    for (int y=1;y<map.Extent();++y) {
        const auto [lo,hi]=map.AxisRange(y);
        for (int x:{lo,hi}) {
            const Point start{x,y};
            if (!map.Contains(start) || !high(start)) continue;
            for (int k=0;k<4;++k) {
                const auto a=Direction[k],b=Direction[(k+1)%4],along=a-b;
                if (map.Contains(start-a) || map.Contains(start-b) ||
                    !map.Contains(start-along) || high(start-along)) continue;
                std::vector<Point> row;
                auto p=start;
                while (map.Contains(p) && high(p) && row.size()<MinimumPlateauSection) {
                    row.push_back(p);
                    p=p+along;
                }
                if (!map.Contains(p) || row.size()>=MinimumPlateauSection) continue;
                bool inset=false,solid=true;
                for (int turn=0;turn<action.order;++turn) {
                    const auto image=[&](Point q){return action.Map(q,turn);};
                    bool detached=true;
                    for (auto q:row) {
                        for (auto v:{q,q+a,q+b,q+a+a,q+a+b,q+b+b})
                            if (!map.Contains(image(v)) || !high(image(v))) solid=false;
                        for (auto v:{q-a,q-b})
                            if (!map.Contains(image(v)) || high(image(v))) detached=false;
                    }
                    inset|=detached;
                }
                if (!inset || !solid) continue;
                for (auto q:row) for (auto v:{q,q+a,q+b})
                    for (int turn=0;turn<action.order;++turn) retired.push_back(action.Map(v,turn));
            }
        }
    }
    std::ranges::sort(retired);
    retired.erase(std::unique(retired.begin(),retired.end()),retired.end());
    return retired;
}

// A long diagonal of the physical frame has one extra outer
// row. Complete a broad frontage on that row when every image
// already reaches the border on the same inner section. Retain
// playable ground and any reserved or unmatched opening.
inline std::vector<Point> CompleteFrameFronts(const MapDomain& map,const MapSymmetry& action,int level,
    const auto& high,const auto& free)
{
    std::vector<Point> added;
    if (!action.Enabled() || !action.Exact()) return added;
    for (int y=1;y<map.Extent();++y) {
        const auto [lo,hi]=map.AxisRange(y);
        for (int x:{lo,hi}) {
            const Point p{x,y};
            if (!map.Contains(p) || high(p)) continue;
            for (int i=0;i<4;++i) {
                const auto a=Direction[i],b=Direction[(i+1)%4],along=a-b;
                const auto lip=[&](Point q) {
                    return map.Contains(q) && !high(q) && !map.Contains(q-a) && !map.Contains(q-b)
                        && high(q+a) && high(q+b);
                };
                if (!lip(p) || lip(p-along)) continue;
                std::vector<Point> row;
                bool match=true,shorter=false;
                for (auto q=p;lip(q);q=q+along) {
                    row.push_back(q);
                    if (!free(q) || map.InsideLocalSize(q,level)) match=false;
                    for (int k=1;k<action.order;++k) {
                        const auto img=[&](Point v){return action.Map(v,k);};
                        for (auto v:{q+a,q+b}) if (!map.Contains(img(v)) || !high(img(v))) match=false;
                        if (!map.Contains(img(q))) shorter=true;
                        else if (!high(img(q))) match=false;
                    }
                }
                if (!match || !shorter) continue;
                // Measure support on the continuous inward ledge. Two
                // existing lips may leave several much shorter openings
                // on the outer row. Never transfer permission to fill
                // from one opening to another, or extend a free end.
                auto width=row.size()+1;
                const auto flank=[&](Point q) {
                    return map.Contains(q) && !map.Contains(q-a) && !map.Contains(q-b);
                };
                const auto before=p-along,after=row.back()+along;
                if (width<MinimumPlateauSection && flank(before) && high(before) && flank(after) && high(after)) {
                    const auto supported=[&](Point q) {
                        if (!flank(q)) return false;
                        for (auto v:{q+a,q+b}) for (int turn=0;turn<action.order;++turn) {
                            const auto at=action.Map(v,turn);
                            if (!map.Contains(at) || !high(at)) return false;
                        }
                        return true;
                    };
                    for (auto q=before;width<MinimumPlateauSection && supported(q);q=q-along) ++width;
                    for (auto q=after;width<MinimumPlateauSection && supported(q);q=q+along) ++width;
                }
                if (width>=MinimumPlateauSection) added.insert(added.end(),row.begin(),row.end());
            }
        }
    }
    return added;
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

// A continuation outside the physical diamond can expose a detached
// second lip in the shorter sectors. Keep the lip that touches playable
// ground, and leave balanced exterior features alone. Both projections
// and every low neighbour must be clear before cutting a tip.
inline std::vector<Point> DetachedFrameTips(const MapDomain& map,const MapSymmetry& action,
    const auto& high,int low)
{
    const auto visible=[&](Point p) {
        return map.InsideLocalSize(p,low+4) || map.InsideLocalSize(p,low) ||
            std::ranges::any_of(Direction,[&](Point d) {
                return map.Contains(p+d) && map.InsideLocalSize(p+d,low);
            });
    };
    std::vector<unsigned char> seen(std::size_t(map.Extent())*map.Extent());
    std::vector<std::vector<Point>> detached;
    for (int y=1;y<map.Extent();++y) {
        const auto [first,last]=map.AxisRange(y);
        for (int x:{first,last}) {
            const Point start{x,y};
            if (!map.Contains(start) || !high(start) || seen[map.Index(start)] || visible(start)) continue;
            std::vector<Point> part{start};
            bool held=false;
            seen[map.Index(start)]=1;
            // Two arcs meeting only at a vertex still share a contact.
            for (std::size_t i=0;i<part.size();++i) for (int u=-1;u<=1;++u) for (int v=-1;v<=1;++v) {
                const auto p=part[i]+Point{u,v};
                if (!map.Contains(p) || seen[map.Index(p)] || !high(p)) continue;
                if (visible(p)) { held=true; continue; }
                part.push_back(p);
                seen[map.Index(p)]=1;
            }
            if (!held) {
                for (auto p:part) seen[map.Index(p)]=2;
                detached.push_back(std::move(part));
            }
        }
    }
    std::vector<Point> removed;
    for (const auto& part:detached) {
        const auto continuation=[&](Point p) {
            for (auto d:Direction) if (!map.Contains(p+d) && high(p+d)) {
                for (int k=1;k<action.order;++k) {
                    const auto q=action.Map(p+d,k);
                    if (map.Contains(q) && high(q) && seen[map.Index(q)]!=2) return true;
                }
            }
            return false;
        };
        if (std::ranges::any_of(part,continuation)) removed.insert(removed.end(),part.begin(),part.end());
    }
    return removed;
}

// A shelf at any elevation can have an uninterrupted lip just outside LocalSize
// and two separated playable shoulders. Continue the minimum section
// between those shoulders, only along an existing, unbroken outer strip.
// The whole section and its images must fit the terrain survey together.
inline std::vector<Point> PlayableFrameSkirts(const MapDomain& map,const MapSymmetry& action,int level,
    const auto& high,const auto& support)
{
    const auto live=[&](Point p){return map.InsideLocalSize(p,level);};
    std::vector<Point> added;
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

// Survey the capacity of a lower shelf before drawing its upper one.
// A possible upper strip needs the full parent inset at every station,
// including the invisible continuation and all symmetry images.
inline std::vector<Point> FrameSkirtFootings(const MapDomain& map,const MapSymmetry& action,int level,
    const auto& inset,const auto& high,const auto& support)
{
    const auto square=[](Point p,const auto& visit) {
        for (int y=-MinimumPlateauSection;y<=MinimumPlateauSection;++y)
            for (int x=-MinimumPlateauSection;x<=MinimumPlateauSection;++x)
                if (!visit(p+Point{x,y})) return false;
        return true;
    };
    const auto fits=[&](Point p) {
        return square(p,[&](Point q){return high(q) || support(q);});
    };
    const auto section=PlayableFrameSkirts(map,action,level,inset,fits);
    std::vector<Point> added;
    for (auto p:section) square(p,[&](Point q) {
        if (!high(q)) added.push_back(q);
        return true;
    });
    return added;
}
}
