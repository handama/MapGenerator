// The boundary of one island may visit the same exterior face twice
// through disjoint pairs of junctions. The long arm can be shortened
// on its own side, but may not pass around the back of the island.
#include "CurveArrangement.h"
#include "ContourEdit.h"
#include <iostream>
#include <stdexcept>
using namespace NewGenerator;

namespace {
void Split(int turn,int width,int height,int lip,int inset,int datum)
{
    const MapDomain map(120,120);
    const auto rotate=[&](Point v) {
        v=v-Point{width/2,height/2};
        for (int i=0;i<turn;++i) v={-v.y,v.x};
        return v+Point{120,120};
    };
    const auto leg=[&](std::initializer_list<Point> bends) {
        std::vector<RimEdge> edges;
        Point p=rotate(*bends.begin());
        for (auto v:bends) {
            const auto q=rotate(v);
            while (p!=q) {
                const int d=p.x<q.x ? 0 : p.y<q.y ? 1 : p.x>q.x ? 2 : 3;
                edges.push_back({p-RimEdge{{},d}.Start(),d});
                p=edges.back().End();
            }
        }
        return edges;
    };
    const Point a{inset,0},b{width-inset,0},c{b.x,height},d{a.x,height};
    const auto arm=leg({b,{width,0},{width,height},c});
    std::array rims{
        Contour(datum,false,leg({a,b}),1,4),
        Contour(datum,false,arm,1),
        Contour(datum,false,leg({c,d}),1,4),
        Contour(datum,false,leg({d,{0,height},{0,0},a}),1),
        Contour(datum,false,leg({b,{b.x,lip},{a.x,lip},a})),
        Contour(datum,false,leg({d,{d.x,height-lip},{c.x,height-lip},c}))};
    const CurveArrangement graph(map,rims);
    if (graph.CheckSides()) throw std::logic_error("invalid split fixture");
    const auto points=graph.Witnesses(1);
    if (points.empty() || graph.Witnesses(3).empty())
        throw std::runtime_error("lost centre across the two cap junctions");
    for (int shift:{1,3}) {
        const auto shortArm=leg({b,{width-shift,0},{width-shift,height},c});
        const auto other=leg({b,{b.x,-shift},{-shift,-shift},{-shift,height+shift},{c.x,height+shift},c});
        const auto fits=[&](const auto& path) {
            return PreservesFacePoints(arm,path,rotate(b),rotate(c),points);
        };
        if (!fits(shortArm) || fits(other)) throw std::runtime_error("wrong side of island");
    }
}
}

int main()
{
    int good=0,bad=0;
    for (int turn=0;turn<4;++turn) for (int w:{19,24,45}) for (int h:{23,38,55})
        for (int lip:{2,5}) for (int inset:{4,7}) for (int datum:{0,4}) {
            try {Split(turn,w,h,lip,inset,datum);++good;}
            catch (const std::exception& e) {
                if (++bad<=4) std::cout<<"FAIL "<<turn<<" "<<w<<" "<<h<<" "<<e.what()<<'\n';
            }
        }
    std::cout<<"split returns "<<good<<" passed, "<<bad<<" failed\n";
    return bad!=0;
}
