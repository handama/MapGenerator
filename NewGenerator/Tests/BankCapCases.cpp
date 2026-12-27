// A channel that cuts off just the extreme tip of the diamond.
#include "WaterPlan.h"
#include <iostream>
using namespace NewGenerator;

namespace {
void Tip(int width,int height,int axis,int depth,int margin)
{
    HeightField map(width,height);
    const auto dir=Direction[axis];
    const auto along=[&](Point p){return p.x*dir.x+p.y*dir.y;};
    int outer=-map.Extent();
    for (const auto& ring:MapRims(map)) for (auto e:ring.Edges())
        outer=std::max(outer,along(e.high));
    std::vector<Point> wet,tip;
    for (int y=0;y<map.Extent();++y) {
        auto [first,last]=map.AxisRange(y);
        for (int x=first;x<=last;++x) {
            const Point p{x,y};
            const int distance=outer-along(p);
            if (distance<depth) tip.push_back(p);
            else if (distance<depth+7) wet.push_back(p);
        }
    }
    if (tip.empty()) throw std::logic_error("missing tip");
    WaterBody bay{};
    bay.kind=WaterKind::Coast;
    bay.rims=OutlineCellRegion(wet,false);
    bay.seaBasins=bay.rims;
    std::vector<RegionSpan> reserve;
    if (margin==2) reserve.push_back({height,width,width+1});
    if (margin) reserve.push_back({tip.front().y,tip.front().x,tip.front().x+1});
    if (margin==2) reserve.push_back({height-1,width,width+1});
    const bool cover=!margin && tip.size()<MinimumConnectedRegionArea &&
        std::ranges::none_of(tip,[&](Point p){return map.InsideLocalSize(p,0);});
    WaterPlan water;
    std::string why;
    if (!PlanBody(map,water,std::move(bay),reserve,&why)) throw std::runtime_error("bay rejected "+why);
    auto& body=water.regions.front();
    for (auto p:tip)
        if (Covers(body.rims,p)!=cover || Covers(body.seaBasins,p)!=cover)
            throw std::runtime_error(cover ? "unusable cap" : "lost dry land");
    if (water.shores.size()!=(cover ? 1u : 2u)) throw std::runtime_error("wrong arc count");
    if (map.HasFilledLevels()) throw std::runtime_error("premature fill");
}
}
int main()
{
    int passed=0,failed=0;
    for (auto [w,h]:{Point{92,92},Point{112,96},Point{144,180},Point{200,200}})
        for (int direction=0;direction<4;++direction) for (int d=1;d<=8;++d)
            for (int locked:{0,1,2}) {
                try { Tip(w,h,direction,d,locked); ++passed; }
                catch (const std::exception& e) {
                    if (++failed<=5) std::cout<<"FAIL "<<w<<' '<<direction<<' '<<d<<' '<<locked<<' '<<e.what()<<'\n';
                }
            }
    std::cout<<"exterior caps "<<passed<<" passed, "<<failed<<" failed\n";
    return failed!=0;
}
