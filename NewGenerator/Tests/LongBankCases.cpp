// Open courses, joined tributaries, cutouts and independent inner banks.
// Measure the visible bank, and separately check the water witnesses.
#include "WaterPlan.cpp"
#include <iostream>
using namespace NewGenerator;
namespace {
void Survey(int model,int width) {
    HeightField map(96,96);
    DescribeRegionLevels({{}},map);
    std::vector<RegionSpan> rows;
    WaterBody body{WaterKind::River};
    for (int y=1;y<map.Extent();++y) for (int x=1;x<map.Extent();++x) {
        Point p{x,y};
        if (!map.Contains(p)) continue;
        const int a=x+y-192,b=x-y;
        const bool arm=model==1 && a>0 && a<36 && std::abs(b-6)<6;
        const bool cut=model==2 && std::abs(b)<10 && a>3;
        const bool hole=model==3 && std::abs(b)<10 && std::abs(a)<5;
        const int offset=model==4 ? int(3*std::sin(b*.12)) :
            model==5 ? (b/13)%3 : model==6 ? (b>18 ? 3 : b< -18 ? -3 : 0) : 0;
        if ((std::abs(a-offset)<=width && !cut && !hole) || arm) rows.push_back({y,x,x+1});
    }
    body.rims=OutlineRegionSpans(UnionRegionSpans(std::move(rows)),false);
    for (int x=50;x<141;++x) {
        Point p{x,192-x-(model==3?8:0)};
        if (Covers(body.rims,p)) body.course.push_back(p);
    }
    if (model==1) body.tributaries.push_back({{112,110},{111,111}});
    if (model>=4) {
        body.course.clear();
        for (int x=51;x<=141;++x) body.course.push_back({x,192-x});
    }
    auto before=ClipBanks(map,body,1);
    if (std::ranges::none_of(before,[](auto& c){return !MeasureMacroReaches(c).empty();}))
        throw std::logic_error("no long reach");
    if (!ShapeWaterGuides(map,{},body,1)) throw std::logic_error("unresolved reach");
    auto after=ClipBanks(map,body,1);
    if (before.size()!=after.size()) throw std::logic_error("lost opening");
    for (auto& c:after) if (!MeasureMacroReaches(c).empty()) throw std::logic_error("unshaped reach");
    for (auto p:body.course) if (!Covers(body.rims,p)) throw std::logic_error("lost water course");
    if (model==3 && Covers(body.rims,{96,96})) throw std::logic_error("island flooded");
}
}
int main() {
    int failed=0;
    for (int m=0;m<7;++m) for (int raw:{0,1,2}) {
        int w=m<4 ? 12+6*raw : 5+raw;
        try { Survey(m,w); }
        catch(const std::exception& e) { ++failed;std::cerr<<m<<" "<<w<<" "<<e.what()<<std::endl; }
    }
    std::cout<<21-failed<<" / 21"<<std::endl;
    return failed!=0;
}
