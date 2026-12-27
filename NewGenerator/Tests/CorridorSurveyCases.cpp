// A straight road fixes dry cells even far away from a bend.
// A deck at the same station can leave its retained wet face below.
#include "RoadLayout.cpp"
#include <iostream>
#include <stdexcept>
using namespace NewGenerator;

namespace {
void Through(const CliffRules& rules,int axis,int side,int gap,int delta,int level,bool wet,bool first)
{
    TerrainPlan terrain{HeightField(90,90,level)};
    auto& map=terrain.levels;
    DescribeRegionLevels({},map);
    if (wet) {
        std::vector<RegionSpan> rows;
        for (int y=54;y<=126;++y) rows.push_back({y,54,126});
        const auto bank=OutlineRegionSpans(rows,false);
        terrain.wet=CurveRegionValues(map.Extent(),std::array{CurveRegionSource{1,bank}});
    }
    const auto center=ReadBoundaryCell(map,terrain.wet,{90,90});
    if (center.level!=level || center.waterOwner!=int(wet)) throw std::logic_error("invalid survey");
    LocalWalkGraph walking(map,terrain.wet,{});
    const auto half=CliffRules::Highway().lanes/2;
    const Corridor c{axis,90,58,122};
    const auto step=Direction[axis^1];
    const auto tip=c.At(90+delta)+Point{side*gap*step.x,side*gap*step.y};
    const Survey survey{terrain,walking,false,rules,map,half,{tip}};
    const int border=half+FlatApronReach+1;
    const auto before=90+delta-border;
    const auto test=[&](int a,int b,bool affected) {
        const bool blocked=survey.Strip(c,a,b)==Survey::Occupied;
        if (blocked!=(!wet && affected && gap<=border)) throw std::logic_error("wrong interval");
    };
    if (first) test(c.begin,before-1,false);
    test(c.begin,c.end,true);
    test(before,before,true);
    test(before+2*border+1,c.end,false);
    if (!first) test(c.begin,before-1,false);
}

void Spacing(int sign,int scale,int hole,int shift,int gap)
{
    std::vector<int> axes;
    for (int k=0;k<=scale;++k) {
        const int p=k*sign+shift;
        if (std::abs(k-scale/2)>hole) axes.push_back(p);
    }
    BankApproach::Frontage side;
    for (int x:axes) side.Include(x);
    const auto free=[&](int a,int b) {
        return BankApproach::Separation({a,11},{a,24},{b,13},{b,22})>BankApproach::SameReachSpacing;
    };
    bool pair=false,kept=false;
    const int chosen=shift+sign*gap;
    for (int a:axes) {
        for (int b:axes) pair|=free(a,b);
        kept|=free(a,chosen);
    }
    if (side.Divides(chosen)!=(pair && !kept)) throw std::logic_error("lost bridge alternative");
}
}
int wmain(int argc,wchar_t** argv)
{
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    int strips=0,spans=0;
    for (int axis:{0,1}) for (int side:{-1,1}) for (int gap=0;gap<=5;++gap)
        for (int station:{-16,0,13}) for (int z:{0,4}) for (bool water:{false,true}) for (bool cache:{false,true}) {
            Through(rules,axis,side,gap,station,z,water,cache);++strips;
        }
    for (int side:{-1,1}) for (int span:{19,30,31,36,45,53,62}) for (int gap:{-1,0,2,9})
        for (int offset:{-105,14,103}) for (int lane=-2;lane<=span+2;++lane) {
            Spacing(side,span,gap,offset,lane);++spans;
        }
    std::cout<<"corridor intervals "<<strips<<", independent bridge axes "<<spans<<" passed\n";
}
