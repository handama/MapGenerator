// A square lobe touches the physical frame, comes up one row short,
// or has a genuine opening. A second arm may or may not reach the sea.
#include "WaterPlan.cpp"
#include <iostream>
#include <stdexcept>
using namespace NewGenerator;

namespace {
bool Mouth(int turn,int offset,int inset,int hold,bool arm,int z)
{
    HeightField map(104,104);
    const auto a=Direction[turn],b=Direction[(turn+1)%4];
    auto r=map.symmetry.center+Point{offset*(a.x-b.x),offset*(a.y-b.y)};
    while (map.Contains(r-a-b)) r=r-a-b;
    if (map.Contains(r-a)) r=r-a;
    if (map.Contains(r-b)) r=r-b;
    const Point tip=r+Point{inset*a.x,inset*a.y};
    std::vector<RegionSpan> cells;
    for (int i=0;i<=map.Extent();++i) for (int j=0;j<=23;++j) {
        if (i>=23 && (!arm || j<6 || j>=15)) continue;
        const Point p=tip+Point{a.x*i+b.x*j,a.y*i+b.y*j};
        if (map.Contains(p)) cells.push_back({p.y,p.x,p.x+1});
    }
    const auto original=UnionRegionSpans(std::move(cells));
    WaterBody body{WaterKind::Coast,{},OutlineRegionSpans(original,false),{},{},{}};
    body.level=z;
    if (hold==1) body.course={tip,tip+a};
    if (hold==2) body.openMouths.emplace(tip+a,WaterBody::Outlet{tip});
    if (hold==3) body.tributaries={{tip+b,tip}};
    const auto before=ClipBanks(map,body,1);
    const bool changed=TrimIncidentalContacts(map,body,before,original);
    const bool visible=map.InsideLocalSize(tip,z) ||
        (!inset && (map.InsideLocalSize(tip+a,z) || map.InsideLocalSize(tip+b,z)));
    const bool wanted=arm && !hold && !visible && (inset==0 || inset==1);
    if (changed!=wanted) throw std::logic_error("wrong tangent decision");
    const auto after=ClipBanks(map,body,1);
    if (before.size()!=after.size()+(wanted && !inset)) throw std::logic_error("lost actual frontage");
    const auto inside=RegionInterior(body.rims,map.Extent());
    const int loss=RegionArea(map,original)-RegionArea(map,inside);
    if (loss!=(wanted ? (inset ? 1 : 3) : 0)) throw std::logic_error("wrong tip extent");
    return changed;
}
}
int main()
{
    int clipped=0,total=0;
    for (int turn=0;turn<4;++turn) for (int offset:{-15,0,21})
        for (int inset:{-3,-1,0,1,2,5}) for (int hold=0;hold<4;++hold)
            for (bool arm:{false,true}) for (int z:{0,4,8}) {
                try {clipped+=Mouth(turn,offset,inset,hold,arm,z);++total;}
                catch (const std::exception& e) {
                    std::cout<<"FAIL "<<turn<<" "<<offset<<" "<<inset<<" "<<hold<<" "<<arm<<" "<<z<<" "<<e.what()<<"\n";
                    return 1;
                }
            }
    std::cout<<"shore frame "<<total<<" tested, "<<clipped<<" trimmed\n";
    return !clipped;
}
