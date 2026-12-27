// Landing shoulders can close very small bays. Exercise the same
// oriented coast union and both sea boundaries used before shaping.
#include "BankLinks.cpp"
#include <iostream>
using namespace NewGenerator;

namespace {
void Inlet(int turn,int side,int depth,int width,int offset,bool detached=false)
{
    HeightField map(140,140);
    const MapSymmetry angles{MapSymmetry::Transform::Rotate,4,280,{140,140}};
    const auto point=[&](int x,int y){return angles.Map({114+x,140+side*y},turn);};
    constexpr int apron=BankApproach::Apron;
    WaterPlan plan;
    std::vector<Contour> land;
    for (int i:{0,1}) {
        std::vector<RegionSpan> rows;
        for (int y=-24;y<=24;++y) for (int j=0;j<40;++j) {
            if (!i && y>=offset && y<offset+width && j<=apron+depth) continue;
            const auto p=point(i ? 52+j : -j,y);
            rows.push_back({p.y,p.x,p.x+1});
        }
        rows=UnionRegionSpans(std::move(rows));
        const auto rims=OutlineRegionSpans(rows,true);
        const int area=RegionArea(map,rows);
        land.push_back(rims.at(0));
        plan.primary.push_back({point(i ? 75 : -24,0),1,area,area,rims});
    }
    auto& sea=plan.regions.emplace_back();
    sea.kind=WaterKind::Coast;
    sea.rims=CombineRegionRims(MapRims(map),land,RimOperation::Subtract,false);
    sea.seaBasins=sea.rims;
    auto a=point(0,0),b=point(52,0);
    if (b<a) plan.approaches.push_back({b,a,2,1,52});
    else plan.approaches.push_back({a,b,1,2,52});
    std::map<int,std::vector<RegionSpan>> caps;
    std::vector<Point> held;
    ProjectLandings(plan.approaches,false,caps,held);
    if (detached) {
        const auto p=point(25,32);
        caps[1].push_back({p.y,p.x,p.x+1});
    }
    const bool closed=offset==4;
    const bool invalid=detached || (closed && depth*width>=MinimumConnectedRegionArea);
    try {
        JoinLandings(map,plan,caps);
    } catch (const std::runtime_error& e) {
        if (invalid && std::string(e.what()).starts_with("disconnected landing")) return;
        throw;
    }
    if (invalid) throw std::runtime_error("detached land or substantial lake accepted");
    const auto& bank=plan.primary.front();
    for (int k=1;k<=depth;++k) for (int w=0;w<width;++w) {
        const auto p=point(-apron-k,offset+w);
        if (Covers(bank.rims,p)!=closed || Covers(sea.rims,p)==closed || Covers(sea.seaBasins,p)==closed)
            throw std::runtime_error("bank and basin disagree");
    }
    if (bank.rims.size()!=1 || bank.area!=RegionArea(map,RegionInterior(bank.rims,map.Extent())) ||
        map.HasFilledLevels()) throw std::runtime_error("lost bank or premature surface");
}
}
int main()
{
    int passed=0,failed=0;
    for (int k=0;k<4;++k) for (int side:{-1,1}) for (int depth:{1,3,9,24,25,26})
        for (int width:{1,2,3}) for (int offset:{4,11}) {
            try {Inlet(k,side,depth,width,offset); ++passed;}
            catch (const std::exception& e) {
                if (++failed<=4) std::cout<<"depth "<<depth<<" width "<<width<<" offset "<<offset<<" "<<e.what()<<'\n';
            }
        }
    for (int k=0;k<4;++k) for (int side:{-1,1}) {
        Inlet(k,side,3,1,11,true);
        ++passed;
    }
    std::cout<<"landing inlets "<<passed<<" passed, "<<failed<<" failed\n";
    return failed!=0;
}
