// A dry plateau and a shore share two physical sockets. A half-turn
// of one rim and a reflection of the other disagree on their order.
#include "JunctionPlan.h"
#include <iostream>
using namespace NewGenerator;
namespace {
using Transform=MapSymmetry::Transform;
void Check(const CliffRules& rules,int radius,int gap,int skew,bool vertical,int mode)
{
    constexpr int centre=105;
    HeightField map(centre,centre);
    map.symmetry={mode==2 ? (vertical ? Transform::MirrorX : Transform::MirrorY) :
        Transform::Center,2,2*centre,{centre,centre}};
    if (mode==1) {
        map.symmetry.riverOrder=2;
        map.symmetry.riverAxis=vertical ? Point{0,1} : Point{1,0};
    }
    const auto box=[&](int first,int past,int start,int end,bool high) {
        if (!vertical) { std::swap(first,start);std::swap(past,end); }
        std::vector<RegionSpan> rows;
        for (int y=start;y<end;++y) rows.push_back({y+centre,first+centre,past+centre});
        return OutlineRegionSpans(rows,high);
    };
    WaterPlan water;
    auto& body=water.regions.emplace_back();
    body.kind=WaterKind::River;
    body.system=1;
    // Keep the source banks below the straight-reach limit. A long
    // rectangle would reject every contact for an unrelated reason.
    std::vector<RegionSpan> banks;
    for (int t=-67;t<=67;++t) {
        const int phase=std::abs(t)%24;
        const int reach=radius-std::clamp(std::min(phase,24-phase)-5,0,5);
        if (vertical) banks.push_back({centre+t,centre-reach,centre+reach+1});
        else for (int y=-reach;y<=reach;++y) banks.push_back({centre+y,centre+t,centre+t+1});
    }
    body.rims=OutlineRegionSpans(UnionRegionSpans(std::move(banks)),false);
    RebuildWaterGuides(map,water);
    water.openContacts=true;
    const auto area=water.area;
    const int edge=radius+gap;
    const int second=mode==2 ? skew : -skew;
    std::array<ContactPlanner::Face,2> dry{{
        {box(-edge-26,1-edge,skew-34,skew+35,true),1},
        {box(edge,edge+27,second-34,second+35,true),0}}};
    auto plan=PlanContacts(map,water,rules);
    plan.coast(dry,.18,[](Point){return true;},[&](Point p){return 2.-.02*std::abs((vertical ? p.y : p.x)-centre);});
    if (map.HasFilledLevels() || water.area!=area) throw std::runtime_error("changed water or filled early");
    for (const auto& face:dry) {
        const auto& edges=face.rims.at(0).Edges();
        int turns=0;
        for (std::size_t i=0;i<edges.size();++i)
            turns+=water.sharedEdges.contains(edges[i])!=water.sharedEdges.contains(edges[(i+1)%edges.size()]);
        if (turns!=(mode==1 ? 0 : 2)) throw std::runtime_error("incorrect return count "+std::to_string(turns));
    }
}
}
int wmain(int argc,wchar_t** argv)
{
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    int passed=0,failed=0;
    for (int mode:{0,1,2}) for (int r:{7,10,13}) for (int gap:{5,7,9})
        for (int skew:{-6,0,6}) for (bool vertical:{false,true}) {
            try { Check(rules,r,gap,skew,vertical,mode);++passed; }
            catch (const std::exception& e) {
                if (++failed<8) std::cerr<<mode<<" "<<r<<" "<<gap<<" "<<skew<<" "<<vertical<<" "<<e.what()<<"\n";
            }
        }
    std::cout<<"waterfront order "<<passed<<" passed, "<<failed<<" failed\n";
    return failed!=0;
}
