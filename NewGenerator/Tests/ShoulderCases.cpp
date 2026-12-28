// Opposed bends from a pre-shaping survey, cropped to the facing banks.
// Preserve a water witness on both sides and test both registration orders.
#include "WaterPlan.cpp"
#include <iostream>
using namespace NewGenerator;
namespace {
bool Check(int shape,bool reverse) {
    HeightField map(96,96);
    DescribeRegionLevels({{}},map);
    constexpr int right[]={129,126,124,122,122,122,119,117,115,114,111,108,105,103,103,102,
        101,101,101,98,97,95,95,94,94,94,93,91,89,87,85,82,80,79,79};
    constexpr int left[]={105,102,102,102,101,100,97,94,94,94,93,92,91,89,86,83,81,79,77,76,74,72,70,69};
    std::vector<WaterBody> systems;
    for (int k=0;k<2;++k) {
        const bool east=(k!=0)!=reverse;
        auto& b=systems.emplace_back(WaterBody{WaterKind::River});
        std::vector<RegionSpan> rows;
        for (int t=0;t<(east?std::size(right):std::size(left));++t) {
            int x=east?right[t]:left[t];
            if (!east && shape==1 && t<9) x-=9-t; // receding head
            if (east && shape==2 && t>29) x=right[29]; // vertical tail
            if (shape==3 && !east) x-=18; // separated control
            const int y=t+79;
            rows.push_back({y,east?x:x-16,east?x+16:x});
            b.course.push_back({x+(east?8:-8),y});
        }
        b.rims=OutlineRegionSpans(rows,false);
    }
    const auto conflicts=[&] {
        int count=0;
        for (auto& a:systems[0].rims) for (auto& b:systems[1].rims)
            for (auto p:a.Edges()) for (auto q:b.Edges()) {
                auto v=p.high-q.high;
                if (std::max(0,std::abs(v.x)-ShoreClearance)+
                    std::max(0,std::abs(v.y)-ShoreClearance)<=ShoreClearance) ++count;
            }
        return count;
    };
    const int before=conflicts();
    auto saved=systems;
    ShareRiverShoulders(map,systems);
    const int after=conflicts();
    std::cout<<shape<<" reverse="<<reverse<<" before="<<before<<" after="<<after<<"\n";
    for (int i=0;i<2;++i) {
        auto& b=systems[i];
        if (b.rims.size()!=1 || !ConnectedInLocalSize(map,b.rims,0)) return false;
        for (auto p:saved[i].course) if (!Covers(b.rims,p)) return false;
        if (shape==3 && !std::ranges::equal(MapInterior(map,b.rims),MapInterior(map,saved[i].rims),[](auto a,auto b){return a.y==b.y && a.first==b.first && a.past==b.past;})) return false;
    }
    return !after && (shape==3 ? !before : before>0);
}
}
int main() {
    bool ok=true;
    for (int shape=0;shape<4;++shape) for (bool order:{false,true}) ok=Check(shape,order) && ok;
    return ok?0:1;
}
