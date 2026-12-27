// Paired reaches whose clearance bands meet on one side of a meander.
#include "FreeComposition.h"
#include "WaterPlan.h"
#include <iostream>
using namespace NewGenerator;

namespace {
void Channels(int axis,int curve,int width,int drift,bool split)
{
    HeightField map(126,126);
    map.symmetry={MapSymmetry::Transform::Center,2,252,{126,126}};
    WaterPlan water;
    FreeComposition art;
    art.wet=FreeComposition::Reaches;
    art.waterOrder=2;
    art.valley.channel=true;
    const auto a=Direction[axis],b=Direction[(axis+1)%4];
    const int middle=width+ShoreClearance;
    for (int sign:{-1,1}) for (int bank:{0,1}) {
        std::vector<RegionSpan> rows;
        const int separation=2*middle+2+(split ? -drift : 3);
        for (int t=-125;t<=125;++t) {
            const int center=20+bank*separation;
            const int shift=bank && sign>0 && std::abs(t-curve)<14 ? drift : 0;
            for (int u=center-width-shift;u<=center+width;++u) {
                const auto p=map.symmetry.center+Point{a.x*t+b.x*sign*u,a.y*t+b.y*sign*u};
                if (map.Contains(p)) rows.push_back({p.y,p.x,p.x+1});
            }
        }
        auto rims=OutlineRegionSpans(UnionRegionSpans(std::move(rows)),true);
        WaterBody body{};
        body.kind=WaterKind::River;
        body.rims=rims;
        water.regions.push_back(std::move(body));
        for (auto& rim:rims) for (auto& arc:ClipContourToMap(map,rim)) water.shores.push_back(std::move(arc));
    }
    art.PlanRiverCrossings(map,water,0);
    if (art.valley.cuts.empty()) throw std::runtime_error("lost the high datum");
    const auto spans=MapInterior(map,art.valley.cuts);
    const auto demand=water.SurveyExtent(map,WaterPlan::Apron::Valley);
    for (auto row:demand) for (int x=row.first;x<row.past;++x) {
        const Point p{x,row.y},q=map.symmetry.Map(p);
        if (!Covers(spans,p)) throw std::runtime_error("cut through a bank");
        if (map.Contains(q) && !Covers(spans,q)) throw std::runtime_error("unpaired river margin");
    }
    if (Covers(spans,map.symmetry.center)) throw std::runtime_error("lost central shelf");
    if (map.HasFilledLevels()) throw std::runtime_error("early fill");
}
}
int main()
{
    int ok=0,fail=0;
    for (int k=0;k<4;++k) for (int bend:{-18,0,21}) for (int width:{3,6})
        for (int shift:{2,3,4}) for (bool split:{false,true}) {
            try { Channels(k,bend,width,shift,split); ++ok; }
            catch (const std::exception& e) {
                if (++fail<=4) std::cout<<"FAIL "<<k<<" "<<bend<<" "<<width<<" "<<shift<<" "<<split<<" "<<e.what()<<'\n';
            }
        }
    std::cout<<"channel shelf variants "<<ok<<" passed, "<<fail<<" failed\n";
    return fail!=0;
}
