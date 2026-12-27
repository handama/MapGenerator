// Move a cut across the top/bottom of LocalSize. Its new landing
// heights can differ from the old levels at the same coordinates.
#include "RampPlan.cpp"
#include <iostream>
using namespace NewGenerator;

namespace {
int Survey(const CliffRules& rules,int offset,int depth,int width,bool bottom)
{
    HeightField map(96,96);
    std::vector<RegionSpan> rows;
    const int left=38+offset,top=96+depth-left;
    for (int y=top;y<top+width;++y) rows.push_back({y,left,left+width});
    auto ring=OutlineRegionSpans(rows,true);
    if (bottom) {
        const MapSymmetry turn{MapSymmetry::Transform::Center,2,192,{96,96}};
        ring=turn.Images(ring);
    }
    std::vector<RegionGuide> regions{{0,0,{}},{0,4,std::move(ring)}};
    const auto rims=DescribeRegionLevels(regions,map);
    const auto land=PlayableLand(map,{});
    const auto required=MainCliffPairs(map,land,rims);
    if (required.size()!=1) throw std::runtime_error("missing visible shelf");
    const auto [pair,id]=*required.begin();
    int playable=0,clear=0;
    RampClaims claims(land.labels.size(),rims.size());
    const auto options=SurveyAccessCuts(map,rims,rules,land,{},{},pair,id,{},claims,{},nullptr,0,
        map.symmetry.Fronts(rims),playable,clear,false,0,false);
    if (options.empty()) throw std::runtime_error("no playable entrance");
    int shifted=0;
    for (const auto& cut:options) {
        const auto& ramp=cut.ramp;
        const auto hi=ramp.origin+ramp.shape->upperLanding,lo=ramp.origin+ramp.shape->lowerLanding;
        if (!map.InsideLocalSize(hi,4) || !map.InsideLocalSize(lo,0))
            throw std::runtime_error("landing projected at old elevation");
        shifted+=map.Level(hi)!=4 || map.Level(lo)!=0;
    }
    if (map.HasFilledLevels()) throw std::runtime_error("premature fill");
    return shifted;
}
}
int wmain(int argc,wchar_t** argv)
{
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    int passed=0,failed=0,shifted=0;
    for (int offset:{-10,0,16}) for (int depth:{4,8,10,12,14,16}) for (int width:{12,18})
        for (bool bottom:{false,true}) {
            try { shifted+=Survey(rules,offset,depth,width,bottom); ++passed; }
            catch (const std::exception& e) {
                if (++failed<=4) std::cout<<"FAIL "<<offset<<" "<<depth<<" "<<width<<" "<<bottom<<" "<<e.what()<<'\n';
            }
        }
    std::cout<<"projected ramps "<<passed<<" passed, "<<failed<<" failed, "<<shifted<<" shifted cuts\n";
    return failed || !shifted;
}
