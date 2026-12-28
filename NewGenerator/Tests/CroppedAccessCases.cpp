// A ledge across a corner has two lower banks in LocalSize. Its
// partner may have only a few visible floor cells at the opposite
// tip. A large plain on the same contour is the wrong partner.
#include "RampPlan.cpp"
#include <iostream>
#include <stdexcept>
using namespace NewGenerator;

namespace {
constexpr int N=114;

Contour Plain(int form,int gap,int edge)
{
    std::vector<RegionSpan> rows;
    for (int y=edge;y<=edge+19;++y) {
        int left=N-std::min(y-gap,17);
        if (form==1 && y>edge+9) left+=std::min(y-edge-9,6);
        if (form==2 && y>=edge+3 && y<=edge+6) left+=5;
        if (form==3) left=N-y+gap;
        rows.push_back({y,left,form==4 ? N+y-2 : N+y+4});
    }
    return OutlineRegionSpans(rows,true).at(0);
}

// Vary the mouth itself. A continuous high shelf, a narrow lip, a
// notch, repeated notches, an ascending stair and a descending stair
// have different sets of available contacts at the exterior corner.
Contour Recess(int form,int shoulder,int edge)
{
    std::vector<RegionSpan> rows;
    for (int y=edge-2;y<=edge+19;++y) {
        int start=0;
        for (int x=-17; x<=30; ++x) {
            int front=edge+std::clamp((-x-1)/2,0,6);
            switch (form) {
            case 0: front+=(x==shoulder)-(x>=10); break;
            case 1: front+=(x>=shoulder && x<shoulder+3)-(x>=12); break;
            case 2: front+=std::max(0,2-std::abs(x-shoulder)); break;
            case 3: front+=x>=0 && (x+shoulder)%5==1; break;
            case 4: if (x>=shoulder) front+=(x-shoulder+2)/4; break;
            case 5: if (x>=shoulder) front-=std::min(2,(x-shoulder+1)/3); break;
            }
            const auto inner=edge+19-std::max(0,-x-13)-std::max(0,x-20);
            const bool inside=y>=front && y<=inner;
            if (inside && !start) start=x+N;
            if ((!inside || x==30) && start) {
                rows.push_back({y,start,N+x+int(inside)});
                start=0;
            }
        }
    }
    return OutlineRegionSpans(rows,true).at(0);
}

bool Check(const CliffRules& rules,const Contour& a,bool rotate,bool recessed)
{
    using T=MapSymmetry::Transform;
    HeightField map(N,N,4);
    map.symmetry=MapSymmetry{rotate ? T::Center : T::MirrorY,2,2*N,{N,N}};
    auto b=map.symmetry.Image(a,1);
    auto rims=DescribeRegionLevels({{},RegionGuide{0,4,{a}},RegionGuide{0,4,{b}}},map);
    const CurveRegionValues wet;
    const auto land=PlayableLand(map,wet);
    const auto required=MainCliffPairs(map,land,rims);
    if (rims.size()!=2 || (required.size()!=3 && (recessed || required.size()!=2)))
        throw std::logic_error("wrong initial contacts");
    // A few shallow controls have no second obligation. No demand
    // should be invented just to mirror a clipped tip.
    if (required.size()==2) return false;
    int tips=0;
    for (const auto& [pair,id]:required) {
        if (land.area[pair.second]>300) continue;
        const auto group=RelatedAccess(map,land,rims,required,{pair,id});
        if (group.size()!=2 || group[1].second==id ||
            land.area.at(group[1].first.second)>=MinimumConnectedRegionArea)
            throw std::logic_error("matched tip to mainland");
        ++tips;
    }
    if (tips!=1) throw std::logic_error("lost lower bank");

    const auto before=SurveyLandInterior(map,land,{});
    const auto plan=PlanRamps(map,rims,rules,73,48,60117,{},wet,{},true);
    std::vector<RampPlacement> ramps(plan.ramps.begin(),plan.ramps.end());
    LocalWalkGraph walks(map,wet,ramps);
    const auto connected=[&](Point high,Point low) {
        return walks.Distance(std::array{high},std::array{low})>=0;
    };
    // A fit can join existing banks. Check the original witnesses as
    // well as the demands reported on the modified layout.
    for (const auto& [pair,index]:required) {
        const auto high=before.landmarks[pair.first],low=before.landmarks[pair.second];
        if (map.Level(high)!=8 || map.Level(low)!=4 || !connected(high,low))
            throw std::logic_error("lost original crossing");
    }
    for (const auto& link:plan.accessTargets)
        if (!connected(link.upper,link.lower)) throw std::logic_error("failed new crossing");
    if (map.HasFilledLevels() || !PassageOrder::Ramps(map.symmetry,rims,map.symmetry.Fronts(rims),plan.ramps))
        throw std::logic_error("premature surface or unpaired ramp");
    return true;
}
}

int wmain(int argc,wchar_t** argv)
{
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    int paired=0,controls=0,challenging=0;
    for (int form=0;form<5;++form) for (int gap:{3,6,8})
        for (int edge:{13,14,15,16}) for (bool turn:{false,true}) {
            if (Check(rules,Plain(form,gap,edge),turn,false)) ++paired;
            else ++controls;
        }
    for (int form=0;form<6;++form) for (int lip:{2,4,6})
        for (int edge:{14,15}) for (bool turn:{false,true})
            challenging+=Check(rules,Recess(form,lip,edge),turn,true);
    std::cout<<"projected floor pairs "<<paired<<" plain, "<<controls<<" shallow, "
             <<challenging<<" notched\n";
    return paired!=75 || controls!=45 || challenging!=72;
}