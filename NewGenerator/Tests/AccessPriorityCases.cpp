// Directed, inhabited shelves compete with easy entrances to higher,
// empty summits. Test selection before any surface tiles are committed.
#include "RampPlan.h"
#include "JunctionPlan.h"
#include "PassageOrder.h"
#include <iostream>
#include <stdexcept>
using namespace NewGenerator;

namespace {
void Check(bool condition,const char* why)
{
    if (!condition) throw std::runtime_error(why);
}

void Home(const CliffRules& rules,int count,int radius,int bevel,int skew,int rate)
{
    HeightField map(200,200);
    using T=MapSymmetry::Transform;
    map.symmetry={count==2 ? T::Center : T::Rotate,count,400,{200,200}};
    std::vector<RegionGuide> levels{{0,0,{}}};
    for (int i=0;i<count;++i) {
        auto image=[&](Point p){return map.symmetry.Map(p,i);};
        const auto middle=image({200+skew,110});
        map.residences.push_back(image({190+skew,110}));
        map.trips.push_back({map.residences.back(),map.symmetry.center});
        std::vector<RegionSpan> sides,top;
        for (int dy=-radius;dy<=radius;++dy) {
            const int w=std::min(radius,radius+bevel-std::abs(dy));
            sides.push_back({middle.y+dy,middle.x-w,middle.x+w+1});
        }
        const auto cap=image({205+skew,110});
        for (int dy=-6;dy<=6;++dy) top.push_back({cap.y+dy,cap.x-6,cap.x+7});
        levels.push_back({0,4,OutlineRegionSpans(sides,true)});
        levels.push_back({levels.size()-1,4,OutlineRegionSpans(top,true)});
    }
    auto rims=DescribeRegionLevels(levels,map);
    for (auto p:map.residences) Check(map.Level(p)==4,"misplaced home");
    const CurveRegionValues wet;
    auto plan=PlanRamps(map,rims,rules,rate,50,3087,{},wet);
    const auto peers=map.symmetry.RimPeers(rims);
    std::set<std::size_t> descents;
    for (const auto& s:plan.ramps) if (s.datum==0) descents.insert(s.contour);
    if (descents.size()!=std::size_t(count)) {
        std::string detail;
        for (const auto& l:plan.seatDiagnostics) if (l.starts_with("no ")) detail+=" "+l;
        throw std::runtime_error("lower "+std::to_string(descents.size())+" total "+std::to_string(plan.ramps.size())+detail);
    }
    for (auto id:descents) Check(descents.contains(peers.at(id)),"partial descent family");
    Check(PassageOrder::Ramps(map.symmetry,rims,map.symmetry.Fronts(rims),plan.ramps),"wrong approach order");
    Check(!map.HasFilledLevels(),"premature surface");
}
}

int wmain(int argc,wchar_t** argv)
{
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    int ok=0,fail=0;
    for (int n:{2,4,6,8}) for (int r:{23,27}) for (int bevel:{0,1,4})
        for (int skew:{-7,6}) for (int rate:{22,49}) {
            try {
                Home(rules,n,r,bevel,skew,rate);
                ++ok;
            } catch (const std::exception& e) {
                std::cout<<"FAIL n="<<n<<" r="<<r<<" bevel="<<bevel<<" skew="<<skew<<" rate="<<rate<<" "<<e.what()<<std::endl;
                ++fail;
            }
        }
    std::cout<<"home descents "<<ok<<" passed, "<<fail<<" failed\n";
    return fail!=0;
}
