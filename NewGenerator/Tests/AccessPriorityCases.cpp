// Directed, inhabited shelves compete with easy entrances to higher,
// empty summits. Test selection before any surface tiles are committed.
#include "RampPlan.h"
#include "JunctionPlan.h"
#include "PassageOrder.h"
#include "ContourEdit.h"
#include <iostream>
#include <stdexcept>
using namespace NewGenerator;

namespace {
void Check(bool condition,const char* why)
{
    if (!condition) throw std::runtime_error(why);
}

void Home(const CliffRules& rules,int count,int radius,int bevel,int skew,int rate,bool independent=false,bool paired=false)
{
    HeightField map(200,200);
    using T=MapSymmetry::Transform;
    map.symmetry={count==2 ? T::Center : T::Rotate,count,400,{200,200}};
    const auto positions=map.symmetry;
    if (independent) map.symmetry={};
    std::vector<RegionGuide> levels{{0,0,{}}};
    for (int i=0;i<count;++i) {
        const int displacement=independent ? (i*7)%13-5 : 0;
        auto image=[&](Point p){return positions.Map(p+Point{displacement,0},i);};
        const auto middle=image({200+skew,110});
        map.residences.push_back(image({190+skew,110}));
        if (!independent) map.trips.push_back({map.residences.back(),map.symmetry.center});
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
    // A second, unrelated orbit shares the foot of the hill, but has
    // its own crest. Both must fit even when one family uses up the
    // optional link target. Two residents may share one descent.
    if (paired) for (int i=0;i<count;++i) {
        const auto p=positions.Map({264-skew,136},i);
        map.residences.push_back(p);
        if (skew>0) map.residences.push_back(p+Point{4,5});
        std::vector<RegionSpan> ledge;
        for (int y=-19;y<=19;++y) {
            const int width=std::min(19,29-std::abs(y));
            ledge.push_back({p.y+y,p.x-width,p.x+width+1});
        }
        levels.push_back({0,4,OutlineRegionSpans(ledge,true)});
    }
    if (independent) {
        // A vacant, larger plateau wins a pure area competition.
        std::vector<RegionSpan> vacant;
        for (int y=166;y<=234;++y) vacant.push_back({y,166,235});
        levels.push_back({0,4,OutlineRegionSpans(vacant,true)});
    }
    auto rims=DescribeRegionLevels(levels,map);
    for (auto p:map.residences) Check(map.Level(p)==4,"misplaced home");
    const CurveRegionValues wet;
    auto plan=PlanRamps(map,rims,rules,rate,50,3087,{},wet);
    if (!rate) { Check(plan.ramps.empty(),"unexpected optional ramp at zero"); return; }
    const auto peers=map.symmetry.RimPeers(rims);
    std::set<std::size_t> descents;
    for (const auto& s:plan.ramps) if (s.datum==0) descents.insert(s.contour);
    if (independent || paired) {
        // Region descriptions are ordered by boundary position. A cut
        // can renumber the edges, so identify each home by containment.
        for (auto p:map.residences) {
            const auto owns=[&](std::size_t id){
                return ArcWinding(rims.at(id).Edges(),p)!=0;
            };
            Check(std::ranges::any_of(descents,owns),"inhabited ledge has no lower access");
        }
        if (rate<=10) Check(plan.ramps.size()==std::size_t(paired ? 2*count : count),"optional seat displaced an exit");
        if (paired) {
            for (auto id:descents) Check(descents.contains(peers.at(id)),"partial descent family");
            Check(PassageOrder::Ramps(map.symmetry,rims,map.symmetry.Fronts(rims),plan.ramps),"ramp order");
        }
        Check(!map.HasFilledLevels(),"premature surface");
        return;
    }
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
    const bool symmetric=fail==0;
    ok=fail=0;
    for (int n:{2,3,4}) for (int r:{23,27}) for (int bevel:{0,4})
        for (int skew:{-7,6}) for (int rate:{0,1,5,10,22,49}) {
            try {
                Home(rules,n,r,bevel,skew,rate,true);
                ++ok;
            } catch (const std::exception& e) {
                if (++fail<6) std::cout<<"FAIL separate n="<<n<<" rate="<<rate<<" "<<e.what()<<std::endl;
            }
        }
    std::cout<<"separate home descents "<<ok<<" passed, "<<fail<<" failed\n";
    const bool separate=fail==0;
    ok=fail=0;
    for (int n:{2,4}) for (int r:{23,27}) for (int bevel:{0,4})
        for (int skew:{-7,6}) for (int rate:{0,1,9,25}) {
            try {
                Home(rules,n,r,bevel,skew,rate,false,true);
                ++ok;
            } catch (const std::exception& e) {
                if (++fail<6) std::cout<<"FAIL paired n="<<n<<" rate="<<rate<<" "<<e.what()<<std::endl;
            }
        }
    std::cout<<"paired home descents "<<ok<<" passed, "<<fail<<" failed\n";
    return !symmetric || !separate || fail!=0;
}
