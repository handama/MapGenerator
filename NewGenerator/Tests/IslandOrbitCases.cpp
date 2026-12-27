// A single basin may serve more player sectors than it has rotating arms.
#include "RegionalPlan.cpp"
#include <iostream>
using namespace NewGenerator;

namespace {
void Islets(int players,int order,int rings,int offset,bool broken)
{
    HeightField map(160,160);
    const Point centre{160,160};
    map.symmetry={MapSymmetry::Transform::Rotate,players,320,centre};
    StartPlan slots;
    slots.slots.resize(players);
    Drawing drawing(map,slots,800,100,12000,42);
    drawing.plan.composition.waterOrder=order;
    const auto origin=Position(centre);
    const int basin=drawing.Place("lake",drawing.All(),origin,origin);
    std::map<int,int> peer;
    for (int family=0;family<rings;++family) {
        const Point first=centre+Point{30+family*25,offset};
        std::vector<int> ids;
        for (int k=0;k<order;++k) {
            if (broken && !family && k+1==order) break;
            const Point p=map.symmetry.Map(first,k*(players/order));
            const auto id=drawing.Place("islet",drawing.All(),Position(p),origin,basin);
            ids.push_back(id);
            for (int d=-3;d<=3;++d) drawing.innerBanks[id].push_back({p.y+d,p.x-3,p.x+4});
        }
        for (int k=0;k<int(ids.size());++k) peer[ids[k]]=ids[(k+1)%ids.size()];
    }
    bool accepted=false;
    try { accepted=drawing.RelateInnerBanks(); }
    catch (const std::runtime_error& e) {
        if (!broken || !std::string_view(e.what()).starts_with("ambiguous island")) throw;
    }
    if (accepted==broken) throw std::runtime_error("missing member mismatch");
    if (accepted) for (const auto [id,next]:peer)
        if (drawing.plan.places.at(id).next!=next) throw std::runtime_error("wrong orbit");
}
}
int main()
{
    int passed=0,failed=0;
    for (int n:{2,4,6,8}) for (int order:{2,3,4,6,8}) if (n%order==0)
        for (int rings:{1,2,3}) for (int offset:{-9,-4,0,7,11}) for (bool broken:{false,true}) {
            try { Islets(n,order,rings,offset,broken); ++passed; }
            catch (const std::exception& e) {
                if (++failed<=4) std::cout<<"FAIL "<<n<<' '<<order<<' '<<rings<<' '<<broken<<' '<<e.what()<<'\n';
            }
        }
    std::cout<<"islet orbits "<<passed<<" passed, "<<failed<<" failed\n";
    return failed!=0;
}
