// A single basin may serve more player sectors than it has rotating arms.
#include "RegionalPlan.cpp"
#include <iostream>
using namespace NewGenerator;

namespace {
// Independent return bends leave unbroken shoulders along both sector
// edges. Measure signed distances in world space after displacement.
void ReturnBend(int order,double heading,double width,double phase,double waist,double radius)
{
    const auto normal=Polar(heading),side=normal.Side();
    const double sector=Pi/order;
    const auto wave=[&](double t) {
        const auto turn=std::hypot(t,6.)-6.;
        return normal*(waist+turn*.82+3.*std::sin(.31*t+phase))+side*t;
    };
    constexpr int reach=32;
    const auto move=ReturnBendOffset(sector,width,reach,radius,normal,wave);
    const double room=std::max(2.,width*.5)+std::hypot(ShoreClearance+.5,ShoreClearance+.5)+1.;
    double slack=1.e6;
    for (int i=-2*reach;i<=2*reach;++i) {
        const auto p=wave(i*.5)+normal*move;
        slack=std::min(slack,Dot(p,normal)-radius-room);
        for (int sign:{-1,1}) {
            const auto border=Polar(heading+sign*sector);
            slack=std::min(slack,sign*(p.x*border.y-p.y*border.x)-room);
        }
    }
    if (!std::isfinite(move) || move<0 || slack< -1.e-8 || (move>0 && slack>1.e-8))
        throw std::runtime_error("missing shoulder or unnecessary translation");
}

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
    int complete=0;
    for (int order:{2,4,6,8}) for (double angle:{0.,Pi/4,1.38,3.19})
        for (double width:{3.,7.,14.}) for (double phase:{0.,1.3,2.6,5.1})
            for (double waist:{9.,36.,115.}) for (double inside:{0.,21.}) {
                try {ReturnBend(order,angle,width,phase,waist,inside);++complete;}
                catch (const std::exception& e) {
                    if (++failed<=4) std::cout<<"FAIL bend "<<order<<" "<<angle<<" "<<e.what()<<'\n';
                }
            }
    std::cout<<"return bends "<<complete<<" passed\n";
    return failed!=0;
}
