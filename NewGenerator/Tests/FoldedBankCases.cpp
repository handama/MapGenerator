// A folded open arc can have enough visible edges in total, yet the
// first usable interval from the coast cannot carry a junction and ramp.
#include "JunctionPlan.cpp"
#include <iostream>
using namespace NewGenerator;

namespace {
void Fold(int offset,int side,int lip,int length,int room,bool blocked)
{
    HeightField map(120,120);
    const Point base{60+offset,180+offset-lip};
    const auto at=[&](int u,int v){
        const auto p=base+Point{u,v};
        return side ? Point{p.y,p.x} : p;
    };
    const auto put=[](Spans& into,Point p){into.push_back({p.y,p.x,p.x+1});};
    Spans high,water;
    // A bay enters behind the raised toe. The return is visible past
    // the notch, but it belongs to a different lower landing.
    for (int v=-16;v<=26;++v) for (int u=-14;u<=12;++u) {
        if (u>0 || (!u && v<0)) put(water,at(u,v));
        else if (v>=0 && u>=-length && (v<7 || v>=14 || !u)) put(high,at(u,v));
    }
    const auto initial=high=UnionRegionSpans(std::move(high));
    const auto wet=UnionRegionSpans(std::move(water));
    const auto open=[&](Point p) {
        const auto q=(side ? Point{p.y,p.x} : p)-base;
        return !blocked && q.x>=-length && q.y>=-room && q.y<0;
    };
    GiveBankFrontage(map,high,{wet},open,0,initial,{});
    for (auto row:high) for (int x=row.first;x<row.past;++x) {
        Point p{x,row.y};
        if (Covers(wet,p) || (!Covers(initial,p) && !open(p))) throw std::logic_error("left authorisation");
    }
    if (!Difference(initial,high).empty()) throw std::logic_error("released the core");
    if (Covers(high,at(-2,-room))==blocked) throw std::logic_error("wrong shoulder extent");
    if (RegionComponents(high).size()!=1 || map.HasFilledLevels()) throw std::logic_error("invalid guide");
}
}
int main()
{
    int ok=0,failed=0;
    for (int side:{0,1}) for (int offset:{-12,0,11}) for (int lip:{16,17})
        for (int length:{5,6,7}) for (int room:{4,7,11}) for (bool locked:{false,true}) {
            try { Fold(offset,side,lip,length,room,locked); ++ok; }
            catch (const std::exception& e) {
                if (++failed<=6) std::cout<<"FAIL "<<side<<" "<<offset<<" "<<lip<<" "<<length
                    <<" "<<room<<" "<<locked<<" "<<e.what()<<'\n';
            }
        }
    std::cout<<"folded banks "<<ok<<" passed, "<<failed<<" failed\n";
    return failed!=0;
}
