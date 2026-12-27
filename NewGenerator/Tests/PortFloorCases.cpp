// A planned opening can reach both landings while its first wall
// contact takes the common floor between two playable rooms.
#include "RampPlan.cpp"
#include <iostream>

using namespace NewGenerator;
namespace {
bool Separates(std::set<Point> remaining,Point contact)
{
    if (!remaining.erase(contact)) return false;
    int main=0;
    while (!remaining.empty()) {
        std::vector<Point> work{*remaining.begin()};
        remaining.erase(work.front());
        for (std::size_t i=0;i<work.size();++i) for (auto d:Direction) {
            const auto next=work[i]+d;
            if (remaining.erase(next)) work.push_back(next);
        }
        if (work.size()>=MinimumConnectedRegionArea) ++main;
    }
    return main>=2;
}
}

int wmain(int argc,wchar_t** argv)
{
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    HeightField map(60,60);
    const Point centre{60,60};
    int pressure=0,free=0;
    std::set<int> widths;
    for (int d=0;d<4;++d) {
        const auto along=Direction[d],side=Direction[(d+1)%4];
        const auto position=[&](int s,int t) {
            return centre+Point{s*along.x+t*side.x,s*along.y+t*side.y};
        };
        std::map<int,const RampShape*> shapes;
        for (const auto& r:rules.Ramps(d)) shapes.try_emplace(r.lanes,&r);
        if (shapes.empty()) throw std::runtime_error("missing native mouths");
        for (int extent:{1,2,4}) for (int lanes:{1,2,3}) for (int depth:{4,7,9}) {
            std::set<Point> room;
            for (int s=-extent-depth;s<=extent+8;++s) {
                const bool neck=std::abs(s)<=extent;
                for (int t=neck ? 0 : -4;t<(neck ? lanes : 5);++t) room.insert(position(s,t));
            }
            std::vector<int> labels(map.Extent()*map.Extent(),-1);
            for (auto p:room) labels[map.Index(p)]=0;
            const auto cuts=MainFloorCuts(map,labels,std::array{int(room.size())},MinimumConnectedRegionArea);
            for (const auto& [width,shape]:shapes) for (int end:{0,1}) for (int offset:{0,-1,2}) {
                widths.insert(width);
                const auto mate=Across(shape->ports[end]).cell;
                const auto origin=position(0,offset)-mate;
                const RampPlacement ramp{shape,origin,0,d,0,0,7+width};
                const bool expected=std::ranges::any_of(shape->ports,[&](auto p) {
                    return Separates(room,origin+Across(p).cell);
                });
                if (expected!=SplitsFloorAtPort(map,cuts,ramp))
                    throw std::runtime_error("socket pressure disagrees with separate room floods");
                if (expected) ++pressure;
                else ++free;
            }
        }
    }
    std::cout<<"port floors "<<pressure<<" separating, "<<free<<" open, "<<widths.size()<<" widths\n";
    return !pressure || !free || widths.size()<2;
}
