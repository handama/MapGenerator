// A planned opening can reach both landings while its first wall
// contact takes the common floor between two playable rooms.
#include "RampPlan.cpp"
#include <iostream>

using namespace NewGenerator;
namespace {
// Vary the width of the neck, the width of a real ramp, and its
// setback. Both ramp ends can be on the main floor even when the
// three-lane landing beyond the neck can no longer leave its bank.
void BridgeRooms(HeightField& map,const CliffRules& rules)
{
    DescribeRegionLevels({},map);
    int blocked=0,open=0,partial=0;
    const Point centre{60,60};
    for (int d=0;d<4;++d) {
        const auto along=Direction[d],side=Direction[(d+1)%4];
        const auto at=[&](int s,int t) {
            return centre+Point{s*along.x+t*side.x,s*along.y+t*side.y};
        };
        std::map<int,const RampShape*> shapes;
        for (const auto& r:rules.Ramps((d+1)%4)) shapes.try_emplace(r.lanes,&r);
        for (int width:{1,2,3,5}) for (int depth:{2,4}) {
            std::set<Point> floor;
            for (int s=-24;s<=14;++s) for (int t=-6;t<=6;++t)
                if (std::abs(s)>depth || (t>=0 && t<width)) floor.insert(at(s,t));
            LandRegions land;
            land.area={int(floor.size())};
            land.labels.resize(map.Extent()*map.Extent(),-1);
            for (auto p:floor) land.labels[map.Index(p)]=0;
            const Point target=at(-23,0);
            LandInterior inner;
            inner.landmarks={target};
            FixturePlanes landings;
            landings.Add(0,{at(12,-1),at(12,0),at(12,1)});
            const auto& row=landings.Parts().front();
            const BankWalk bank{&row,target};
            for (const auto& [size,shape]:shapes) for (int shift:{-2,0,1,3,6}) for (int s:{0,3,12}) {
                auto live=floor;
                RampClaims claims(land.labels.size(),1,std::span{&bank,1});
                const auto origin=at(s,shift)-shape->frames.front().offset;
                for (const auto& f:shape->frames) {
                    const auto p=origin+f.offset;
                    if (live.erase(p)) claims.frames[map.Index(p)]=true;
                }
                std::vector<Point> queue{target};
                if (!live.erase(target)) throw std::logic_error("invalid bank interior");
                for (std::size_t i=0;i<queue.size();++i) for (auto step:Direction)
                    if (live.erase(queue[i]+step)) queue.push_back(queue[i]+step);
                int reached=0;
                for (Point p:row.footprint) reached+=std::ranges::find(queue,p)!=queue.end();
                WalkRegions joint(map);
                joint.Refresh(map,land.labels,claims.frames);
                if (claims.KeepsBanks(map,land,inner,joint)!=(reached>0))
                    throw std::logic_error("reserved landing disagrees with independent floor flood");
                if (reached) ++open; else ++blocked;
                if (reached>0 && reached<3) ++partial;
            }
        }
    }
    if (!blocked || !open || !partial) throw std::logic_error("missing bank room controls");
    std::cout<<"bridge rooms "<<blocked<<" blocked, "<<open<<" open including "<<partial<<" partial\n";
}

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

int wmain(int argc,wchar_t** argv) try
{
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    HeightField map(60,60);
    BridgeRooms(map,rules);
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
} catch (const std::exception& e) {
    std::cerr<<e.what()<<"\n";
    return 1;
}
