// Placement sees declared sockets and the same protected landings as the
// physical lock. No trial paving or ground heights are needed in the survey.
#include "GroundBridge.h"
#include "RampPlan.h"
#include <iostream>
#include <stdexcept>

using namespace NewGenerator;
namespace {
struct Results {
    int checked=0,blocked=0,missed=0,invented=0;
    void Compare(bool expected,bool actual) {
        ++checked;
        blocked+=expected;
        missed+=expected && !actual;
        invented+=!expected && actual;
    }
    bool Report(const char* name) const {
        std::cout<<name<<" checks="<<checked<<" blocked="<<blocked<<" misses="<<missed<<" overblocking="<<invented<<'\n';
        return checked && blocked && checked>blocked && !missed && !invented;
    }
};

void Decks(const CliffRules& rules,Results& results)
{
    HeightField map(100,100);
    for (int axis:{0,1}) for (bool paved:{false,true}) for (int z:{0,4}) {
        const auto d=Direction[axis+1];
        const Point first{85,85};
        PathBridges links;
        auto& bridge=links.spans.emplace_back();
        bridge.span={first,first+Point{18*d.x,18*d.y},z,paved};
        auto& span=bridge.span;
        FixedSpace space;
        space.Add(span.Declaration(rules,map,[&](Point){return BoundarySurfaceCell{z,0};}));
        std::vector<std::uint8_t> overhead;
        std::vector<FrameCeiling> limits;
        StageGroundBridges(links,map,overhead,limits,{});
        for (int end:{0,span.Length()}) for (int lane=-1;lane<=1;++lane) {
            const auto [x,y]=span.Landing(end).ApronCell(lane);
            for (auto ray:BackProbes) for (int rise:{3,4,5}) {
                const auto p=Point{x,y}+ray;
                if (space.body.contains(p) || space.landings.contains(p)) continue;
                FixedSpace lip;
                lip.sockets.insert(p);
                lip.tops.Add(z+rise,{p});
                const auto [visible,back]=limits[map.Index(p)];
                const bool blocked=(visible && z+rise>=visible) || (back && z+rise>=back);
                results.Compare(blocked,bool(lip.OccludedSocket(space)));
                results.Compare(blocked,!space.AllowsApproaches(lip));
                results.Compare(blocked,!lip.AllowsApproaches(space));
            }
        }
    }
}

void Turns(Results& results)
{
    // The upper edge of a wide port must leave the first square of
    // its declared upper side. A single shadow need not cut every turn.
    for (int facing=0;facing<4;++facing) for (int side:{1,2}) for (int low:{0,4,8}) {
        const CliffPort port{{50,50},facing,side};
        const auto edge=ApproachEdge(port,1);
        const Point forward=GridStep(facing),inside=edge.high-edge.Low(),q=edge.high;
        FixedSpace holder;
        holder.Occupy(port.cell);
        holder.Occupy(port.cell+(edge.Low()-q));
        holder.ReservePort(port,low+4,low,RampWingWidths);
        const std::array exits{q+forward,q+inside,q+forward+inside};
        for (int mask=0;mask<8;++mask) for (int rise:{3,4}) {
            FixedSpace neighbor;
            // Place a lower tread beyond each requested face. Keep
            // incidental hits on all six rays when computing the oracle.
            for (int i=0;i<3;++i) if (mask&(1<<i)) {
                auto ray=std::ranges::find_if(BackProbes,[&](Point r) {
                    const auto p=exits[i]-r;
                    if (p==q || holder.body.contains(p) || std::ranges::find(BackProbes,q-p)!=BackProbes.end()) return false;
                    for (int j=0;j<3;++j) if (!(mask&(1<<j)) &&
                        std::ranges::find(BackProbes,exits[j]-p)!=BackProbes.end()) return false;
                    return true;
                });
                if (ray!=BackProbes.end()) neighbor.treads.emplace_back(exits[i]-*ray,low+4-rise);
            }
            const auto cut=[&](Point h) {
                return std::ranges::any_of(neighbor.treads,[&](auto tread){
                    return low+4-tread.second>=4 && std::ranges::find(BackProbes,h-tread.first)!=BackProbes.end();
                });
            };
            if (cut(q)) throw std::logic_error("test displaced the first socket");
            const bool cutOff=std::ranges::all_of(exits,cut);
            FixedSpace merged;
            merged.Add(neighbor);
            results.Compare(cutOff,!merged.AllowsApproaches(holder));
            results.Compare(cutOff,!holder.AllowsApproaches(merged));
        }
    }
}
}

int wmain(int argc,wchar_t** argv)
{
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    Results decks,turns;
    Decks(rules,decks);
    Turns(turns);
    const bool ok=decks.Report("landing rays");
    return !(turns.Report("upper turns") && ok);
}
