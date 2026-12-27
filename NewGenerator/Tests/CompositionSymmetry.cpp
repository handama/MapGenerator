#include "StartPlan.h"
#include "WaterPlan.h"
#include <array>
#include <iostream>
#include <map>
#include <set>
#include <stdexcept>

using namespace NewGenerator;

int main()
{
    using L=WaterLayout;
    using T=MapSymmetry::Transform;
    MapDomain map(200,200),rectangle(160,200);
    for (auto [w,h,p,area] : {std::array{30,200,8,600}, {200,30,8,600},
            {175,75,8,400}, {66,125,6,400}, {150,100,8,600}}) {
        MapDomain strip(w,h);
        int mirrors=0;
        std::set<std::string_view> formations;
        for (unsigned seed=0;seed<128;++seed) {
            strip.symmetry=SelectSymmetry(strip,L::Inland,p,seed,area);
            if (strip.symmetry.order!=2) throw std::runtime_error("rotation across short axis");
            mirrors+=strip.symmetry.Reflection();
            const auto plan=PlanSettlements(strip,L::Inland,p,area,65,seed);
            formations.insert(plan.FormationName());
            if (plan.slots.size()!=p) throw std::runtime_error("missing home");
            if (std::min(w,h)==30 && plan.formation!=StartPlan::Formation::File)
                throw std::runtime_error("narrow map needs single file");
            for (int j=0;j<p/2;++j) {
                const auto a=plan.slots[j].target,b=plan.slots[j+p/2].target;
                if (strip.symmetry.Plot(a,1)!=b || !strip.InsideLocalSize(a,0) || !strip.InsideLocalSize(b,0))
                    throw std::runtime_error("invalid home orbit");
            }
        }
        if (mirrors<55 || mirrors>98 || (std::min(w,h)>30 && formations.size()<3))
            throw std::runtime_error("missing strip families");
        std::cout<<w<<"x"<<h<<" mirrors="<<mirrors<<" layouts="<<formations.size()<<"\n";
    }
    for (int p : {2,4,6,8}) {
        std::array<int,4> counts{};
        std::map<T,int> axes;
        std::set<std::pair<int,int>> seen;
        for (unsigned seed=0;seed<10000;++seed) {
            const auto s=SelectSymmetry(map,L::Inland,p,seed);
            if (p%s.order) throw std::runtime_error("unequal sectors");
            for (auto land : {L::Continent,L::Archipelago}) {
                const auto peer=SelectSymmetry(map,land,p,seed);
                if (s.order!=peer.order || s.transform!=peer.transform)
                    throw std::runtime_error("land type rerolled symmetry");
            }
            const auto rect=SelectSymmetry(rectangle,L::Inland,p,seed);
            if (s.order!=rect.order || s.Reflection()!=rect.Reflection() ||
                rect.transform==T::MirrorX || rect.transform==T::MirrorY)
                throw std::runtime_error("rectangle changed family or selected invalid mirror");
            const int family=s.Reflection() ? 0 : s.transform==T::Center ? 1 : s.order==p ? 3 : 2;
            ++counts[family];
            if (s.Reflection()) ++axes[s.transform];
            const auto mode=MapGenControls::StartingDistribution(p,CoordinateHash(p,0,seed^0x5ea171u)%100);
            if (!seen.emplace(int(mode),family).second) continue;
            map.symmetry=s;
            const int teams=MapGenControls::StartingTeamCount(mode,p);
            for (auto land : {L::Inland,L::Archipelago}) {
                const auto plan=PlanSettlements(map,land,p,800,65,seed);
                if (plan.slots.size()!=p || plan.mode!=mode) throw std::runtime_error("changed seat draw");
                std::map<int,int> groups;
                for (const auto& slot:plan.slots) {
                    ++groups[slot.team];
                    if (land==L::Archipelago && plan.coasts.at(slot.island-1).team!=slot.team)
                        throw std::runtime_error("wrong island affiliation");
                }
                if (teams) {
                    for (int i=1;i<=teams;++i)
                        if (groups[i]!=p/teams) throw std::runtime_error("unbalanced group");
                } else if (groups[0]!=p) throw std::runtime_error("assigned free player to team");
            }
        }
        if (seen.size()!=(p==2 ? 4 : p==4 ? 9 : 16)) throw std::runtime_error("missing distribution / symmetry pair");
        const int unit=10000/(p==2 ? 5 : p==4 ? 7 : 9);
        const std::array<int,4> target{3*unit,2*unit,p>=6 ? 2*unit : 0,p>=4 ? 2*unit : 0};
        if (axes.size()!=4) throw std::runtime_error("missing mirror axis");
        for (const auto& [axis,hits]:axes)
            if (std::abs(hits-target[0]/4)>120) throw std::runtime_error("mirror axis weight drift");
        for (int i=0;i<4;++i)
            if (std::abs(counts[i]-target[i])>200) throw std::runtime_error("symmetry weight drift");
        std::cout<<p<<" players: mirror / center / intermediate / full";
        for (int count:counts) std::cout<<" "<<count;
        for (const auto& [axis,hits]:axes) std::cout<<" axis-"<<int(axis)<<"="<<hits;
        std::cout<<"\n";
    }
}
