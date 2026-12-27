// Compare complete symmetric core orbits on the measured walk graph.
#include "StartingAreas.cpp"
#include <iostream>
using namespace NewGenerator;

namespace {
void Check(bool valid,const char* why)
{
    if (!valid) throw std::runtime_error(why);
}

void Coasts(int order,int teams,int shift,bool common)
{
    HeightField map(120,120);
    using T=MapSymmetry::Transform;
    map.symmetry={order==2 ? T::Center : T::Rotate,order,240,{120,120}};
    const PlayerOrbits players(map,8);
    StartPlan layout;
    std::vector<int> group,capacity(24,4800);
    std::vector<std::size_t> principal;
    std::map<OrbitComponents,Landing> choices;
    for (int i=0;i<8;++i) {
        const int team=((i+shift)%8)*teams/8;
        const int id=common ? 17 : 2*team+1;
        layout.slots.push_back({{},team+1,i+1});
        group.push_back(team+1);
        principal.push_back(id);
    }
    for (int m=0;m<players.members;++m) {
        OrbitComponents ids{};
        for (int k=0;k<order;++k) ids[k]=int(principal[players.Slot(m,k)]);
        choices[ids].Consider(m,800,8);
        // A roomier but disconnected choice for only one teammate.
        if (m==0 && teams<8) {
            ids[0]=20;
            choices[ids].Consider(m,850,0);
        }
    }
    // A quarter turn does not preserve a pair of four-player teams.
    const int step=std::max(1,order/teams);
    const auto solve=[&]{return AssignOrbitLandings(players,layout,group,choices,capacity,principal,850,step);};
    const auto solution=solve();
    Check(solution.size()==8,"rejected legal team partition");
    for (int i=0;i<8;++i) Check(std::size_t(solution[i])==principal[i],"split a walking team");
    // All teams using one component must fit at once.
    capacity[principal.back()]=(common ? 8 : 8/teams)*MapGenControls::MinimumStartingArea-1;
    Check(solve().empty(),"component capacity counted separately per role");
}

void Channels(int order,int step,int shift,bool broken)
{
    // Adjacent pads can cross a river. Only turns preserving the
    // channels must also preserve the cross-role walk relation.
    const auto first=[&](int k){return 1+(k+shift)%order;};
    const auto other=[&](int k){
        const int v=(k+shift)%order;
        if (broken && v==0) return 23;
        return v%step ? 20 : 1+v;
    };
    Check(ConsistentTrips(order,step,first,other)==!broken,"wrong paired trip action");
}
}

int main()
{
    int teams=0,channels=0,rejected=0;
    for (int order:{2,4}) for (int n:{2,4,8}) for (int offset=0;offset<8;++offset)
        for (bool common:{false,true}) {
            try { Coasts(order,n,offset,common); ++teams; }
            catch (const std::exception& e) {if (++rejected<3) std::cout<<e.what()<<'\n';}
        }
    for (int order:{4,6,8}) for (int step=1;step<order;++step) if (order%step==0)
        for (int offset=0;offset<order;++offset) for (bool broken:{false,true}) {
            try { Channels(order,step,offset,broken); ++channels; }
            catch (const std::exception& e) {if (++rejected<3) std::cout<<e.what()<<'\n';}
        }
    std::cout<<"coast partitions "<<teams<<", channel pairs "<<channels<<", failed "<<rejected<<'\n';
    return rejected!=0;
}
