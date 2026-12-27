// Test the obligation *before* the crossing search. The shape of the
// water alone does not say which pairs of homes have to be joined.
#include "BankLinks.cpp"
#include <iostream>
#include <numbers>
using namespace NewGenerator;

namespace {
struct Score {
    int hit=0,total=0;
    void Record(bool ok) {++total;hit+=ok;}
};
void Partitions(Score& stable,Score& broken,Score& unknown)
{
    // Restricted-growth strings enumerate each partition exactly once.
    // Compare all unordered journeys, including pairs of different roles.
    for (int n:{3,4,5,6,7,8}) for (int roles=1;n*roles<=8;++roles) {
        HeightField map(100,100);
        map.symmetry={MapSymmetry::Transform::Rotate,n,200,{100,100}};
        WaterPlan plan;
        const int count=roles*n;
        std::vector<int> labels(count);
        for (int k=0;k<count;++k) plan.settlement.slots.push_back({{80,80+k},0,0});
        const auto visit=[&](const auto& self,int i,int groups)->void {
            if (i<count) {
                for (int j=0;j<=groups;++j) {
                    labels[i]=j;
                    self(self,i+1,std::max(groups,j+1));
                }
                return;
            }
            if (groups<2) return;
            BankNetwork banks;
            banks.land.resize(groups);
            for (int k=0;k<count;++k)
                banks.land[labels[k]].push_back({80+k,80,81});
            bool preserves=true;
            for (int a=0;a<count;++a) for (int b=0;b<a;++b)
                if ((labels[a]==labels[b])!=(labels[(a+roles)%count]==labels[(b+roles)%count]))
                    preserves=false;
            (preserves ? stable : broken).Record(CarriesHomeOrder(map,plan,banks)==preserves);
            if (!preserves) return;
            // No assumptions about an unsurveyed home or an extra bank.
            ++plan.settlement.slots.back().target.x;
            unknown.Record(!CarriesHomeOrder(map,plan,banks));
            --plan.settlement.slots.back().target.x;
            banks.land.push_back({{91,103,104}});
            unknown.Record(!CarriesHomeOrder(map,plan,banks));
        };
        visit(visit,0,0);
    }
}

// A fan cut by narrow straight or winding channels, with and without
// a central pool. Compare a true lower-order split, one misplaced home
// and a complete family of inhabited sectors. No preassigned bank IDs.
void Channels(Score& independent,Score& bound)
{
    constexpr double circle=2*std::numbers::pi;
    for (int n:{4,6,8}) for (int mode:{0,1,2,3}) for (int shape:{0,1,2}) {
        if (mode==3 && n>4) continue;
        const int arms=mode==1 ? 2 : n;
        const double angle=circle/arms;
        HeightField map(140,140);
        map.symmetry={MapSymmetry::Transform::Rotate,n,280,{140,140}};
        WaterPlan plan;
        auto& river=plan.regions.emplace_back();
        river.kind=WaterKind::River;
        const auto twist=[&](double r){return shape==1 ? 0.19*std::sin(r/17) : 0.;};
        const auto at=[&](double r,double t) {
            t+=twist(r);
            return Point{140+int(std::lround(r*std::cos(t))),140+int(std::lround(r*std::sin(t)))};
        };
        for (int k=0;k<arms;++k) {
            auto p=at(130,angle*k);
            river.openMouths[p]={p,WaterBody::Outlet::Bound};
        }
        for (int k=0;k<n;++k) {
            const auto turn=mode==2 && !k ? 1 : k;
            plan.settlement.slots.push_back({at(mode==2 && !k ? 77 : 62,circle*(turn+0.5)/n),0,0});
            // All four banks still have homes. Only a cross-role trip
            // reveals that a companion moved into the next sector.
            if (mode==3) plan.settlement.slots.push_back({at(77,circle*(k+(!k ? 1.24 : 0.5))/n),0,0});
        }
        const auto surface=[&](Point p) {
            const double x=p.x-140,y=p.y-140,r=std::hypot(x,y);
            const double off=std::remainder(std::atan2(y,x)-twist(r),angle);
            const bool wet=r*std::abs(std::sin(off))<=3 || (shape==2 && r<=30);
            return BoundarySurfaceCell{0,wet ? 1 : 0};
        };
        const auto separate=MainlandBanks(map,{},surface,BankNetwork::Coast::Actual,{});
        if (separate.land.size()!=std::size_t(arms)) throw std::logic_error("model lost an occupied sector");
        std::vector<std::size_t> labels(map.Extent()*map.Extent());
        for (int k=0;k<arms;++k) for (auto row:separate.land[k])
            for (int x=row.first;x<row.past;++x) labels[map.Index({x,row.y})]=k+1;
        std::set<Point> homes;
        for (const auto& s:plan.settlement.slots)
            if (!labels[map.Index(s.target)] || !homes.insert(s.target).second)
                throw std::logic_error("wet or duplicate model home");
        for (int rate:{0,2,49,50,51,80}) for (auto coast:{BankNetwork::Coast::Actual,BankNetwork::Coast::Movable}) {
            plan.settlement.connectivity=rate;
            const auto survey=BankNetwork::Survey(map,plan,surface,coast);
            bool refused=false;
            try {survey.Check(map,labels,{});}
            catch (const std::runtime_error& e) {
                if (!std::string_view(e.what()).starts_with("missing mainland connection")) throw;
                refused=true;
            }
            const bool need=mode!=0 || rate>=50;
            (need ? bound : independent).Record(need==refused);
            if (need) {
                auto joined=labels;
                for (auto& id:joined) if (id) id=1;
                if (survey.Check(map,joined,{})!=1) throw std::logic_error("refused connected mainland");
            }
        }
    }
}
}

int main()
{
    Score stable,broken,unknown,independent,bound;
    Partitions(stable,broken,unknown);
    Channels(independent,bound);
    const auto report=[](const char* what,const Score& r) {
        std::cout<<what<<" "<<r.hit<<"/"<<r.total<<'\n';
        return !r.total || r.hit!=r.total;
    };
    return report("preserved partitions",stable)+report("changed partitions",broken)+
        report("incomplete survey",unknown)+report("independent sectors",independent)+
        report("obligatory links",bound);
}
