// Exhaust every subset in a small abstract access problem. Use a
// transitive closure matrix independent of the planner's union-find.
// A family with several landings consumes its whole width allowance.
#include "RampPlan.cpp"
#include <iostream>
#include <random>

namespace NewGenerator {
namespace {
using Demand=std::map<Link,std::size_t>;
using Matrix=std::array<std::array<bool,8>,8>;
void Connect(Matrix& m,Link link) {
    const auto [a,b]=link;
    m[a][b]=m[b][a]=true;
}

std::set<Link> Exhaust(Matrix permanent,RampWidths costs,const Demand& wanted,
    std::span<const LimitedAccess> offers)
{
    auto best=wanted.size();
    std::set<Link> result;
    for (unsigned mask=0;mask<(1u<<offers.size());++mask) {
        auto matrix=permanent;
        auto used=costs;
        for (std::size_t i=0;i<offers.size();++i) if (mask&(1u<<i)) {
            used.wide+=offers[i].cost.wide;
            used.veryWide+=offers[i].cost.veryWide;
            for (auto p:offers[i].links) Connect(matrix,p);
        }
        if (used.wide>1 || used.veryWide>MaximumVeryWideRamps) continue;
        for (auto k=0;k<8;++k) for (auto i=0;i<8;++i) if (matrix[i][k])
            for (auto j=0;j<8;++j) matrix[i][j]|=matrix[k][j];
        std::set<Link> missing;
        for (auto [p,id]:wanted) if (!matrix[p.first][p.second]) missing.insert(p);
        if (missing.size()>best) continue;
        if (missing.size()<best) {best=missing.size(); result.clear();}
        result.insert(missing.begin(),missing.end());
    }
    return result;
}
void Probe(std::mt19937& rng,int n,int graph,RampWidths used,int phase)
{
    AccessGroups ordinary(n);
    Matrix reach{};
    Demand wanted;
    for (int i=1;i<n;++i) {
        int parent=graph==0 ? i-1 : graph==1 ? 0 : int(rng()%i);
        wanted.emplace(Link{parent,i},i);
    }
    if (graph==3) {
        wanted.emplace(Link{0,n-1},0);
        wanted.emplace(Link{1,n-1},1);
    }
    const auto link=[&]() ->Link {
        int a=rng()%n,b=(a+1+rng()%(n-1))%n;
        return {a,b};
    };
    for (int i=0;i<phase%3;++i) {
        const auto p=link();
        ordinary.Join(p.first,p.second);
        Connect(reach,p);
    }
    std::vector<LimitedAccess> offers;
    constexpr RampWidths costs[]={{1,0},{0,1},{1,1},{0,2},{0,4},{2,0}};
    for (int i=0;i<4+phase%5;++i) {
        auto& row=offers.emplace_back();
        row.cost=costs[rng()%std::size(costs)];
        const int size=row.cost.wide+row.cost.veryWide;
        for (int k=0;k<size;++k) row.links.push_back(link());
    }
    if (phase%2==0) offers.push_back(offers.front());
    const auto expected=Exhaust(reach,used,wanted,offers);
    if (expected!=MissingAccess(ordinary,used,wanted,offers)) throw std::logic_error("joint width support");
    std::ranges::reverse(offers);
    if (expected!=MissingAccess(ordinary,used,wanted,offers)) throw std::logic_error("input order");
}
}
}

int main()
{
    using namespace NewGenerator;
    std::mt19937 rng(642707u);
    int passed=0;
    for (int n=3;n<=8;++n) for (int graph=0;graph<4;++graph)
        for (int wide:{0,1}) for (int large=0;large<=MaximumVeryWideRamps;++large)
            for (int phase=0;phase<12;++phase) {
                Probe(rng,n,graph,{wide,large},phase);
                ++passed;
            }
    std::cout<<"shared width subsets "<<passed<<" in both orders\n";
}
