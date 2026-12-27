// Exercise *different* bank adjacency graphs, independently of their
// embeddings. Every permitted axis must first pass the physical survey.
// An independent subset oracle checks the best number of bank mergers.
// Each family stays on one side of the development / challenge split.
#include "BankLinks.cpp"
#include <iostream>
#include <random>
#include <string_view>

namespace NewGenerator {
namespace {
struct NetworkCase {
    const char* name;
    std::vector<std::string_view> rows;
    bool challenge=false;
};
const NetworkCase networks[]={
    {"chain",   {"###"}},
    {"fork",    {"###",".#."}},
    {"loop",    {"##","##"}},
    {"double-Y",{"#.#","###","#.#"}},
    {"cross",   {".#.","###",".#."},true},
    {"lollipop",{"###","##."},true},
    {"ring",    {"###","#.#","###"},true},
    {"long-arm",{"####",".#.."},true},
    {"ladder",  {"###","###"},true},
    {"stair",   {"##.",".##","..#"},true},
    {"joined",  {"##.","###",".##"},true}
};
using AxisList=std::vector<BankApproach>;
struct Survey {
    std::vector<Point> centers;
    std::map<std::pair<int,int>,AxisList> slots;
    int rx,ry;
    Survey(const NetworkCase& model,bool across,int skew) {
        HeightField map(144,144);
        BankNetwork banks;
        std::vector<Contour> rims;
        rx=across ? 10 : 5;
        ry=across ? 5 : 10;
        constexpr int gap=28;
        const auto w=int(model.rows[0].size()),h=int(model.rows.size());
        for (int y=0;y<h;++y) for (int x=0;x<w;++x) if (model.rows[y][x]=='#') {
            Point p{144+(2*x+1-w)*gap/2,144+(2*y+1-h)*gap/2};
            if (skew) {
                if (across) p.x+=skew*(y%2);
                else p.y+=skew*(x%2);
            }
            centers.push_back(p);
            auto& rows=banks.land.emplace_back();
            for (int yy=p.y-ry;yy<=p.y+ry;++yy) rows.push_back({yy,p.x-rx,p.x+rx+1});
            rims.push_back(OutlineRegionSpans(rows,true).at(0));
        }
        const CurveRegionValues wet(map.Extent(),std::array{CurveRegionSource{0,rims}},1);
        for (const auto& s:MainlandAxes(map,banks,wet,rims)) {
            if (s.length>SingleWaterGap) continue;
            BridgeSpan span{s.a,s.b,0,false,false};
            for (int lane=-1;lane<=1;++lane) for (int j=-BankApproach::Apron;j<=s.length+BankApproach::Apron;++j) {
                const auto p=span.At(j,lane);
                const bool inside=map.InsideLocalSize(p,0);
                if (!inside || (wet[map.Index(p)]!=0)!=(0<j && j<s.length))
                    throw std::logic_error("invalid axis in fixture");
            }
            slots[{s.from,s.to}].push_back(s);
        }
        int expected=0;
        for (int y=0;y<h;++y) for (int x=0;x<w;++x) if (model.rows[y][x]=='#') {
            if (x && model.rows[y][x-1]=='#') ++expected;
            if (y && model.rows[y-1][x]=='#') ++expected;
        }
        if (int(slots.size())!=expected) throw std::logic_error("wrong physical bank graph");
    }
};

// Check the physical setback of the earlier-ranked approach against
// the later axis directly. Use neither the production overlap predicate
// nor the production partition representation for the exhaustive oracle.
bool Conflict(const BankApproach& a,const BankApproach& b,int margin)
{
    const auto gap=[](int a,int b,int c,int d){return std::max(c-b,a-d);};
    constexpr int side=BankApproach::HalfWidth,head=BankApproach::Apron;
    return gap(a.a.x,a.b.x,b.a.x,b.b.x)<=margin+(a.a.x==a.b.x ? side : head) &&
           gap(a.a.y,a.b.y,b.a.y,b.b.y)<=margin+(a.a.y==a.b.y ? side : head);
}
int Components(int n,const AxisList& locked,const AxisList& chosen)
{
    std::array<unsigned,16> neighbours{};
    for (const auto* group:{&locked,&chosen}) for (const auto& s:*group) {
        neighbours[s.from]|=1u<<s.to;
        neighbours[s.to]|=1u<<s.from;
    }
    int count=0;
    unsigned free=(2u<<n)-2u;
    while (free) {
        ++count;
        unsigned frontier=free&(~free+1u);
        while (frontier) {
            const int i=std::countr_zero(frontier);
            free&=~(1u<<i);
            frontier=(frontier|neighbours[i])&free;
        }
    }
    return count;
}
bool Allows(const Labels& teams,const AxisList& locked,const AxisList& chosen,const BankApproach& s)
{
    if (teams.at(s.from)!=teams.at(s.to)) return false;
    for (const auto& e:locked) if (Conflict(e,s,0)) return false;
    for (const auto& e:chosen)
        if ((e.from==s.from && e.to==s.to) || Conflict(e,s,BankApproach::Apron)) return false;
    return true;
}

struct Comparison {
    int optimal,actual;
    AxisList selected,witness;
    Comparison(const AxisList& axes,const AxisList& locked,const Labels& teams) {
        const int n=int(teams.size())-1;
        optimal=Components(n,locked,{});
        const int target=int(std::set<int>(teams.begin()+1,teams.end()).size());
        AxisList current;
        const auto visit=[&](const auto& self,std::size_t i) ->void {
            if (optimal==target) return;
            if (i==axes.size()) {
                const int c=Components(n,locked,current);
                if (c<optimal) {optimal=c;witness=current;}
                return;
            }
            if (Allows(teams,locked,current,axes[i])) {
                current.push_back(axes[i]);
                self(self,i+1);
                current.pop_back();
            }
            self(self,i+1);
        };
        visit(visit,0);
        const CrossingForest plan(teams,axes,locked);
        std::size_t j=0;
        for (const auto& s:plan.sites) {
            while (j<axes.size() && (s.a!=axes[j].a || s.b!=axes[j].b)) ++j;
            if (j==axes.size() || !Allows(teams,locked,selected,s))
                throw std::logic_error("inconsistent physical support");
            ++j;
            selected.push_back(s);
        }
        actual=Components(n,locked,selected);
        if (actual<optimal || int(selected.size())!=Components(n,locked,{})-actual)
            throw std::logic_error("cyclic or invalid witness");
    }
};

void Print(const Survey& survey,const NetworkCase& model,int example,const AxisList& axes,
    const AxisList& locked,const Labels& teams,const Comparison& test)
{
    std::cout<<model.name<<'\t'<<example<<'\t'<<test.optimal<<'\t'<<test.actual<<'\t'
             <<survey.rx<<','<<survey.ry<<'\t';
    for (auto p:survey.centers) std::cout<<p.x<<','<<p.y<<' ';
    std::cout<<'\t';
    for (std::size_t i=1;i<teams.size();++i) std::cout<<teams[i];
    for (const auto* group:{&axes,&locked,&test.witness,&test.selected}) {
        std::cout<<'\t';
        for (const auto& s:*group)
            std::cout<<s.from<<','<<s.to<<','<<s.a.x<<','<<s.a.y<<','<<s.b.x<<','<<s.b.y<<' ';
    }
    std::cout<<'\n';
}
int Exercise(const NetworkCase& model,bool emit)
{
    int total=0,wrong=0,possible=0,missed=0;
    // One fixed seed per side. Vary the number, position and coupling
    // of free bridge seats. Some groups have a pre-existing crossing
    // or multiple teams that must not be joined.
    std::mt19937 rng(model.challenge ? 0xa29cd7u : 0x3513b8u);
    for (bool across:{false,true}) for (int skew:{0,3}) {
        const Survey survey(model,across,skew);
        for (int sample=0;sample<32;++sample) {
            AxisList choices,locked;
            Labels teams(survey.centers.size()+1,1);
            for (const auto& [pair,available]:survey.slots) {
                const auto count=available.size();
                if (count<5) throw std::logic_error("insufficient station choices");
                if (sample==0) {
                    choices.push_back(available.front());
                    continue;
                }
                const auto n=1u+rng()%3;
                std::set<std::size_t> kept;
                while (kept.size()<n) kept.insert(rng()%count);
                for (auto k:kept) choices.push_back(available[k]);
            }
            std::ranges::sort(choices,{},[](const auto& a){
                return std::tuple{-a.slack,a.length,a.a};
            });
            if (sample%4==2) std::ranges::reverse(choices);
            if (sample%8==4) teams[1+rng()%(teams.size()-1)]=2;
            if (sample%8==6) {
                const auto pos=choices.begin()+rng()%choices.size();
                locked.push_back(*pos);
                choices.erase(pos);
            }
            const Comparison result(choices,locked,teams);
            const auto groups=int(std::set<int>(teams.begin()+1,teams.end()).size());
            if (result.optimal==groups) ++possible;
            if (result.optimal!=result.actual) {
                ++wrong;
                if (result.optimal==groups) ++missed;
            }
            if (emit) Print(survey,model,total,choices,locked,teams,result);
            ++total;
        }
    }
    std::cerr<<(model.challenge ? "challenge " : "development ")<<model.name<<" optimal "<<total-wrong<<"/"<<total
        <<" connectable "<<possible-missed<<"/"<<possible<<" constrained "<<total-possible<<std::endl;
    return wrong;
}
}
}
int main(int argc,char** argv) try
{
    using namespace NewGenerator;
    const std::string_view mode=argc>1 ? argv[1] : "all";
    if (mode!="all" && mode!="development" && mode!="challenge") return 2;
    int failed=0;
    for (const auto& model:networks)
        if (mode=="all" || (mode=="challenge")==model.challenge)
            failed+=Exercise(model,argc>2);
    return failed ? 1 : 0;
}
catch(const std::exception& e) {
    std::cerr<<e.what()<<std::endl;
    return 2;
}
