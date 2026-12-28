// The count follows the opposite material mouth, then stops at the hub
// of a side arm. A through crossing, a stop and a clipped seam differ.
#include "ContourSolver.cpp"
#include <iostream>
using namespace NewGenerator;
namespace {
void Junction(PathCurve curve,const MapDomain& map,int count,bool both,bool paved) {
    const auto profile=CliffRules::Highway();
    // Mutate only our value copy of the test demand.
    auto& ends=const_cast<std::array<PathEnd,2>&>(curve.Ends());
    std::array<PathFixture,6> fixtures{};
    std::vector<PathSection> sections;
    const auto mount=[&](int i,Point p,bool through) {
        auto& f=fixtures[i];
        f.frames.resize(1);
        f.center=Point{1,0};
        f.ports.push_back({{{0,0},3},profile.family});
        f.ports.push_back({{{1,-1},0},profile.family});
        f.ports.push_back({{{1,1},2},profile.family});
        if (through) f.ports.push_back({{{2,0},1},profile.family});
        return PathEnd{p,Across(At(f.ports[0].seam,p)),&f,0};
    };
    Point p=ends[1].terminal;
    ends[1]=mount(0,p,count>0);
    if (both) {
        auto& f=fixtures.back();
        f.frames.resize(1);
        f.center=Point{};
        for (int d:{1,0,2}) f.ports.push_back({{Direction[d],d},profile.family});
        ends[0].fixed=&f;
        ends[0].port=0;
    }
    sections.push_back(curve.Section());
    std::map<std::size_t,int> balances;
    for (int i=0;i<count;++i) {
        auto& f=fixtures[i];
        const auto mouth=At(f.ports[3].seam,p);
        PathEnd next{mouth.cell,Across(mouth),&f,3};
        p=p+Point{13,0};
        auto end=mount(i+1,p,i+1<count);
        sections.push_back({std::size_t(i+1),{next,end},0,profile,{}});
        if (paved) balances[i+1]=10-profile.cellsPerBend;
    }
    const PathIncidence network(sections);
    const auto rate=ThroughRate(curve,network,balances,map);
    const int expected=2+count*(13-(paved ? profile.cellsPerBend : 0));
    if (!rate.sideJunction || rate.ends[0]!=(both ? 2 : 1) || rate.ends[1]!=expected ||
        rate.FitsVisible(3*profile.cellsPerBend-1,3,true,true) ||
        !rate.FitsVisible(3*profile.cellsPerBend,3,true,true) || !rate.FitsVisible(6,1,true,true))
        throw std::logic_error("miscounted side arm");
}
}
int wmain(int argc,wchar_t** argv) {
    if (argc!=4) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    const auto file=std::filesystem::path(argv[3])/"arm.txt";
    std::filesystem::create_directories(file.parent_path());
    std::ofstream(file)<<"60 100 1 0\n92 100 3 0\nstop 0 service\nstop 1 service\n";
    HeightField map(100,100);
    auto paths=PathGraph::Plan(map,std::array{PathDemand{file,CliffRules::Highway()}},rules.PathFixtures());
    int tested=0;
    for(int n:{0,1,3}) for(bool both:{false,true}) for(bool paved:{false,true}) {
        if(!n && paved) continue;
        try { Junction(paths.Sections().front(),map,n,both,paved); ++tested; }
        catch(const std::exception& e){std::cerr<<n<<" "<<both<<" "<<paved<<" "<<e.what()<<std::endl;return 1;}
    }
    std::cout<<tested<<" junction balances passed"<<std::endl;
}

