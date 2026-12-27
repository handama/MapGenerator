// Isolate the paving stage. Two real fixed stops, three staggered
// openings and a return leg beyond the projection of the exit.
#include "MapCurves.h"
#include <fstream>
#include <iostream>
using namespace NewGenerator;
namespace fs=std::filesystem;

// This executable replaces Main.cpp. It uses the same two stage
// functions without making either of them callable from planning.
struct NewGenerator::GenerationOptions {
    const CliffRules& rules;
    int turn,hand,length,stagger;
    bool blocked;
};

void NewGenerator::TerrainGeneration::Generate(GenerationOptions& settings,const fs::path& dir,const char*& stage)
{
    const auto& [rules,turn,hand,length,stagger,blocked]=settings;
    MapCurves map{{HeightField(146,146)}};
    auto& domain=map.terrain.levels;
    const auto v=Direction[turn],u=Direction[(turn+hand+4)%4];
    const auto at=[&](int x,int y) {
        return Point{146+u.x*(x-58)+v.x*(y-49),146+u.y*(x-58)+v.y*(y-49)};
    };
    const auto outlet=at(39,98);
    const auto demand=dir/"demand.txt";
    fs::create_directories(dir);
    {
        std::ofstream d(demand),g(dir/"guide.txt");
        const auto first=at(0,-1),last=at(38,98);
        d<<first.x<<" "<<first.y<<" "<<turn<<" 0\n"
            <<last.x<<" "<<last.y<<" "<<(turn+hand+4)%4<<" 0\nstop 0 service\nstop 1 service\n";
        Point current=at(0,0);
        g<<current.x<<" "<<current.y<<"\n";
        for (const auto corner:{at(0,30),at(stagger,30),at(stagger,55),at(31,55),
            at(31,80),at(39+length,80),at(39+length,98),outlet}) {
            while (current!=corner) {
                const auto delta=corner-current;
                current=current+Point{std::clamp(delta.x,-1,1),std::clamp(delta.y,-1,1)};
                g<<current.x<<" "<<current.y<<"\n";
            }
        }
    }
    const auto& profile=CliffRules::Highway();
    map.paths=PathGraph::Plan(domain,std::array{PathDemand{demand,profile}},rules.PathFixtures());
    auto& graph=*map.paths;
    const auto& path=graph.Sections().front();
    if (path.Entry().cell!=at(0,0) || path.Exit().cell!=outlet || !path.HasFixtures())
        throw std::logic_error("invalid fixed terminals");
    graph.DeclareNodes(domain);
    map.Connect({},{},{});
    auto fixed=TerrainGeneration::StageKeyTerrain(domain,{}, {},{},&graph);
    const auto wall=[&](int x,int y){
        return (y==13 && std::abs(x)>4) || (y==41 && std::abs(x-stagger)>4) ||
            (y==67 && std::abs(x-31)>4) || (blocked && y==0 && x==0);
    };
    std::ofstream held(dir/"walls.txt");
    for (int y:{0,13,41,67}) for (int x=-240;x<=240;++x) if (wall(x,y)) {
        const auto p=at(x,y);
        if (!domain.Contains(p)) continue;
        fixed.keyFrames[domain.Index(p)]=true;
        held<<p.x<<" "<<p.y<<"\n";
    }
    auto cells=fixed.cells;
    try {
        const auto paved=TerrainGeneration::PavePaths(domain,rules,fixed,graph,cells,1729,dir);
        if (paved.size()!=1 || paved.front().ends[0].socket!=path.Entry() ||
            paved.front().ends[1].socket!=path.Exit()) throw std::logic_error("lost fixed terminal");
    } catch (const std::runtime_error& ex) {
        const std::string reason=ex.what();
        if (blocked && reason.find("native curve at")!=std::string::npos &&
            reason.find("budget exhausted")==std::string::npos) return;
        throw;
    }
    if (blocked) throw std::logic_error("crossed a sealed entry");
    std::ifstream line(dir/"path-centerline.tsv");
    std::string header;
    std::getline(line,header);
    int id,piece,travel=0,bends=0;
    Point q{},previous{},heading{};
    bool initial=true;
    while (line>>id>>piece>>q.x>>q.y) {
        if (!initial) {
            auto d=q-previous;
            const int run=std::abs(d.x)+std::abs(d.y);
            if (!run || (d.x && d.y)) throw std::logic_error("invalid centre step");
            const Point next{d.x/run,d.y/run};
            bends+=heading!=Point{} && heading!=next;
            travel+=run;
            heading=next;
        }
        initial=false;
        previous=q;
    }
    // Each stop contributes one cell, independently of the ordinary run.
    if (initial || travel%2 || travel/2+2<bends*profile.cellsPerBend)
        throw std::logic_error("invalid visible bend spacing");
    std::ifstream owners(dir/"path-owners.tsv");
    std::getline(owners,header);
    int tile,part,terrain;
    std::set<Point> occupied;
    while (owners>>id>>piece>>q.x>>q.y>>tile>>part>>terrain)
        if (fixed.keyFrames[domain.Index(q)] || !occupied.insert(q).second)
            throw std::logic_error("duplicate or obstructed frame");
    if (occupied.empty()) throw std::logic_error("missing road frames");
    std::cout<<dir.filename().string()<<" "<<travel/2<<" cells "<<bends<<" bends\n";
}

int wmain(int argc,wchar_t** argv)
{
    if (argc!=4) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    const fs::path out=argv[3];
    int solved=0,sealed=0,fail=0;
    for (int turn=0;turn<4;++turn) for (int hand:{-1,1})
        for (int length:{52,68,78}) for (int stagger:{17,22}) for (bool blocked:{false,true}) {
            const auto name=std::to_string(turn)+(hand<0?"L":"R")+"-"+std::to_string(length)+
                "-"+std::to_string(stagger)+(blocked ? "-sealed" : "-open");
            try {
                GenerationOptions settings{rules,turn,hand,length,stagger,blocked};
                const char* stage="pave-roads";
                TerrainGeneration::Generate(settings,out/name,stage);
                ++(blocked ? sealed : solved);
            } catch (const std::exception& e) {
                if (++fail<=10) std::cerr<<"FAIL "<<name<<" "<<e.what()<<"\n";
            }
        }
    std::cout<<"folded roads "<<solved<<" passed, "<<sealed<<" sealed, "<<fail<<" failed\n";
    return fail!=0;
}
