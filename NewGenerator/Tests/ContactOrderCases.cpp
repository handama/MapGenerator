// Compare physical declarations after permuting independent demands.
// A single, two parallel, end-to-end, and three-sided group have
// different shared-space graphs even with all directions held fixed.
#include "MapCurves.h"
#include <fstream>
#include <iostream>
using namespace NewGenerator;
namespace fs=std::filesystem;
using Claims=std::map<CliffPort,std::set<Point>>;
struct NewGenerator::GenerationOptions {
    const CliffRules& rules;
    int model;
    bool reverse;
    Claims claims;
};
void NewGenerator::TerrainGeneration::Generate(GenerationOptions& settings,const fs::path& dir,const char*& stage)
{
    const auto& rules=settings.rules;
    MapCurves map{{HeightField(110,110)}};
    auto& domain=map.terrain.levels;
    fs::create_directories(dir);
    std::vector<PathDemand> demands;
    const auto line=[&](Point a,Point b,int facing) {
        auto file=dir/(std::to_string(demands.size())+".txt");
        std::ofstream out(file);
        out<<a.x<<" "<<a.y<<" "<<facing<<" 0\n"<<b.x<<" "<<b.y<<" "<<(facing^2)
           <<" 0\nstop 0 service\nstop 1 service\n";
        demands.push_back({file,CliffRules::Highway()});
    };
    line({74,104},{106,104},1);
    if (settings.model==1) line({74,111},{106,111},1);
    if (settings.model==2) line({112,104},{144,104},1);
    if (settings.model==3) {
        line({112,110},{112,142},2);
        line({112,98},{112,66},0);
    }
    if (settings.reverse) std::ranges::reverse(demands);
    map.paths=PathGraph::Plan(domain,demands,rules.PathFixtures());
    auto& graph=*map.paths;
    graph.DeclareNodes(domain);
    map.Connect({},{},{});
    auto fixed=StageKeyTerrain(domain,{},{},{},&graph);
    const auto collect=[&] {
        Claims result;
        for (const auto& [id,item]:domain.fixtures.Items())
            for (const auto& [port,cells]:item.portSpace)
                if (!result.emplace(port,cells).second) throw std::logic_error("duplicate port");
        return result;
    };
    const auto before=collect();
    ReserveNativeContacts(domain,rules,fixed,graph);
    settings.claims=collect();
    if (settings.claims.size()!=2*demands.size() || before==settings.claims)
        throw std::logic_error("did not exercise new claims");
    for (auto& [socket,cells]:settings.claims)
        if (!cells.contains(Across(socket).cell)) throw std::logic_error("lost immediate mate");
    ReserveNativeContacts(domain,rules,fixed,graph);
    if (collect()!=settings.claims) throw std::logic_error("unstable declarations");
    auto cells=fixed.cells;
    auto paved=PavePaths(domain,rules,fixed,graph,cells,1729,dir);
    if (paved.size()!=demands.size()) throw std::logic_error("lost path");
}
int wmain(int argc,wchar_t** argv)
{
    if (argc!=4) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    for (int m=0;m<4;++m) {
        GenerationOptions a{rules,m,false},b{rules,m,true};
        const char* stage="contacts";
        try {
            for (auto q:{&a,&b}) TerrainGeneration::Generate(*q,fs::path(argv[3])/std::to_string(m*2+q->reverse),stage);
            if (a.claims!=b.claims) throw std::logic_error("order changed occupied space");
            std::cout<<m<<" "<<a.claims.size()<<" stable sockets"<<std::endl;
        } catch (const std::exception& e) { std::cerr<<m<<" "<<e.what()<<std::endl; return 1; }
    }
}
