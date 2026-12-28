// Replay a frozen open bank. Usage: FrozenBankCases <FrozenBank.txt>
// Link with the same NewGenerator sources as the water/contour test runner.
#include "WaterPlan.h"
#include "ContourEdit.h"
#include <array>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
using namespace NewGenerator;

namespace {
struct Fixture {
    std::vector<RimEdge> edges;
    std::vector<RegionSpan> locks, wet;
};
Fixture Load(const wchar_t* path)
{
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open fixture");
    Fixture f;
    std::string line;
    Point high{}, vertex{};
    bool haveStart=false, haveDirections=false;
    constexpr std::array<Point,4> offsets{{{0,0},{1,0},{1,1},{0,1}}};
    while (std::getline(in,line)) {
        std::istringstream s(line);
        char kind;
        if (!(s>>kind)) continue;
        if (kind=='B') {
            if (haveStart || !(s>>high.x>>high.y)) throw std::runtime_error("bad start");
            haveStart=true;
        } else if (kind=='D') {
            std::string dirs;
            if (!haveStart || haveDirections || !(s>>dirs)) throw std::runtime_error("bad directions");
            haveDirections=true;
            for (char ch:dirs) {
                if (ch<'0' || ch>'3') throw std::runtime_error("bad direction");
                int d=ch-'0';
                RimEdge edge{f.edges.empty()?high:vertex-offsets[d],d};
                f.edges.push_back(edge);
                vertex=edge.End();
            }
        } else if (kind=='L' || kind=='W') {
            RegionSpan r{};
            if (!(s>>r.y>>r.first>>r.past) || r.first>=r.past)
                throw std::runtime_error("bad span");
            (kind=='L'?f.locks:f.wet).push_back(r);
        } else throw std::runtime_error("unknown record");
    }
    if (f.edges.empty() || f.wet.empty() || f.locks.empty()) throw std::runtime_error("incomplete fixture");
    return f;
}
// Compare cell-centre winding between the old and new arcs, closing the
// difference with the reverse arc. This checks the side of every locked cell.
int SideDifference(Point p,const std::vector<RimEdge>& old,const std::vector<RimEdge>& now)
{
    const auto twice=[](Point a){return Point{2*a.x,2*a.y};};
    const Point witness{2*p.x+1,2*p.y+1};
    int winding=0;
    for (auto e:old) winding+=WindingStep(twice(e.Start()),twice(e.End()),witness);
    for (auto e:now) winding-=WindingStep(twice(e.Start()),twice(e.End()),witness);
    return winding;
}
bool Replay(const Fixture& f,int mode)
{
    HeightField map(200,200);
    std::vector<bool> locks(map.Extent()*map.Extent());
    for (auto r:f.locks) for (int x=r.first;x<r.past;++x) {
        if ((mode==1 && x<200) || (mode==2 && x>=200) || mode==3) continue;
        Point p{x,r.y};
        if (!map.Contains(p)) throw std::runtime_error("lock outside map");
        locks[map.Index(p)]=true;
    }
    auto rims=OutlineRegionSpans(UnionRegionSpans(f.wet),false);
    std::array sources{CurveRegionSource{1,rims}};
    CurveRegionValues wet(map.Extent(),sources);
    Contour bank(0,false,f.edges,1);
    if (MeasureMacroReaches(bank).empty()) throw std::runtime_error("missing failing reach");
    auto p=bank.Edges().front().high;
    int edits=ContourEditor(map,bank,locks,&wet).ShapeMacroGuide(CoordinateHash(p.x,p.y,0x67756964u),{},false);
    const auto& after=bank.Edges();
    if (after.empty()) return false;
    bool ends=after.front().Start()==f.edges.front().Start() && after.back().End()==f.edges.back().End();
    bool held=true;
    for (auto r:f.locks) for (int x=r.first;x<r.past;++x) {
        Point q{x,r.y};
        if (locks[map.Index(q)] && SideDifference(q,f.edges,after)!=0) held=false;
    }
    bool fitted=MeasureMacroReaches(bank).empty();
    std::cout<<"mode="<<mode<<" edits="<<edits<<" endpoints="<<ends<<" locks="<<held<<" fitted="<<fitted<<"\n";
    return edits>0 && ends && held && fitted;
}
}
int wmain(int argc,wchar_t** argv)
{
    if (argc!=2) { std::cerr<<"usage: FrozenBankCases <FrozenBank.txt>\n"; return 2; }
    try {
        auto fixture=Load(argv[1]);
        bool ok=true;
        for (int mode=0;mode<4;++mode) ok=Replay(fixture,mode) && ok;
        return ok?0:1;
    } catch (const std::exception& e) { std::cerr<<e.what()<<"\n"; return 2; }
}
