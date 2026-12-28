// One real socket, one mobile exit. Compare the replaceable witness
// with actual native paving in corridors of different connectivity.
#include "MapCurves.h"
#include "ContourSolver.cpp"
#include <iostream>

namespace NewGenerator {
struct GenerationOptions {
    const CliffRules& rules;
    int turn,pattern;
    bool reverse,wide;
};

void TerrainGeneration::Generate(GenerationOptions& test,const std::filesystem::path&,const char*&)
{
    const auto& [rules,turn,pattern,reverse,wide]=test;
    const auto& profile=wide ? CliffRules::Highway() : CliffRules::Trail();
    MapCurves map{{HeightField(84,84)}};
    auto& ground=map.terrain.levels;
    map.Connect({},{},{});
    auto fixed=StageKeyTerrain(ground,{},{},{},nullptr);
    const auto u=Direction[turn],v=Direction[(turn+1)%4];
    const auto at=[&](int s,int t) {
        return Point{84+u.x*(s+10)+v.x*(t-10),84+u.y*(s+10)+v.y*(t-10)};
    };
    int last=0;
    while (ground.Contains(at(last+1,0))) ++last;
    const auto start=CliffPort{at(0,0),turn^2,CliffPort::Center};
    const auto end=CliffPort{at(last,0),turn,CliffPort::Center};
    const auto blocked=[&](Point p) {
        const auto d=p-at(0,0);
        const int s=d.x*u.x+d.y*u.y,t=d.x*v.x+d.y*v.y;
        if (s<0 || std::abs(t)>13) return true;
        if (pattern==1) return s>=last-20 && t>=-4;
        if (pattern==2) return s>=last-20 && t<=4;
        if (pattern==3) return s>=17 && s<=30 && std::abs(t)<=4;
        if (pattern==4) return (s>=14 && s<=20 && t<3) || (s>=39 && s<=45 && t>-3);
        if (pattern==5) return s>=17 && s<=30;
        if (pattern==6) return (s>=14 && s<=20 && t<3) || (s>=19 && s<=25 && t>-3);
        return false;
    };
    for (int y=1;y<ground.Extent();++y) {
        const auto [lo,hi]=ground.AxisRange(y);
        for (int x=lo;x<=hi;++x) if (blocked({x,y}))
            fixed.clearLandings[ground.Index({x,y})]=true;
    }
    std::vector<std::size_t> owners(fixed.cells.size(),NoBoundaryPiece);
    std::vector<BoundaryPlacement> placed;
    std::vector<std::pair<std::size_t,Point>> joined,projected,merged;
    CurvePavingWork work{ground,rules,fixed,owners,placed,joined,projected,merged};
    work.family=CurveId::Path;
    work.SetApproaches({});
    const CurveWave wave{0};
    const TerrainCurve curve(0,0,profile.family,profile.allowsRepeatedArt,wave);
    const auto a=reverse ? end : start,b=Across(reverse ? start : end);
    const OpenTerminals open{reverse,!reverse,profile.lanes,profile.directions};
    std::vector<Point> proof;
    const bool possible=pattern<5;
    const bool found=curve.NativePortReachable(work,a,b,blocked,proof,false,false,0,-1,open);
    if (found!=possible || found==proof.empty() || std::ranges::any_of(proof,blocked))
        throw std::logic_error("wrong directed witness");
    // A diagonal trail can exit from the row behind the last
    // cardinal contact. Require an actual outward step on the proof.
    const auto leaves=[&](Point p) {
        for (int f=0;f<profile.directions;++f)
            if (ground.Contains(p) && !ground.Contains(p+GridStep(f))) return true;
        return false;
    };
    if (possible && std::ranges::none_of(proof,leaves))
        throw std::logic_error("witness ended inland");
    // Occupy the same exclusions, and require a complete physical
    // solution or the corresponding closed-cut rejection.
    work.committed=fixed.cells;
    std::vector<GuideStation> line;
    for (int s=0;s<=last;++s) line.push_back({at(reverse ? last-s : s,0),{}});
    const BoundaryWindowCommit accept=[](const NativeBoundaryChain&){return true;};
    EditableArc edit{{},nullptr,accept};
    edit.open=open;
    const auto chosen=curve.SelectTiles(work,a,b,line,{},{},{},{},false,edit,wave,73,profile.fit);
    if (bool(chosen.path.size())!=possible)
        throw std::logic_error("native paving mismatch "+chosen.failure);
}
}
using namespace NewGenerator;
int wmain(int argc,wchar_t** argv)
{
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    int bad=0;
    for (int pattern=0;pattern<7;++pattern) {
        int correct=0;
        for (int turn=0;turn<4;++turn) for (bool reverse:{false,true}) for (bool wide:{false,true}) {
            GenerationOptions test{rules,turn,pattern,reverse,wide};
            const char* phase=nullptr;
            try { TerrainGeneration::Generate(test,{},phase); ++correct; }
            catch (const std::exception& ex) {
                if (++bad<=8) std::cout<<"FAIL "<<pattern<<" "<<turn<<" "<<reverse<<" "<<wide<<" "<<ex.what()<<"\n";
            }
        }
        std::cout<<"one movable end pattern "<<pattern<<" "<<correct<<"/16\n";
    }
    return bad!=0;
}
