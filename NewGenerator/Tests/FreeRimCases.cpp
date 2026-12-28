// Move both ends on a real map perimeter after learning a cut.
// The opposite approach is still available. The first valid chain
// must cover the reach of the bow rather than closing at either tip.
#include "MapCurves.h"
#include "ContourSolver.cpp"
#include <iostream>

namespace NewGenerator {
struct GenerationOptions {
    const CliffRules& rules;
    Point center,normal;
    int reach,depth;
    bool shore;
};

void TerrainGeneration::Generate(GenerationOptions& test,const std::filesystem::path&,const char*&)
{
    const auto& [rules,center,n,reach,depth,shore]=test;
    MapCurves map{{HeightField(96,96)}};
    auto& ground=map.terrain.levels;
    map.Connect({},{},{});
    auto fixed=StageKeyTerrain(ground,{},{},{},nullptr);
    std::vector<std::size_t> owners(fixed.cells.size(),NoBoundaryPiece);
    std::vector<BoundaryPlacement> placed;
    std::vector<std::pair<std::size_t,Point>> joined,projected,merged;
    CurvePavingWork work{ground,rules,fixed,owners,placed,joined,projected,merged};
    work.SetApproaches({});
    const auto at=[&](int station,int inset) {
        return center+Point{n.y*station-n.x*inset,-n.x*station-n.y*inset};
    };
    const Point first=at(-reach,0),last=at(reach,0),bend=at(0,depth);
    // Enter the diamond first on both sides. A global choice of
    // x-first legs would put two of the four rotations outside it.
    const auto elbow=[&](Point tip) {
        return (bend.x-tip.x)*n.x<0 ? Point{bend.x,tip.y} : Point{tip.x,bend.y};
    };
    std::vector<RimEdge> rim;
    Point previous=first;
    for (auto q:{elbow(first),bend,elbow(last),last}) {
        const auto leg=ProjectGuideEnds({},previous,q);
        for (auto e:leg) if (!ground.Contains(e.high) && !ground.Contains(e.Low()))
            throw std::logic_error("bow leaves map");
        rim.insert(rim.end(),leg.begin(),leg.end());
        previous=q;
    }
    std::array<Contour,1> curves{Contour{0,false,rim,shore ? 1u : 0u}};
    work.contours=curves;
    const CurveWave wave{45};
    const TerrainCurve curve(0,curves[0],ProfileFor(curves[0]),wave,rules.WaterTile());
    work.knownPassageCuts[0].push_back({at(1,depth)});
    std::optional<ProjectedArc> selected;
    const BoundaryWindowCommit accept=[&](const NativeBoundaryChain& chain) {
        selected=curve.ProjectArc(work,rim,rim,chain,{});
        return bool(selected);
    };
    EditableArc edit{{},nullptr,accept};
    edit.open={true,true};
    const auto native=curve.SelectTiles(work,PortAtEdge(rim.front(),true),Across(ExitAt(rim.back())),
        BoundaryStations(rim),{},{},{},{},false,edit,wave,1729);
    if (native.path.empty() || !selected || selected->edges.empty())
        throw std::logic_error("no projection "+native.failure);
    const auto near=[&](Point p,Point home) {
        return std::abs(p.x-home.x)+std::abs(p.y-home.y)<=reach;
    };
    if (!near(selected->edges.front().Start(),first) || !near(selected->edges.back().End(),last))
        throw std::logic_error("lost rim reach "+std::to_string(selected->edges.size()));
    if (ground.HasFilledLevels()) throw std::logic_error("premature fill");
}
}

int wmain(int argc,wchar_t** argv)
{
    using namespace NewGenerator;
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    int passed=0,total=0;
    for (auto n:{Point{1,1},Point{1,-1},Point{-1,1},Point{-1,-1}}) {
        const Point mid=n.x==n.y ? (n.x>0 ? Point{145,144} : Point{49,49}) :
            (n.x>0 ? Point{143,48} : Point{48,143});
        for (int reach:{6,8,10}) for (int depth:{3,5}) for (bool shore:{false,true}) {
            ++total;
            GenerationOptions test{rules,mid,n,reach,depth,shore};
            const char* phase=nullptr;
            try { TerrainGeneration::Generate(test,{},phase); ++passed; }
            catch(const std::exception& e) {
                std::cerr<<n.x<<" "<<n.y<<" "<<reach<<" "<<depth<<" "<<shore<<" "<<e.what()<<std::endl;
            }
        }
    }
    std::cout<<"free rim "<<passed<<" / "<<total<<std::endl;
    return passed==total ? 0 : 1;
}
