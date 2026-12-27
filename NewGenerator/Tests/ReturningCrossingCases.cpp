// Both sockets lie on the same bank. The bend must reach three
// transverse lines. Use a flat shore under a raised deck and a
// separate water cliff with the same contacts but no upper slab.
// Run the production native stage, with no fixed intermediate station.
#include "ContourSolver.cpp"
#include <iostream>

namespace NewGenerator {
namespace {
void Fold(const CliffRules& rules,int turn,int depth,int width,int skew,bool raised,bool blocked)
{
    HeightField map(64,64);
    DescribeRegionLevels({{}},map);
    const auto size=map.Extent()*map.Extent();
    TerrainDraft fixed;
    fixed.cells.resize(size);
    fixed.keyFrames.resize(size);
    fixed.walkableFrames.resize(size);
    fixed.clearLandings.resize(size);
    fixed.supportsShoreApron.resize(size);
    fixed.boundaryFrames.resize(size);
    fixed.overhead.resize(size);
    const auto u=Direction[(turn+1)%4],v=Direction[(turn+2)%4];
    const auto at=[&](int x,int y){return Point{64+u.x*x+v.x*y,64+u.y*x+v.y*y};};
    std::vector<RimEdge> edges;
    Point vertex=RimEdge{at(0,0),turn}.Start();
    const auto run=[&](int d,int count) {
        d=(d+turn)%4;
        for (int i=0;i<count;++i) {
            edges.push_back({vertex-RimEdge{{},d}.Start(),d});
            vertex=edges.back().End();
        }
    };
    // Stagger the shoulder of one approach back towards the bridge
    // head. On the other side a small return competes with the exit.
    run(0,4);
    for (int k=0;k<3;++k) {run(1,1);run(0,1);}
    run(1,2);
    run(2,2);
    run(1,depth-5);
    run(0,1);
    run(1,1);
    run(0,1);
    run(3,1);
    run(0,width-2);
    run(3,depth-4);
    for (int k=0;k<2;++k) {run(0,1);run(3,1);}
    run(0,1);
    run(1,1+skew);
    run(0,1);
    run(3,1);
    run(0,1);
    run(3,2+skew);
    run(0,3);
    std::vector<Contour> contours{{0,false,edges,1,raised ? 4 : 0}};
    std::vector<CurveConnection> keys;
    for (bool start:{true,false}) {
        const auto p=Across(PortAtEdge(start ? edges.front() : edges.back(),start));
        const int station=start ? 0 : int(edges.size())-1;
        auto& joint=keys.emplace_back(CurveConnection{0,0,{station,station},{p,p}});
        joint.end=start ? CurveConnection::End::Start : CurveConnection::End::Finish;
        fixed.keyFrames[map.Index(p.cell)]=fixed.boundaryFrames[map.Index(p.cell)]=true;
    }
    for (int y=depth-2;y<=depth;++y) {
        fixed.crossings.emplace_back(1,BoundaryProfile::LeftLayer,at(5,y),at(21,y));
        if (!raised) for (int x=5;x<=21;++x) fixed.overhead[map.Index(at(x,y))]=8;
    }
    if (!raised) for (int y=depth-3;y<=depth+1;++y)
        for (int x:{2,3,4,22,23}) fixed.keyFrames[map.Index(at(x,y))]=true;
    if (blocked) for (auto p:{edges.front().high,edges.front().Low()}) fixed.keyFrames[map.Index(p)]=true;
    const CurveRegionValues wet;
    WalkConnectivity walk(map,wet,fixed,{},{},&rules);
    std::vector<CurveWave> waves{CurveWave{0}};
    std::vector<BoundaryFill> fills{{BoundaryFillCell{0,1,rules.WaterTile()},BoundaryFillCell{raised ? 4 : 0,0,0}}};
    std::vector<std::pair<std::size_t,Point>> joins,arcs,corners;
    std::vector<LocalWindowExchange> edits;
    std::vector<BoundaryPlacement> pieces;
    try {
        pieces=SolveNativeBoundaries(map,contours,rules,keys,fixed,waves,fills,1729,
            fixed.keyFrames,joins,arcs,corners,walk,edits,nullptr,nullptr,0,nullptr,nullptr,nullptr,{});
    } catch (const ContourSolveFailure&) {
        if (blocked) return;
        throw;
    }
    const auto& actual=contours.front().Edges();
    if (blocked || pieces.empty() || actual.empty() || actual.front().Start()!=edges.front().Start() ||
        actual.back().End()!=edges.back().End()) throw std::logic_error("lost original socket");
    for (const auto& line:fixed.crossings) if (std::ranges::none_of(actual,[&](auto e){return line.Touches(e);}))
        throw std::logic_error("lost transverse contact");
    std::set<Point> occupied;
    for (auto& piece:pieces) for (auto& f:rules.Shape(piece.shape).frames) {
        const auto p=piece.origin+f.offset;
        if (!map.Contains(p) || fixed.keyFrames[map.Index(p)] || !occupied.insert(p).second)
            throw std::logic_error("overlapping frame");
    }
}
}
}

int wmain(int argc,wchar_t** argv)
{
    using namespace NewGenerator;
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    int cases=0,failed=0;
    for (int d=0;d<4;++d) for (bool raised:{false,true}) Fold(rules,d,8,6,1,raised,true);
    for (int d=0;d<4;++d) for (int depth:{7,8,9}) for (int width:{6,8}) for (int skew:{0,1})
        for (bool raised:{false,true}) {
            ++cases;
            try {
                Fold(rules,d,depth,width,skew,raised,false);
            } catch (const std::exception& e) {
                ++failed;
                std::cout<<"FAIL "<<d<<' '<<depth<<' '<<width<<' '<<skew<<' '<<raised<<' '<<e.what()<<std::endl;
            }
        }
    std::cout<<"returning channel crossings "<<cases-failed<<" / "<<cases<<", sealed controls 8"<<std::endl;
    return failed ? 1 : 0;
}
