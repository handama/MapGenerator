// Two opposing arms can meet the same three transverse lanes.
// Only one is on the lane at their closest section. The other
// carries its own fixed ends and reaches the far end of the span.
#include "ContourSolver.cpp"
#include <iostream>
#include <stdexcept>

namespace NewGenerator {
namespace {
void CrossedBanks(const CliffRules& rules,int turn,int depth,int bend)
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
    const auto p=[&](int x,int y){return Point{64+u.x*x+v.x*y,64+u.y*x+v.y*y};};
    const auto vertex=[&](Point t){return RimEdge{p(t.x,t.y),turn}.Start();};
    std::vector<Contour> lines;
    std::vector<CurveConnection> keys;
    const auto arm=[&](std::vector<Point> turnpoints) {
        std::vector<RimEdge> edges;
        Point start=vertex(turnpoints.front());
        for (auto stop:turnpoints) {
            const auto q=vertex(stop);
            if (start==q) continue;
            auto e=ProjectGuideEnds({},start,q);
            edges.insert(edges.end(),e.begin(),e.end());
            start=q;
        }
        const auto id=lines.size();
        lines.emplace_back(0,false,edges,1);
        for (bool first:{true,false}) {
            const auto socket=Across(PortAtEdge(first ? edges.front() : edges.back(),first));
            const int station=first ? 0 : int(edges.size())-1;
            auto& key=keys.emplace_back(CurveConnection{id,0,{station,station},{socket,socket}});
            key.end=first ? CurveConnection::End::Start : CurveConnection::End::Finish;
            fixed.keyFrames[map.Index(socket.cell)]=fixed.boundaryFrames[map.Index(socket.cell)]=true;
        }
    };
    arm({{-10,depth-1},{-2,depth-1},{-2,depth-2},{-1,depth-2},{-1,depth-3},{0,depth-3},
        {0,12},{2,12},{2,9},{4,9},{4,2},{3,2},{3,0},{4,0},{4,-1},{5,-1},
        {5,-2-bend},{7,-2-bend},{7,-3-bend},{13,-3-bend}});
    arm({{7,-17},{7,-12},{6,-12},{6,-9},{5,-9},{5,-7},{4,-7},{4,-5},{3,-5},
        {3,-2},{2,-2},{2,-1},{1,-1},{1,1},{0,1},{0,2},{-1,2},{-1,3},{-2,3},{-2,4},
        {-4,4},{-4,5+bend},{-8,5+bend},{-8,6+bend},{-15,6+bend}});
    for (int x=-2;x<=0;++x) {
        fixed.crossings.emplace_back(1,BoundaryProfile::LeftLayer,p(x,-2),p(x,depth));
        for (int y=-2;y<=depth;++y) fixed.overhead[map.Index(p(x,y))]=8;
        for (int y:{-3,depth+1}) fixed.clearLandings[map.Index(p(x,y))]=true;
    }
    // Exercise the schedule independently of the final pavement.
    // A parallel span in a different region cannot pin this pair.
    constexpr int freeGap=std::numeric_limits<int>::max();
    for (bool related : {false,true}) for (bool reverse : {false,true}) {
        auto lanes=fixed.crossings;
        if (!related) for (auto& lane:lanes) ++lane.owner;
        std::array<int,2> gaps{freeGap,freeGap};
        std::array<std::size_t,2> order{0,1};
        if (reverse) std::ranges::reverse(order);
        ApproachOrder priority(2);
        OrderNarrowApproaches(lines,{},order,priority,lanes,gaps);
        priority.Advance(order,[&](auto i){return gaps[i];});
        if (gaps[0]!=freeGap || gaps[1]!=(related ? 2 : freeGap) || order.front()!=(related || reverse))
            throw std::logic_error("unexpected approach order "+std::to_string(gaps[0])+" "+std::to_string(gaps[1]));
    }
    const CurveRegionValues wet;
    WalkConnectivity walk(map,wet,fixed,{},{},&rules);
    std::vector<CurveWave> waves(2);
    std::vector<BoundaryFill> fills(2,BoundaryFill{BoundaryFillCell{0,1,rules.WaterTile()},BoundaryFillCell{0,0,0}});
    std::vector<std::pair<std::size_t,Point>> joins,arcs,corners;
    std::vector<LocalWindowExchange> edits;
    const auto before=lines;
    const auto pieces=SolveNativeBoundaries(map,lines,rules,keys,fixed,waves,fills,1729,
        fixed.keyFrames,joins,arcs,corners,walk,edits,nullptr,nullptr,0);
    if (pieces.empty()) throw std::logic_error("empty paving");
    std::set<Point> occupied;
    for (const auto& piece:pieces) for (const auto& f:rules.Shape(piece.shape).frames) {
        const auto at=piece.origin+f.offset;
        if (!map.Contains(at) || fixed.keyFrames[map.Index(at)] || fixed.clearLandings[map.Index(at)] ||
            !occupied.insert(at).second) throw std::logic_error("overlap");
    }
    for (int i=0;i<2;++i) {
        const auto& path=lines[i].Edges();
        if (path.empty() || path.front().Start()!=before[i].Edges().front().Start() ||
            path.back().End()!=before[i].Edges().back().End()) throw std::logic_error("moved end");
        for (const auto& lane:fixed.crossings)
            if (std::ranges::none_of(path,[&](RimEdge e){return lane.Touches(e);}))
                throw std::logic_error("missing contact");
    }
}
}
}

int wmain(int argc,wchar_t** argv)
{
    using namespace NewGenerator;
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    int passed=0,total=0;
    for (int d=0;d<4;++d) for (int depth:{18,21,24}) for (int stagger:{0,1}) {
        ++total;
        try { CrossedBanks(rules,d,depth,stagger); ++passed; }
        catch(const std::exception& error) {
            std::cout<<"error "<<d<<" "<<depth<<" "<<stagger<<" "<<error.what()<<std::endl;
        }
    }
    std::cout<<"two banks "<<passed<<" / "<<total<<std::endl;
    return passed==total ? 0 : 1;
}
