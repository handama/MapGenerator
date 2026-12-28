// Open arcs in a channel. Keep topology, endpoint and frame assertions independent
// of queue scores. A blocked mouth is a negative control for each structure.
#include "ContourSolver.cpp"
#include <iostream>

namespace NewGenerator {
namespace {
void Fold(const CliffRules& rules,int turn,int model,int length,bool raised,bool blocked)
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
    // Changes of sign, number of gates, and nesting distinguish these cases.
    // Models 16-19 keep the same geometry and vary the kind of claim.
    std::vector<Point> waypoints;
    std::vector<Point> pins,walls;
    switch (model) {
    case 0: // land tongue
        waypoints={{5,0},{5,7},{length,7},{length,0},{length+6,0}};
        pins={{9,3}};
        break;
    case 1: // staggered gates on opposite sides of the chord
        waypoints={{5,0},{5,6},{14,6},{14,-6},{length+2,-6},{length+2,0},{length+8,0}};
        pins={{9,2},{18,-2}};
        break;
    case 2: // return to a second socket behind the entry
        waypoints={{length,0},{length,9},{-2,9}};
        walls={{5,4},{8,4},{11,4}};
        break;
    case 3: // diagonal jaws straddling a dogleg
        waypoints={{10,0},{10,8},{length,8}};
        walls={{7,4},{8,4},{8,5},{12,3},{13,3},{12,2}};
        break;
    case 4: // two bays with a narrow outward spur
        waypoints={{5,0},{5,8},{13,8},{13,1},{20,1},{20,8},{length+6,8},{length+6,0},{length+11,0}};
        pins={{8,4},{16,5},{23,4}};
        break;
    case 5: // spiral ending inside the arm
        waypoints={{length,0},{length,15},{5,15},{5,7},{length-6,7}};
        walls={{10,4},{14,4},{9,11},{12,11}};
        break;
    case 6: // obstructed guide, protected back of the obstacle
        waypoints={{length,0}};
        for (int y=-6;y<0;++y) walls.push_back({10,y});
        pins={{10,3}};
        break;
    case 7: // two staggered obstacles with a narrow central gate
        waypoints={{length,0}};
        for (int y=-4;y<0;++y) walls.push_back({6,y});
        for (int y=0;y<=4;++y) walls.push_back({16,y});
        pins={{6,3},{16,-4}};
        break;
    case 8: // a comb with no direct connection to the outlet
        waypoints={{length+6,0}};
        for (int x:{6,13,20}) for (int y=-4;y<0;++y) walls.push_back({x,y});
        break;
    case 9: // claw with the entry facing into the closed end
        waypoints={{length,0}};
        for (int y=-5;y<0;++y) walls.push_back({11,y});
        for (int x=4;x<=10;++x) walls.push_back({x,-5});
        break;
    case 10: // blocked elbow between distant sockets
        waypoints={{11,0},{11,9},{length,9}};
        for (int x=8;x<=10;++x) walls.push_back({x,0});
        for (int y=1;y<=5;++y) walls.push_back({10,y});
        break;
    case 11: // split return with a barrier across one arm
        waypoints={{length,0},{length,10},{0,10}};
        for (int y=-5;y<0;++y) walls.push_back({11,y});
        pins={{11,3},{11,6}};
        break;
    case 12: // a hairpin must pass behind a face, not cut across its tip
        waypoints={{8,0},{8,8},{10,8},{10,0},{length,0}};
        pins={{9,7}};
        break;
    case 13: // alternating needles
        waypoints={{6,0},{6,6},{8,6},{8,0},{15,0},{15,-6},{17,-6},{17,0},{length,0}};
        pins={{7,5},{16,-6}};
        break;
    case 14: // narrow spur nested inside a returning arm
        waypoints={{7,0},{7,7},{9,7},{9,0},{length,0},{length,14},{0,14}};
        pins={{8,6},{13,10}};
        break;
    case 15: // two ears on one side with a protected inlet
        waypoints={{6,0},{6,7},{8,7},{8,0},{16,0},{16,7},{18,7},{18,0},{length,0}};
        pins={{7,6},{12,2},{17,6}};
        break;
    case 16: // orthogonal pinch just inside a narrow hairpin
        waypoints={{5,0},{5,4},{6,4},{6,0},{11,0}};
        pins={{5,3}};
        break;
    case 17: // successive opposite one-cell recesses
        waypoints={{4,0},{4,3},{5,3},{5,-3},{6,-3},{6,0},{10,0}};
        pins={{4,2},{5,-3}};
        break;
    case 18: // two returns around an intermediate finger
        waypoints={{4,0},{4,4},{5,4},{5,0},{8,0},{8,4},{9,4},{9,0},{13,0}};
        pins={{4,3},{6,1},{8,3}};
        break;
    default: // side arm on an elbow
        waypoints={{5,0},{5,3},{9,3},{9,4},{5,4},{5,10}};
        pins={{8,3}};
        break;
    }
    fixed.boundaryClearance.resize(size);
    for (auto q:pins) {
        if (model>=12 && (model<16 || length==22)) fixed.faceWitnesses.push_back(at(q.x,q.y));
        else fixed.boundaryClearance[map.Index(at(q.x,q.y))]=true;
    }
    for (auto q:walls) fixed.keyFrames[map.Index(at(q.x,q.y))]=true;
    Point prior{};
    for (auto q:waypoints) {
        auto d=q-prior;
        run(d.x ? (d.x>0 ? 0 : 2) : (d.y>0 ? 1 : 3),std::abs(d.x)+std::abs(d.y));
        prior=q;
    }
    std::vector<Contour> contours{{0,false,edges,1,raised ? 4 : 0}};
    std::vector<CurveConnection> keys;
    for (bool start:{true,false}) {
        const auto p=Across(PortAtEdge(start ? edges.front() : edges.back(),start));
        const int station=start ? 0 : int(edges.size())-1;
        auto& joint=keys.emplace_back(CurveConnection{0,0,{station,station},{p,p}});
        joint.end=start ? CurveConnection::End::Start : CurveConnection::End::Finish;
        fixed.keyFrames[map.Index(p.cell)]=fixed.boundaryFrames[map.Index(p.cell)]=true;
    }
    if (blocked) for (auto p:{edges.front().high,edges.front().Low()}) fixed.keyFrames[map.Index(p)]=true;
    if (!blocked) {
        std::cout<<" GUIDE 0,0";
        for (auto p:waypoints) std::cout<<" "<<p.x<<","<<p.y;
        std::cout<<" PINS";
        for (auto p:pins) std::cout<<" "<<p.x<<","<<p.y;
        std::cout<<" WALLS";
        for (auto p:walls) std::cout<<" "<<p.x<<","<<p.y;
    }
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
    const auto sweep=SweptArcSides(edges,actual);
    for (auto q:pins) if (sweep.contains(at(q.x,q.y))) throw std::logic_error("protected side reversed");
    for (auto q:walls) if (sweep.contains(at(q.x,q.y))) throw std::logic_error("fixture swept");
    std::set<Point> occupied;
    for (auto& piece:pieces) for (auto& f:rules.Shape(piece.shape).frames) {
        const auto p=piece.origin+f.offset;
        if (!map.Contains(p) || fixed.keyFrames[map.Index(p)] || fixed.OpenGround(map.Index(p)) ||
            !occupied.insert(p).second)
            throw std::logic_error("overlapping frame");
    }
    std::cout<<" OK 0,0";
    for (auto e:actual) {
        const auto p=e.End()-at(0,0);
        std::cout<<" "<<p.x<<","<<p.y;
    }
    std::cout<<std::endl;
}
}
}

int wmain(int argc,wchar_t** argv)
{
    using namespace NewGenerator;
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    int cases=0,failed=0;
    for (int model=0;model<20;++model) for (int length:{22,25}) for (bool raised:{false,true}) {
        if (length==25 && model>=12 && model<16) continue; // identical input
        ++cases;
        std::cout<<model<<' '<<length<<' '<<raised<<std::flush;
        try {
            Fold(rules,0,model,length,raised,true);
            Fold(rules,0,model,length,raised,false);
        } catch (const std::exception& e) {
            ++failed;
            std::cout<<" FAIL "<<e.what()<<std::endl;
        }
    }
    std::cout<<cases-failed<<" / "<<cases<<std::endl;
    return failed ? 1 : 0;
}

