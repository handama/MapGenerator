// Two fixed highway stops joined around a corner. A bank approaches
// one leg and another bank still needs room at the far bend.
#include "MapCurves.h"
#include "ContourSolver.cpp"
#include <fstream>
#include <iostream>
using namespace NewGenerator;
namespace fs=std::filesystem;

struct NewGenerator::GenerationOptions {
    const CliffRules& rules;
    int turn,hand,level,length,station;
};

void NewGenerator::TerrainGeneration::Generate(GenerationOptions& test,const fs::path& dir,const char*&)
{
    const auto& [rules,turn,hand,z,length,station]=test;
    MapCurves map{{HeightField(108,108)}};
    auto& ground=map.terrain.levels;
    const auto direction=[&](int d) { return (turn+hand*d+4)%4; };
    const auto u=Direction[direction(1)],v=Direction[direction(2)];
    const auto at=[&](int x,int y) {
        return Point{108+u.x*x+v.x*y,108+u.y*x+v.y*y};
    };
    const auto demand=dir/"stops.txt";
    const int back=length-11;
    fs::create_directories(dir);
    {
        const auto a=at(back+1,0),b=at(0,-length-1);
        std::ofstream f(demand);
        f<<a.x<<" "<<a.y<<" "<<direction(3)<<" "<<z<<"\n"
            <<b.x<<" "<<b.y<<" "<<direction(2)<<" "<<z<<"\nstop 0 service\nstop 1 service\n";
    }
    const auto& profile=CliffRules::Highway();
    map.paths=PathGraph::Plan(ground,std::array{PathDemand{demand,profile}},rules.PathFixtures());
    auto& graph=*map.paths;
    const auto& path=graph.Sections().front();
    if (path.Entry().cell!=at(back,0) || path.Exit().cell!=at(0,-length) ||
        int(path.Guide().size())!=back+length+1) throw std::logic_error("invalid fixed elbow");
    graph.DeclareNodes(ground);
    map.Connect({},{},{});
    auto fixed=StageKeyTerrain(ground,{}, {},{},&graph);
    fixed.excludesApron.resize(fixed.cells.size());
    const auto mark=[&](Point p) {
        const auto i=ground.Index(p);
        if (fixed.keyFrames[i]) return;
        fixed.clearLandings[i]=true;
        fixed.excludesApron[i]=TerrainDraft::ApronConflict::FaceOrCorner;
    };
    for (int i=-1;i<=1;++i) {
        for (int x=-1;x<=back;++x) mark(at(x,i));
        for (int y=-length;y<=1;++y) mark(at(i,y));
    }
    ReserveNativeContacts(ground,rules,fixed,graph);
    std::vector<std::size_t> owners(fixed.cells.size(),NoBoundaryPiece);
    std::vector<BoundaryPlacement> placed;
    std::vector<std::pair<std::size_t,Point>> joined,projected,merged;
    CurvePavingWork work{ground,rules,fixed,owners,placed,joined,projected,merged};
    work.RequireLandingPlanes();
    work.SetApproaches({});
    work.pathSupport.paths=&graph;
    // An asymmetric inlet. The bank can either take the outside lane
    // with its apron or turn a cell earlier and keep the lane free.
    std::vector<RimEdge> rim;
    const auto edge=[&](int x,int y,int n) { rim.push_back({at(x,y-station),direction(n)}); };
    for (int x=4;x>=2;--x) {
        edge(x,4-x,2);
        edge(x-1,5-x,1);
    }
    edge(1,4,1);
    for (int x=2;x<=4;++x) edge(x,5,0);
    edge(4,5,1);
    edge(5,6,0);
    if (hand<0) std::ranges::reverse(rim);
    std::array<Contour,1> curves{Contour{z,false,rim,1}};
    work.contours=curves;
    const CurveWave wave{45};
    const TerrainCurve curve(0,curves[0],ProfileFor(curves[0]),wave,rules.WaterTile());
    PathCuts cuts;
    auto& support=work.pathSupport;

    const auto lane=ground.Index(path.Entry().cell);
    if (!work.landingRequirements.contains(lane) || work.landingRequirements.at(lane)!=z)
        throw std::logic_error("missing registered plane");
    work.landingRequirements.at(lane)=z+4;
    curve.PreservesPaths(work,{},cuts);
    if (!support.open.empty()) throw std::logic_error("crossed wrong-level mouth");
    work.landingRequirements.at(lane)=z;
    support.ready=false;
    curve.PreservesPaths(work,{},cuts);
    if (support.open.size()!=1 || support.open[0].turnLimit<3)
        throw std::logic_error("no support through flat road");
    // Either bank alone must permit a witness. Together they would
    // force five bends where the two stops can only pay for three.
    const auto shoulder=ground.Index(at(1,-station));
    const auto bank=[&](bool present) {
        for (int x=1;x<=8;++x) fixed.keyFrames[ground.Index(at(x,-station))]=present;
    };
    bank(true);
    support.ready=false;
    curve.PreservesPaths(work,{},cuts);
    if (support.open.empty() || support.users.contains(shoulder))
        throw std::logic_error("road could not yield");
    const auto wall=[&](bool present) {
        for (int y=-4;y<=1;++y) fixed.keyFrames[ground.Index(at(-2,y))]=present;
    };
    wall(true);
    support.ready=false;
    curve.PreservesPaths(work,{},cuts);
    if (!support.open.empty()) throw std::logic_error("unpaid turn");
    wall(false);
    bank(false);
    support.ready=false;
    curve.PreservesPaths(work,{},cuts);

    const BoundaryWindowCommit commit=[&](const NativeBoundaryChain& chain) {
        if (!curve.PreservesPaths(work,chain.Pieces(),cuts)) return false;
        placed.assign(chain.Pieces().begin(),chain.Pieces().end());
        return true;
    };
    const auto native=curve.SelectTiles(work,PortAtEdge(rim.front(),true),Across(ExitAt(rim.back())),
        BoundaryStations(rim),{},{},{},{},false,{{},nullptr,commit},wave,1729);
    if (native.path.empty() || placed.empty()) throw std::runtime_error("bank: "+native.failure);
    for (std::size_t i=0;i<placed.size();++i) work.IndexFootprint(placed[i],i);
    std::ofstream diagram(dir/"cells.tsv");
    diagram<<"x\ty\trole\n";
    for (const auto& e:rim) diagram<<e.high.x<<"\t"<<e.high.y<<"\tguide\n";
    for (const auto& b:placed) for (const auto& f:rules.Shape(b.shape).frames) {
        const auto p=b.origin+f.offset;
        diagram<<p.x<<"\t"<<p.y<<"\tbank\n";
    }
    for (auto p:support.open.front().footprint) diagram<<p.x<<"\t"<<p.y<<"\troad\n";
    // The other shoulder reaches the corner after this window closes.
    wall(true);
    for (int y=-4;y<=1;++y) {
        const auto p=at(-2,y);
        diagram<<p.x<<"\t"<<p.y<<"\twall\n";
    }
    support.ready=false;
    curve.PreservesPaths(work,{},cuts);
    if (support.open.empty()) throw std::runtime_error("spent opposite turn");
    if (ground.HasFilledLevels()) throw std::logic_error("premature surface");

    // On the flat map, release the temporary strip and pave the real
    // road against the chosen bank and the other bank's retained wall.
    if (z) return;
    PavingPlan plan;
    plan.contours.assign(curves.begin(),curves.end());
    plan.placements=placed;
    std::fill(fixed.clearLandings.begin(),fixed.clearLandings.end(),false);
    for (const auto& b:placed) for (const auto& f:rules.Shape(b.shape).frames)
        fixed.keyFrames[ground.Index(b.origin+f.offset)]=true;
    auto cells=fixed.cells;
    ReserveShoreContacts(ground,rules,plan,cells,fixed);
    auto roads=PavePaths(ground,rules,fixed,graph,cells,1729,dir);
    if (roads.size()!=1 || roads[0].ends[0].socket!=path.Entry() || roads[0].ends[1].socket!=path.Exit())
        throw std::logic_error("lost terminal");
    std::ifstream output(dir/"path-owners.tsv");
    std::string header;
    std::getline(output,header);
    int id,piece,tile,part,terrain;
    Point q{};
    std::set<Point> seen;
    while (output>>id>>piece>>q.x>>q.y>>tile>>part>>terrain) {
        const auto i=ground.Index(q);
        if (!seen.insert(q).second || fixed.keyFrames[i] ||
            fixed.excludesApron[i]==TerrainDraft::ApronConflict::Attached)
            throw std::logic_error("overlap or blocked shoulder");
    }
    if (seen.empty()) throw std::runtime_error("missing road frames");
}

// Move the indexed seam of a closed shore through a deck. On an open
// course the two real ends must survive even when all joints are covered.
static int DeckClosures()
{
    MapDomain ground(88,88);
    const auto size=ground.Extent()*ground.Extent();
    int checked=0,blocked=0;
    for (int n:{32,43}) for (bool closed:{false,true}) for (int turn=0;turn<4;++turn)
        for (int shift:{0,1,6,13}) {
            const Point corners[4]={{65,65},{64+n,65},{64+n,64+n},{65,64+n}};
            std::vector<RimEdge> rim;
            for (int k=0;k<(closed ? 4 : 1);++k) {
                const int side=(turn+k)%4;
                auto p=corners[side];
                for (int j=0;j<n;++j,p=p+Direction[(side+1)%4]) rim.push_back({p,side});
            }
            if (closed) std::rotate(rim.begin(),rim.begin()+shift,rim.end());
            const Contour contour{0,closed,rim,1};
            TerrainDraft fixed{};
            fixed.keyFrames.resize(size);
            fixed.boundaryFrames.resize(size);
            const auto gates=[&] {return FindGates(ground,contour,{},[](CliffPort){return true;},fixed);};
            const auto original=gates();
            const auto ends=closed ? 0u : 2u;
            if (original.size()<=ends) throw std::logic_error("missing provisional gate");
            if (closed) {
                std::vector<std::size_t> owners(size,NoBoundaryPiece);
                const auto clear=[&](CliffPort port){return FreeClosingApproaches(ground,owners,port);};
                const auto gate=original[shift%original.size()].exit;
                for (auto end : {gate,Across(gate)}) {
                    auto at=end.cell;
                    for (int step=1;step<=CliffPortApproach;++step) {
                        at=at-GridStep(end.facing);
                        owners[ground.Index(at)]=0;
                        const auto moved=FindGates(ground,contour,{},clear,fixed);
                        if (moved.empty() || std::ranges::any_of(moved,[&](const auto& g){return !clear(g.exit);}) ||
                            clear(gate)!=(step==CliffPortApproach)) throw std::runtime_error("wrong provisional closing approach");
                        owners[ground.Index(at)]=NoBoundaryPiece;
                        if (!clear(gate)) throw std::runtime_error("withdrew chain but kept blocked gate");
                        ++blocked;
                    }
                }
            }
            const auto first=closed ? 0 : 1+shift%(original.size()-ends);
            for (int run:{1,2,3,int(original.size())}) for (int half:{1,2,3}) {
                fixed.overhead.assign(size,0);
                for (int j=0;j<run;++j) {
                    const auto port=original[(first+j)%original.size()].exit;
                    const auto cover=[&](Point p){if (ground.Contains(p)) fixed.overhead[ground.Index(p)]=4;};
                    if (half&1) cover(port.cell);
                    if (half&2) cover(Across(port).cell);
                }
                if (run==original.size() && half==3) std::ranges::fill(fixed.overhead,4);
                const auto moved=gates();
                if (!closed && (moved.size()<2 || moved.front().exit!=original.front().exit ||
                    moved.back().exit!=original.back().exit)) throw std::logic_error("moved real terminal");
                for (const auto& gate:moved) {
                    if (!closed && (gate.station<0 || gate.station==n-1)) continue;
                    for (auto p:{gate.exit.cell,Across(gate.exit).cell})
                        if (fixed.overhead[ground.Index(p)]) throw std::runtime_error("pinned a shared crossing");
                }
                if (run==1 && moved.size()<=ends) throw std::runtime_error("lost other free joints");
                ++checked;
            }
        }
    std::cout<<"free closing approaches "<<blocked<<" passed\n";
    return checked;
}

int wmain(int argc,wchar_t** argv)
{
    if (argc!=4) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    const auto decks=DeckClosures();
    std::cout<<"provisional closures under decks "<<decks<<" passed\n";
    int passed=0,failed=0;
    for (int turn=0;turn<4;++turn) for (int hand:{-1,1}) for (int z:{0,4})
        for (int length:{53,61}) for (int station:{19,32,40}) {
            auto name=std::to_string(turn)+(hand<0?"L":"R")+"-"+std::to_string(z)+"-"+
                std::to_string(length)+"-"+std::to_string(station);
            try {
                GenerationOptions test{rules,turn,hand,z,length,station};
                const char* stage="solve-contours";
                TerrainGeneration::Generate(test,fs::path(argv[3])/name,stage);
                ++passed;
            } catch (const std::exception& e) {
                if (++failed<=12) std::cerr<<name<<" "<<e.what()<<"\n";
            }
        }
    std::cout<<"inlet at road elbow "<<passed<<" passed, "<<failed<<" failed\n";
    return failed!=0;
}
