#include "BridgeService.h"
#include "ContourSolver.h"
#include "TerrainRules/BoundaryWindows.h"

#include <fstream>
#include <iostream>

using namespace NewGenerator;

// Frozen island survey, seed 164, 200x200, order 8. At y=180 the
// discovery pair (last two edges) is a notch on island 18. Widening
// to three lanes extends the real axis back to the common island 20.
static void TestBankIncidence()
{
    constexpr std::array<std::string_view,3> rows{
        "...~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~.....~~~~~~..~........",
        "....~~~...~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~.~....",
        "....~.......~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~..."};
    const auto surface=[&](Point p) {
        return BoundarySurfaceCell{0,int(rows.at(p.y-179).at(p.x-202)=='~')};
    };
    std::vector<PathIntersection> contacts;
    constexpr std::array<std::size_t,6> edges{11,17,21,208,206,204};
    for (int x=203;x<=268;++x) {
        const Point a{x-1,180},b{x,180};
        const auto u=surface(a),v=surface(b);
        if (u==v) continue;
        const auto index=contacts.size();
        contacts.push_back({0,std::size_t(x-202),index<3 ? 20u : 18u,edges.at(index),
            a,b,0,0,u.waterOwner,v.waterOwner});
    }
    PathBridge link{{{202,180},{268,180},0,false,false},{},{contacts.at(4),contacts.at(5)},0,true};
    if (!link.BindGroundBanks(contacts,surface) || link.banks.size()!=2 ||
        link.banks.front().contour!=20 || link.banks.front().edge!=11 ||
        link.banks.back().contour!=18 || link.banks.back().edge!=204 ||
        link.waters!=std::vector<int>{1})
        throw std::runtime_error("lost outer bridge bank while clearing a short coastal notch");

    // The two shores are re-ordered and a new relief contour precedes
    // both. The two directions of travel still name the original cut.
    PathBridges network;
    network.spans.push_back(link);
    const std::array relief{Contour{0,false,{{{32,40},1}}}};
    const auto a=link.banks.front().from,b=link.banks.back().to;
    const std::array shores{Contour{0,false,{{b,3}},1},Contour{0,false,{{a,1}},1}};
    network.BindHeadStations(relief,shores);
    const auto& banks=network.spans.front().banks;
    if (banks.front().contour!=2 || banks.back().contour!=1 || banks.front().edge || banks.back().edge ||
        banks.front().station!=contacts.front().station || banks.back().station!=contacts.back().station)
        throw std::runtime_error("lost low deck after reordering shore contours");
}

static void TestSurface()
{
    const MapDomain map(48,48);
    std::vector<LocalWalkGraph::Contact> floor(map.Extent()*map.Extent());
    // Starts on a structure, crosses an up-slope and a down-slope.
    for (int x=42; x<=48; ++x) floor[map.Index({x,47})]={int(x==45),x==44 ? 1 : x==46 ? 3 : 0,x==42};
    LocalWalkGraph graph(map,floor);
    const std::array starts{Point{42,47},Point{42,46}};
    const std::array goals{Point{48,47}};
    std::vector<int> trace;
    if (graph.Distance(starts,goals,-1,{},&trace)!=6 || trace.size()!=7 ||
        graph.Distance(goals,starts)!=-1 ||
        graph.Distance(starts,goals,-1,std::array{graph.Index({45,47})},&trace)!=-1 || !trace.empty())
        throw std::runtime_error("one-way contact or terrain obstacle");
    const ShelfTransfer transfer{starts.front(),goals.front(),0,6,6};
    std::vector<int> before(floor.size(),0);
    if (transfer.Length(graph)!=-1 || transfer.Length(graph,{},&trace,before)!=6 ||
        transfer.Length(graph,std::array{graph.Index({45,47})},nullptr,before)!=-1)
        throw std::runtime_error("ordinary hill changed shelf identity or ignored a blocking object");
    before[map.Index({45,47})]=4;
    if (transfer.Length(graph,{},nullptr,before)!=-1)
        throw std::runtime_error("different original floor used in a transfer");
    floor[map.Index({44,47})].slope=2;
    if (LocalWalkGraph(map,floor).Distance(starts,goals)!=-1)
        throw std::runtime_error("non-matching slope edges");
}

static void TestFoundations(const CliffRules& rules,std::istream& input)
{
    const MapDomain map(64,64);
    std::vector<MapCell> cells(map.Extent()*map.Extent());
    ServiceSpace space;
    space.reserved.resize(cells.size());
    std::vector<BridgeSpan> bridges{{{58,58},{70,58},0}};
    const auto at=[&](Point p) -> MapCell& { return cells[map.Index(p)]; };
    const auto addDeck=[&](const BridgeSpan& span) {
        for (int i=0; i<=span.Length(); ++i) for (int lane=-1; lane<=1; ++lane)
            at(span.At(i,lane)).overlay=std::uint8_t(MapGenBridgeTiles::LowOverlay(true,span.first.x,i,span.Length(),true));
    };
    addDeck(bridges.front());
    const Point site{57,61};
    const auto check=[&](bool accepted,const char* what,int index=0) {
        const BridgeService service(map,rules,cells,bridges,space);
        const auto options=service.Sites(index);
        if ((std::ranges::find(options,site,&ServiceSite::at)!=options.end())!=accepted)
            throw std::runtime_error(what);
    };
    check(true,"clear ground");
    // Only the named foundations are free. No walk is prescribed.
    const auto choose=[&](std::set<Point> available,std::uint32_t seed=1,
        std::span<const ShelfTransfer> transfers={}) {
        auto free=space;
        std::fill(free.reserved.begin(),free.reserved.end(),true);
        for (auto p : available) free.reserved[map.Index(p)]=false;
        PathBridges source;
        for (const auto& span : bridges) source.spans.push_back({span});
        BridgeService service(map,rules,cells,bridges,free);
        std::vector<int> walkable;
        if (!transfers.empty()) walkable.resize(cells.size());
        const auto huts=service.AllocateRepairHuts(source,walkable,{},{},seed,transfers);
        std::set<Point> result;
        for (const auto& hut : huts) result.insert(hut.at);
        return result;
    };
    const auto expect=[&](std::set<Point> offered,std::set<Point> expected,const char* what) {
        if (choose(offered)!=expected) throw std::runtime_error(what);
    };
    const Point left{57,61},opposite{71,55},mirror{71,61},other{71,56};
    expect({left,opposite,mirror,other},{left,opposite},"central before mirror");
    expect({left,mirror,other},{left,mirror},"mirror before asymmetric");
    expect({left,other},{left,other},"asymmetric pair before single");
    expect({left},{left},"one bank");
    // One extra step is insufficient to go around this hut. A different
    // site still serves that bank. With room for two steps, the original
    // site also works and must remain eligible.
    ShelfTransfer passage{{55,61},{59,61},0,4,5};
    const Point spare{57,55};
    if (choose({left,spare,mirror},1,std::array{passage})!=std::set<Point>{spare,mirror})
        throw std::runtime_error("competitive transfer did not move the repair hut");
    passage.limit=6;
    if (choose({left,mirror},1,std::array{passage})!=std::set<Point>{left,mirror})
        throw std::runtime_error("hut solver incorrectly reserved a specific route");
    space.floorGoals.insert(int(map.Index(left)));
    check(false,"repair hut on a main approach");
    space.floorGoals.clear();
    expect({},{},"no building");
    const std::set<Point> both{left,opposite,mirror,{57,55}};
    const auto first=choose(both);
    if (choose(both)!=first) throw std::runtime_error("unstable hut assignment");
    bool changed=false;
    for (unsigned seed=2; seed<20; ++seed) changed|=choose(both,seed)!=first;
    if (!changed) throw std::runtime_error("fixed side of bridge");
    const auto frame=[&]() {
        int tile,sub;
        if (!(input>>tile>>sub)) throw std::runtime_error("missing TMP sample");
        return MapCell{tile,std::uint8_t(sub)};
    };
    const auto rough=frame(),wet=frame(),rock=frame(),road=frame();
    at(site)=rough;
    check(true,"dry rough shore");
    at(site)=wet;
    check(false,"wet shore");
    at(site)=rock;
    check(false,"rock");
    at(site)=road;
    check(false,"road");
    at(site)={rules.TreadTile(1)};
    check(false,"slope");
    at(site)={0,0,4};
    check(false,"wrong elevation");
    at(site)={};
    at(site+Point{1,1})=rock;
    at(site+Point{1,1}).elevation=4;
    check(false,"cliff back");
    at(site+Point{1,1})={};
    for (auto delta : {Point{2,2},Point{0,1},Point{0,-1},Point{0,0}}) {
        at(site+delta).overlay=MapGenBridgeTiles::PavedHighX;
        check(false,"high deck clearance");
        at(site+delta)={};
    }
    space.reserved[map.Index(site)]=true;
    check(false,"building reservation");
    space.reserved[map.Index(site)]=false;
    space.obstacles.insert(site);
    check(false,"occupied building site");
    space.obstacles.clear();
    bridges.push_back({{58,64},{70,64},0});
    addDeck(bridges.back());
    check(false,"equidistant from near bank");
    check(false,"equidistant from far bank",2);
    // The intermediate site is exactly equidistant. Keep both banks
    // even when their only two huts are less than five cells apart.
    expect({{57,60},{57,61},{57,62}},{{57,60},{57,62}},"nearby unique foundations");
    expect({{57,55},{57,56},{57,62}},{{57,55},{57,62}},"crowding within eight cells");
    expect({{57,55},{57,56},{57,66}},{{57,56},{57,66}},"no penalty beyond eight cells");
    expect({{57,56},{57,60},{57,62},{57,66},{71,56},{71,60},{71,62},{71,66}},
        {{57,56},{57,66},{71,56},{71,66}},"coordinated mirror pairs");
    bridges.back().level=4;
    for (int i=0; i<=bridges.back().Length(); ++i) for (int lane=-1; lane<=1; ++lane)
        at(bridges.back().At(i,lane)).elevation=4;
    // The raised lane at (+2,+2) covers Clear even when it is not
    // rock. Use the walkable rough sample to isolate bridge ownership
    // and the building's view from the independent movement rule.
    check(false,"clear below a raised lane");
    at(site)=rough;
    check(true,"different levels");
    // The upper bridge does not own the lower site's ground. Its
    // projected height nevertheless hides a building on that site.
    auto isolated=space;
    std::fill(isolated.reserved.begin(),isolated.reserved.end(),true);
    isolated.reserved[map.Index(site)]=false;
    PathBridges plan;
    for (const auto& span : bridges) plan.spans.push_back({span});
    const auto assign=[&](bool visible) {
        BridgeService service(map,rules,cells,bridges,isolated);
        const auto huts=service.AllocateRepairHuts(plan,{}, {},{});
        if (huts.size()!=static_cast<std::size_t>(visible) || (visible && huts.front().at!=site))
            throw std::runtime_error("hut visibility and foundation access mixed");
        const std::array buildings{site};
        bool accepted=true;
        try {
            const auto c=service.Ends().front().Center();
            const std::array<RepairHut,1> expected{{{site,c,0}}};
            service.VerifyRepairHuts(buildings,expected,{});
        } catch (const std::runtime_error&) { accepted=false; }
        if (accepted!=visible) throw std::runtime_error("repair hut readback accepted a hidden foundation");
    };
    assign(false);
    at(site+Point{2,2}).elevation=3;
    assign(true);
    at(site+Point{2,2}).elevation=4;
    space.obstacles.insert(site);
    check(false,"occupied despite different levels");
    space.obstacles.clear();
    bridges.pop_back();
    check(true,"removed bank");
    for (int lane=-1; lane<=1; ++lane) space.obstacles.insert(bridges.front().At(0,lane));
    check(false,"no launch lane");
}

// A head on a plateau trimmed by the map can have two visible
// arcs whose native terminals meet around one clipped outer cell.
static void TestClippedCorner()
{
    const MapBounds bounds{104,104};
    const Contour tail{0,false,{{{26,128},2}}},head{0,false,{{{25,127},3}}};
    const CliffPort socket{{26,128},3,1};
    if (!ClippedCornerJoin(bounds,tail,head,socket) ||
        !ClippedCornerJoin({150,150},{4,false,{{{262,187},1}}},{4,false,{{{261,188},2}}},
            {{262,187},2,1}))
        throw std::runtime_error("lost a reciprocal corner on the perimeter");
    if (ClippedCornerJoin({110,110},tail,head,socket) ||
        ClippedCornerJoin(bounds,head,tail,Across(socket)) ||
        ClippedCornerJoin(bounds,tail,{0,false,{{{25,126},3}}},socket) ||
        ClippedCornerJoin(bounds,tail,head,{{26,127},3,1}) ||
        ClippedCornerJoin(bounds,tail,{0,true,head.Edges()},socket) ||
        ClippedCornerJoin(bounds,tail,{4,false,head.Edges()},socket) ||
        ClippedCornerJoin(bounds,tail,{0,false,head.Edges(),1,4},socket))
        throw std::runtime_error("unrelated contour accepted as clipped corner");
}

int wmain(int argc,wchar_t** argv)
{
    TestSurface();
    TestBankIncidence();
    TestClippedCorner();
    if (argc==4) {
        std::ifstream input(argv[3]);
        try {
            TestFoundations(CliffRules::Load(argv[1],argv[2],true,true,true,{true,true}),input);
            return 0;
        } catch (const std::exception& error) {
            std::cerr<<error.what()<<'\n';
            return 1;
        }
    }
    if (argc!=2) return 1;
    std::ifstream file(argv[1]);
    int x,y,level,slot,overlay,n=0;
    while (file>>x>>y>>level>>slot>>overlay) {
        const auto bank=slot ? MapGenRoads::HighBridgeLanding(x,y,level,
            *std::ranges::find(MapGenWoodBridges::Heads,slot,&MapGenWoodBridges::Head::slot))
            : MapGenRoads::LowBridgeLanding(x,y,level,overlay);
        const RepairEnd end{bank,slot!=0};
        const auto at=end.Center();
        for (auto p : end.Sites()) std::cout<<n<<'\t'<<at.x<<'\t'<<at.y<<'\t'<<bank.z<<'\t'<<p.x<<'\t'<<p.y<<'\n';
        ++n;
    }
    return n && file.eof() ? 0 : 1;
}
