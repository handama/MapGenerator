#include "GroundBridge.h"
#include "BankLinks.h"
#include "PassageOrder.h"
#include "PassageBenefit.h"
#include "RampPlan.h"
#include "TerrainRules/AccessGroups.h"
#include "TerrainRules/BoundaryRules.h"
#include "TerrainRules/InteriorConnectivity.h"
#include "ContourSolver.h"

#include <algorithm>
#include <array>
#include <bit>
#include <set>
#include <stdexcept>
#include <iostream>
#include <sstream>

using namespace NewGenerator;

static void CheckBankSocketRoom()
{
    for (const auto step : {Point{1,0},Point{0,1}}) {
        const Point start{17,15},end=start+Point{22*step.x,22*step.y};
        const auto bank=BankSocketRoom::Project({start,end,1,2,22});
        const Point d{step.x*BankApproach::Setback,step.y*BankApproach::Setback};
        if (bank.first!=start-d || bank.last!=end+d)
            throw std::logic_error("bank projection missed its dry setback");
        for (const auto vertex : {start,end,Point{1,5}}) {
            std::vector<RegionSpan> spans;
            bank.ExcludeOffsets(vertex,spans);
            for (int y=-12;y<=12;++y) for (int x=-12;x<=12;++x) {
                const auto p=vertex+Point{x,y};
                const auto near=[&](Point q) {
                    return std::max(std::abs(q.x-p.x),std::abs(q.y-p.y))<=CliffPortApproach+2;
                };
                const bool blocked=std::ranges::any_of(spans,[&](auto s) {
                    return s.y==y && s.first<=x && x<s.past;
                });
                if (blocked!=(near(bank.first) || near(bank.last)) || blocked!=bank.Contains(p))
                    throw std::logic_error("projected and physical bank clearances disagree");
            }
        }
    }
}

// On the same axis compare a transverse release to a longitudinal
// slide past each dry end. Exercise both sides of both return sockets.
static void CheckReturnShifts()
{
    int moves=0,shoulders=0,decks=0;
    HeightField map(100,100);
    for (bool along:{true,false}) for (int length:{10,18,26}) {
        const Point start{88,88};
        const auto to=[&](int row,int side){return start+(along ? Point{row,side} : Point{side,row});};
        const auto end=to(length,0);
        const auto bank=BankSocketRoom::Project({start,end,1,2,length});
        for (int face:{-1,1}) for (int sign:{-1,1}) {
            const int row=face<0 ? 0 : length;
            constexpr int w=BankSocketRoom::Room;
            for (int separation=1;separation<=w;++separation) for (int distance:{1,w,w+3,2*w+2}) {
                const auto before=to(row,sign*separation);
                const auto slides=to(row+face*distance,sign*separation);
                const auto releases=to(row+face*distance,sign*(w+1));
                const auto cuts=to(row+face*distance,-sign*(w+1));
                if (!bank.CrowdsReturn(before,slides) || bank.CrowdsReturn(before,releases) ||
                    !bank.CrowdsReturn(before,cuts) || bank.CrowdsReturn(releases,cuts))
                    throw std::logic_error("lost the incidence of a bank return");
                moves+=4;
            }
            for (int gap:{2,3,4}) for (int height:{0,4}) for (bool wet:{true,false}) {
                const auto target=to(row+face,gap*sign);
                BridgeSpan span{start,end,height,false,false};
                const auto ground=[&](Point p) {
                    if (p!=target) return BoundarySurfaceCell{height,0};
                    return BoundarySurfaceCell{wet ? height : height+4,wet ? 1 : 0};
                };
                if (span.CrowdsBankTurn(map,ground)!=(gap<=CliffPortApproach))
                    throw std::logic_error("wrong shoulder on a ground approach");
                span.elevated=true;
                if (span.CrowdsBankTurn(map,ground)) throw std::logic_error("ground shoulder on a high deck");
                shoulders+=2;
            }
            for (int facing=0;facing<4;++facing) for (int gap:{0,1,2,3}) {
                FixedSpace joint,structure;
                const CliffPort port{to(row,sign),facing,1};
                const auto mate=Across(port).cell;
                joint.portSpace[port].insert(mate);
                const auto cell=mate+to(face,gap*sign)-start;
                structure.overhead.Add(4,{cell});
                if (structure.BesideLanding(joint)!=(gap<=1))
                    throw std::logic_error("deck shoulder measured from wrong socket");
                ++decks;
            }
        }
    }
    std::cout<<"PASS return shifts "<<moves<<", bank shoulders "<<shoulders<<", deck mouths "<<decks<<'\n';
}

static void CheckSingleConnectorBound()
{
    // Enumerate all ordinary graphs, shared candidate sets and requests
    // on four vertices. Compare against independent transitive closures
    // with no shared edge or exactly one of the available shared edges.
    using Link=SingleConnectorBound::Link;
    constexpr Link pairs[]={{0,1},{0,2},{0,3},{1,2},{1,3},{2,3}};
    constexpr unsigned limit=1u<<std::size(pairs);
    unsigned connected[limit]{};
    for (unsigned graph=0;graph<limit;++graph) {
        unsigned rows[]={1,2,4,8};
        for (std::size_t i=0;i<std::size(pairs);++i) if (graph&(1u<<i)) {
            const auto [a,b]=pairs[i];
            rows[a]|=1u<<b;
            rows[b]|=1u<<a;
        }
        for (int via=0;via<4;++via)
            for (auto& row : rows) if (row&(1u<<via)) row|=rows[via];
        for (std::size_t i=0;i<std::size(pairs);++i) {
            const auto [a,b]=pairs[i];
            if (rows[a]&(1u<<b)) connected[graph]|=1u<<i;
        }
    }
    for (unsigned graph=0;graph<limit;++graph) for (unsigned choices=0;choices<limit;++choices) {
        AccessGroups ordinary(4);
        std::vector<Link> pool;
        unsigned attainable=connected[graph];
        for (std::size_t i=0;i<std::size(pairs);++i) {
            const auto [a,b]=pairs[i];
            if (graph&(1u<<i)) ordinary.Join(a,b);
            if (choices&(1u<<i)) {
                pool.emplace_back(b,a);
                attainable|=connected[graph|(1u<<i)];
            }
        }
        for (unsigned demands=0;demands<limit;++demands) {
            SingleConnectorBound bound(ordinary,pool);
            for (std::size_t i=0;i<std::size(pairs);++i)
                if (demands&(1u<<i)) bound.Require(pairs[i].first,pairs[i].second);
            auto minimumMissing=[&](unsigned goals) {
                int value=std::popcount(goals&~connected[graph]);
                for (unsigned bit=1;bit<limit;bit<<=1)
                    if (choices&bit) value=std::min(value,std::popcount(goals&~connected[graph|bit]));
                return std::size_t(value);
            };
            if (bound.MinimumMissing()!=minimumMissing(demands))
                throw std::runtime_error("shared connector bound disagrees with exact closures");
            const bool competition=minimumMissing(demands&attainable)>0;
            for (std::size_t i=0;i<std::size(pairs);++i) if (demands&(1u<<i)) {
                const auto [a,b]=pairs[i];
                const bool possible=(attainable&(1u<<i))!=0,needs=!(connected[graph]&(1u<<i));
                if (bound.Possible(a,b)!=possible || bound.NeedsAlternative(a,b)!=(needs && (!possible || competition)))
                    throw std::runtime_error("shared connector misclassified a link");
            }
        }
    }
    std::cout<<"PASS "<<limit*limit*limit<<" shared connector graphs against exact closures\n";
}

static void CheckWalkRegions()
{
    // A 3x3 patch straddles four sectors. A remote, level-sensitive
    // crossing exercises a non-local incoming edge in both directions.
    const MapDomain map(55,45);
    std::vector<int> cells(map.Extent()*map.Extent(),MapDomain::Outside);
    std::vector<bool> occupied(cells.size());
    std::vector<Point> samples;
    for (int y=49;y<=51;++y) for (int x=49;x<=51;++x) {
        samples.push_back({x,y});
        cells[map.Index(samples.back())]=0;
    }
    const Point remote{72,50};
    samples.push_back(remote);
    cells[map.Index(remote)]=4;
    LocalWalkGraph graph(map,cells,{});
    graph.Connect(samples.front(),0,remote,4,24);
    WalkRegions planned(map),actual(map);
    actual.Observe(samples);
    actual.Observe(std::span<const Point>(samples).last(4));
    std::size_t comparisons=0;
    // Gray order changes exactly one cell at a time, including the
    // landing at the far end of the crossing. Compare with fresh floods.
    for (unsigned step=0;step<(1u<<samples.size());++step) {
        const unsigned mask=step^(step>>1);
        for (unsigned i=0;i<samples.size();++i) {
            const auto at=samples[i];
            const auto id=map.Index(at);
            const bool blocked=(mask&(1u<<i))!=0;
            if (occupied[id]==blocked) continue;
            occupied[id]=blocked;
            graph.SetLevel(at,blocked ? MapDomain::Outside : cells[id]);
            planned.Invalidate(at);
            actual.Invalidate(at);
        }
        const auto a=planned.Refresh(map,cells,occupied),b=actual.Refresh(graph);
        if ((step && (a!=1 || b!=1)) || actual.Refresh(graph) || planned.Refresh(map,cells,occupied))
            throw std::runtime_error("unchanged sectors were rebuilt");
        auto flat=cells;
        for (auto p : samples) if (occupied[map.Index(p)]) flat[map.Index(p)]=MapDomain::Outside;
        const auto plain=LocalWalkGraph(map,flat,{}).Components(),linked=graph.Components();
        const auto live=actual.DominantComponents();
        if (live.size()!=2) throw std::runtime_error("lost walk regions");
        for (std::size_t id=0;id<live.size();++id) {
            const auto area=std::span<const Point>(samples).last(id ? 4 : samples.size());
            std::map<std::size_t,int> sizes;
            int largest=0;
            for (auto p : area) if (const auto component=linked.label[map.Index(p)])
                largest=std::max(largest,++sizes[component]);
            const auto& [label,count,witness,split,others]=live[id];
            if (count!=largest || split!=(sizes.size()>1) || (label>=0)!=(largest>0) ||
                (count && (std::ranges::find(area,witness)==area.end() ||
                    sizes.at(linked.label[map.Index(witness)])!=largest)))
                throw std::runtime_error("incremental bank size disagrees with flood");
            if (count) sizes.erase(linked.label[map.Index(witness)]);
            std::erase_if(sizes,[](const auto& entry){return entry.second<MinimumConnectedRegionArea;});
            for (auto p : others)
                if (std::ranges::find(area,p)==area.end() || !sizes.erase(linked.label[map.Index(p)]))
                    throw std::runtime_error("unexpected detached bank");
            if (!sizes.empty()) throw std::runtime_error("missing detached bank");
        }
        for (auto p : samples) for (auto q : samples) {
            const auto matches=[&](const LocalWalkGraph::Regions& regions) {
                const auto label=regions.label[map.Index(p)];
                return label && label==regions.label[map.Index(q)];
            };
            if (planned.Connected(p,q)!=matches(plain) || actual.Connected(p,q)!=matches(linked))
                throw std::runtime_error("incremental component disagrees with flood");
            comparisons+=2;
        }
    }
    std::cout<<"PASS "<<comparisons<<" regional reachability comparisons with fresh floods\n";
}

static void CheckBankContinuity()
{
    HeightField map(55,45);
    DescribeRegionLevels({{}},map);
    TerrainDraft fixed;
    fixed.keyFrames.resize(map.Extent()*map.Extent());
    // A point on the right bank may become impassable. Keeping that one
    // point on the left while cutting off the *rest* is a genuine cut.
    fixed.walkInteriors={{{40,50},{41,50}},{{49,50},{50,50},{51,50},{52,50},{53,50}}};
    WalkConnectivity walk(map,{},fixed,{});
    WalkConnectivity::Changes covered,rejected,wall,erased;
    if (!walk.Active() || walk.Accept({{{49,50},MapDomain::Outside}},covered))
        throw std::runtime_error("a bank was pinned to an individual cell");
    walk.Undo(covered);
    for (int y=0;y<map.Extent();++y) if (map.Contains({50,y}))
        wall[{50,y}]=MapDomain::Outside;
    if (!walk.Accept(wall,rejected) || !rejected.empty())
        throw std::runtime_error("an isolated minority was mistaken for the bank");
    for (auto p : fixed.walkInteriors[0]) erased[p]=MapDomain::Outside;
    if (!walk.Accept(erased,rejected) || !rejected.empty())
        throw std::runtime_error("erased bank must roll back");
    wall.erase({50,60});
    if (walk.Accept(wall,rejected))
        throw std::runtime_error("a bank retained the withdrawn cut");
    std::cout<<"PASS covered witness, detached majority, erased bank and reopened seam\n";
}

static void CheckAccessInteriors()
{
    HeightField map(55,45);
    DescribeRegionLevels({{}},map);
    TerrainDraft fixed;
    fixed.keyFrames.resize(map.Extent()*map.Extent());
    const CurveRegionValues dry;
    const Point center{40,50},peer{60,50};
    // Both fixed landings are on the same side of the proposed wall.
    // The other half of the floor still needs a way back to either.
    fixed.walkEntrances={{41,50},{43,50}};
    WalkConnectivity walk(map,dry,fixed,{});
    WalkConnectivity::Changes previous,rejected,ring,wall;
    if (!walk.Active() || walk.Accept({{center,MapDomain::Outside}},previous))
        throw std::runtime_error("a moving edge must be allowed to cover an access sample");
    walk.Undo(previous);
    previous.clear();
    for (auto step : Direction) ring[peer+step]=MapDomain::Outside;
    if (walk.Accept(ring,previous))
        throw std::runtime_error("an isolated fringe cell was treated as a floor");
    walk.Undo(previous);
    previous.clear();
    for (int y=0; y<map.Extent(); ++y) if (map.Contains({50,y}) && y!=54)
        wall[{50,y}]=MapDomain::Outside;
    if (walk.Accept(wall,previous) || !walk.Accept({{{50,54},4}},rejected) || !rejected.empty())
        throw std::runtime_error("access must use an open alternative and reject its final cut");
    walk.Undo(previous);
    // Applying a different floor over the original sites cannot inherit
    // their identity, even when the replacement itself is connected.
    WalkRegions regions(map);
    std::vector<int> level(map.Extent()*map.Extent(),4);
    std::vector<bool> occupied(level.size());
    std::array sites{center,peer};
    regions.Observe(sites,0);
    regions.Refresh(map,level,occupied);
    if (regions.DominantComponents()[0].size)
        throw std::runtime_error("a displaced shelf was counted as the original floor");
    std::cout<<"PASS movable floor, isolated fringe, split interior, open bypass, withdrawal and level identity\n";
}

static void CheckMainFloorCuts()
{
    // All connected shapes in a 4 x 3 window. Compare each reported
    // separator with independent floods after deleting just that cell.
    MapDomain map(12,12);
    const auto index=[&](int i){ return map.Index({10+i%4,10+i/4}); };
    const auto pieces=[](unsigned sites,int minimum) {
        int count=0;
        while (sites) {
            unsigned part=sites & (0u-sites),previous=0;
            while (previous!=part) {
                previous=part;
                part|=sites & ((part>>4) | (part<<4) | ((part&0x777)<<1) | ((part&0xeee)>>1));
            }
            sites&=~part;
            count+=std::popcount(part)>=minimum;
        }
        return count;
    };
    int checks=0;
    std::vector<int> labels(map.Extent()*map.Extent(),-1);
    for (unsigned sites=1;sites<4096;++sites) {
        if (pieces(sites,1)!=1) continue;
        const std::array sizes{std::popcount(sites)};
        for (int i=0;i<12;++i) labels[index(i)]=sites&(1u<<i) ? 0 : -1;
        for (int minimum : {1,2,3}) {
            auto cuts=MainFloorCuts(map,labels,sizes,minimum);
            for (int i=0;i<12;++i) {
                if (cuts[index(i)]!=(pieces(sites&~(1u<<i),minimum)>=2))
                    throw std::runtime_error("playable cut disagrees with cell removal");
                ++checks;
            }
        }
    }
    std::cout<<"PASS "<<checks<<" playable cuts against independent cell removals\n";
}

static void CheckPeripheralFloor()
{
    HeightField map(55,45);
    DescribeRegionLevels({{}},map);
    TerrainDraft fixed;
    fixed.keyFrames.resize(map.Extent()*map.Extent());
    fixed.walkEntrances={{41,50},{43,50}};
    WalkConnectivity walk(map,{},fixed,{});
    // A substantial side of the platform can lie outside its deepest
    // band, with both access points and all deep witnesses on the other side.
    WalkConnectivity::Changes walls,previous,rejected;
    const Point door{59,50};
    for (int y=45;y<=55;++y) for (int x=59;x<=69;++x)
        if ((x==59 || x==69 || y==45 || y==55) && Point{x,y}!=door)
            walls[{x,y}]=MapDomain::Outside;
    if (walk.Accept(walls,previous)) throw std::runtime_error("connected side of a floor refused");
    std::vector<Point> cut;
    if (!walk.Accept({{door,MapDomain::Outside}},rejected,&cut) || !rejected.empty() ||
        cut!=std::vector<Point>{door})
        throw std::runtime_error("lost the side of a floor outside its deepest band");
    walk.Undo(previous);
    if (walk.Accept({{door,MapDomain::Outside}},rejected))
        throw std::runtime_error("a former contact was pinned after the walls were withdrawn");
    std::cout<<"PASS peripheral floor, last contact and withdrawal\n";
}

static void CheckNarrowApproach()
{
    HeightField map(55,45);
    DescribeRegionLevels({{}},map);
    TerrainDraft fixed;
    fixed.keyFrames.resize(map.Extent()*map.Extent());
    fixed.cells.resize(fixed.keyFrames.size());
    // Isolate a floor that has room for a cardinal approach. Its
    // missing diagonal corner should be offered, without pinning it.
    // A two-level step isolates this approach. A four-level wall would
    // additionally remove two playable rows under Recalc_Attributes.
    constexpr int width=2*CliffPortApproach-1;
    constexpr int length=MinimumConnectedRegionArea/width+width;
    const Point corner{41,48},landing=corner+Point{0,width/2};
    for (int y=-1;y<=width;++y) for (int x=-1;x<=length;++x) {
        if (x>=0 && x<length && y>=0 && y<width && (x || y)) continue;
        const auto i=map.Index(corner+Point{x,y});
        fixed.keyFrames[i]=true;
        fixed.cells[i].elevation=2;
    }
    fixed.walkEntrances.push_back(landing);
    WalkConnectivity walk(map,{},fixed,{});
    const auto envelope=walk.ApproachRoom(landing);
    if (!walk.Active() || std::ranges::find(envelope,corner)==envelope.end())
        throw std::runtime_error("missing diagonal clearance at a narrow landing");
    WalkConnectivity::Changes previous,cut;
    for (int y=0;y<width;++y) if (y!=width/2)
        cut[corner+Point{length/2,y}]=MapDomain::Outside;
    if (walk.Accept(cut,previous))
        throw std::runtime_error("an open passage through the envelope must suffice");
    WalkConnectivity::Changes rejected;
    if (!walk.Accept({{corner+Point{length/2,width/2},MapDomain::Outside}},rejected) || !rejected.empty())
        throw std::runtime_error("a severed terrace was accepted");
    walk.Undo(previous);
    std::cout<<"PASS diagonal clearance proposal, reduced approach and final cut\n";
}

// FA2sp blue box for Size=100,100 and LocalSize=3,5,94,89.
// In 15 px rows the top hairline is at 10 and the bottom line at
// 191. The same cell can cross either as its surface rises.
constexpr MapGenConnections::LocalSizeRect blueBox{3,5,94,89};
static_assert(blueBox.Contains(100,{55,56},0));
static_assert(!blueBox.Contains(100,{55,56},1));
static_assert(!blueBox.Contains(100,{145,146},0));
static_assert(blueBox.Contains(100,{145,146},1));
static_assert(blueBox.Contains(100,{55,56},0,1));
static_assert(!blueBox.Contains(100,{55,56},0,13));
static_assert(blueBox.Contains(100,{145,146},0,1));
static_assert(!blueBox.Contains(100,{145,146},0,5));
static_assert(!blueBox.Contains(100,{33,127},0));
static_assert(!blueBox.Contains(100,{127,33},8));
static_assert(blueBox.Contains(100,{34,126},0));

static void CheckCliffBackContacts()
{
    HeightField map(55,45);
    DescribeRegionLevels({{}},map);
    TerrainDraft fixed;
    fixed.keyFrames.resize(map.Extent()*map.Extent());
    const Point p{44,50},m=p+Point{1,1},q=p+Point{2,2};
    fixed.walkLandings.push_back({p,0,{}});
    using Contact=WalkConnectivity::Contact;
    using Changes=WalkConnectivity::Changes;
    constexpr std::array<Point,6> offsets{{{0,-1},{-1,0},{2,2},{1,1},{-1,1},{1,-1}}};
    static_assert(BackProbes==offsets);
    for (const auto high : offsets) for (const int terrain : {0,7,8,9,10,11,12,13,14,15}) {
        WalkConnectivity walk(map,{},fixed,{});
        Changes previous,wrong;
        std::vector<Point> cut;
        const auto at=p+high;
        const auto probe=[&](int z){return Contact{NativeSurface{terrain}.Wheel() ? z : MapDomain::Outside,terrain,z};};
        if (walk.Accept({{at,probe(3)}},previous))
            throw std::runtime_error("three levels must not close a landing");
        if (!walk.Accept({{at,probe(4)}},wrong,&cut) || !wrong.empty() || cut!=std::vector<Point>{at})
            throw std::runtime_error("four levels did not identify the changed sample");
        for (const int ground : {0,1,2,3,4,5,6,11,12,13,14}) {
            Changes before;
            const bool closed=walk.Accept({{at,probe(5)},{p,Contact{0,ground,0}}},before).has_value();
            if (closed!=(ground<=4 || ground==13))
                throw std::runtime_error("wrong TileType exemption for a high sample");
            if (!closed) {
                if (!walk.Accept({{p,Contact{0,13,0}}},wrong) || !wrong.empty())
                    throw std::runtime_error("material-only edit failed to close a clear landing");
                walk.Undo(before);
            }
        }
        if (!walk.Accept({{at,probe(4)}},wrong))
            throw std::runtime_error("stale material after undo");
        walk.Undo(previous);
    }
    for (const auto d : std::array<Point,5>{{{-1,-1},{0,1},{1,0},{2,1},{1,2}}}) {
        WalkConnectivity walk(map,{},fixed,{});
        Changes before;
        if (walk.Accept({{p+d,Contact{8,0,8}}},before))
            throw std::runtime_error("an unsampled direction closed a landing");
    }
    // The two diagonal cells are tested independently. Resurfacing the
    // farther one never makes the other one's Clear material a Road.
    for (int material : {0,9,11,12,13,14}) for (int level : {0,1}) {
        auto landing=fixed;
        landing.walkLandings={{m,level,{}}};
        WalkConnectivity near(map,{},landing,{});
        Changes before,after;
        if (near.Accept({{p,Contact{material==9 ? MapDomain::Outside : 0,material,0}},
                         {m,Contact{level,13,level}}},before))
            throw std::runtime_error("unexpected obstruction before height edit");
        const bool closed=near.Accept({{q,Contact{4,0,4}}},after).has_value();
        if (closed!=(level==0)) throw std::runtime_error("intervening tread used its neighbour's height");
        if (!closed) near.Undo(after);
        if (near.Accept({{q,Contact{4,0,4}},{m,Contact{level,12,level}}},after))
            throw std::runtime_error("road on the intervening square was not exempt");
        near.Undo(after);
        near.Undo(before);
    }
    std::cout<<"PASS six height probes, thresholds, material exemptions, intermediate tread and undo\n";
}

static void CheckWindowRemoval()
{
    const MapDomain map(55,45);
    std::vector<int> levels(map.Extent()*map.Extent(),MapDomain::Outside);
    WalkWindow window;
    // The third row supplies an unrestricted return through the centre.
    // Only the first two rows count as routes around the divider head.
    for (int y=45;y<=47;++y) for (int x=50;x<=54;++x) {
        const int cell=int(map.Index({x,y}));
        levels[cell]=0;
        if (y<47) (x==50 ? window.source : x==54 ? window.target : window.interior).push_back(cell);
    }
    LocalWalkGraph graph(map,levels,{});
    std::vector<int> trace;
    const int first=graph.Index({52,45}),second=graph.Index({52,46});
    if (!window.Trace(graph,trace) || !window.Trace(graph,trace,std::array{first}) ||
        std::ranges::find(trace,second)==trace.end() || std::ranges::find(trace,first)!=trace.end())
        throw std::runtime_error("bypass alternate route lost");
    if (window.Trace(graph,trace,std::array{first,second}) ||
        window.Trace(graph,trace,window.source) || window.Trace(graph,trace,window.target))
        throw std::runtime_error("bypass accepted blocked window");
    if (!graph.TryBlock({52,45}) || !graph.TryBlock({52,46}) || window.Trace(graph,trace))
        throw std::runtime_error("global component confused with bypass");
    std::cout<<"PASS alternate bypass, blocked entrances, removal with global return\n";
}

static void CheckOppositeSweeps()
{
    // A moving arm can pass over a future return. No part of the old
    // low pocket should become a high island or open water on closing.
    using Changes=WalkConnectivity::Changes;
    const Point p{44,50};
    HeightField map(55,45);
    DescribeRegionLevels({{}},map);
    TerrainDraft fixed;
    fixed.keyFrames.resize(map.Extent()*map.Extent());
    fixed.walkLandings.push_back({p,0,{}});
    for (bool shore : {false,true}) {
        WalkConnectivity walk(map,{},fixed,{});
        const int dry=shore ? BoundaryProfile::RightLayer : BoundaryProfile::LeftLayer;
        const BoundarySurfaceCell blocked=shore ? BoundarySurfaceCell{0,1} : BoundarySurfaceCell{4,0};
        Changes moved,undoMoved;
        walk.AddArcChange(moved,p,{0,0},7,dry);
        if (walk.Accept(moved,undoMoved) || !undoMoved.contains(p))
            throw std::runtime_error("a level-preserving sweep was forgotten");
        Changes unrelated,discard;
        walk.AddArcChange(unrelated,p,blocked,8,1-dry);
        if (!walk.Accept(unrelated,discard) || !discard.empty())
            throw std::runtime_error("unrelated curves cancelled each other");
        Changes returned,undoReturn;
        walk.AddArcChange(returned,p,blocked,7,1-dry);
        if (walk.Accept(returned,undoReturn) || !undoReturn.contains(p))
            throw std::runtime_error("opposite sweeps produced an isolated pocket");
        walk.Undo(undoReturn);
        Changes restored;
        walk.AddArcChange(restored,p,blocked,7,1-dry);
        if (restored!=returned) throw std::runtime_error("withdrawal lost the previous oriented sweep");
        walk.Undo(undoMoved);
        Changes alone;
        walk.AddArcChange(alone,p,blocked,7,1-dry);
        if (!walk.Accept(alone,discard) || !discard.empty())
            throw std::runtime_error("a withdrawn sweep still hid a blocked landing");
    }
    std::cout<<"PASS opposite sweeps on land and shore, distinct curves and undo\n";
}

static void CheckProjectedApron()
{
    HeightField map(100,100);
    DescribeRegionLevels({{}},map);
    TerrainDraft fixed;
    fixed.keyFrames.resize(map.Extent()*map.Extent());
    fixed.walkEntrances={{88,100},{90,100}};
    WalkConnectivity walk(map,{},fixed,{});
    WalkConnectivity::Changes strip,previous;
    // A vertical cliff now closes x=100 and x=99 independently.
    // Neither blocked row represents an isolated piece of playable land.
    for (int y=65;y<=135;++y) strip[{101,y}]={MapDomain::Outside,7,4};
    strip[{100,67}]=strip[{100,133}]=MapDomain::Outside;
    if (walk.Accept(strip,previous)) throw std::runtime_error("cliff apron counted as a separate area");
    walk.Undo(previous);
    auto mixed=strip;
    for (int y=85;y<=97;++y) for (int x=110;x<=116;++x)
        if (y==85 || y==97 || x==110 || x==116) mixed[{x,y}]=MapDomain::Outside;
    WalkConnectivity::Changes refused;
    if (!walk.Accept(mixed,refused)) throw std::runtime_error("apron hid a smaller disconnected floor");
    // A rough strip between the cliff and the covered row is real
    // land. A single opening beyond that band also restores the
    // ordinary area check, regardless of the main floor's size.
    auto exposed=strip;
    for (int y=68;y<=132;++y) exposed[{100,y}]={0,14,0};
    exposed[{101,102}]=MapDomain::Outside;
    exposed[{97,100}]=exposed[{98,99}]=exposed[{98,101}]=MapDomain::Outside;
    WalkConnectivity::Changes rejected;
    if (!walk.Accept(exposed,rejected)) throw std::runtime_error("real peripheral area lost to apron filtering");
    fixed.walkLandings.push_back({{100,100},0,{}});
    WalkConnectivity withLanding(map,{},fixed,{});
    WalkPassageEvidence evidence;
    if (!withLanding.Accept(strip,rejected,nullptr,&evidence) ||
        evidence.coveredBy.at({100,100})!=Point{101,101})
        throw std::runtime_error("explicit landing lost in apron or wrong height source");
    std::cout<<"PASS projected ribbon, attached real floor and mandatory landing\n";
}

static void CheckTerraceDetour()
{
    HeightField map(55,45);
    map.symmetry.center={50,50};
    std::vector<int> floor(map.Extent()*map.Extent(),MapDomain::Outside);
    for (int y=42;y<=58;++y) for (int x=42;x<=58;++x) {
        const int radius=std::max(std::abs(x-50),std::abs(y-50));
        if (radius>=5) floor[map.Index({x,y})]=4;
    }
    LocalWalkGraph graph(map,floor,{});
    std::vector<int> cycle;
    if (!graph.TerraceCircuit(4,cycle) || cycle.empty())
        throw std::runtime_error("missing terrace circuit");
    std::array first{cycle.front()};
    if (!graph.TerraceCircuit(4,cycle,floor,first) || std::ranges::find(cycle,first[0])!=cycle.end())
        throw std::runtime_error("terrace detour pinned the first circuit");
    std::vector<int> wall;
    for (int x=55;x<=58;++x) wall.push_back(graph.Index({x,50}));
    if (graph.TerraceCircuit(4,cycle,floor,wall) || !graph.TerraceCircuit(4,cycle))
        throw std::runtime_error("lost terrace cut or rollback");
    std::cout<<"PASS terrace circuit, replacement, complete cut and rollback\n";
}

static void CheckPassageCuts()
{
    HeightField map(55,45);
    DescribeRegionLevels({{}},map);
    TerrainDraft fixed;
    fixed.keyFrames.resize(map.Extent()*map.Extent());
    fixed.walkEntrances={{40,50},{60,50}};
    WalkConnectivity walk(map,{},fixed,{});
    WalkConnectivity::Changes wall,previous,rejected;
    const Point a{50,48},b{50,52},bypass{50,57};
    for (int y=0;y<map.Extent();++y) {
        const Point p{50,y};
        if (map.Contains(p) && p!=a && p!=b) wall[p]=MapDomain::Outside;
    }
    if (walk.Accept(wall,previous)) throw std::runtime_error("open passage was blocked");
    // A rejected chain closes two doors and also covers unrelated cells
    // on both banks. The latter cannot explain the cut.
    WalkConnectivity::Changes trial{{a,MapDomain::Outside},{b,4},
        {{43,50},MapDomain::Outside},{{57,50},MapDomain::Outside}};
    std::vector<Point> cut;
    if (!walk.Accept(trial,rejected,&cut) || !rejected.empty() || cut!=std::vector<Point>{a,b})
        throw std::runtime_error("passage conflict included unrelated contacts or missed a door");
    for (const auto free : cut) {
        auto open=trial;
        open.erase(free);
        WalkConnectivity::Changes undo;
        if (walk.Accept(open,undo)) throw std::runtime_error("cut did not admit either open door");
        walk.Undo(undo);
    }
    // Both prior doors may still close if the new arc offers another.
    trial[bypass]=0;
    WalkConnectivity::Changes restore;
    if (walk.Accept(trial,restore,&cut) || !cut.empty())
        throw std::runtime_error("a previous conflict pinned the route or leaked to a later chain");
    walk.Undo(restore);
    walk.Undo(previous);
    std::cout<<"PASS two-door cut, unrelated contacts, either door and a new bypass\n";
}

static void CheckWalkWithdrawal()
{
    HeightField map(55,45);
    DescribeRegionLevels({{}},map);
    TerrainDraft fixed;
    fixed.keyFrames.resize(map.Extent()*map.Extent());
    fixed.walkLandings.push_back({{40,50},0,Point{60,50}});
    WalkConnectivity walk(map,{},fixed,{});
    WalkConnectivity::Changes wall,beforeWall,shift,beforeShift,close,rejected;
    for (int y=0;y<map.Extent();++y) if (map.Contains({50,y}) && y!=50)
        wall[{50,y}]=MapDomain::Outside;
    shift[{50,50}]=MapDomain::Outside;
    shift[{50,60}]=0;
    close[{50,60}]=4;
    if (walk.Accept(wall,beforeWall) || walk.Accept(shift,beforeShift))
        throw std::runtime_error("a different route through the wall must be legal");
    std::vector<Point> cut;
    if (!walk.Accept(close,rejected,&cut) || !rejected.empty() || cut!=std::vector<Point>{{50,60}})
        throw std::runtime_error("a closed local passage must explain its lost contact and roll back");
    walk.Undo(beforeShift);
    if (!walk.Accept({{{50,50},MapDomain::Outside}},rejected) || !rejected.empty())
        throw std::runtime_error("withdrawal retained the shifted opening");
    walk.Undo(beforeWall);
    if (walk.Accept({{{50,50},MapDomain::Outside}},rejected))
        throw std::runtime_error("withdrawal retained a wall");
    std::cout<<"PASS simultaneous reroute, rejected contact, nested withdrawal and restored bypass\n";
}

static void CheckSharedShelves()
{
    // A landing at (37,48) can reach the next pair of ramps in 20
    // or 28 steps on the middle floor. The high floor is also a
    // bypass, so global reachability alone cannot detect a lost turn.
    HeightField map(55,45);
    const auto floor=[](int a,int b,int c,int d) {
        std::vector<RegionSpan> rows;
        for (int y=b;y<=d;++y) rows.push_back({y,a,c+1});
        return OutlineRegionSpans(rows,true);
    };
    DescribeRegionLevels({{},{0,4,floor(35,35,70,66)},{1,4,floor(61,40,67,60)}},map);
    map.trips={{{32,48},{46,48}},{{46,48},{63,48}}};
    TerrainDraft fixed;
    fixed.keyFrames.resize(map.Extent()*map.Extent());
    fixed.walkEntrances={{37,48},{57,48},{57,56}};
    RampShape shape{};
    shape.lowerLanding={-5,0};
    for (int x=1;x<5;++x) shape.frames.push_back({{-x,0},0,0,std::uint8_t(4-x),1});
    const std::array ramps{RampPlacement{&shape,{37,48},0,3},
        RampPlacement{&shape,{62,48},4,3},RampPlacement{&shape,{62,56},4,3}};
    const CurveRegionValues dry;
    WalkConnectivity walk(map,dry,fixed,ramps);
    WalkConnectivity::Changes wall,undo,previous;
    for (int y=44;y<=52;++y) wall[{47,y}]=MapDomain::Outside;
    const Point unrelated{48,62};
    wall[unrelated]=MapDomain::Outside;
    std::vector<Point> cut;
    const auto blocked=walk.Accept(wall,previous,&cut);
    if (!blocked || blocked->reason!="lost direct transfer" || !previous.empty() || cut.empty() ||
        std::ranges::find(cut,unrelated)!=cut.end())
        throw std::runtime_error("lost or misattributed a middle-floor transfer");
    for (const int gap : {44,52}) {
        auto alternate=wall;
        alternate.erase({47,gap});
        undo.clear();
        if (walk.Accept(alternate,undo,&cut) || !cut.empty())
            throw std::runtime_error("a replacement transfer at the competing distance was refused");
        if (!walk.Accept({{{47,gap},MapDomain::Outside}},previous,&cut) || !previous.empty() ||
            cut!=std::vector<Point>{{47,gap}})
            throw std::runtime_error("missed the loss of the shifted transfer");
        walk.Undo(undo);
    }
    // A trip confined to a single level cannot impose a shortcut on
    // this unrelated pair of slopes.
    map.trips.pop_back();
    WalkConnectivity plain(map,dry,fixed,ramps);
    if (plain.Accept(wall,previous))
        throw std::runtime_error("an unrelated route acquired a transfer");
    std::cout<<"PASS shared shelf, two replacement routes, withdrawal and a different journey\n";
}

static void CheckPassageSavings()
{
    const MapDomain map(55,45);
    std::vector<int> levels(map.Extent()*map.Extent(),MapDomain::Outside);
    for (int x=40;x<=60;++x) for (int y=45;y<=55;++y)
        if (x!=50 || y==55) levels[map.Index({x,y})]=0;
    LocalWalkGraph ground(map,levels,{});
    const std::array trips{TravelGoal{{40,50},{60,50},true}};
    PassageBenefit value(ground,trips);
    auto cost=value.Via({49,52},{51,52},2);
    const auto direct=value.Via({49,50},{51,50},2);
    if (cost.rank!=PassageCost::Saving{0,-6,0} || direct.rank!=PassageCost::Saving{0,-10,0})
        throw std::runtime_error("a shortcut should be priced against its existing detour");
    cost.Include(direct);
    cost.Include(direct);
    if (cost.rank!=direct.rank || PassageBenefit(ground,trips,false).Via({49,50},{51,50},2).rank!=PassageCost::Saving{})
        throw std::runtime_error("a trip was counted more than once or in the wrong pass");
    ground.SetLevel({50,55},MapDomain::Outside);
    if (PassageBenefit(ground,trips).Via({49,50},{51,50},2).rank!=PassageCost::Saving{-1,0,20})
        throw std::runtime_error("a new connection and a shortcut had the same price");
    std::cout<<"PASS new connection, detour saving and overlapping offers for the same trip\n";
}

static void CheckJointPassageOrder()
{
    const MapSymmetry halfTurn{MapSymmetry::Transform::Center,2,600,{300,300}};
    const auto square=[](int x,int y,int width) {
        std::vector<RegionSpan> rows;
        for (int j=0;j<width;++j) rows.push_back({y+j,x,x+width});
        return OutlineRegionSpans(rows,true).front();
    };
    const std::array rims{square(150,150,300),square(50,274,52),square(498,274,52)};
    // Frozen ordering from a common ridge. Either bridge is legal in
    // isolation. Stations 640 and 156 straddle opposite sides of the
    // second ramp family; pairing them changes the order of approaches.
    const std::array stations{407,1097,139,670};
    for (const int seam : {0,201,846}) {
        const auto shift=[&](int at) {return (at+seam)%1200;};
        std::array<PlannedRamp,4> ramps{};
        for (int k=0;k<4;++k) ramps[k].first=shift(stations[k]);
        PassageOrder order(halfTurn,rims,ramps);
        using Deck=PassageOrder::Deck;
        std::array pair{Deck{{{1,126,0},{0,shift(640),0}}},Deck{{{0,shift(156),0},{2,7,0}}}};
        if (order.Matches(pair[0][1],pair[1][0],1) || order.Insert(pair))
            throw std::runtime_error("a paired bridge crossed a ramp group");
        pair[0][1].first=shift(702);
        if (!order.Matches(pair[0][1],pair[1][0],1) || !order.Insert(pair) || order.Insert(pair))
            throw std::runtime_error("invalid placement or duplicate station in joint order");
    }
    // A shallow bridge can take both mouths from one island. On its
    // half-turn partner the native deck lists them in reverse order.
    // Both assignments fit an empty cycle, only one preserves the gap
    // that a subsequent link to a different island must use.
    {
        const std::array banks{rims[0],rims[1],square(499,275,52)};
        PassageOrder islands(halfTurn,banks,{});
        using Deck=PassageOrder::Deck;
        const auto mapped=[&](int station) {
            const auto target=halfTurn.Map(banks[1].Edges()[station].high);
            const auto& other=banks[2].Edges();
            const auto it=std::ranges::find(other,target,&RimEdge::high);
            if (it==other.end()) throw std::runtime_error("missing opposite bank");
            return int(it-other.begin());
        };
        const std::array pair{Deck{{{1,10,0},{1,40,0}}},Deck{{{2,mapped(40),0},{2,mapped(10),0}}}};
        if (!islands.Insert(pair) || !islands.Matches({1,25,0},{2,mapped(25),0},1) ||
            islands.Matches({1,25,0},{2,mapped(70),0},1))
            throw std::runtime_error("shallow bridge reversed the next crossing interval");
    }
    // One crossing of an open river exchanges its mouths. Another
    // crossing can follow it only in the opposite bank direction.
    const MapSymmetry mirror{MapSymmetry::Transform::MirrorX,2,100,{50,50}};
    std::vector<RimEdge> a,b;
    // One bank is closer to its own projected centroid than to
    // the opposite bank. Their terminal order identifies the pair.
    for (int i=0;i<80;++i) {
        a.push_back({{48,i},1});
        b.push_back({{64,79-i},3});
    }
    const std::array banks{Contour(0,false,a,1),Contour(0,false,b,1)};
    PassageOrder order(mirror,banks,{});
    const auto add=[&](int u,int v) {
        const PassageOrder::Deck span{{{0,u,0},{1,v,0}}};
        return order.Insert({&span,1});
    };
    if (!add(15,50) || add(25,55) || !add(25,22))
        throw std::runtime_error("reversed order on open river");
    std::cout<<"PASS shared ridge, paired ramp intervals and reflected river crossings\n";
}

static void CheckTeamRelayLinks()
{
    // The two crossings form one symmetry orbit but different walk
    // components. Both need intermediate land before relief planning.
    HeightField map(160,160);
    map.symmetry={MapSymmetry::Transform::Center,2,320,{160,160}};
    WaterPlan plan;
    plan.layout=WaterLayout::Archipelago;
    plan.settlement.connectivity=75;
    std::vector<Contour> land;
    for (int team : {1,2}) for (auto p : {Point{104,124},Point{216,124}}) {
        const auto center=map.symmetry.Map(p,team-1);
        std::vector<RegionSpan> rows;
        for (int y=-20;y<=20;++y) {
            const int reach=std::min(20,32-std::abs(y));
            rows.push_back({center.y+y,center.x-reach,center.x+reach+1});
        }
        auto rim=OutlineRegionSpans(rows,true);
        const int area=RegionArea(map,rows);
        land.push_back(rim.front());
        plan.primary.push_back({center,1,area,area,std::move(rim)});
        plan.settlement.coasts.push_back({center,1,team,team});
        plan.settlement.slots.push_back({center,team,int(plan.primary.size())});
    }
    WaterBody sea{};
    sea.kind=WaterKind::Coast;
    sea.rims=CombineRegionRims(MapRims(map),land,RimOperation::Subtract,false);
    sea.seaBasins=sea.rims;
    sea.system=1;
    const auto sameFace=[&](const auto& a,const auto& b) {
        return std::ranges::equal(RegionInterior(a,map.Extent()),RegionInterior(b,map.Extent()),
            [](RegionSpan x,RegionSpan y){return x.y==y.y && x.first==y.first && x.past==y.past;});
    };
    // A sea covering the entire water face must follow a bank edit.
    // A distinct inland basin in a joined system must stay a subset.
    auto combined=plan;
    auto body=sea;
    std::vector<RegionSpan> basin;
    for (int y=150;y<=170;++y) basin.push_back({y,150,171});
    body.lakeBasins=OutlineRegionSpans(basin,false);
    const auto inland=body.lakeBasins;
    if (!PlanBody(map,combined,std::move(body)) || !sameFace(inland,combined.regions.front().lakeBasins))
        throw std::runtime_error("a distinct inland basin expanded to the complete water system");
    if (!PlanBody(map,plan,std::move(sea))) throw std::runtime_error("invalid relay fixture");
    const auto checkSea=[&] {
        const auto& face=plan.regions.front();
        if (!sameFace(face.rims,face.seaBasins))
            throw std::runtime_error("coastal basin does not follow the current shore");
    };
    checkSea();
    plan.SurveyApproaches(map);
    checkSea();
    if (plan.primary.size()<=4 || plan.approaches.size()!=plan.primary.size()-2)
        throw std::runtime_error("missing teammate relays");
    const auto& coasts=plan.settlement.coasts;
    for (const auto& s : plan.approaches)
        if (coasts.at(s.from-1).link!=coasts.at(s.to-1).link)
            throw std::runtime_error("a reflected relay inherited its opponent's walking group");
    auto& rims=plan.regions.front().rims;
    rims=CombineRegionRims(rims,inland,RimOperation::Subtract,false);
    RebuildWaterGuides(map,plan);
    checkSea();
    std::cout<<"PASS edited banks preserve whole and partial basin ownership\n";
    std::cout<<"PASS symmetric relay stations retain their own team's component\n";
}

static void CheckBridgeRows()
{
    for (bool alongX : {true,false}) for (bool elevated : {true,false}) {
        for (int rows : {29,30}) {
            const Point first{20,20};
            const auto last=first+(alongX ? Point{rows-1,0} : Point{0,rows-1});
            BridgeSpan span{first,last,elevated ? 4 : 0,false,elevated};
            if (!span.NativeExtent() || span.ValidExtent()!=(rows==29))
                throw std::runtime_error("wood row limit must include both heads without rejecting historical art");
            span.paved=true;
            if (!span.ValidExtent()) throw std::runtime_error("a wood limit leaked into a highway");
        }
    }
    std::cout<<"PASS both axes: 29/30 rows including heads, paved, wood and native decoding\n";
}

int main()
try
{
    CheckBankSocketRoom();
    CheckReturnShifts();
    CheckBridgeRows();
    CheckTeamRelayLinks();
    CheckJointPassageOrder();
    CheckSharedShelves();
    CheckPassageSavings();
    CheckSingleConnectorBound();
    CheckWalkRegions();
    CheckBankContinuity();
    CheckAccessInteriors();
    CheckMainFloorCuts();
    CheckPeripheralFloor();
    CheckNarrowApproach();
    CheckWalkWithdrawal();
    CheckCliffBackContacts();
    CheckWindowRemoval();
    CheckOppositeSweeps();
    CheckProjectedApron();
    CheckTerraceDetour();
    CheckPassageCuts();
    using Status=LocalWalkGraph::Status;
    using Trip=LocalWalkGraph::Trip;
    constexpr Trip crossing{Status::Reached,13};
    static_assert(!BridgeBenefit({Status::Reached,27},crossing));
    static_assert( BridgeBenefit({Status::Reached,28},crossing));
    static_assert( BridgeBenefit({Status::Reached,29},crossing));
    static_assert(!BridgeBenefit({Status::Blocked,-1},crossing));
    static_assert(!BridgeBenefit({Status::Limited,-1},crossing));
    static_assert(!BridgeBenefit({Status::Disconnected,-1},{Status::Blocked,-1}));

    static_assert(!BridgeBenefit({Status::Reached,32},crossing,false));
    static_assert( BridgeBenefit({Status::Reached,33},crossing,false));
    static_assert( BridgeBenefit({Status::Reached,34},crossing,false));
    static_assert(!BridgeBenefit({Status::Limited,-1},crossing,false));
    static_assert(!BridgeBenefit({Status::Blocked,-1},crossing,false));
    static_assert(!BridgeBenefit({Status::Reached,42},crossing,false,true));
    static_assert( BridgeBenefit({Status::Reached,43},crossing,false,true));
    static_assert( BridgeBenefit({Status::Reached,44},crossing,false,true));
    static_assert(!BridgeBenefit({Status::Blocked,-1},crossing,false,true));
    static_assert(!BridgeBenefit({Status::Limited,-1},crossing,false,true));
    static_assert( BridgeBenefit({Status::Disconnected,-1},crossing,false,true));
    const MapDomain map(84,84);
    const BridgeSpan deck{{77,78},{88,78},0};
    const auto first=deck.At(-1),last=deck.At(deck.Length()+1);
    const auto require=[](bool ok) { if (!ok) throw std::runtime_error("travel classification"); };
    // An elevated shortcut consumes the last three ground cells of a
    // valley. A two-cell foundation leaves a detour on either axis.
    for (const bool alongX : {false,true}) {
        const auto at=[&](int x,int y) { return Point{82,82}+(alongX ? Point{x,y} : Point{y,x}); };
        const BridgeSpan raised{at(-2,0),at(2,0),4,false,true};
        std::vector<int> floor(map.Extent()*map.Extent(),MapDomain::Outside);
        for (int x=-1;x<=1;++x) for (int y=-4;y<=4;++y) floor[map.Index(at(x,y))]=0;
        const auto a=at(-3,0),b=at(3,0),u=at(0,-4),v=at(0,4);
        floor[map.Index(a)]=floor[map.Index(b)]=4;
        LocalWalkGraph terrain(map,floor,{});
        raised.Attach(terrain);
        require(terrain.Measure(a,b).length==6 && terrain.Measure(u,v).length==8);
        terrain.ExcludeFoundations({at(-1,0),at(0,0)});
        require(terrain.Measure(u,v).length==10);
        terrain.ExcludeFoundations({at(1,0)});
        require(terrain.Measure(a,b).length==6 && terrain.Measure(u,v).status==Status::Disconnected);

        HeightField plan(84,84);
        DescribeRegionLevels({{}},plan);
        LocalWalkGraph survey(plan,CurveRegionValues{},{});
        std::vector<Point> wall;
        for (int x=-81;x<plan.Extent()-82;++x)
            if (x && plan.Contains(at(x,0))) wall.push_back(at(x,0));
        survey.ExcludeFoundations(std::move(wall));
        require(survey.Measure(u,v).length==8);
        survey.ExcludeFoundations({at(0,0)});
        require(survey.Measure(u,v).status==Status::Disconnected);
    }
    std::cout<<"PASS elevated span and lower valley, two axes, survey and final floors\n";
    // The north-west pocket of 2754504383, with the actual six surviving
    // ground cells. Each removed frame alone is harmless. The whole set
    // must be rejected atomically, yet a single outlet is sufficient.
    {
        const std::array pocket{Point{47,204},Point{47,205},Point{47,206},
            Point{48,205},Point{48,206},Point{48,207}};
        std::set<Point> edge;
        for (auto p : pocket) for (auto step : Direction)
            if (std::ranges::find(pocket,p+step)==pocket.end()) edge.insert(p+step);
        std::vector<Point> frames(edge.begin(),edge.end());
        const MapDomain scene(200,200);
        std::vector<int> levels(scene.Extent()*scene.Extent(),4);
        LocalWalkGraph ground(scene,levels,{});
        for (auto p : frames) require(ground.AllowsRemoval(std::array{p}));
        require(!ground.TryRemove(frames));
        for (auto p : frames) require(ground.Level(ground.Index(p))==4);
        frames.pop_back();
        require(ground.TryRemove(frames));
        for (auto p : frames) require(ground.Level(ground.Index(p))==MapDomain::Outside);
    }
    std::cout<<"PASS a six-cell inlet requires a simultaneous footprint check\n";
    // A repair hut closes the inside corner. The only apparent detour
    // round the tree uses a side entry into a ground deck (188145607).
    for (bool transpose : {false,true}) {
        const auto at=[&](int x,int y) {return Point{82,82}+(transpose ? Point{y,x} : Point{x,y});};
        std::vector<int> flat(map.Extent()*map.Extent(),MapDomain::Outside);
        for (int x=0;x<=2;++x) for (int y=-2;y<=0;++y)
            if (x!=1 || y!=-1) flat[map.Index(at(x,y))]=0;
        const auto p=at(0,0),a=at(0,-1),b=at(1,0);
        LocalWalkGraph bank(map,flat,{}),plain=bank;
        bank.RestrictToAxis({at(2,-2),at(2,-1)},0,transpose);
        require(!bank.TryBlock(p) && bank.Measure(a,b).length==2);
        require(plain.TryBlock(p) && plain.Measure(a,b).length==6);
        require(!plain.TryBlock(at(1,-2)) && plain.Measure(a,b).length==6);
    }
    std::cout<<"PASS two axes, live object detours exclude lateral bridge entry and prior blockers\n";
    // Symmetric archipelago seed 164. The actual NE and NW grades at
    // (199,221) and (179,132) meet the outer lanes at equal height. The
    // grade edge is explicit in both graph constructors, not a flat step.
    for (const bool alongX : {false,true}) {
        const MapDomain scene(200,200);
        const auto side=alongX ? Point{199,221} : Point{179,132};
        const auto lane=side+(alongX ? Point{0,1} : Point{1,0});
        const auto next=lane+(alongX ? Point{1,0} : Point{0,1});
        const int grade=alongX ? 8 : 7;
        std::vector<int> levels(scene.Extent()*scene.Extent(),MapDomain::Outside);
        std::vector<std::uint8_t> slopes(levels.size());
        std::vector<LocalWalkGraph::Contact> contacts(levels.size());
        slopes[scene.Index(side)]=std::uint8_t(grade);
        for (auto p : {side,lane,next}) {
            levels[scene.Index(p)]=0;
            contacts[scene.Index(p)]={0,slopes[scene.Index(p)]};
        }
        const auto check=[&](LocalWalkGraph graph) {
            require(graph.Measure(side,lane).length==1 && graph.Measure(lane,side).length==1);
            graph.RestrictToAxis({lane,next},0,alongX);
            if (graph.Measure(side,lane).status!=Status::Disconnected ||
                graph.Measure(lane,side).status!=Status::Disconnected)
                throw std::runtime_error("grade opens a lateral entry onto a low deck");
            require(graph.Measure(lane,next).length==1 && graph.Measure(next,lane).length==1);
        };
        check(LocalWalkGraph(scene,levels,{},slopes));
        check(LocalWalkGraph(scene,contacts));
    }
    std::cout<<"PASS both low deck axes exclude lateral slopes in terrain and contact graphs\n";
    for (const int away : {7,8,9,10,11,14,15,16,0}) {
        std::vector<int> levels(map.Extent()*map.Extent(),MapDomain::Outside);
        for (int row=0; row<=away; ++row)
            for (const auto at : {first,last}) levels[map.Index(at+Point{0,row})]=0;
        if (away) for (int i=0; i<=deck.Length(); ++i) levels[map.Index(deck.At(i,away))]=0;
        LocalWalkGraph graph(map,levels,{});
        const auto before=graph.Measure(first,last);
        if (away) {
            require(before.length==13+2*away);
            const auto limited=graph.Measure(first,last,before.length-1);
            require(limited.status==Status::Limited && !BridgeBenefit(limited,crossing));
        } else require(before.status==Status::Disconnected);
        deck.Attach(graph);
        const auto after=graph.Measure(first,last);
        require(after.length==13 && BridgeBenefit(before,after)==(away!=7));
        require(BridgeBenefit(before,after,false)==(away==0 || away>=10));
        graph.SetLevel(first,MapDomain::Outside);
        const auto blocked=graph.Measure(first,last);
        require(blocked.status==Status::Blocked && !BridgeBenefit(blocked,after));
        for (const auto neighbor : {deck.At(3,-2),deck.At(4,2)}) {
            graph.SetLevel(neighbor,0);
            require(graph.Measure(neighbor,deck.At(4)).status==Status::Disconnected);
        }
    }
    // A single change to the far bank shortens the detour by two steps.
    // Both diagrams use the exact same crossing and physical terminals.
    for (const bool paved : {true,false}) {
        auto span=deck;
        span.paved=paved;
        PathBridges plan;
        plan.spans.push_back({span,{}, {},0,!paved});
        const PathGraph paths;
        const int away=paved ? 8 : 10;
        std::vector<int> levels(map.Extent()*map.Extent(),MapDomain::Outside);
        for (int row=0; row<=away; ++row)
            for (const auto at : {first,last}) levels[map.Index(at+Point{0,row})]=0;
        const auto open=[&](int row) {
            for (int i=0; i<=deck.Length(); ++i) levels[map.Index(deck.At(i,row))]=0;
            return LocalWalkGraph(map,levels,{});
        };
        auto original=open(away);
        plan.CheckTravel(paths,original,TravelStage::Planning,{});
        auto shifted=open(away-1);
        require(shifted.Measure(first,last).length==original.Measure(first,last).length-2);
        const auto rejected=[&](TravelStage stage,std::string_view reason) {
            try { plan.CheckTravel(paths,shifted,stage,{}); }
            catch (const std::runtime_error& e) { return std::string_view(e.what()).starts_with(reason); }
            return false;
        };
        require(rejected(TravelStage::Planning,"insufficient bridge saving"));
        plan.CheckTravel(paths,shifted,TravelStage::PlanningAdvisory,{});
        plan.CheckTravel(paths,shifted,TravelStage::AsBuilt,{});
        shifted.SetLevel(last,MapDomain::Outside);
        require(rejected(TravelStage::AsBuilt,"bridge transit failed"));
        require(rejected(TravelStage::PlanningAdvisory,"bridge transit failed"));
    }
    std::cout<<"PASS planned savings 16/20, observed 14/18, missing landing rejected\n";
    {
        // Two separate bypasses each cost twelve extra steps. Removing
        // only one span would measure 52, not the true baseline of 64.
        PathBridge a{{{67,78},{77,78},4,true,true},{},{},5};
        PathBridge b{{{89,78},{99,78},4,true,true},{},{},6};
        std::vector<int> levels(map.Extent()*map.Extent(),MapDomain::Outside);
        for (int x=64; x<=104; ++x)
            if (x<=66 || (x>=78 && x<=88) || x>=100) levels[map.Index({x,78})]=4;
        for (const auto& span : {a.span,b.span}) {
            for (int x=-1; x<=span.Length()+1; ++x) levels[map.Index(span.At(x,-6))]=4;
            for (int y=-6; y<=0; ++y) for (int x : {-1,span.Length()+1}) levels[map.Index(span.At(x,y))]=4;
        }
        const LocalWalkGraph graph(map,levels,{});
        const RouteTrip both{0,{Point{64,78},Point{104,78}},1,false},one{1,{Point{83,78},Point{64,78}},1,true};
        const std::array network={BridgeTravel{&a,{both,one}},BridgeTravel{&b,{{0,both.goals,2,false}}}};
        std::ostringstream log,gates;
        for (const auto& link : network) require(link.Check(graph,network,TravelStage::Planning,&log,{},&gates).empty());
        require(log.str()=="5,6\t64\t78\t104\t78\t64\t40\tshortened\n5\t83\t78\t64\t78\t31\t19\tshortened\n");
        require(gates.str()=="0\t5,6\t66\t78\t100\t78\t58\t34\t0\tshortened\n"
                             "1\t5\t78\t78\t66\t78\t24\t12\t0\tshortened\n");
        auto far=graph;
        far.SetLevel(both.goals.front(),MapDomain::Outside);
        for (const auto strict : {TravelStage::Planning,TravelStage::AsBuilt})
            require(network[0].Check(far,network,strict,nullptr,{}).starts_with("unreachable bridge route"));
        for (const auto advisory : {TravelStage::PlanningAdvisory,TravelStage::AsBuiltAdvisory}) {
            std::ostringstream evidence;
            require(network[0].Check(far,network,advisory,&evidence,{}).empty());
            require(evidence.str().find("unreachable")!=std::string::npos);
        }
        auto damaged=graph;
        damaged.SetLevel(b.span.At(-1),MapDomain::Outside);
        require(network[1].Check(damaged,network,TravelStage::Planning,nullptr,{}).starts_with("bridge transit failed"));
        require(network[1].Check(damaged,network,TravelStage::AsBuiltAdvisory,nullptr,{}).starts_with("bridge transit failed"));
        std::cout<<"PASS original routes: two spans 64/40, shared one 31/19, second landing blocked\n";
    }
    // The two mainland gates always have a shortest path round the other
    // corner. Only the optional vertical link changes island connectivity.
    // A 36 by 48 offset is exactly 60 despite the 84-step road.
    for (const bool island : {true,false}) for (const int dy : {47,48,49}) {
        const Point start{60,60},end{96,60+dy};
        PathBridge a{{{61,60},{71,60},4,true,true},{},{},5};
        PathBridge b{{{96,end.y-11},{96,end.y-1},4,true,true},{},{},6};
        std::vector<int> levels(map.Extent()*map.Extent(),MapDomain::Outside);
        for (int y=start.y; y<=end.y; ++y) {
            levels[map.Index({start.x,y})]=4;
            if (y<=end.y-12) levels[map.Index({end.x,y})]=4;
            if (!island) levels[map.Index({80,y})]=4;
        }
        for (int x=start.x; x<=end.x; ++x) {
            levels[map.Index({x,end.y})]=4;
            if (x>=72) levels[map.Index({x,start.y})]=4;
        }
        LocalWalkGraph graph(map,levels,{});
        const std::array<Point,2> goals{start,end};
        const std::array network={BridgeTravel{&b,{{0,goals,2,false}}},BridgeTravel{&a,{{0,goals,1,false}}}};
        std::ostringstream gates,remote,neighbors,advisory;
        for (const auto& link : network) {
            const auto issue=link.Check(graph,network,TravelStage::Planning,&remote,{},&gates);
            const auto neighbor=link.Check(graph,network,TravelStage::Planning,&neighbors,"4\t9\t");
            require(neighbor==issue);
            require(link.Check(graph,network,TravelStage::PlanningAdvisory,nullptr,{},&advisory).empty());
            if (link.crossing==&a && !island && dy<=48) require(issue.starts_with("insufficient bridge saving"));
            else require(issue.empty());
        }
        require(advisory.str()==gates.str());
        auto drawn=network;
        for (auto& link:drawn) link.routes.front().drawn=true;
        for (const auto& link:drawn)
            require(link.Check(graph,drawn,TravelStage::Planning,nullptr,{}).empty());
        const auto length=std::to_string(dy+36);
        const auto lost=dy>48 ? "\t\t\tlong-relay" : length+"\t"+length+(island ? "\t1\tconnected" : "\t0\tinsufficient");
        require(gates.str()=="0\t5,6\t60\t60\t96\t"+std::to_string(end.y)+"\t"+lost+"\n");
        require(neighbors.str().starts_with("4\t9\t1,0\t60\t60\t96\t"));
        if (dy>48) require(remote.str().ends_with("\t\t"+length+"\treachable\n"));
        graph.SetLevel(b.span.At(-1),MapDomain::Outside);
        require(drawn[0].Check(graph,drawn,TravelStage::Planning,nullptr,{}).starts_with("bridge transit failed"));
        require(network[0].Check(graph,network,TravelStage::Planning,nullptr,{}).starts_with("bridge transit failed"));
        require(network[0].Check(graph,network,TravelStage::PlanningAdvisory,nullptr,{}).starts_with("bridge transit failed"));
    }
    std::cout<<"PASS equal-distance groups: island counted once, mainland tie rejected, strict 60, damaged long relay rejected\n";
    for (const bool alongX : {false,true}) {
        const BridgeSpan high{{77,78},alongX ? Point{88,78} : Point{77,89},4,true,true};
        const auto start=high.At(5,-7),end=high.At(5,7);
        std::vector<int> levels(map.Extent()*map.Extent(),MapDomain::Outside);
        for (int lane=-7; lane<=7; ++lane) levels[map.Index(high.At(5,lane))]=0;
        for (int lane=-1; lane<=1; ++lane) for (int i : {-1,high.Length()+1})
            levels[map.Index(high.At(i,lane))]=high.level;
        LocalWalkGraph graph(map,levels,{});
        require(graph.Measure(start,end).length==14);
        const auto [without,with]=high.Measure(graph);
        require(without.status==Status::Disconnected && with.length==high.Length()+2);
        require(graph.Measure(start,end).length==14);
        for (int lane=-1; lane<=1; ++lane) {
            const auto a=high.At(-1,lane),b=high.At(high.Length()+1,lane);
            require(graph.Measure(a,b).length==high.Length()+2);
            require(graph.Measure(a,start).status==Status::Disconnected);
            require(graph.Measure(b,end).status==Status::Disconnected);
            require(graph.Measure(b,high.At(5,lane)).status==Status::Disconnected);
            require(graph.Measure(a,b,high.Length()+1).status==Status::Limited);
        }
        graph.SetLevel(high.At(-1),MapDomain::Outside);
        require(graph.Measure(high.At(-1),high.At(high.Length()+1)).status==Status::Blocked);
    }
    std::cout<<"PASS two axes, all three lanes, independent surface below the deck\n";
    std::cout<<"PASS savings 14/15/16 and optional 19/20/21, blocked, limited, disconnected, axis-only\n";
    return 0;
}
catch (const std::exception& error)
{
    std::cerr<<"FAIL BridgeBenefit: "<<error.what()<<'\n';
    return 1;
}
