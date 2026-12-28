// Three independent mainland banks without preselected starting sites.
// Survey before growing relief, then check the physical approaches and
// connectivity without relying on the numbering or order of the banks.
#include "BankLinks.h"
#include "GroundBridge.h"
#include "PathCurve.h"
#include <iostream>
#include <stdexcept>
using namespace NewGenerator;

namespace {
void Check(bool ok,const char* what)
{
    if (!ok) throw std::logic_error(what);
}

constexpr Point centre{200,200};
struct Axis {
    Point u,v;
    Point At(int x,int y) const {return centre+Point{u.x*x+v.x*y,u.y*x+v.y*y};}
    template<class InWater>
    WaterBody Channel(const MapDomain& map,InWater water) const {
        std::vector<RegionSpan> rows;
        for (int y=1;y<map.Extent();++y) {
            const auto [first,last]=map.AxisRange(y);
            int begin=-1;
            for (int x=first;x<=last;++x) {
                const auto d=Point{x,y}-centre;
                const bool inside=water(d.x*u.x+d.y*u.y,d.x*v.x+d.y*v.y);
                if (inside && begin<0) begin=x;
                if (!inside && begin>=0) {rows.push_back({y,begin,x});begin=-1;}
            }
            if (begin>=0) rows.push_back({y,begin,last+1});
        }
        WaterBody body{};
        body.rims=OutlineRegionSpans(rows,false);
        return body;
    }
};

// One visible corner and a corresponding exterior tip. The latter
// would disappear from bank clipping if treated independently.
bool PairedTips(const Axis& axis,int north,int south,bool paired)
{
    HeightField map(200,200);
    if (paired) map.symmetry={MapSymmetry::Transform::Center,2,400,centre};
    auto body=axis.Channel(map,[&](int x,int y) {
        return std::abs(x)<57 && y>=north-199 && y<=199-south;
    });
    std::vector<ContactPlanner::Face> faces{{body.rims,0}};
    std::vector<RegionSpan> held;
    const auto sites=PlanMainlandLandings(map,faces,held,{},false);
    Check(sites.empty(),"unrequested crossing");
    const auto& next=faces.front().rims;
    const auto before=MapInterior(map,body.rims),after=MapInterior(map,next);
    const bool expected=paired && south>0 && south<=3;
    Check(held.empty()!=expected,"unexpected change of a corner");
    for (int i=0;i<=24;++i) for (int x=-i+1;x<i;++x) {
        const auto a=axis.At(x,i-199),b=axis.At(-x,199-i);
        Check(Covers(before,a)==Covers(after,a),"moved the full bank");
        Check(Covers(after,b)==(expected ? Covers(before,a) : Covers(before,b)),"unpaired shore");
    }
    return expected;
}

// Without symmetry these still are required banks. A ramp must see
// the deck and its dry returns before taking one of these shoulders.
void BeforeRamps(const HeightField& map,WaterPlan plan,const CliffRules& rules,const BankNetwork& banks)
{
    TerrainPlan terrain{map};
    DescribeRegionLevels({{}},terrain.levels);
    terrain.water=std::move(plan);
    RebuildWaterGuides(map,terrain.water);
    terrain.wet=DescribeWaterOwners(map,terrain.water);
    PathGraph graph;
    std::vector<bool> held;
    FixedSpace seats;
    graph.ReserveBankSeats(terrain,{}, {},rules,held,seats,{});
    Check(!held.empty(),"skipped non-symmetric bank survey");
    for (const auto& rows:banks.land) {
        int covered=0;
        for (auto row:rows) for (int x=row.first;x<row.past;++x)
            if (held[map.Index({x,row.y})]) ++covered;
        Check(covered>=9,"lost dry deck approach before grading");
    }
    held.clear();
    seats={};
    terrain.water.settlement.connectivity=0;
    graph.ReserveBankSeats(terrain,{}, {},rules,held,seats,{});
    Check(held.empty(),"reserved unrequested decks");
}

// A single through course can separate the mainland as completely
// as a fork. Exercise an offset neck, a meander and two opposed bays.
void Through(const Axis& axis,int shape)
{
    HeightField map(200,200);
    auto body=axis.Channel(map,[&](int x,int y) {
        const int middle=shape==1 ? int(18*std::sin(y*.04)) : 0;
        const int half=shape==0 ? (std::abs(y-35)<20 ? 7 : 14) :
            shape==1 ? 8 : (std::abs(y)<38 ? 18 : 8);
        return std::abs(x-middle)<=half;
    });
    body.kind=WaterKind::River;
    std::vector<RegionSpan> held;
    const auto links=PlanMainlandLandings(map,std::span(&body,1),held);
    Check(!links.empty(),"unserved through river");
    WaterPlan plan;
    plan.regions.push_back(body);
    plan.approaches=links;
    plan.settlement.connectivity=80;
    held.clear();
    plan.GrowthRoom(map,{},100,held);
    const auto wet=MapInterior(map,body.rims);
    for (const auto& link:links) {
        Check(link.from!=link.to && !Covers(wet,link.a) && !Covers(wet,link.b),"lost dry bank");
        Check(Covers(held,link.a) && Covers(held,link.b),"unreserved landing");
    }
}

void Direct(const Axis& axis,int width,bool fork,int shift,const CliffRules& rules)
{
    HeightField map(200,200);
    WaterPlan plan;
    const auto band=[&](int t){return t>=shift && t<shift+width;};
    if (fork) plan.regions.push_back(axis.Channel(map,[&](int x,int y) {
        return band(y) || (y>=shift && band(x));
    }));
    else for (int side:{-1,1})
        plan.regions.push_back(axis.Channel(map,[&](int x,int) {return band(x-side*66);}));
    const auto wet=DescribeWaterOwners(map,plan);
    std::vector<RegionSpan> changes,low;
    plan.approaches=PlanMainlandLandings(map,plan.regions,changes);
    Check(plan.approaches.size()==2,"lost a direct approach");
    for (auto row:changes) for (int x=row.first;x<row.past;++x)
        Check(!map.InsideLocalSize({x,row.y},0) || !map.InsideLocalSize({x,row.y},4) || wet[map.Index({x,row.y})],
            "extended an already sufficient approach");
    const auto after=DescribeWaterOwners(map,plan);
    const auto at=[&](Point p){return BoundarySurfaceCell{0,wet[map.Index(p)]};};
    plan.settlement.connectivity=80;
    auto banks=BankNetwork::Survey(map,plan,at);
    Check(banks.land.size()==3,"not three mainland banks");
    if (shift==0) for (auto& site:plan.approaches) site.highway=true;
    plan.GrowthRoom(map,{},100,low);
    std::set<int> covered;
    for (const auto& site:plan.approaches) {
        const BridgeSpan span{site.a,site.b,0,false,false};
        covered.insert(site.from);
        covered.insert(site.to);
        Check(site.from!=site.to && site.length==width+1 && span.Length()==site.length,"wrong physical width");
        for (int lane=-1;lane<=1;++lane) for (int depth=-BankApproach::Apron;depth<=site.length+BankApproach::Apron;++depth) {
            const auto p=span.At(depth,lane);
            const auto i=map.Index(p);
            Check(map.InsideLocalSize(p,0) && wet[i]==after[i] && bool(wet[i])==(depth>0 && depth<site.length),
                "changed a bank or missed a physical lane");
            Check(Covers(low,p),"unprotected mainland apron");
        }
    }
    Check(covered.size()==3,"both axes serve the same banks");
    if (shift==-13 && (width==10 || width==18)) BeforeRamps(map,plan,rules,banks);
    banks.CombineShortCrossings(map,plan,wet);
    Check(banks.land.size()==1,"required banks disconnected");
}

// A mouth approaches one corner along one side only. A neighbouring
// projected cliff bank retreats from the next side and clips its tip.
bool Corner(const Axis& axis,int offset,bool mirror,bool branch)
{
    HeightField map(200,200);
    using T=MapSymmetry::Transform;
    if (mirror) map.symmetry={T::MirrorSum,2,400,centre};
    auto body=axis.Channel(map,[&](int x,int y){return x>=offset && x<=32 && y>=50;});
    auto lip=axis.At(offset,150);
    while (map.Contains(lip+axis.v)) lip=lip+axis.v;
    const auto middle=axis.At(21,90),inland=axis.At(21,54);
    if (branch) {
        body.tributaries={{lip,middle}};
        body.course={inland,middle,axis.At(21,135)};
    } else body.course={lip,middle,inland};
    body.openMouths.emplace(lip,WaterBody::Outlet{lip});
    std::vector<RegionSpan> cleared;
    const auto original=body.rims;
    const auto spans=PlanMainlandLandings(map,std::span(&body,1),cleared);
    Check(spans.empty() && body.openMouths.size()==1,"unexpected new bridge or lost mouth");
    const auto& path=branch ? body.tributaries.front() : body.course;
    const auto end=path.front();
    Check(path[1]==middle && body.openMouths.contains(end) && Covers(body.rims,end),"dry river endpoint");
    const auto& outlet=body.openMouths.at(end);
    const bool clipped=Covers(cleared,lip);
    Check(clipped==(offset!=14),"unexpected extent of the dry corner");
    Check(outlet.lip==lip && (end!=lip)==clipped && (outlet.state==WaterBody::Outlet::Placed)==clipped,
        "lost original mouth or moved a clear end");
    if (clipped) {
        const auto step=axis.u-axis.v;
        auto p=lip;
        while (p!=end && Covers(original,p) && Covers(cleared,p)) p=p+step;
        Check(p==end,"outlet skipped the nearest surviving point of its own opening");
    }
    return clipped;
}
}

int wmain(int argc,wchar_t** argv)
try
{
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    int direct=0,moved=0,unchanged=0,changed=0,controls=0;
    for (int d=0;d<4;++d) for (int side:{1,3}) {
        const Axis axis{Direction[(d+side)%4],Direction[d]};
        for (int shape=0;shape<3;++shape) Through(axis,shape);
        for (int width:{10,14,18,19}) for (int shift:{-13,0,7}) for (bool fork:{false,true}) {
            Direct(axis,width,fork,shift,rules);
            ++direct;
        }
        for (int a:{9,11,13}) for (int b:{0,1,2,3,10}) for (bool paired:{false,true})
            PairedTips(axis,a,b,paired) ? ++changed : ++controls;
        for (bool branch:{false,true}) for (bool mirror:{false,true}) for (int offset:{1,3,5,14})
            Corner(axis,offset,mirror,branch) ? ++moved : ++unchanged;
    }
    Check(moved && unchanged,"missing clipped or unaffected control");
    std::cout<<"PASS frame tips "<<changed<<", unchanged "<<controls<<", pre-ramp surveys 32 with controls\n";
    std::cout<<"PASS three-bank surveys "<<direct<<", moved river mouths "<<moved<<", unchanged "<<unchanged<<'\n';
}
catch (const std::exception& e)
{
    std::cerr<<e.what()<<'\n';
    return 1;
}
