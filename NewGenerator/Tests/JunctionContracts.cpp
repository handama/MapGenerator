// Directed planning fixtures. Link against Release objects except the CLI entry.
#include "JunctionPlan.h"
#include "RiverCourse.h"
#include "CurveArrangement.h"
#include "FixedSpaceProjection.h"
#include "TerrainRules/ShoreBeach.h"
#include "TerrainRules/BoundaryWindows.h"
#include "GroundBridge.h"
#include "BankLinks.h"
#include "ElevatedBridge.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>

using namespace NewGenerator;
using Spans=std::vector<RegionSpan>;

void Require(bool test,const char* reason)
{
    if (!test) throw std::runtime_error(reason);
}

Contour ReadFixtureRing(std::istream& input)
{
    Point at;
    std::string directions;
    input>>at.x>>at.y>>directions;
    std::vector<RimEdge> edges;
    for (char ch : directions) {
        const int side=ch-'0';
        Require(side>=0 && side<4,"bad fixture direction");
        edges.push_back({at-RimEdge{{},side}.Start(),side});
        at=edges.back().End();
    }
    Require(!edges.empty() && at==edges.front().Start(),"open frozen ring");
    return Contour(0,true,std::move(edges));
}

WaterPlan Body(const HeightField& map,Spans spans,WaterKind kind)
{
    WaterPlan result;
    WaterBody body{};
    body.kind=kind;
    body.system=1;
    body.rims=OutlineRegionSpans(UnionRegionSpans(std::move(spans)),false);
    result.regions.push_back(std::move(body));
    RebuildWaterGuides(map,result);
    return result;
}

void CheckBindings(HeightField map,WaterPlan& water,std::vector<RegionGuide> regions)
{
    auto relief=ReliefArcs(DescribeRegionLevels(regions,map),water);
    BindJunctions(map,water.junctions,relief,water.shores);
    for (const auto& joint : water.junctions)
        Require(joint.bindings.size()==joint.shape->sockets.size(),"incomplete junction");
    auto blocked=water.junctions;
    ++blocked.front().origin.x;
    try { BindJunctions(map,blocked,relief,water.shores); }
    catch (const std::runtime_error&) { return; }
    throw std::runtime_error("misplaced structure accepted");
}

WaterPlan CrossMapRiver(const HeightField& map,int direction,int width)
{
    Spans spans;
    const auto xy=[&](int u,int v) { return direction%2 ? Point{v,u} : Point{u,v}; };
    const auto mid=[](int v) { return 200+int(std::round(3*std::sin(v*.045))); };
    for (int v=0; v<=400; ++v) for (int u=0; u<width; ++u) {
        auto at=xy(mid(v)+u-width/2,v);
        spans.push_back({at.y,at.x,at.x+1});
    }
    auto water=Body(map,std::move(spans),WaterKind::River);
    auto& course=water.regions.front().course;
    for (int v=2; v<=398; v+=5) course.push_back(xy(mid(v),v));
    if (direction==0 || direction==3) std::ranges::reverse(course);
    water.target=water.area;
    return water;
}

std::pair<Spans,Spans> Valley()
{
    // Two banks of one winding channel cross the same connected plateau.
    Spans river,high;
    const auto bank=[](int v) {
        if (std::abs(v-180)<=6) return 160;
        if (std::abs(v-224)<=6) return 204;
        if (v>186 && v<218) return 160+(v-186)*44/32;
        return v-20+int(std::round(6*std::sin((v-180)*.13)));
    };
    for (int y=90; y<313; ++y) {
        const int first=bank(y);
        int past=first;
        while (past<335 && bank(past)<=y) ++past;
        river.push_back({y,first,past});
    }
    for (int y=126; y<224; ++y) high.push_back({y,y<180 ? 180 : 126,224});
    return {river,high};
}

std::pair<Spans,Spans> Lake()
{
    Spans lake,high;
    for (int y=180; y<254; ++y) {
        const int dx=int(std::round(7*std::sin((y-180)*.12)));
        lake.push_back({y,144+dx,250+dx});
    }
    for (int y=137; y<165; ++y) high.push_back({y,158,242});
    for (int y=165; y<196; ++y) {
        high.push_back({y,164,187});
        high.push_back({y,209,232});
    }
    return {lake,high};
}

WaterPlan UpperLake(const HeightField& map)
{
    WaterPlan plan;
    WaterBody lake{};
    lake.kind=WaterKind::Lake;
    lake.rims=PlanLakeRims({200,200},160,160,9);
    Require(PlanBody(map,plan,std::move(lake))>0,"invalid upper lake");
    plan.regions.front().level=4;
    plan.target=plan.area-900;
    RebuildWaterGuides(map,plan);
    return plan;
}

RegionGuide UpperSupport()
{
    Spans support;
    for (int y=110; y<290; ++y) support.push_back({y,110,290});
    return {0,4,OutlineRegionSpans(support,true)};
}

#ifndef INTEGRATION_FIXTURE
#include "PathCurve.h"
#include "ElevatedBridge.h"
#include "RampPlan.h"
void CheckIslands(const CliffRules& rules)
{
    HeightField map(200,200);
    auto water=UpperLake(map);
    auto checkRejected=[&](WaterPlan sample,const char* reason) {
        std::vector<RegionGuide> levels{{0,0,{}}};
        auto banks=sample.shores;
        const auto area=sample.area;
        PlanLakeIslands(map,sample,rules,levels,banks,100,9);
        Require(sample.islands.empty() && sample.junctions.empty() && sample.sharedEdges.empty()
            && levels.size()==1 && banks.size()==sample.shores.size() && area==sample.area,reason);
        RegisterLakeObjectives(map,sample,levels,banks);
        Require(sample.islands.empty() && sample.area==area,"reserved a site without its supporting lake floor");
    };
    checkRejected(water,"elevated water without a parent");
    auto shortfall=water;
    shortfall.regions.front().level=0;
    shortfall.target=shortfall.area*2;
    checkRejected(shortfall,"insufficient water");
    Spans lane;
    for (int y=150; y<250; ++y) lane.push_back({y,190,210});
    auto narrow=Body(map,std::move(lane),WaterKind::Lake);
    checkRejected(narrow,"narrow lake");
    std::vector<RegionGuide> levels{{0,0,{}},UpperSupport()};
    auto banks=water.shores;
    PlanLakeIslands(map,water,rules,levels,banks,100,9);
    for (const auto& site : water.islandSurvey)
        std::cout<<"upper lake "<<site.width<<"x"<<site.height<<" "<<site.result<<std::endl;
    Require(water.islands.size()==1 && levels.size()==3 && levels.back().parent==1
        && water.islands.front().junctions==2,"lost upper island or mixed ports");
    const auto volume=water.area;
    const auto shores=banks.size();
    RegisterLakeObjectives(map,water,levels,banks);
    RegisterLakeObjectives(map,water,levels,banks);
    std::set<std::size_t> indexed;
    for (const auto& site : water.islands) if (site.originalShore) {
        Require(site.level==4 && !site.raised && !site.junctions && site.host==1,"bad original island");
        indexed.insert(site.bank);
    }
    Require(water.islands.size()==3 && indexed==std::set<std::size_t>{1,2}
        && banks.size()==shores && water.area==volume && levels.size()==3,
        "original island counted twice or changed the upper basin");
    CheckBindings(map,water,levels);
    std::cout<<"PASS upper lake support, one new island, two existing dry banks"<<std::endl;
}

void CheckWaterJoins(int direction)
{
    HeightField map(200,200);
    auto water=CrossMapRiver(map,direction,10);
    auto& body=water.regions.front();
    auto& main=body.course;
    const auto mid=main.size()/2;
    const auto joint=main[mid],fixed=main[mid+5];
    const auto step=direction%2 ? Point{0,1} : Point{1,0};
    const auto inlet=joint+step+step;
    body.tributaries={{inlet,joint},{fixed+step,fixed},{main[3],main.front()}};
    body.lakeMouths.push_back(fixed);
    auto wet=DescribeWaterOwners(map,water);
    const auto before=body.course;
    const std::set<Point> occupied{joint,main[mid-1],fixed,main.front()};
    ProjectWaterJoins(map,water,wet,occupied);
    const auto after=body.tributaries.front().back();
    Require(!occupied.contains(after) && std::ranges::find(main,after)!=main.end(),"branch left its parent reach");
    Require(body.tributaries.front().front()==inlet && body.tributaries[1].back()==fixed &&
        body.tributaries[2].back()==main.front() && body.course==before,"lost a fixed mouth");
    std::vector<bool> locks(map.Extent()*map.Extent());
    ProtectWaterEndpoints(map,water,locks);
    Require(locks[map.Index(after)] && !locks[map.Index(joint)] && WaterBodyConnected(map,body),
        "new confluence not secured");
    const auto pins=water.RetainedEndpoints(map);
    Require(pins.contains(after) && !pins.contains(joint) && pins.contains(fixed),
        "directed faces used stale confluence markers");
    FixedSpace seat;
    seat.OccupyOverlay(after);
    Require(!seat.CrowdsContacts(pins),"a free overhead deck closed its ground face");
    seat.approaches.Add(body.level,{after});
    Require(seat.CrowdsContacts(pins),"ignored a socket approach over a retained landmark");
    body.tributaries.front().back()=joint;
    ProjectWaterJoins(map,water,wet,{main.begin(),main.end()});
    Require(body.tributaries.front().back()==joint,"slid past the entire parent reach");
}

// Exercise the original aperture, including an inland last sample and
// another wet exit of the same river behind a dry notch.
void CheckGeneratedMouth(int side)
{
    HeightField map(200,200);
    const Point lip=std::array<Point,4>{{{100,299},{299,100},{100,101},{300,300}}}[side];
    const Point along{1,side<2 ? 1 : -1};
    const Point inward=Direction[std::array<int,4>{1,3,2,0}[side]];
    const auto sample=lip+inward+inward;
    Spans spans;
    for (int y=lip.y-10; y<=lip.y+10; ++y) for (int x=lip.x-10; x<=lip.x+10; ++x) {
        if (Point{x,y}==lip+along+along) continue;
        spans.push_back({y,x,x+1});
    }
    auto water=Body(map,spans,WaterKind::River);
    auto& body=water.regions.front();
    const auto inside=sample+inward+inward;
    body.course={inside,sample};
    if (side%2) std::ranges::reverse(body.course);
    auto& end=side%2 ? body.course.front() : body.course.back();
    body.openMouths.emplace(end,lip);
    const auto wet=DescribeWaterOwners(map,water);
    const std::set<Point> occupied{sample,lip};
    std::vector<bool> locks(map.Extent()*map.Extent());
    locks[map.Index(sample)]=true;
    ProjectWaterJoins(map,water,wet,occupied,locks);
    Require(end==sample,"moved a locked river mouth");
    locks[map.Index(sample)]=false;
    body.lakeMouths.push_back(sample);
    ProjectWaterJoins(map,water,wet,occupied,locks);
    Require(end==sample,"moved a lake mouth");
    body.lakeMouths.clear();
    auto full=occupied;
    for (auto p=lip+along; map.Contains(p) && wet[map.Index(p)]; p=p-along) full.insert(p);
    ProjectWaterJoins(map,water,wet,full,locks);
    Require(end==sample,"jumped a dry notch to another exit");
    ProjectWaterJoins(map,water,wet,occupied,locks);
    Require((end==lip+along || end==lip-along) && wet[map.Index(end)]==1 &&
        WaterBodyConnected(map,body),"left the original water opening");
    const auto bound=end;
    ProjectWaterJoins(map,water,wet,{bound});
    ProtectWaterEndpoints(map,water,locks);
    Require(end==bound && locks[map.Index(bound)] && !locks[map.Index(sample)] &&
        locks[map.Index(inside)],"rebound a committed outlet or retained its old sample");

    // The last usable part of the original opening may be on the
    // second row. Keep both native faces, including the dry one.
    auto tipWater=Body(map,spans,WaterKind::River);
    auto& reach=tipWater.regions.front();
    reach.course={inside,lip};
    reach.openMouths.emplace(lip,lip);
    CurveFootprints edge{{{},BankSide(tipWater.shores,1,BoundaryProfile::RightLayer)}},kept;
    std::set<Point> extent;
    for (auto p=lip; map.Contains(p) && wet[map.Index(p)]; p=p-along) {
        edge.front().body.push_back(p);
        VisitClearanceVicinity(map,p,[&](Point q){if (wet[map.Index(q)]) extent.insert(q);});
    }
    std::vector<bool> held(locks.size());
    ProjectWaterJoins(map,tipWater,wet,extent,held,&kept,edge);
    const auto outlet=reach.course.back();
    Require(outlet!=lip && extent.contains(outlet) && !map.Contains(outlet-inward) && wet[map.Index(outlet)],
        "missed the available outer face of the original mouth");
    for (auto at : edge.front().body) VisitClearanceVicinity(map,at,[&](Point q){
        Require(q!=outlet,"used a dry face as an outlet");
    },1);
    ProtectWaterEndpoints(map,tipWater,held);
    auto edited=tipWater.shores;
    auto values=DescribeWaterOwners(map,tipWater);
    const auto result=AvoidObstacles(map,edited,edge,held,&values,kept,MapEnds(edited));
    Require(result.blocked.empty() && !result.moved.empty(),"failed to attach the outer face");
    std::vector<RegionGuide> regions{{0,0,{}}};
    RejoinRegionEdits(map,regions,tipWater,tipWater.shores,edited,result);
    Require(WaterBodyConnected(map,tipWater.regions.front()) && DescribeWaterOwners(map,tipWater)[map.Index(outlet)]
        && !map.HasFilledLevels(),"lost outer face after rejoin");
}

// A transverse object reaches the rim between the last two samples.
// The old end is still wet in isolation, but would no longer be part
// of the river. The opposite bank and all interior samples are inputs.
void CheckOutletLocks()
{
    HeightField map(200,200);
    const Point edge{299,100}, other{298,99}, inside{200,200};
    Require(!map.InsideLocalSize(edge,0) && map.InsideLocalSize(inside,0),"expected cropped outlet");
    WaterPlan water;
    auto& river=water.regions.emplace_back();
    river.kind=WaterKind::River;
    river.course={edge,inside};
    river.tributaries.push_back({other,inside});
    river.openMouths.emplace(edge,edge);
    river.openMouths.emplace(inside,inside);
    const auto protectedAt=[&](bool fixed) {
        std::vector<bool> locked(map.Extent()*map.Extent());
        locked[map.Index(edge)]=fixed;
        ProtectWaterEndpoints(map,water,locked);
        Require(locked[map.Index(inside)] && locked[map.Index(other)],"released an interior or explicit endpoint");
        return bool(locked[map.Index(edge)]);
    };
    Require(protectedAt(false),"lost confirmed guide outlet");
    river.BindOutlets();
    Require(!protectedAt(false),"an exterior sample became a fixed native frame");
    Require(protectedAt(true),"dropped a fixed declaration at a cropped outlet");
    river.lakeMouths.push_back(edge);
    Require(protectedAt(false),"dropped a lake inlet at the perimeter");
    std::cout<<"PASS generated, named and fixed mouth locks before and after clipping"<<std::endl;
}

void CheckOutletTip(int side)
{
    HeightField map(200,200);
    const Point rim=std::array<Point,4>{{{100,299},{299,100},{100,101},{300,300}}}[side];
    const auto u=Direction[std::array{1,2,1,0}[side]],v=Direction[std::array{0,3,2,3}[side]];
    const auto at=[&](int x,int y){return rim+Point{x*u.x+y*v.x,x*u.y+y*v.y};};
    Spans area;
    for (int x=0; x<=20; ++x) for (int y=-24; y<=30; ++y) {
        auto p=at(x,y);
        area.push_back({p.y,p.x,p.x+1});
    }
    auto plan=Body(map,area,WaterKind::River);
    auto& body=plan.regions.front();
    const auto lip=at(15,-15),inside=at(10,25);
    body.course={lip,at(10,1),inside};
    if (side%2) std::ranges::reverse(body.course);
    auto& end=side%2 ? body.course.back() : body.course.front();
    auto owners=DescribeWaterOwners(map,plan);
    CurveFootprints footprint{{{},BankSide(plan.shores,1,BoundaryProfile::RightLayer)}},faces;
    std::set<Point> cut;
    for (int x=8; x<=20; ++x) {
        footprint.front().body.push_back(at(x,-6));
        VisitClearanceVicinity(map,footprint.front().body.back(),[&](Point p){if (owners[map.Index(p)]) cut.insert(p);});
    }
    Require(!cut.contains(lip),"fixture directly covered the endpoint");
    std::vector<bool> locks(map.Extent()*map.Extent());
    const auto keep=[&] {
        ProjectWaterJoins(map,plan,owners,cut,locks,&faces);
        Require(end==lip && faces.empty(),"released a fixed or inhabited outlet");
    };
    keep();
    body.openMouths.emplace(lip,lip);
    locks[map.Index(at(14,-12))]=true;
    keep();
    locks[map.Index(at(14,-12))]=false;
    body.tributaries.push_back({at(14,-12),inside});
    keep();
    body.tributaries.clear();
    body.lakeMouths.push_back(at(14,-12));
    keep();
    body.lakeMouths.clear();
    ProjectWaterJoins(map,plan,owners,cut,locks,&faces);
    const auto target=end;
    Require(end!=lip && !cut.contains(end) && !faces.empty() && !map.Contains(end-u)
        && body.course[1]==at(10,1),"missed the remaining opening or changed the interior");
    ProtectWaterEndpoints(map,plan,locks);
    auto shores=plan.shores;
    const auto edit=AvoidObstacles(map,shores,footprint,locks,&owners,faces,MapEnds(shores));
    Require(edit.blocked.empty() && !edit.moved.empty(),"failed to rejoin the projected outlet");
    std::vector<RegionGuide> regions{{0,0,{}}};
    RejoinRegionEdits(map,regions,plan,plan.shores,shores,edit);
    const auto actual=DescribeWaterOwners(map,plan);
    Require(WaterBodyConnected(map,plan.regions.front()) && actual[map.Index(target)]==1
        && !actual[map.Index(lip)] && actual[map.Index(inside)]==1 && !map.HasFilledLevels(),
        "mouth does not belong to the original connected course");

    // The same transverse object can cover the old end, or leave the
    // end on the main stem and strand an empty part on the far side.
    for (const auto old : {at(8,-8),at(3,-3)}) {
        auto original=Body(map,area,WaterKind::River);
        auto& river=original.regions.front();
        river.course={old,at(10,1),inside};
        if (side%2) std::ranges::reverse(river.course);
        auto& terminal=side%2 ? river.course.back() : river.course.front();
        river.openMouths.emplace(old,old);
        auto wet=DescribeWaterOwners(map,original);
        CurveFootprints retained;
        std::vector<bool> fixed(locks.size());
        ProjectWaterJoins(map,original,wet,cut,fixed,&retained);
        const auto selected=terminal;
        Require(!cut.contains(selected) && (cut.contains(old) || selected==old) &&
            !map.Contains(selected-u) && !retained.empty(),"failed to retain the connected mouth");
        ProtectWaterEndpoints(map,original,fixed);
        auto banks=original.shores;
        const auto result=AvoidObstacles(map,banks,footprint,fixed,&wet,retained,MapEnds(banks));
        Require(!result.moved.empty() && result.blocked.empty(),"the projected rim could not be connected");
        std::vector<RegionGuide> levels{{0,0,{}}};
        RejoinRegionEdits(map,levels,original,original.shores,banks,result);
        const auto joined=DescribeWaterOwners(map,original);
        Require(WaterBodyConnected(map,original.regions.front()) && joined[map.Index(selected)]==1 &&
            joined[map.Index(inside)]==1 && !joined[map.Index(lip)] && !map.HasFilledLevels(),
            "the detached part of the opening survived or the main channel was lost");
    }

    // The clearance margin spans the entire channel but the fixed
    // object itself leaves the existing mouth a way through.
    auto narrow=Body(map,area,WaterKind::River);
    auto& reach=narrow.regions.front();
    const auto start=at(1,-1);
    reach.course={start,at(10,10),inside};
    reach.openMouths.emplace(start,start);
    auto wet=DescribeWaterOwners(map,narrow);
    CurveFootprints obstacle{{{},BankSide(narrow.shores,1,BoundaryProfile::RightLayer)}},kept;
    std::set<Point> vicinity;
    for (int x=2; x<=20; ++x) {
        obstacle.front().body.push_back(at(x,0));
        VisitClearanceVicinity(map,obstacle.front().body.back(),[&](Point p){if (wet[map.Index(p)]) vicinity.insert(p);});
    }
    std::vector<bool> fixed(locks.size());
    Require(vicinity.contains(start) && vicinity.contains(at(0,0)),"margin does not split the opening");
    ProjectWaterJoins(map,narrow,wet,vicinity,fixed,&kept);
    const auto outlet=reach.course.front();
    Require(!vicinity.contains(outlet) && !map.Contains(outlet-u) && kept.empty(),
        "removed every approach to a partially open mouth");
    ProtectWaterEndpoints(map,narrow,fixed);
    auto banks=narrow.shores;
    {
        auto held=fixed;
        for (const auto& edge : banks.front().Edges()) held[map.Index(edge.high)]=true;
        auto pinned=banks;
        auto before=wet;
        const auto stop=AvoidObstacles(map,pinned,obstacle,held,&before,kept,MapEnds(pinned));
        Require(!stop.blocked.empty() && stop.moved.empty() && pinned.size()==banks.size()
            && pinned.front().Edges()==banks.front().Edges(),"consumed the fixed opposite arm");
    }
    const auto routed=AvoidObstacles(map,banks,obstacle,fixed,&wet,kept,MapEnds(banks));
    Require(routed.blocked.empty() && !routed.moved.empty(),"could not keep a narrow opening connected");
    RejoinRegionEdits(map,regions,narrow,narrow.shores,banks,routed);
    Require(WaterBodyConnected(map,narrow.regions.front()) && DescribeWaterOwners(map,narrow)[map.Index(outlet)]==1
        && !map.HasFilledLevels(),"lost the remaining aperture");
}

// Keep the river endpoint itself wet. Where exactly one dry bank
// face fits, the normal clearance must end against that water face.
void CheckEndpointFaces(bool turn,bool reverse,int gap)
{
    HeightField field(200,200);
    const auto at=[&](int x,int y) {
        if (reverse) x=-x;
        return turn ? Point{200+y,200+x} : Point{200+x,200+y};
    };
    Spans river;
    for (int x=0; x<12; ++x) for (int y=-12; y<=12; ++y) {
        const auto p=at(x,y);
        river.push_back({p.y,p.x,p.x+1});
    }
    auto plan=Body(field,river,WaterKind::River);
    const auto fixed=at(gap,0);
    plan.regions.front().course={fixed,at(5,6)};
    auto wet=DescribeWaterOwners(field,plan);
    std::vector<bool> locks(field.Extent()*field.Extent());
    ProtectWaterEndpoints(field,plan,locks);
    auto banks=plan.shores;
    CurveFootprints cells{{{at(0,0)},BankSide(banks,1,BoundaryProfile::RightLayer)}};
    const auto edit=AvoidObstacles(field,banks,cells,locks,&wet);
    Require(locks[field.Index(fixed)] && wet[field.Index(fixed)]==1,"lost river endpoint");
    if (gap<2) {
        Require(!edit.blocked.empty() && edit.moved.empty() && plan.shores.front().Edges()==banks.front().Edges()
            && wet[field.Index(at(0,0))]==1,"missing bank face silently accepted");
    } else {
        Require(edit.blocked.empty() && !edit.moved.empty() && !wet[field.Index(at(0,0))]
            && !wet[field.Index(at(1,0))],"did not retain both native faces");
        RejoinBankEdits(field,plan,banks);
        Require(WaterBodyConnected(field,plan.regions.front()) &&
            !DescribeWaterOwners(field,plan)[field.Index(at(1,0))],"disconnected endpoint");
    }
}

// A diagonal map edge leaves the mouth with only two neighbours.
// The arm must stay connected on the outer face of the approaching
// clearance even though the other neighbour has to become dry.
void CheckOpeningFaces(int side)
{
    HeightField map(200,200);
    const Point corner=std::array<Point,4>{{{299,100},{100,299},{100,101},{300,300}}}[side];
    const auto u=Direction[std::array{1,2,3,1}[side]],v=Direction[std::array{2,1,2,0}[side]];
    const auto at=[&](int x,int y){ return corner+Point{x*u.x+y*v.x,x*u.y+y*v.y}; };
    // A channel with one dry bank tucked behind a diagonal outlet.
    Spans region;
    for (int y=-2; y<=20; ++y)
        for (int x=y==-2 ? -2 : y<4 ? -3 : -6; x<=(y==0 ? 0 : -1); ++x) {
            const auto p=at(x,y);
            if (map.Contains(p)) region.push_back({p.y,p.x,p.x+1});
        }
    auto water=Body(map,region,WaterKind::River);
    auto& reach=water.regions.front();
    const auto lip=at(-1,-1),inland=at(-3,14);
    reach.course={lip,at(-2,4),inland};
    reach.openMouths.emplace(lip,lip);
    auto wet=DescribeWaterOwners(map,water);
    std::set<Point> occupied;
    CurveFootprints cells,faces;
    const RimEdge root{at(-3,-2),int(std::ranges::find(Direction,v)-Direction.begin())};
    const auto source=std::ranges::find_if(water.shores,[&](const Contour& r){
        return std::ranges::find(r.Edges(),root)!=r.Edges().end();
    });
    Require(source!=water.shores.end(),"lost the initial approach edge");
    for (int y=-2;y<=2;++y) for (int x=-3;x<=-2;++x) {
        const auto p=at(x,y);
        ContactArea(cells,{std::size_t(source-water.shores.begin()),BoundaryProfile::RightLayer,ArcAnchor::Arm,root}).push_back(p);
        VisitClearanceVicinity(map,p,[&](Point q){if (wet[map.Index(q)]) occupied.insert(q);});
    }
    std::vector<bool> locks(map.Extent()*map.Extent());
    ProjectWaterJoins(map,water,wet,occupied,locks,&faces,cells);
    const auto outlet=reach.course.front();
    Require(outlet!=lip && wet[map.Index(outlet)]==1 && !map.Contains(outlet+u),"left the original aperture");
    ProtectWaterEndpoints(map,water,locks);
    auto banks=water.shores;
    const auto result=AvoidObstacles(map,banks,cells,locks,&wet,faces,MapEnds(banks));
    Require(result.blocked.empty() && !result.moved.empty(),"the second bank took back the outlet");
    std::vector<RegionGuide> levels{{0,0,{}}};
    RejoinRegionEdits(map,levels,water,water.shores,banks,result);
    const auto final=DescribeWaterOwners(map,water);
    Require(WaterBodyConnected(map,water.regions.front()) && final[map.Index(outlet)] && final[map.Index(inland)]
        && std::ranges::none_of(cells.front().body,[&](Point p){return final[map.Index(p)]!=0;})
        && !map.HasFilledLevels(),"lost the lower contact or its connected outlet");
}

void CheckBoundaryMouth(bool turn,int gap)
{
    HeightField map(200,200);
    const auto at=[&](int x,int y) {
        const Point p{100+x,299-y};
        return turn ? Point{p.y,p.x} : p;
    };
    Spans area;
    for (int x=0; x<=20; ++x) for (int y=-24; y<=30; ++y) {
        const auto p=at(x,y);
        area.push_back({p.y,p.x,p.x+1});
    }
    auto plan=Body(map,area,WaterKind::River);
    plan.regions.front().course={at(0,0),at(4,5),at(10,15)};
    auto owners=DescribeWaterOwners(map,plan);
    auto shores=plan.shores;
    std::vector<bool> locks(map.Extent()*map.Extent());
    CurveFootprints faces;
    ProtectWaterEndpoints(map,plan,locks);
    const CurveFootprints footprint{{{at(0,gap),at(1,gap)},BankSide(shores,1,BoundaryProfile::RightLayer)}};
    const auto edit=AvoidObstacles(map,shores,footprint,locks,&owners,faces,MapEnds(shores));
    if (gap==1) {
        Require(!edit.blocked.empty() && edit.moved.empty() &&
            plan.shores.front().Edges()==shores.front().Edges(),"lost necessary face at diagonal mouth");
        return;
    }
    Require(edit.blocked.empty() && !edit.moved.empty(),"detached a diagonal mouth");
    std::vector<RegionGuide> regions{{0,0,{}}};
    RejoinRegionEdits(map,regions,plan,plan.shores,shores,edit);
    const auto actual=DescribeWaterOwners(map,plan);
    Require(WaterBodyConnected(map,plan.regions.front()) && actual[map.Index(at(0,0))]==1
        && actual[map.Index(at(1,0))]==1 && !actual[map.Index(at(0,1))] && !actual[map.Index(at(1,1))]
        && !map.HasFilledLevels(),"incorrect rim or disconnected water at diagonal mouth");
}

// The upper and lower rings share a contact, but only the incident
// rim moves. A separate depression stays intact. A newly isolated tip
// can be retired on both sides unless it carries a fixed face.
void CheckContactRings(const CliffRules& rules,bool turn,bool tip,bool locked=false)
{
    HeightField map(200,200);
    const auto at=[&](int x,int y) { return turn ? Point{y,x} : Point{x,y}; };
    const auto orient=[&](Spans rows) {
        if (!turn) return rows;
        Spans flipped;
        for (auto r : rows) for (int x=r.first; x<r.past; ++x) flipped.push_back({x,r.y,r.y+1});
        return UnionRegionSpans(std::move(flipped));
    };
    auto [basin,high]=Lake();
    if (tip) {
        basin.clear(); high.clear();
        for (int y=200; y<266; ++y) basin.push_back({y,154,276});
        for (int y=155; y<200; ++y) high.push_back({y,200,252});
        for (int y=0; y<=5; ++y) high.push_back({200+y,203+y,214-y});
        for (int y=200; y<216; ++y) high.push_back({y,235,252});
    }
    auto water=Body(map,orient(std::move(basin)),WaterKind::Lake);
    water.enforceDesignTargets=false;
    water.target=water.area;
    const auto banks=water.shores;
    PlanContacts(map,water,rules);
    std::string reason;
    auto parts=IntersectPlateau(map,water,rules,orient(UnionRegionSpans(std::move(high))),{},0,{},&reason);
    if (parts.empty()) throw std::runtime_error("contact ring input "+reason);
    const auto peak=at(208,205);
    Spans pit;
    if (!tip) {
        // This low ring in the initial high ground is dry on all sides.
        for (int y=176; y<184; ++y) pit.push_back({y,213,218});
        pit=orient(std::move(pit));
        parts.back().rims.push_back(OutlineRegionSpans(pit,false).front());
    }
    std::vector<RegionGuide> regions{{0,0,{}}};
    regions.insert(regions.end(),parts.begin(),parts.end());
    BindRegionGuides(map,water,DescribeRegionLevels(regions,map),banks);
    if (locked) {
        water.anchors.insert(peak);
    }
    const auto check=[&](bool before) {
        const auto area=RegionInterior(regions.back().rims,map.Extent());
        const auto wet=DescribeWaterOwners(map,water);
        if (tip) {
            Require(Covers(area,peak)==(before || locked) && bool(wet[map.Index(peak)])==(!before && !locked),
                "changed protected tip or abandoned unprotected fragment");
        } else for (auto row : pit) for (int x=row.first; x<row.past; ++x)
            Require(!Covers(area,{x,row.y}) && !wet[map.Index({x,row.y})],"lost independent low ring");
        Require(regions.back().rims.size()==(tip ? 1u : 2u) && water.regions.front().rims.size()==1
            && WaterBodyConnected(map,water.regions.front()) && !map.HasFilledLevels(),"orphan bank or plateau ring");
    };
    check(true);
    FixedSpace required;
    if (tip) {
        for (int x=190; x<=203; ++x) for (int y=189; y<=211; ++y) required.Occupy(at(x,y));
    } else for (int y=173; y<188; ++y) required.Occupy(at(208,y));
    Require(TransitionConflict(water,required).has_value(),"missing ring conflict");
    const auto arcs=ProjectBankContacts(map,water,regions,rules,required,{},banks);
    Require(!arcs.empty() && !TransitionConflict(water,required),"occupied bank after projection");
    check(false);
    CheckBindings(map,water,regions);
}

// Both strips are longer than the local contact. With a wall pinned,
// the other end of the straight projection is occupied by the next arm.
void CheckCorner(const HeightField& map,const WaterPlan& water,const std::vector<RegionGuide>& regions,
    const CliffRules& rules,std::span<const Contour> banks,std::size_t id,bool fixed)
{
    const auto& joint=water.junctions[id];
    const auto vertex=joint.origin+joint.shape->vertex;
    const auto port=std::ranges::find(joint.shape->sockets,BoundaryFamily::WaterCliff,&JunctionSocket::family);
    Require(port!=joint.shape->sockets.end(),"missing common socket");
    const auto dir=Direction[port->port.facing];
    const Point tangent{-dir.y,dir.x};
    std::vector<RimEdge> walls;
    FixedSpace required;
    if (fixed) {
        walls.push_back(ApproachEdge(At(port->port,joint.origin),1));
        Require(water.sharedEdges.contains(walls.front()),"missing retained wall");
        for (int i=0; i<=7; ++i) required.Occupy(vertex-Point{dir.x*i,dir.y*i});
        for (int i=-4; i<=4; ++i) required.Occupy(vertex+Point{tangent.x*i,tangent.y*i});
    } else for (int i=-15; i<=15; ++i) {
        required.Occupy(vertex+Point{i,0});
        required.Occupy(vertex+Point{0,i});
    }
    Require(TransitionConflict(water,required).has_value(),"missing corner pressure");
    auto draft=map;
    auto proposal=water;
    auto owners=regions;
    const auto arcs=ProjectBankContacts(draft,proposal,owners,rules,required,walls,banks);
    const auto& moved=proposal.junctions.at(id);
    const auto d=moved.origin-joint.origin;
    Require(!arcs.empty() && d.x && d.y && !TransitionConflict(proposal,required)
        && !draft.HasFilledLevels() && WaterBodyConnected(draft,proposal.regions.front()),
        "lost incident bank or occupied corner");
    if (fixed) Require(proposal.sharedEdges.contains(walls.front()),"lost wall beside corner");
    else Require(std::abs(d.x)+std::abs(d.y)<15,"went around a strip instead of using its corner");
    CheckBindings(draft,proposal,owners);
}

void CheckSocketPlanes(int side)
{
    const auto port=PortAtEdge({{62,61},side},false);
    const auto arm=ApproachEdge(port,2);
    const auto inward=arm.high-arm.Low();
    const auto back=arm.high+inward;
    const auto verify=[&](int high,Point cell,int level,bool conflict) {
        FixedSpace seat,combined;
        for (auto p : {arm.high,arm.Low(),back}) seat.clearance.insert(p);
        const auto before=seat.Claims();
        seat.ReservePort(port,high,0);
        combined.Add(seat);
        Require(combined.Claims()==before && combined.Top(back)<0,"socket room became exclusive or fixed the ground");
        FixedSpace deck;
        deck.overhead.Add(level,{cell});
        Require(!deck.Fits(combined)==conflict && !combined.Fits(deck)==conflict,
            "asymmetric or missing socket clearance");
        const auto offsets=FixedSpaceProjection(deck).Offsets(combined);
        Require(Covers(offsets,{})==conflict,"unshifted socket projection");
        const Point shift{3,7};
        deck.overhead={};
        deck.overhead.Add(level,{cell+shift});
        Require(Covers(FixedSpaceProjection(deck).Offsets(combined),shift)==conflict,
            "translated socket lost its clearance");
    };
    verify(4,back,4,true);
    verify(4,back,5,false);
    verify(4,arm.Low(),4,false);
    verify(4,back+inward,4,false);
    verify(0,back,4,false);

    // A later deck must not take the only exposed seam of a ramp.
    // Include both orders, a merged claim and the exact height threshold.
    {
        FixedSpace seat,merged,view,visible;
        seat.ReservePort(port,4,0);
        merged.Add(seat);
        const auto lip=Across(port).cell;
        const auto contact=lip-Point{2,2};
        view.exposed.push_back({0,{contact}});
        visible.Add(view);
        Require(!merged.AllowsApproaches(visible) && !visible.AllowsApproaches(merged) &&
            merged.OccludedSocket(visible),"deck erased a compulsory receiving socket");
        visible.exposed.front().datum=1;
        Require(merged.AllowsApproaches(visible) && visible.AllowsApproaches(merged),
            "deck rejected a lower receiving socket");
        FixedSpace flexible;
        flexible.room.upper.Add(4,{lip});
        Require(flexible.AllowsApproaches(view) && view.AllowsApproaches(flexible),
            "a possible turn was treated as a compulsory socket");
        for (auto offset : BackProbes) {
            FixedSpace ramp,locked;
            ramp.treads.emplace_back(lip-offset,0);
            locked.Add(ramp);
            Require(!merged.AllowsApproaches(locked) && !locked.AllowsApproaches(merged)
                && merged.OccludedSocket(locked),"mandatory lip shadows a lower tread");
            Require(flexible.AllowsApproaches(locked) && locked.AllowsApproaches(flexible),
                "optional turn suppressed an open tread");
            locked.treads.front().second=1;
            Require(merged.AllowsApproaches(locked) && locked.AllowsApproaches(merged),
                "three levels of rise shadowed a tread");
        }
        FixedSpace outerLane;
        outerLane.OccupyOverlay(arm.high);
        Require(!outerLane.AllowsApproaches(merged) && !merged.AllowsApproaches(outerLane),
            "an approach took the outer lane of a reserved crossing");
    }

    // The floor under a high deck must remain flat. Cover both orderings
    // and the shifted offsets used for survey, including a level wing.
    for (int kind : {0,1,2}) {
        FixedSpace support,declared,span;
        RampFrame part{};
        part.offset=arm.high-port.cell;
        part.slope=kind==1;
        part.wing=kind==2;
        support.OccupyFrame(port.cell,part);
        declared.Add(support);
        span.overhead.Add(4,{arm.high});
        const bool uneven=kind!=0;
        Require(declared.Fits(span)==!uneven && span.Fits(declared)==!uneven,
            "high bridge depends on placement order or loses its flat floor");
        const Point delta{4,-3};
        span.overhead={};
        span.overhead.Add(4,{arm.high+delta});
        Require(Covers(FixedSpaceProjection(span).Offsets(declared),delta)==uneven
            && Covers(FixedSpaceProjection(declared).Offsets(span),Point{}-delta)==uneven,
            "translated bridge disagrees with the physical floor");
    }

    // Seen on two parallel approaches beside a stepped footprint.
    // A solid frame at the outside corner of the last projected row
    // affects the preferred translation, never the hard contact set.
    FixedSpace armSpace,merged;
    armSpace.ReservePort(port,0,0,{},true,2);
    merged.Add(armSpace);
    const auto lip=ApproachEdge(port,CliffPortApproach+2+1);
    const auto corner=lip.high+inward;
    // A two-wide native return turns beside the port. Its outside
    // corner needs one more flat cell, even beside a solid road end
    // with no landing. This is a seating preference in both directions.
    for (int side : {-1,1}) {
        const auto step=side>0 ? inward : Point{}-inward;
        const auto near=(side>0 ? arm.high : arm.Low())+step+step+step;
        FixedSpace stop,remote,elevated,ordinary;
        stop.Occupy(near);
        remote.Occupy(near+step);
        elevated.OccupyOverlay(near);
        ordinary.ReservePort(port,0,0,{},false,2);
        const MapDomain domain(64,64);
        const auto turns=[&](const FixedSpace& held,const FixedSpace& site) {
            return Covers(FixedSpaceProjection(held).TurnOffsets(domain,site),{});
        };
        Require(stop.Fits(merged) && turns(stop,merged) && !stop.CrowdsApron(merged)
            && !turns(remote,merged) && !turns(elevated,merged) && !turns(stop,ordinary),
            "wrong outside turn clearance beside a road end");
    }
    for (const Point shift : {Point{},Point{3,-7}}) {
        FixedSpace solid,overlay;
        solid.Occupy(corner+shift);
        overlay.OccupyOverlay(corner+shift);
        const FixedSpaceProjection frames(solid),deck(overlay);
        Require(!Covers(frames.Offsets(merged),shift) && Covers(frames.ClearOffsets(merged,false),shift)
            && !Covers(deck.ClearOffsets(merged,false),shift),"wrong translated apron neighbourhood");
        if (shift==Point{})
            Require(solid.CrowdsApron(merged) && !overlay.CrowdsApron(merged) && solid.Fits(merged),
                "apron preference changed hard occupancy");
        FixedSpace ordinary;
        ordinary.ReservePort(port,0,0,{},false,2);
        Require(!Covers(frames.ClearOffsets(ordinary,false),shift),"flat room leaked into another socket profile");
    }
}

void CheckMovableCoast()
{
    const MapDomain map(64,64);
    Require(map.MainlandArea()==400,"unexpected mainland fixture size");
    WaterPlan water;
    water.settlement.connectivity=Connectivity::MainLand;
    water.regions.emplace_back();
    using Coast=BankNetwork::Coast;
    const auto banks=[&](int side,Coast coast) {
        return BankNetwork::Survey(map,water,[&](Point p) {
            return BoundarySurfaceCell{0,54<=p.x && p.x<54+side && 54<=p.y && p.y<54+side ? 0 : 1};
        },coast);
    };
    const auto candidate=banks(19,Coast::Movable);
    Require(candidate.land.size()==1 && RegionArea(map,candidate.land.front())==361 &&
        banks(19,Coast::Actual).land.empty() && banks(17,Coast::Movable).land.empty() &&
        banks(20,Coast::Actual).land.size()==1,"coastal fringe confused with actual mainland");
    water.settlement.connectivity=Connectivity::MainLand-1;
    Require(banks(20,Coast::Movable).land.empty(),"fringe forced a disconnected coastline to join");
}

void CheckMainlandSpans()
{
    HeightField map(128,128);
    BankNetwork banks;
    Spans water;
    for (int first:{53,98,165}) {
        auto& dry=banks.land.emplace_back();
        for (int y=111;y<145;++y) dry.push_back({y,first,first+34});
        banks.group.push_back(1);
    }
    for (int y=111;y<145;++y) {
        water.push_back({y,87,98});
        water.push_back({y,132,165});
    }
    WaterPlan plan;
    plan.regions.emplace_back().rims=OutlineRegionSpans(water,false);
    banks.CombineShortCrossings(map,plan,DescribeWaterOwners(map,plan));
    Require(banks.land.size()==2 && banks.group.size()==2 &&
        std::ranges::any_of(banks.land,[](const auto& dry) {
            return Covers(dry,{75,123}) && Covers(dry,{100,123}) &&
                !Covers(dry,{150,123}) && !Covers(dry,{180,123});
        }),"wood span omitted or assigned across an unbridgeable gap");
}

void CheckContactAtBoundary()
{
    const MapBounds bounds{60,44};
    const std::vector<RegionSpan> empty;
    for (auto step : Direction) {
        // Put the end cell just beyond a side of the physical diamond.
        // Compare the projected displacement to a direct visibility test.
        const auto [lo,hi]=bounds.AxisRange(40);
        const int edge=step.x+step.y>0 ? lo : hi;
        const auto body=step.x ? Point{edge,40} : Point{40,edge};
        FixedSpace site;
        site.Occupy(body);
        site.sockets.insert(body-step);
        site.socketPeers.insert(body-step-step);
        const auto visible=[&](Point d){return site.VisibleAt(bounds,d);};
        Require(!visible({}) && !visible(step) && visible(step+step),"bad contact boundary fixture");
        FixedOffsets free{empty,site};
        Require(free.Project(step,1,false,visible,bounds)==step+step,
            "contact projection discarded the first visible socket pair");
        Require(!free.Project(step,-1,false,visible,bounds),"contact projected through the opposite side");
        const auto q=step+step;
        const std::vector<RegionSpan> occupied{{q.y,q.x,q.x+1}};
        FixedOffsets busy{occupied,site};
        Require(busy.Project(step,1,false,visible,bounds)==q+step,
            "contact projection ignored the obstacle at the first visible station");
    }
}

void CheckStraightArm(int side)
{
    const auto port=PortAtEdge({{70,50},side},false);
    FixedSpace road,contact;
    const auto step=Direction[port.facing];
    road.Occupy(port.cell);
    road.landings.Add(0,{port.cell+step});
    road.faces.Add(4,{port.cell+step+step});
    contact.landings.Add(0,{port.cell});
    const auto shifts=FixedSpaceProjection(road).Offsets(contact);
    Require(Covers(shifts,{}) && !Covers(shifts,step) && Covers(shifts,step+step),
        "projected landing did not respect fixed bodies and shared planes");
    for (int length : {0,1,2}) {
        FixedSpace site;
        site.Occupy(port.cell);
        site.ReservePort(port,0,0,{},true,length);
        const auto arm=ApproachEdge(port,length+CliffPortApproach);
        Require(site.sockets==std::set<Point>{Across(port).cell},"straight join replaced its physical socket");
        Require(site.clearance.size()==2*length,"straight join did not declare both faces");
        for (auto p : {arm.high,arm.Low()}) {
            FixedSpace direct;
            direct.landings.Add(0,{p+step});
            const auto offsets=FixedSpaceProjection(direct).Offsets(site);
            Require(!direct.Fits(site) && Covers(offsets,{}),"end of the declared arm overlooked the landing");
            Require(!Covers(offsets,Point{}-step),"unobstructed arm required extra setback");
            direct.landings={};
            direct.landings.Add(4,{p+step});
            Require(direct.Fits(site) && !Covers(FixedSpaceProjection(direct).Offsets(site),{}),
                "lower apron blocked an overhead approach");
        }
    }
}

void CheckProjection(const CliffRules& rules,bool river)
{
    HeightField map(200,200);
    FixedSpace flat;
    const Point site{200,200};
    FixturePlanes approach;
    approach.Add(0,{site});
    DeclareRoadApproaches(flat,map,{},approach);
    Require(flat.landings.size()==1 && flat.landings.contains(site) && flat.approaches.empty(),
        "flat site gained a second reservation");
    auto [basin,high]=river ? Valley() : Lake();
    auto water=Body(map,std::move(basin),river ? WaterKind::River : WaterKind::Lake);
    water.target=water.area;
    const auto banks=water.shores;
    water.enforceDesignTargets=false;
    PlanContacts(map,water,rules);
    std::string reason;
    auto fragments=IntersectPlateau(map,water,rules,high,{},0,{},&reason);
    if (fragments.empty()) throw std::runtime_error((river?"valley ":"lake ")+reason);
    Require(!fragments.empty() && !water.junctions.empty(),"missing projection input");
    std::vector<RegionGuide> regions{{0,0,{}}};
    regions.insert(regions.end(),fragments.begin(),fragments.end());
    BindRegionGuides(map,water,DescribeRegionLevels(regions,map),banks);
    const auto wet=DescribeWaterOwners(map,water);
    if (!river) {
        int paired=0;
        for (std::size_t i=0; i<water.junctions.size(); ++i) {
            CheckCorner(map,water,regions,rules,banks,i,false);
            const auto& j=water.junctions[i];
            const auto p=j.origin+j.shape->vertex;
            const auto port=std::ranges::find(j.shape->sockets,BoundaryFamily::WaterCliff,&JunctionSocket::family);
            Require(port!=j.shape->sockets.end(),"missing common socket");
            const auto t=Direction[port->port.facing];
            if (std::ranges::any_of(water.junctions,[&](const auto& other) {
                const auto d=other.origin+other.shape->vertex-p;
                return d.x*t.y==d.y*t.x && d.x*t.x+d.y*t.y<0;
            })) {
                CheckCorner(map,water,regions,rules,banks,i,true);
                ++paired;
            }
        }
        Require(paired>0,"missing neighboring contact");
        std::cout<<"PASS transverse corners and retained bends, "<<"facing arms="<<paired<<std::endl;
    }
    for (const auto& joint : water.junctions) {
        auto draft=map;
        auto proposal=water;
        auto owners=regions;
        // Exact frames, first socket and the end of a flat approach
        // must be accounted for by both the test and the displacement.
        const auto shape=joint.Space();
        for (const auto& f : joint.shape->frames) {
            const auto p=joint.origin+f.offset;
            FixedSpace obstruction;
            obstruction.Occupy(p);
            Require(shape.body.contains(p) && !obstruction.Fits(shape)
                && !shape.Fits(obstruction),"native body overlaps another fixture");
        }
        const auto check=[&](const FixedSpace& fixed,Point at,bool conflict) {
            Require(TransitionConflict(proposal,fixed).has_value()==conflict,"inconsistent original contact");
            const auto offsets=FixedSpaceProjection(fixed).Offsets(shape);
            Require(Covers(offsets,{})==conflict,"projection disagrees with unshifted fixture");
            if (conflict) Require(TransitionConflict(proposal,fixed)==at,"wrong socket conflict");
        };
        for (const auto& socket : joint.shape->sockets) {
            const auto seam=At(socket.port,joint.origin);
            const int floor=joint.datum+socket.level;
            if (socket.family==BoundaryFamily::Shore) {
                const auto lip=ApproachEdge(seam,CliffPortApproach+1).high;
                if (proposal.junctionOwner.contains(lip)) continue;
                FixedSpace dry;
                dry.landings.Add(floor+4,{lip});
                check(dry,lip,false);
                dry.landings={};
                dry.landings.Add(floor,{lip});
                check(dry,lip,true);
            } else {
                const auto next=Across(seam).cell;
                FixedSpace ceiling;
                ceiling.overhead.Add(floor+5,{next});
                check(ceiling,next,false);
                ceiling.overhead.Add(floor+4,{next});
                check(ceiling,next,true);
            }
        }
        // The reservation crosses an upper plane only where a physical
        // frame reaches it. Moving the plane alone changes this contact.
        const auto frame=std::ranges::max_element(joint.shape->frames,{},&RampFrame::elevation);
        const auto at=joint.origin+frame->offset;
        const int top=joint.datum+frame->elevation;
        FixedSpace deck;
        deck.overhead.Add(top+4,{at});
        Require(!TransitionConflict(proposal,deck),"lower bank blocked by another plane");
        deck.overhead.Add(top,{at});
        Require(TransitionConflict(proposal,deck)==at,"missing high frame under the deck");
        const auto cleared=ProjectBankContacts(draft,proposal,owners,rules,deck,{},banks);
        Require(!cleared.empty() && !TransitionConflict(proposal,deck)
            && WaterBodyConnected(draft,proposal.regions.front()) && !draft.HasFilledLevels(),
            "deck clearance moved a frame onto the same plane or split a bank");
        CheckBindings(draft,proposal,owners);

        draft=map;
        proposal=water;
        owners=regions;
        FixedSpace seat;
        const auto edge=std::ranges::find_if(joint.seams,[](const auto& e) {
            return e.leftWater && e.leftLevel!=e.rightLevel;
        });
        Require(edge!=joint.seams.end(),"missing shared edge");
        FixturePlanes road;
        road.Add(joint.datum,{edge->edge.Low()});
        DeclareRoadApproaches(seat,map,water,road);
        Require(seat.landings.size()==1 && seat.landings.Meets(edge->edge.Low(),joint.datum),
            "projected road assigned its plane to neighbouring terrain");
        Require(TransitionConflict(proposal,seat).has_value(),"projection missed original reservation");
        const auto arcs=ProjectBankContacts(draft,proposal,owners,rules,seat,{},banks);
        Require(!TransitionConflict(proposal,seat) && !arcs.empty(),"clearance still occupied");
        // A moved vertex must not claim a dry part of the same approach
        // merely because the old shore was outside that part.
        VisitClearanceVicinity(map,edge->edge.Low(),[&](Point p) {
            if (wet[map.Index(p)] || map.Level(p)!=joint.datum || p==edge->edge.Low()) return;
            Require(!proposal.junctionOwner.contains(p),"translated vertex captured a dry approach");
        });
        Require(WaterBodyConnected(draft,proposal.regions.front()),"projection splits water");
        CheckBindings(draft,proposal,owners);

        // A transverse road makes a long strip unavailable. No new
        // vertex position or curve controls are supplied to the planner.
        FixedSpace strip;
        const auto p=joint.origin+joint.shape->vertex;
        const auto normal=Direction[joint.shape->direction];
        for (int k=-CliffPortApproach; k<=CliffPortApproach; ++k)
            VisitCrossSection(p+Point{k*normal.x,k*normal.y},normal,3,[&](Point q){strip.Occupy(q);});
        draft=map;
        proposal=water;
        owners=regions;
        Require(TransitionConflict(proposal,strip).has_value(),"strip missed contact");
        const auto moved=ProjectBankContacts(draft,proposal,owners,rules,strip,{},banks);
        Require(!moved.empty() && !TransitionConflict(proposal,strip),"strip retains an occupied arm");
        Require(proposal.junctions.size()==water.junctions.size() && WaterBodyConnected(draft,proposal.regions.front()),
            "strip changed junctions or severed the basin");
        CheckBindings(draft,proposal,owners);
    }
}

void CheckBayProjection(const CliffRules& rules,bool turn,bool reverse)
{
    HeightField map(200,200);
    const auto at=[&](int x,int y) {
        if (reverse) x=-x;
        return turn ? Point{200+y,200+x} : Point{200+x,200+y};
    };
    const auto box=[&](Spans& rows,int x0,int x1,int y0,int y1) {
        for (int y=y0; y<y1; ++y) for (int x=x0; x<x1; ++x) {
            const auto p=at(x,y);
            rows.push_back({p.y,p.x,p.x+1});
        }
    };
    Spans basin,high;
    box(basin,-18,-5,-28,0);
    box(basin,-8,58,0,56);
    box(high,0,36,-42,17);
    high=UnionRegionSpans(std::move(high));
    auto water=Body(map,std::move(basin),WaterKind::Lake);
    water.target=water.area;
    water.enforceDesignTargets=false;
    const auto banks=water.shores;
    PlanContacts(map,water,rules);
    std::string reason;
    auto fragments=IntersectPlateau(map,water,rules,high,{},0,{},&reason);
    if (fragments.empty()) throw std::runtime_error("bay input "+reason);
    std::vector<RegionGuide> regions{{0,0,{}}};
    regions.insert(regions.end(),fragments.begin(),fragments.end());
    BindRegionGuides(map,water,DescribeRegionLevels(regions,map),banks);
    Require(water.junctions.size()==2,"missing bay contacts");
    const auto& joint=*std::ranges::min_element(water.junctions,{},[&](const auto& j) {
        const auto d=j.origin+j.shape->vertex-at(0,0);
        return std::abs(d.x)+std::abs(d.y);
    });
    const auto port=std::ranges::find(joint.shape->sockets,BoundaryFamily::WaterCliff,&JunctionSocket::family);
    Require(port!=joint.shape->sockets.end(),"missing water cliff socket");
    const std::array wall{ApproachEdge(At(port->port,joint.origin),1)};
    FixedSpace required;
    const auto occupied=std::ranges::find_if(joint.seams,[](const auto& e){
        return e.leftWater && e.leftLevel!=e.rightLevel;
    });
    Require(occupied!=joint.seams.end() && water.sharedEdges.contains(wall[0]),"bay has no common face");
    required.Occupy(occupied->edge.high);
    Require(TransitionConflict(water,required).has_value(),"unobstructed bay input");
    const auto arcs=ProjectBankContacts(map,water,regions,rules,required,wall,banks);
    Require(!arcs.empty() && !TransitionConflict(water,required) && water.sharedEdges.contains(wall[0])
        && !map.HasFilledLevels(),"lost wall or bay approach");
    const auto wet=DescribeWaterOwners(map,water);
    Require(water.regions.front().rims.size()==1 && WaterBodyConnected(map,water.regions.front())
        && wet[map.Index(at(-13,-20))]==1 && wet[map.Index(at(15,24))]==1,"detached bay");
    CheckBindings(map,water,regions);
}

void CheckSharedWaterAllowance(const CliffRules& rules)
{
    HeightField map(200,200);
    auto [lake,high]=Lake();
    auto input=Body(map,std::move(lake),WaterKind::Lake);
    WaterPlan water;
    Require(PlanBody(map,water,std::move(input.regions.front()))>0,"invalid bank for allowance");
    water.openContacts=true;
    const auto joint=CombineRegionRims(water.regions.front().rims,OutlineRegionSpans(high,true),RimOperation::Intersect);
    const auto cost=RegionArea(map,RegionInterior(joint,map.Extent()));
    // Use the public basin query to straddle the last affordable unit.
    // Both proposals must retain the same two contacts with the lake.
    int lo=0,hi=water.area;
    while (hi-lo>1) {
        water.target=(lo+hi)/2;
        if (IslandRoom(map,water,0,IslandRange::Lakes).budget>=cost) lo=water.target;
        else hi=water.target;
    }
    for (auto target : {lo,hi}) {
        auto draft=water;
        draft.target=target;
        const auto room=IslandRoom(map,draft,0,IslandRange::Lakes).budget;
        Require(room==cost-int(target==hi),"lost shared water allowance boundary");
        const auto parts=PlanContacts(map,draft,rules)(high);
        Require(parts.size()==1 && !draft.sharedEdges.empty() && draft.junctions.empty()
            && draft.area==water.area-(target==lo ? cost : 0) && WaterBodyConnected(map,draft.regions.front()),
            "optional plateau spent unavailable water or lost its contact");
        Require(RegionArea(map,RegionInterior(parts.front().rims,map.Extent()))==
            RegionArea(map,high)-(water.area==draft.area ? cost : 0),"shared bank counted the wrong side");
    }
    std::cout<<"PASS common water allowance at exact cost and one unit short"<<std::endl;
}

void CheckContact(const CliffRules& rules,bool river)
{
    HeightField map(200,200);
    auto [spans,high]=river ? Valley() : Lake();
    auto input=Body(map,std::move(spans),river ? WaterKind::River : WaterKind::Lake);
    WaterPlan water;
    Require(PlanBody(map,water,std::move(input.regions.front()))>0,"invalid source for contact");
    auto plan=PlanContacts(map,water,rules);
    if (!river) {
        Spans narrow,excess;
        for (int y=140; y<200; ++y) narrow.push_back({y,177,185});
        for (int y=140; y<232; ++y) excess.push_back({y,159,229});
        // With styling enabled the long straight shore of the larger
        // footprint is still independently rejected by the shape rules.
        std::string reason;
        Require(IntersectPlateau(map,water,rules,excess,{},0,{},&reason,nullptr).empty()
            && reason=="shoreline shape","lost independent shoreline check");
        // Use the original inputs unchanged in the geometry-only pass.
        // A successful cut must bind all three arms on both sides.
        for (const auto* footprint : {&narrow,&excess}) {
            auto trial=water;
            trial.enforceDesignTargets=false;
            const auto& basin=trial.regions.front();
            const auto before=RegionArea(map,RegionInterior(basin.rims,map.Extent()));
            const auto result=PlanContacts(map,trial,rules)(*footprint);
            Require(result.size()==1 && trial.junctions.size()==2 && WaterBodyConnected(map,trial.regions.front()),
                "lost plateau, transition pair or water connection");
            const auto after=RegionArea(map,RegionInterior(trial.regions.front().rims,map.Extent()));
            Require(after<before && (footprint!=&excess || 4*(before-after)>=before),"missing original lake incursion");
            const auto first=trial.junctions.front().Space(),last=trial.junctions.back().Space();
            Require(first.Fits(last) && last.Fits(first) && first.AllowsApproaches(last) && last.AllowsApproaches(first),
                "contact overlapped frames or their socket space");
            std::vector<RegionGuide> geometry{{0,0,{}}};
            geometry.insert(geometry.end(),result.begin(),result.end());
            CheckBindings(map,trial,geometry);
            for (const auto& joint : trial.junctions)
                Require(joint.bindings.size()==3,"incomplete dry, wet and shore attachment");
            Require(!map.HasFilledLevels(),"contact painted its draft");
            std::cout<<"PASS lake contact "<<(footprint==&narrow ? "narrow" : "large")<<" area "<<before<<" -> "<<after
                <<", six live sockets, displaced mate rejected"<<std::endl;
        }
        Require(water.junctions.empty() && water.sharedEdges.empty(),"draft changed original");
        auto upper=water;
        upper.regions.front().level=4;
        Require(!PlanContacts(map,upper,rules),"same-height upper water must not cut its parent");
    }
    auto fragments=plan(high);
    std::cout<<(river ? "valley" : "lake")<<" contacts "<<water.junctions.size()<<" fragments "<<fragments.size()<<std::endl;
    Require(fragments.size()==(river ? 2u : 1u) && water.junctions.size()==4,"lost a crossing");
    std::vector<RegionGuide> regions{{0,0,{}}};
    regions.insert(regions.end(),fragments.begin(),fragments.end());
    CheckBindings(map,water,regions);
}

void CheckRepairableIntervals(const PathIntervals& plan)
{
    int spans=0,last=-1;
    for (auto p : plan.Piers()) {
        const auto cut=plan.Range(p);
        Require(plan.At(p).form==PathRun::HighBridge && p-cut.first>=BridgeSpan::PierNear &&
            cut.last-p>=BridgeSpan::PierNear && cut.last-cut.first>=BridgeSpan::MinimumPierLength,
            "an interior pier cannot replace a repair apron");
    }
    for (const auto& [station,run] : plan.Starts()) if (run.form==PathRun::HighBridge) {
        const auto cut=plan.Range(station);
        Require(cut.last-cut.first<=BridgeSpan::MaximumHighLength,"oversized internal free span");
        Require(last<0 || (cut.first-last>1 && plan.At(last+1).form==PathRun::Land),
            "missing dry relay between repairable spans");
        ++spans;
        last=cut.last;
    }
    Require(spans>=2,"a long internal crossing must split into separate elevated spans");
}

void CheckDistrictSwitches(const CliffRules& rules)
{
    for (bool explicitBasin : {false,true}) {
        TerrainPlan land{HeightField(200,200)};
        land.regions={{0,0,{}}};
        Spans basin;
        for (int y=140;y<260;++y) basin.push_back({y,140,260});
        land.water=Body(land.levels,std::move(basin),WaterKind::Lake);
        auto& lake=land.water.regions.front();
        if (explicitBasin) lake.lakeBasins=lake.rims;
        land.wet=DescribeWaterOwners(land.levels,land.water);
        PathGraph paths;
        paths.PlanHighways(land,rules,75,1,{});
        const auto routes=paths.Routes();
        Require(routes.size()==2 && routes[0].size()==3 && routes[1].size()==3 &&
            routes[0][1].section==routes[1][1].section && paths.Sections().size()==5,
            "parallel lake crossings must own one common section and two tees");
        paths.PlanJunctionSites(land.levels,rules.PathFixtures(),{});
        paths.DeclareNodes(land.levels);
        paths.PlanIntervals(land,rules,{},1);
        for (const auto& section : paths.Sections()) if (section.Id()==routes[0][1].section)
            CheckRepairableIntervals(section.Intervals());
        paths.CheckRoadSpace(land,rules,{});
        paths.PlanLinks();
        Require(!paths.HasProposals(),"shared crossing was cut twice");
    }
    for (int percent : {0,20,50,100}) {
        TerrainPlan terrain{HeightField(128,128)};
        PathGraph paths;
        if (percent) paths.PlanHighways(terrain,rules,percent,1,{});
        if (!percent) Require(paths.Sections().empty(),"disabled family left an axis");
        else {
            Require(!paths.Sections().empty(),"missing automatic highway");
            for (const auto& p : paths.Sections()) for (const auto& end : p.Ends()) {
                Require(end.IsStop()==(percent<50),"incorrect highway density transition");
                if (!end.fixed) Require(!terrain.levels.Contains(Across(end.socket).cell),"false map outlet");
            }
        }
    }
}

void CheckReservedDrop(const CliffRules& rules,int direction)
{
    HeightField map(200,200);
    const auto original=CrossMapRiver(map,direction,6);
    auto reference=original;
    PlanWaterfalls(map,reference,rules,100,2);
    Require(reference.junctions.size()==1,"missing reference fall");
    const auto& site=reference.junctions.front();
    const auto fixed=site.Space();
    FixtureLayout fixtures;
    const FixtureId owner{FixtureId::Junction,0};
    fixtures.Set(owner,fixed);
    const auto& claims=fixtures.Obstacles();
    std::size_t open=0;
    for (const auto& [port,room] : fixed.portSpace) {
        ArcAccess active;
        active.ends[0]=SocketKey{owner,port};
        for (const auto& frame : site.shape->frames)
            Require(claims.Blocks(site.origin+frame.offset,active),"a socket opened a tile frame");
        for (auto p : fixed.socketFaces) {
            Require(claims.Blocks(p),"a structural face has no owner");
            const bool mine=room.contains(p);
            Require(claims.Blocks(p,active)!=mine,"structural face belongs to another socket");
            open+=mine;
        }
    }
    Require(fixed.socketFaces.empty() || open==2,"outer lip must meet two lateral sockets");
    for (const auto& seam : site.seams) if (seam.leftLevel!=seam.rightLevel) {
        const bool wet=seam.leftWater && seam.rightWater;
        const auto channel=[&](Point p) {
            const auto& core=site.shape->channel;
            return fixed.body.contains(p) && std::ranges::find(core,p-site.origin)!=core.end();
        };
        Require(channel(seam.edge.high)==wet && channel(seam.edge.Low())==wet,
            "dry cap or wet lip changed its medium after binding");
    }
    const auto& course=original.regions.front().course;
    const auto transverse=Direction[(direction+1)%4];
    const auto center=site.origin+site.shape->frames[site.shape->frames.size()/2].offset;
    for (const bool twoAxes : {false,true}) {
        FixedSpace reserve;
        for (int t=-map.Extent(); t<=map.Extent(); ++t) {
            const auto mark=[&](Point axis) {
                const auto p=center+Point{t*axis.x,t*axis.y};
                if (map.Contains(p)) reserve.Occupy(p);
            };
            mark(transverse);
            if (twoAxes) mark(Direction[direction]);
        }
        Require(!reserve.Fits(site.Space()),"unobstructed test section");
        auto proposal=original;
        auto levels=PlanWaterfalls(map,proposal,rules,100,2,reserve);
        Require(proposal.junctions.size()==1 && levels.size()==2,"fall lost during projection");
        const auto& placed=proposal.junctions.front();
        Require(placed.shape==site.shape && reserve.Fits(placed.Space()),"reserved crossing still obstructed");
        for (const auto& seam : placed.seams) if (seam.leftWater && seam.rightWater)
            Require(!reserve.Blocks(seam.edge.high) && !reserve.Blocks(seam.edge.Low()),
                "wet frame lost its cross-medium clearance");
        Require(proposal.regions.back().course.front()==course.front() &&
            proposal.regions.front().course.back()==course.back(),"projection changed a fixed river end");
        for (const auto& body : proposal.regions)
            Require(WaterBodyConnected(map,body),"projected reach disconnected");
        CheckBindings(map,proposal,levels);
    }
}

void CheckHeldBank(const CliffRules& rules,int direction,bool above)
{
    HeightField map(200,200);
    auto water=CrossMapRiver(map,direction,8);
    const auto original=water.shores;
    water.openContacts=true;
    auto terrain=PlanWaterfalls(map,water,rules,100,2);
    BindRegionGuides(map,water,DescribeRegionLevels(terrain,map),original);
    Require(water.drops.size()==1 && water.junctions.empty(),"missing uncommitted drop");
    const auto [up,down]=water.drops.front();
    const auto lip=water.DropLine(up,down);
    const auto end=std::ranges::min_element(lip,{},[](auto e){return e.high.x+e.high.y;})->high;
    const auto d=Direction[direction];
    FixedSpace fixed;
    fixed.Occupy(end);
    const auto cross=[&](Point p) {
        auto a=p-end;
        return a.x*d.x+a.y*d.y;
    };
    // Hold both surveyed sides of a transverse crossing, leaving
    // the guide between it and the fall completely unspecified.
    std::vector<RimEdge> held;
    for (const auto& rim : water.regions[above ? up : down].rims)
        for (auto e : rim.Edges())
            if (cross(e.high)==(above ? -4 : 4) && cross(e.Low())==cross(e.high))
                held.push_back(e);
    Require(held.size()==2,"missing transverse survey");
    BindBankContacts(map,water,terrain,rules,fixed,held,original);
    Require(water.junctions.size()==1 && fixed.Fits(water.junctions.front().Space()),"lost drop or covered fixed contact");
    for (auto e : held)
        Require(std::ranges::any_of(water.shores,[&](const Contour& c) {
            return std::ranges::find(c.Edges(),e)!=c.Edges().end();
        }),"moved a retained river edge");
    for (const auto& river : water.regions) Require(WaterBodyConnected(map,river),"open drop split its reach");
    CheckBindings(map,water,terrain);
}

void CheckRiverBasinDrop(const CliffRules& rules)
{
    // An inland river can take in a lake along a bank without ending
    // in it. Such a lake is legal downstream of a complete cross cut.
    HeightField map(200,200);
    constexpr auto seed=645826899u;
    auto water=PlanWaterGuides(map,46,100,seed);
    water.openContacts=true;
    const auto terraces=PlanWaterfalls(map,water,rules,100,seed);
    Require(!water.drops.empty() && water.junctions.empty(),"lost open waterfall");
    bool sideBasin=false;
    for (auto [upper,lower] : water.drops) {
        const auto& tail=water.regions.at(lower);
        const auto& head=water.regions.at(upper);
        Require(!head.containsLake && head.lakeBasins.empty() && head.level==tail.level+4,
            "lake or elevation on the wrong reach");
        if (!tail.containsLake || !tail.lakeMouths.empty()) continue;
        sideBasin=true;
        Require(!tail.lakeBasins.empty() && WaterBodyConnected(map,head) && WaterBodyConnected(map,tail),
            "missing lateral basin or broken river");
        Require(CombineRegionRims(head.rims,tail.lakeBasins,RimOperation::Intersect).empty(),
            "fall cut through the lateral basin");
    }
    Require(sideBasin,"missing river with a lateral lake");
    auto visible=ReliefArcs(DescribeRegionLevels(terraces,map),water);
    visible.insert(visible.end(),water.shores.begin(),water.shores.end());
    const CurveArrangement faces(map,visible,water.BoundarySeams());
    if (const auto why=faces.CheckSides())
        throw std::runtime_error("open reaches disagree on incident surfaces: "+why.Describe());
}

void CheckTerraceBank()
{
    // Pre-contact directed curves from 645826899, when the high reach
    // touched a separate lake. Keep this incidence independent of later
    // changes to the course and the noise sampler. No paved tiles or
    // water grid participate in the reconstruction.
    HeightField map(200,200);
    std::ifstream input(std::filesystem::path(__FILEW__).parent_path()/"Fixtures"/"terrace-bank-645826899.txt");
    input.exceptions(std::ios::failbit|std::ios::badbit);
    WaterPlan water;
    water.openContacts=true;
    for (auto kind : {WaterKind::River,WaterKind::River,WaterKind::Lake,WaterKind::River}) {
        WaterBody body{};
        body.kind=kind;
        input>>body.level>>body.system;
        body.rims.push_back(ReadFixtureRing(input));
        water.regions.push_back(std::move(body));
    }
    water.drops.emplace_back(3,0);
    const std::vector<RegionGuide> terraces{{0,0,{}},{0,4,{ReadFixtureRing(input)}}};
    water.sharedEdges=water.SharedBanks(map,terraces);
    RebuildWaterGuides(map,water);
    Require(water.DropLine(3,0).size()==9 && water.sharedEdges.size()==7 &&
        water.sharedEdges.contains({{287,141},1}),"lost the frozen lip or the adjoining lake wall");
    const auto relief=DescribeRegionLevels(terraces,map);
    std::set<RimEdge> dry,expected;
    for (const auto& c : relief) dry.insert(c.Edges().begin(),c.Edges().end());
    for (const auto& body : water.regions) for (const auto& c : body.rims)
        for (auto e : c.Edges()) if (dry.contains(e)) expected.insert(e);
    for (auto [upper,lower] : water.drops) for (auto e : water.DropLine(upper,lower)) {
        expected.erase(e);
        expected.erase({e.Low(),e.outward^2});
    }
    Require(!expected.empty() && expected==water.sharedEdges,"missing terrace wall or included drop line");
    auto visible=ReliefArcs(relief,water);
    visible.insert(visible.end(),water.shores.begin(),water.shores.end());
    const CurveArrangement faces(map,visible,water.BoundarySeams());
    if (const auto why=faces.CheckSides())
        throw std::runtime_error("terrace and lake disagree on incident surfaces: "+why.Describe());
    for (const auto& c : visible) for (auto e : c.Edges())
        if (c.waterRegion && c.heightStep) Require(expected.erase(e)==1,"unexpected or repeated water cliff");
    Require(expected.empty(),"missing visible water cliff");
}

// The longest row in this face crosses a one-cell return. Its
// midpoint is unsuitable as an interior witness for either arm.
void CheckReturnWitness()
{
    const HeightField map(64,64);
    Spans spans;
    for (int y=55;y<74;++y) spans.push_back({y,y==64 ? 45 : 65,74});
    const auto loop=OutlineRegionSpans(spans,true);
    auto ring=loop.front().Edges();
    const Point a{65,55},b{65,74};
    std::rotate(ring.begin(),std::ranges::find(ring,a,&RimEdge::Start),ring.end());
    const auto split=std::ranges::find(ring,b,&RimEdge::Start);
    Require(ring.front().Start()==a && split!=ring.end(),"missing return terminals");
    std::vector<Contour> arms;
    arms.emplace_back(0,false,std::vector<RimEdge>(ring.begin(),split));
    arms.emplace_back(0,false,std::vector<RimEdge>(split,ring.end()));
    // The third arm establishes two real junctions.
    Point p=a;
    std::vector<RimEdge> outside;
    for (auto q : {Point{65,52},Point{77,52},Point{77,77},Point{65,77},b}) {
        const int d=q.y<p.y ? 3 : q.y>p.y ? 1 : q.x>p.x ? 0 : 2;
        while (p!=q) {
            outside.push_back({p-RimEdge{{},d}.Start(),d});
            p=outside.back().End();
        }
    }
    arms.emplace_back(0,false,std::move(outside));
    const CurveArrangement graph(map,arms);
    for (int id : {0,1})
        Require(std::ranges::any_of(graph.Witnesses(id),[](Point q) {
            return q.x==69 && q.y>=59 && q.y<70;
        }),"a return had no witness in its nine-cell interior");
}

void CheckInteriorTouch(bool shore)
{
    HeightField map(64,64);
    const auto box=[&](int start) {
        Spans cells;
        for (int y=start; y<start+10; ++y) cells.push_back({y,start,start+10});
        return Contour(0,true,OutlineRegionSpans(cells,!shore).front().Edges(),shore ? 1 : 0);
    };
    const std::array pair{box(54),box(64)};
    const CurveArrangement graph(map,pair);
    Require(graph.Ends({64,64}).empty(),"unexpected terminal at touching corners");
    // A turn around a fixed support may change which face contains it
    // without any new edge touching it. Keep the support away from
    // the centroid, which can already serve as a hole witness.
    const std::array mountFrames{RampFrame{{},1,0,0,0},RampFrame{{1,0},1,1,0,0}};
    FixedSpace support;
    const Point inside{56,58};
    support.mounted.push_back({inside,mountFrames,0,shore});
    for (const auto& frame:mountFrames) support.Occupy(inside+frame.offset);
    map.fixtures.Set({FixtureId::Bridge,0},std::move(support));
    const CurveArrangement held(map,pair);
    for (const auto& frame:mountFrames) {
        const auto at=inside+frame.offset;
        const auto has=[&](int id) {
            const auto marks=held.Witnesses(id);
            return std::ranges::find(marks,at)!=marks.end();
        };
        Require(held.Landmarks().contains(at) && has(0) && !has(1),
            "interior support lost its face or constrained an unrelated loop");
    }
    const auto bends=graph.SeparateTouches([](const auto&){return true;});
    Require(bends.size()==1,"point contact between intact bends remained");
    const auto [a,b]=bends.front().before;
    Require(graph.Half(a).curve==graph.Half(b).curve && graph.Edge(a).End()==Point{64,64},
        "diagonal edit switched owners");
    Require(graph.SeparateTouches([](const auto&){return false;}).empty(),"ignored pinned corner");
    const std::array apart{box(54),box(65)};
    Require(CurveArrangement(map,apart).SeparateTouches([](const auto&){return true;}).empty(),
        "moved two independent rims");
}

void CheckDividerClearance(const CliffRules& rules,int direction,int width)
{
    HeightField map(200,200);
    const auto original=CrossMapRiver(map,direction,width);
    auto clear=original;
    PlanWaterfalls(map,clear,rules,100,2);
    Require(clear.junctions.size()==2,"expected a divided river");
    const auto delta=Direction[direction];
    const auto along=[&](Point p) { return p.x*delta.x+p.y*delta.y; };
    const auto& a=clear.junctions.front();
    const auto& b=clear.junctions.back();
    Require(along(b.origin-a.origin)==CliffPortApproach,"free island failed to bend");
    auto aligned=b;
    aligned.origin=aligned.origin-Point{delta.x*CliffPortApproach,delta.y*CliffPortApproach};
    const auto straight=aligned.Space();
    // One occupied row just beyond the straight approach stands for a
    // crossing. The old and new mouths themselves are not prescribed.
    const auto turned=b.Space();
    const auto reserved=turned.Claims();
    const auto wall=along(std::ranges::max(reserved,{},along));
    FixedSpace reserve;
    for (auto p:reserved) if (along(p)==wall) reserve.Occupy(p);
    Require(!reserve.Fits(turned) && reserve.Fits(a.Space()) && reserve.Fits(straight),
        "reserved crossing did not distinguish the two seats");
    auto proposed=original;
    auto terrain=PlanWaterfalls(map,proposed,rules,100,2,reserve);
    Require(proposed.junctions.size()==2,"reserved crossing removed an opening");
    const auto& left=proposed.junctions.front();
    const auto& right=proposed.junctions.back();
    Require(reserve.Fits(left.Space()) && reserve.Fits(right.Space()),"turn collided with crossing");
    Require(along(right.origin-left.origin)==0,"reserved crossing did not keep the straight divider");
    for (const auto& body:proposed.regions)
        Require(WaterBodyConnected(map,body),"island disconnected the upper or lower river");
    CheckBindings(map,proposed,terrain);
}

int CheckOpenDrop(const CliffRules& rules,int direction,int width,bool nested)
{
    HeightField map(200,200);
    auto water=CrossMapRiver(map,direction,width);
    auto original=water.shores;
    water.openContacts=true;
    auto terrain=PlanWaterfalls(map,water,rules,100,nested ? 4 : 2);
    original.insert(original.end(),water.dropIslands.begin(),water.dropIslands.end());
    const auto tiers=nested ? 2U : 1U;
    Require(water.drops.size()==tiers && terrain.size()==tiers+1 && water.regions.size()==tiers+1,
        "unbound waterfall lost a reach");
    const auto raw=DescribeRegionLevels(terrain,map);
    const auto cliffs=BindRegionGuides(map,water,raw,original);
    Require(water.junctions.empty() && water.junctionOwner.empty() && std::ranges::none_of(water.FixtureLocks(map),std::identity{}),
        "waterfall reserved before road fixtures");
    std::size_t mouths=0;
    for (auto [upper,lower] : water.drops) {
        const auto edges=water.DropLine(upper,lower);
        const int gap=width-static_cast<int>(edges.size());
        Require((!gap && width<14) || (width>=10 && gap>=3 && gap<=7),"lost or unsupported river divide");
        mouths+=gap ? 2 : 1;
        for (auto edge : edges) {
            Require(edge.outward==direction && map.Level(edge.high)==map.Level(edge.Low())+4,
                "river drop has no level change");
            for (const auto* arcs : {&cliffs,static_cast<const std::vector<Contour>*>(&water.shores)})
                for (const auto& c : *arcs) for (auto e : c.Edges())
                    Require(e!=edge && e!=RimEdge{edge.Low(),edge.outward^2},"interior river edge is a bank");
        }
    }
    const auto final=BindBankContacts(map,water,terrain,rules,{}, {},original);
    Require(water.drops.empty() && !water.openContacts && water.junctions.size()==mouths
        && !std::ranges::none_of(water.FixtureLocks(map),std::identity{}) && !final.empty(),"missing late waterfall");
    for (const auto& j : water.junctions) Require(j.shape->direction==direction && j.shape->width>=4 && j.shape->width<=width+2
        && j.bindings.size()==6 && j.sources.size()==6,"unbound late waterfall socket");
    CheckBindings(map,water,terrain);
    // A translated pair must share one real cliff on the dry island.
    // Looking only at the two waterfall sprites would miss a broken
    // crest, or a bend that was lost when later contacts were bound.
    int turns=0;
    for (const auto& a:water.junctions) for (const auto& b:water.junctions) {
        const auto [x,y]=b.origin-a.origin;
        const int across=direction%2 ? y : x;
        if (a.datum!=b.datum || across<=0) continue;
        const auto id=a.bindings.at(3).contour;
        Require(id==b.bindings.at(0).contour && id<final.size(),"divider lost its inner crest");
        const auto& ridge=final[id];
        const auto flow=Direction[direction];
        const int downstream=x*flow.x+y*flow.y;
        const auto cross=std::ranges::count_if(ridge.Edges(),[&](RimEdge e) {
            return e.outward%2!=direction%2;
        });
        Require(!ridge.closed && cross==std::abs(downstream),"open divider crest has the wrong turn");
        const int span=across+b.shape->width;
        const int gap=across-a.shape->width;
        Require((span>=18 && gap>=6)==(downstream!=0),"free divider missed its turn or bent a short lip");
        if (downstream) {
            Require(std::abs(downstream)==CliffPortApproach,"unexpected shift across the island");
            ++turns;
        }
    }
    return turns;
}

void CheckDrop(const CliffRules& rules,int direction,int width,bool nested)
{
    HeightField map(200,200);
    auto water=CrossMapRiver(map,direction,width);
    const auto& course=water.regions[0].course;
    const auto seed=nested ? 4 : 2;
    auto shortRiver=water;
    shortRiver.regions[0].course.resize(10);
    Require(PlanWaterfalls(map,shortRiver,rules,100,seed).size()==1,"short reach accepted");
    Require(PlanWaterfalls(map,water,rules,0,seed).size()==1 && water.junctions.empty(),"zero density accepted");
    auto interior=water;
    interior.regions.front().course.erase(interior.regions.front().course.begin(),interior.regions.front().course.begin()+5);
    Require(PlanWaterfalls(map,interior,rules,100,seed).size()==1,"interior source accepted");
    auto crossing=water;
    crossing.regions[0].tributaries.push_back({course.front(),course.back()});
    Require(PlanWaterfalls(map,crossing,rules,100,seed).size()==1,"tributary across the cut");
    auto terraces=PlanWaterfalls(map,water,rules,100,seed);
    std::cout<<"direction "<<direction<<" width "<<width<<" tiers "<<water.junctions.size()<<std::endl;
    Require(terraces.size()==(nested ? 3u : 2u),"wrong tier count");
    for (std::size_t i=0; i+1<terraces.size(); ++i) {
        int openings=0,wet=0;
        for (const auto& joint : water.junctions) if (joint.datum==4*int(i)) {
            Require(joint.shape->direction==direction && joint.shape->width>=4,"wrong native shape");
            ++openings;
            wet+=joint.shape->width-2;
        }
        Require((openings==1 && width<14 && wet==width) ||
            (openings==2 && width>=10 && wet<=width-3 && wet>=width-7),"wrong upper/lower lip or median width");
        Require(terraces[i+1].parent==i && terraces[i+1].heightDifference==4,"incorrect nesting");
        Require(water.regions[i+1].level==4*int(i+1) && water.regions[i+1].system==1,"lost system");
    }
    CheckBindings(map,water,terraces);
    auto plan=water;
    auto high=terraces;
    bool rejected=false;
    try { ProjectBankContacts(map,plan,high,rules,water.junctions.front().Space(),{},water.shores); }
    catch (const std::runtime_error& failure) {
        rejected=std::string(failure.what())=="fixed water structure blocks contact";
    }
    Require(rejected && plan.sharedEdges==water.sharedEdges && plan.junctionOwner==water.junctionOwner,
        "fixed waterfall was treated as a provisional vertex");
}

// No route or tile selection here. A narrow spur of the same proposal
// reaches across a channel, but the opposite sliver owns no high anchor.
// A seat has to push the facing arm too when its actual low frames
// and the two bank faces span the channel. Supply only the landing
// and dry footprint. The offset of the opposite bank is not given.
void CheckFacingBank(const CliffRules& rules,bool turn,bool reverse,bool fixed)
{
    HeightField map(200,200);
    const auto at=[&](int along,int across) {
        Point p{200+along,200+(reverse ? -across : across)};
        return turn ? Point{p.y,p.x} : p;
    };
    Spans channel,core;
    const auto add=[&](Spans& area,int along,int across) {
        const auto p=at(along,across);
        area.push_back({p.y,p.x,p.x+1});
    };
    for (int x=-199; x<=199; ++x) for (int y=0; y<4; ++y) add(channel,x,y);
    for (int x=-2; x<=2; ++x) for (int y=-5; y<0; ++y) add(core,x,y);
    core=UnionRegionSpans(std::move(core));
    std::vector<Point> seat;
    for (int x=-2; x<=2; ++x) seat.push_back(at(x,1));
    auto water=Body(map,channel,WaterKind::River);
    water.target=water.area;
    water.regions.front().course={at(-120,2),at(120,2)};
    PlanContacts(map,water,rules);
    Require(water.shores.size()==2,"expected two independent arms");
    if (fixed) water.anchors.insert(at(0,4));
    const auto before=water.regions.front().rims.front().Edges();
    const auto owners=DescribeWaterOwners(map,water);
    // No frame touches the retained wall. The opposite shore needs
    // to retreat through its low side for the closer of the two seats.
    const auto outward=at(0,4)-at(0,5);
    const std::array held{RimEdge{at(0,5),int(std::ranges::find(Direction,outward)-Direction.begin())}};
    std::vector<RampFrame> frames;
    for (auto p : seat) frames.push_back({p-at(0,1),0,0,0,0});
    Require(!ClearsRetainedBanks(map,water,owners,rules,{at(0,1),frames,0},held)
        && ClearsRetainedBanks(map,water,owners,rules,{at(0,-1),frames,0},held)
        && water.regions.front().rims.front().Edges()==before && !map.HasFilledLevels(),
        "retained wall projection or non-mutating seat survey");
    std::vector<RegionGuide> regions{{0,0,{}}};
    std::vector<std::size_t> absorbed(1);
    auto banks=water.shores;
    const auto result=AddPlateau(map,water,rules,regions,absorbed,banks,core,core,0,1000,{{},{},{},seat,{},true});
    if (fixed) {
        Require(std::holds_alternative<std::string>(result) && regions.size()==1 &&
            water.regions.front().rims.front().Edges()==before,"moved fixed facing bank");
        return;
    }
    if (const auto* error=std::get_if<std::string>(&result)) throw std::runtime_error(*error);
    const auto wet=DescribeWaterOwners(map,water);
    Require(std::ranges::none_of(seat,[&](Point p){ return wet[map.Index(p)]; })
        && wet[map.Index(at(0,4))] && WaterBodyConnected(map,water.regions.front())
        && !map.HasFilledLevels(),"seat lost its bank or disconnected water");
}

// An outgoing dry arm reaches the raised bank across an open channel.
// The identical water footprint can meet either a low bank requiring
// a dry return or a raised bank that can share the proposed wall.
void CheckHeadReturn(const CliffRules& rules,int side,bool raised)
{
    HeightField map(200,200);
    const auto d=Direction[side];
    const auto at=[&](int lateral,int along) {return Point{200+lateral*d.y+along*d.x,200-lateral*d.x+along*d.y};};
    Spans channel,high,window;
    const auto add=[](Spans& rows,Point p){rows.push_back({p.y,p.x,p.x+1});};
    for (int v=-14; v<12; ++v) for (int u=-16; u<12; ++u) {
        if (u<2 && v<4) add(channel,at(u,v));
        else if (v>=4 || raised) add(high,at(u,v));
        if (std::abs(u)<4 && v>=-10 && v<=0) add(window,at(u,v));
    }
    auto water=Body(map,std::move(channel),WaterKind::River);
    const std::vector<RegionGuide> regions{{},{0,4,OutlineRegionSpans(UnionRegionSpans(std::move(high)),true)}};
    DescribeRegionLevels(regions,map);
    const auto owners=DescribeWaterOwners(map,water);
    // The opposing fixture owns the complete native wall. In some
    // orientations the only low frames are at its two outer lanes.
    const auto held=BridgeSpan::HeadWall({at(0,4),side^2});
    const auto& profile=CliffRules::Highway();
    const SupportBanks banks{map,water,owners,held};
    Require(bool(banks.HeadSpace(rules,at(0,0),d,0,profile))==raised,
        "treated an elevated neighbour as a dry return or displaced a retained wall");
    Require(banks.HeadSpace(rules,at(0,-8),d,0,profile).has_value(),"lost a free bank upstream");
    SupportSite site;
    site.approaches.push_back({at(0,-8),d,profile});
    site.IncludeApproach(std::array{at(0,-8)});
    auto plateau=UnionRegionSpans(std::move(window));
    Require(site.LocateHeads(banks,plateau,rules,0,profile),"free approach rejected");
    const auto face=site.heads.at(0);
    Require(face.high!=at(0,-8) && banks.HeadSpace(rules,face.high,d,0,profile) &&
        Covers(plateau,face.high) && !Covers(plateau,face.Low()) && !map.HasFilledLevels(),
        "growth overran the retained bank or lost the fixed wall");
}

// Supply only the initial approaches. The common bank must decide how
// far each wall has to move to leave earlier sockets available.
// Measure the gap between the two native sets directly. In
// particular a dry foot can project beyond the deck-bearing rows.
void CheckHeadSpan(const CliffRules& rules,int side,bool paved,bool wet)
{
    const Point origin{160,180};
    const auto step=Direction[side];
    const auto station=[&](Point p) {
        const auto d=p-origin;
        return d.x*step.x+d.y*step.y;
    };
    const auto at=[&](int i){return origin+Point{i*step.x,i*step.y};};
    const auto water=[&](Point p){return BoundarySurfaceCell{0,(station(p)<3)==wet ? 1 : 0};};
    const int width=ProfileFor(BoundaryFamily::Shore).ContactWidth();
    const RimEdge first{origin,side};
    const auto span=BridgeSpan::RequiredSpan(rules,first,{at(12),side^2},0,paved,water,width);
    for (int length : {span-1,span}) {
        int left=-1,right=length+1;
        FixedSpace fixed;
        for (auto face : {first,RimEdge{at(length),side^2}}) {
            const auto head=BridgeSpan::HeadAt(rules,face,0,paved,water(face.Low()).waterOwner!=0);
            Require(head.has_value(),"missing abutment on a mixed bank");
            BridgeSpan::ReserveHead(fixed,face,*head);
            for (const auto& frame : head->frames) {
                const auto q=head->origin+frame.offset;
                Require(fixed.body.contains(q),"physical head missing from reservation");
                if (face==first) left=std::max(left,station(q));
                else right=std::min(right,station(q));
            }
            for (auto e : BridgeSpan::HeadWall(face))
                Require(fixed.faces.Plane(e.high)==4 && fixed.faces.Plane(e.Low())==0,"incomplete declared wall");
        }
        Require((right-left-1>=width)==(length==span),"wrong clearance between physical abutments");
    }
}

void CheckAdjacentHeads(const CliffRules& rules,int side,bool compact,bool blocked)
{
    HeightField map(200,200);
    Spans lake;
    for (int y=178; y<=222; ++y) lake.push_back({y,178,223});
    const auto water=Body(map,std::move(lake),WaterKind::Lake);
    const auto owners=DescribeWaterOwners(map,water);
    const SupportBanks banks{map,water,owners,{}};
    SupportSite site;
    FixedSpace occupied;
    const auto center=Point{200,200};
    for (int i : {0,2,1,3}) {
        const auto step=Direction[(side+i)%4];
        const int radius=compact ? (i%2 ? 2 : 3) : 7;
        const auto at=center+Point{radius*step.x,radius*step.y};
        site.approaches.push_back({at,step,i%2 ? CliffRules::Trail() : CliffRules::Highway()});
        site.IncludeApproach(std::array{at});
        if (blocked && i==1) occupied.Occupy(at+step+step);
    }
    auto plateau=RegionInterior(site.approachRims,map.Extent());
    const auto placed=site.LocateHeads(banks,plateau,rules,0,CliffRules::Highway(),occupied);
    if (blocked) {
        Require(!placed,"forced an arm through a fixed neighbour");
        return;
    }
    Require(placed && site.heads.size()==site.approaches.size(),"lost arm on compact bank");
    FixedSpace previous;
    bool shifted=false;
    for (std::size_t i=0; i<site.heads.size(); ++i) {
        const auto& arm=site.approaches[i];
        const auto wall=site.heads[i];
        const auto body=banks.HeadSpace(rules,wall.high,arm.step,0,arm.profile);
        Require(body && previous.AllowsApproaches(*body) && Covers(plateau,wall.high) &&
            !Covers(plateau,wall.Low()),"adjacent head covers an outgoing arm");
        const auto delta=wall.high-arm.road;
        Require(delta.x*arm.step.y==delta.y*arm.step.x && delta.x*arm.step.x+delta.y*arm.step.y>=0,
            "head left its approach");
        if (i<2) Require(wall.high==arm.road,"moved an earlier free head");
        previous.Add(*body);
        shifted|=wall.high!=arm.road;
    }
    Require(shifted==compact && !map.HasFilledLevels(),"wrong movement or premature fill");
}

void CheckLowerAccess(const CliffRules& rules,int side,bool declared)
{
    HeightField map(200,200);
    const auto d=Direction[side];
    const auto at=[&](int x,int y) {return Point{200+x*d.y+y*d.x,200-x*d.x+y*d.y};};
    Spans channel,core,access;
    const auto add=[&](Spans& rows,int x,int y) {
        const auto p=at(x,y);
        rows.push_back({p.y,p.x,p.x+1});
    };
    for (int x=-199; x<=199; ++x) for (int y=0; y<16; ++y) add(channel,x,y);
    for (int x=-2; x<=2; ++x) for (int y=3; y<6; ++y) add(core,x,y);
    if (declared) for (int y=-2; y<3; ++y) add(access,0,y);
    auto water=Body(map,std::move(channel),WaterKind::River);
    water.regions.front().course={at(-120,12),at(120,12)};
    water.target=water.area;
    PlanContacts(map,water,rules);
    core=UnionRegionSpans(std::move(core));
    access=UnionRegionSpans(std::move(access));
    const auto center=at(0,4);
    const PlateauWindow window{center-Point{2,2},center+Point{3,3},{},{},{},true,access};
    std::vector<RegionGuide> regions{{}};
    std::vector<std::size_t> absorbed(1);
    auto original=water.shores;
    const auto result=AddPlateau(map,water,rules,regions,absorbed,original,core,core,0,1000,window);
    if (!declared) {
        Require(std::holds_alternative<std::string>(result) && regions.size()==1 &&
            water.shores.front().Edges()==original.front().Edges(),"crossed an undeclared bank");
        return;
    }
    if (auto error=std::get_if<std::string>(&result)) throw std::runtime_error(*error);
    const auto wet=DescribeWaterOwners(map,water);
    const auto raised=RegionInterior(regions.at(1).rims,map.Extent());
    Require(Covers(raised,center) && !Covers(raised,at(0,0)) && !wet[map.Index(at(0,0))] &&
        wet[map.Index(at(0,12))] && WaterBodyConnected(map,water.regions.front()) &&
        !map.HasFilledLevels(),"lower approach grew high ground or severed the channel");
}

void CheckInlet(int side)
{
    HeightField map(200,200);
    const auto d=Direction[side];
    const auto at=[&](int x,int y) {return Point{200+x*d.y+y*d.x,200-x*d.x+y*d.y};};
    Spans basin,landing,through;
    const auto add=[&](Spans& rows,int x,int y) {
        auto p=at(x,y);
        rows.push_back({p.y,p.x,p.x+1});
    };
    for (int x=-199; x<=199; ++x) for (int y=0; y<6; ++y) add(basin,x,y);
    for (int x=-5; x<=5; ++x) for (int y=6; y<21; ++y) add(basin,x,y);
    for (int x=-2; x<=2; ++x) add(landing,x,10);
    for (int y=0; y<6; ++y) add(through,-80,y);
    const auto water=Body(map,std::move(basin),WaterKind::River);
    const auto wet=DescribeWaterOwners(map,water);
    FixedSpace left,right;
    left.approaches.Add(0,{at(-5,10)});
    right.approaches.Add(0,{at(5,10)});
    Require(KeepsInletsConnected(map,water,wet,landing,left) &&
        KeepsInletsConnected(map,water,wet,landing,right),"blocked an open inlet");
    left.Add(right);
    Require(!KeepsInletsConnected(map,water,wet,landing,left) &&
        KeepsInletsConnected(map,water,wet,through,{}) && !map.HasFilledLevels(),
        "lost the inlet or rejected a transferable open channel");
}

// A short terrace ends on a third face. A deep one can yield to
// the same seat, provided a flat arm does not straddle its rise.
void CheckBankSweep(const CliffRules& rules,int side,bool narrow)
{
    HeightField map(200,200);
    const auto d=Direction[side];
    const auto at=[&](int x,int y) {return Point{200+x*d.y+y*d.x,200-x*d.x+y*d.y};};
    Spans channel,bank;
    for (int x=-199; x<=199; ++x) for (int y=0; y<(narrow ? 5 : 20); ++y) {
        const auto p=at(x,y);
        (y<4 ? channel : bank).push_back({p.y,p.x,p.x+1});
    }
    auto water=Body(map,std::move(channel),WaterKind::River);
    const std::vector<RegionGuide> regions{{},{0,4,OutlineRegionSpans(UnionRegionSpans(std::move(bank)),true)}};
    const auto& wall=regions[1].rims.front().Edges();
    for (auto e : water.regions.front().rims.front().Edges())
        if (std::ranges::find(wall,e)!=wall.end()) water.sharedEdges.insert(e);
    RebuildWaterGuides(map,water);
    DescribeRegionLevels(regions,map);
    const auto wet=DescribeWaterOwners(map,water);
    const auto before=water.regions.front().rims.front().Edges();
    const std::array<RampFrame,1> frames{{{Point{},0,0,0,0}}};
    const auto incident=[&](const CurveFootprints& areas,Point p,std::size_t offset,int level) {
        const auto it=std::ranges::find_if(areas,[&](const CurveFootprint& f){return std::ranges::find(f.body,p)!=f.body.end();});
        Require(it!=areas.end() && it->anchor && it->anchor->root && it->anchor->kind==ArcAnchor::Through,
            "missing directed contact");
        const auto& anchor=*it->anchor;
        const auto& rim=water.shores.at(anchor.curve-offset);
        const auto& profile=ProfileFor(rim);
        const auto side=profile.SurfaceForSide(rim,anchor.side);
        const auto other=profile.SurfaceForSide(rim,anchor.side^1);
        Require(side.level==level && !side.waterOwner && other.waterOwner==1 && other.level==0 &&
            rim.heightStep==level,"lost a dry or raised bank face");
        return *anchor.root;
    };
    auto rims=regions[1].rims;
    rims.insert(rims.end(),water.shores.begin(),water.shores.end());
    // The same clearance touches the high bank and an ordinary one.
    // Its wet cells must inherit the actual return side. An already
    // dry contact stays visible to a simultaneous opposite sweep.
    for (const auto& [y,level] : {std::pair{4,4},std::pair{-1,0}}) {
        const auto offset=regions[1].rims.size();
        CurveFootprints faces;
        const auto flat=at(1,y);
        BindSeatClearance(map,water,wet,ExposedClearance(map,std::array{at(0,y)},1,0),rims,{flat},faces);
        Require(std::ranges::none_of(faces,[&](const auto& f){return std::ranges::find(f.body,flat)!=f.body.end();}),"overrode a flat seat");
        for (auto p : {at(0,y),at(0,y==4 ? 3 : 0)}) {
            incident(faces,p,offset,level);
        }
    }
    // One declaration can reach two separated strips of the
    // same water body. A contact on each bank keeps its own arm.
    std::set<Point> both;
    for (int y : {-1,0,3,4}) both.insert(at(0,y));
    CurveFootprints split;
    BindSeatClearance(map,water,wet,both,rims,{},split);
    for (int y : {-1,0,3,4}) {
        const auto root=incident(split,at(0,y),regions[1].rims.size(),y<2 ? 0 : 4);
        Require(root.Low()==at(0,y<2 ? 0 : 3),"disconnected apron borrowed the other bank");
    }
    const FixedTerrainPiece seat{at(0,1),frames,0};
    Require(ClearsRetainedBanks(map,water,wet,rules,seat,{})==!narrow &&
        ClearsRetainedBanks(map,water,wet,rules,{at(0,-4),frames,0},{}),
        "bank sweep lost a third face or blocked a free approach");
    if (!narrow) {
        FixedSpace flat;
        flat.approaches.Add(0,{at(0,5),at(0,6)});
        Require(!ClearsRetainedBanks(map,water,wet,rules,seat,{},&flat),"split a flat landing across two levels");
    }
    Require(!map.HasFilledLevels() && before==water.regions.front().rims.front().Edges(),
        "changed a bank during contact selection");
    const auto after=DescribeWaterOwners(map,water);
    for (std::size_t i=0; i<wet.size(); ++i)
        Require(wet[i]==after[i],"changed water ownership during contact selection");
}

void CheckReturnArm(const CliffRules& rules,int side,bool fixed,bool inland=false)
{
    HeightField map(200,200);
    const auto d=Direction[side];
    const auto at=[&](int x,int y) {return Point{200+x*d.y+y*d.x,200-x*d.x+y*d.y};};
    const auto box=[&](int left,int top,int right,int bottom) {
        Spans area;
        for (int y=top; y<bottom; ++y) for (int x=left; x<right; ++x) {
            const auto p=at(x,y);
            area.push_back({p.y,p.x,p.x+1});
        }
        return UnionRegionSpans(std::move(area));
    };
    auto water=Body(map,box(-199,0,200,4),WaterKind::River);
    water.target=water.area;
    water.regions.front().course={at(-120,2),at(120,2)};
    const auto bank=inland ? box(-40,-24,40,-1) : box(-199,4,200,30);
    std::vector<RegionGuide> regions{{},{0,4,OutlineRegionSpans(bank,true)}};
    const auto& wall=regions[1].rims.front().Edges();
    for (auto e : water.regions.front().rims.front().Edges())
        if (std::ranges::find(wall,e)!=wall.end()) water.sharedEdges.insert(e);
    RebuildWaterGuides(map,water);
    PlanContacts(map,water,rules);
    DescribeRegionLevels(regions,map);
    Require(water.shores.size()==2 && map.Level(at(0,inland ? -2 : 4))==4,"missing facing cliff");
    if (fixed) water.anchors.insert(at(0,4));
    FixedSpace arms;
    const auto outward=(side+3)%4;
    arms.ReservePort(PortAtEdge({at(0,inland ? -1 : 1),outward},inland),4,0);
    const std::array foot{at(1,1)};
    if (!inland) {
        const std::array<RampFrame,1> frames{{{Point{},0,0,0,0}}};
        const FixedTerrainPiece seat{at(0,-1),frames,0};
        const auto wet=DescribeWaterOwners(map,water);
        const std::array nearWall{RimEdge{at(0,4),side^2}};
        const std::array farWall{RimEdge{at(50,4),side^2}};
        Require(ClearsRetainedBanks(map,water,wet,rules,seat,nearWall) &&
            !ClearsRetainedBanks(map,water,wet,rules,seat,nearWall,&arms) &&
            ClearsRetainedBanks(map,water,wet,rules,seat,farWall,&arms) && !map.HasFilledLevels(),
            "dry arm omitted from the fixed landing survey");
    }
    const auto core=box(-1,inland ? -1 : -3,1,2);
    const auto before=water.regions.front().rims.front().Edges();
    std::vector<std::size_t> absorbed(regions.size());
    auto banks=water.shores;
    const auto result=AddPlateau(map,water,rules,regions,absorbed,banks,core,core,0,1000,{{},{},{},foot,&arms,true});
    if (fixed) {
        Require(std::holds_alternative<std::string>(result) && regions.size()==2 &&
            water.regions.front().rims.front().Edges()==before,"changed a fixed facing cliff");
        return;
    }
    if (const auto* error=std::get_if<std::string>(&result)) throw std::runtime_error(*error);
    DescribeRegionLevels(regions,map);
    const auto wet=DescribeWaterOwners(map,water);
    for (auto [p,z] : arms.approaches.Cells())
        Require(!wet[map.Index(p)] && map.Level(p)==(inland ? z+4 : z),"wet or split landing on outgoing arm");
    Require(WaterBodyConnected(map,water.regions.front()) && map.Level(at(0,inland ? -20 : 20))==4 &&
        !map.HasFilledLevels(),"lost facing wall or channel");
}

Spans UnionBox(bool turn,int x,int y,int w,int h)
{
    if (turn) { std::swap(x,y); std::swap(w,h); }
    Spans result;
    for (int i=0; i<h; ++i) result.push_back({y+i,x,x+w});
    return result;
}

// Two crossings on the same plane have different boundary owners.
// One is a depression. The other's free lip reaches an outside lane.
void CheckWallPocket(const CliffRules& rules,bool turn,bool far,bool pinned)
{
    TerrainPlan terrain{HeightField(200,200)};
    auto& [map,regions,relief,water,wet,relays,banks]=terrain;
    const auto at=[&](int x,int y) {
        if (far) x=371-x;
        return turn ? Point{y,x} : Point{x,y};
    };
    const auto box=[&](int x,int y,int w,int h) {
        auto rows=UnionBox(false,far ? 372-x-w : x,y,w,h);
        return turn ? TransposeSpans(rows) : rows;
    };
    auto shelf=box(160,178,20,55);
    const auto lip=box(180,201,3,5);
    FitPlateau(shelf,lip,{});
    regions={{},{0,4,OutlineRegionSpans(shelf,true)},{0,4,OutlineRegionSpans(box(192,178,21,55),true)}};
    relief=DescribeRegionLevels(regions,map);
    auto waterway=box(180,178,12,55);
    const auto existing=box(180,220,1,1);
    FitPlateau(waterway,{},lip);
    FitPlateau(waterway,{},existing);
    water=Body(map,waterway,WaterKind::Lake);
    wet=DescribeWaterOwners(map,water);
    const auto plane=[&](Point p){return BoundarySurfaceCell{map.Level(p),wet[map.Index(p)]};};
    const auto p=at(182,205);
    Require(plane(p).level==4 && !plane(p).waterOwner,"missing free corner before seating");
    auto a=at(179,206),b=at(192,206);
    if (b<a) std::swap(a,b);
    const BridgeSpan span{a,b,4,true,true};
    map.fixtures.Set({FixtureId::Bridge,0},span.Declaration(rules,map,plane));
    if (pinned) {
        FixedSpace stop;
        stop.landings.Add(0,{p});
        map.fixtures.Set({FixtureId::PathNode,1},std::move(stop));
    }
    GuideAvoidance edit(map);
    edit.Project(map.fixtures.All());
    edit.Apply(terrain);
    Require(!plane(p).level && bool(plane(p).waterOwner)!=pinned,"wrong ownership of newly exposed corner");
    Require(!plane(at(180,220)).waterOwner && WaterBodyConnected(map,water.regions.front()) &&
        !map.HasFilledLevels(),"lost original pocket or water passage");
}

void CheckIndependentWalls(const CliffRules& rules,bool turn,bool reverse)
{
    TerrainPlan terrain{HeightField(200,200)};
    auto& [map,regions,relief,water,wet,relays,banks]=terrain;
    const auto at=[&](int x,int y){return turn ? Point{y,x} : Point{x,y};};
    const auto box=[&](int x,int y,int width,int height) {
        auto rows=UnionBox(false,x,y,width,height);
        return turn ? TransposeSpans(rows) : rows;
    };
    auto upper=box(160,197,55,25);
    auto opening=box(180,205,12,17);
    const auto lip=box(184,205,1,3);
    FitPlateau(upper,lip,opening);
    regions={{},{0,4,OutlineRegionSpans(box(160,158,55,26),true)},
        {1,-4,OutlineRegionSpans(box(180,166,12,11),false)},
        {0,4,OutlineRegionSpans(upper,true)}};
    relief=DescribeRegionLevels(regions,map);
    Require(map.Level(at(184,207))==4 && !map.Level(at(184,208)),"missing free lip");
    const auto pit=regions[2].rims.front().Edges();
    const auto plane=[&](Point p){return BoundarySurfaceCell{map.Level(p),0};};
    for (std::size_t i=0; i<2; ++i) {
        const int y=bool(i)==reverse ? 171 : 208;
        BridgeSpan span{at(179,y),at(192,y),4,true,true};
        map.fixtures.Set({FixtureId::Bridge,i},span.Declaration(rules,map,plane));
    }
    GuideAvoidance edit(map);
    edit.Project(map.fixtures.All());
    edit.Apply(terrain);
    Require(regions[2].rims.size()==1 && regions[2].rims.front().Edges()==pit,
        "a remote floor changed a depression");
    for (int y : {171,208}) for (int x=180; x<192; ++x) for (int k=-1; k<=1; ++k)
        Require(map.Level(at(x,y+k))==0,"upper side in a deck lane");
    Require(map.Level(at(184,206))==4 && !map.HasFilledLevels(),"lost the rest of the lip");
    auto duplicate=regions;
    duplicate.push_back(regions[1]);
    bool rejected=false;
    try { RejoinRegionEdits(map,duplicate,water,{}, {},{}); }
    catch (const std::logic_error& e) { rejected=std::string(e.what()).find("duplicate directed relief edge")!=std::string::npos; }
    Require(rejected,"a directed relief edge cannot belong to two regions");

}

// A road can descend from an inner hill onto a hollow, just as it
// can cross the opposite wall from the exterior plateau. The two
// transitions share a level but must never own the same directed edge.
void CheckNestedWalls(bool turn)
{
    const auto at=[&](int x,int y){return turn ? Point{y,x} : Point{x,y};};
    const auto box=[&](int x,int y,int width,int height,bool raised=true) {
        auto rows=UnionBox(false,x,y,width,height);
        return OutlineRegionSpans(turn ? TransposeSpans(rows) : rows,raised);
    };
    enum { Within, Extend, Trim, JoinHigh, JoinLow };
    for (auto mode : {Within,Extend,Trim,JoinHigh,JoinLow}) {
        TerrainPlan terrain{HeightField(200,200)};
        auto& map=terrain.levels;
        auto& regions=terrain.regions;
        regions={{},{0,4,box(145,145,110,110)},
            {1,-4,box(165,165,70,70,false)},{2,4,box(188,188,24,24)}};
        terrain.relief=DescribeRegionLevels(regions,map);
        // A point in every ring is a valid witness for all three.
        // Swapping their storage order must not swap their entrances.
        MapSymmetry action;
        const auto centre=at(200,200);
        for (int i=0;i<3;++i)
            action.fronts.push_back({centre,centre,i,0,2,i!=1,0,2,-1,i-1,i});
        std::vector<Contour> shuffled{regions[3].rims[0],regions[1].rims[0],regions[2].rims[0]};
        Require(action.Fronts(shuffled)==std::vector<int>({2,0,1}),"same-level front lost its enclosing wall");
        shuffled.pop_back();
        Require(action.Fronts(shuffled)==std::vector<int>({-1,0}),"missing enclosing face silently rebound");
        GuideAvoidance edit(map);
        const int edge=mode==Extend ? 216 : mode==Trim ? 207 : 212;
        edit.Passage(box(195,204,9,edge-204),4);
        edit.Passage(box(195,edge,9,228-edge),0);
        if (mode==JoinHigh) edit.Passage(box(195,160,9,40),4);
        if (mode==JoinLow) edit.Passage(box(195,225,9,38),0);
        edit.Apply(terrain);
        for (int x=195; x<204; ++x) for (int y=204; y<228; ++y)
            Require(map.Level(at(x,y))==(y<edge ? 4 : 0),"wrong wall moved for nested landing");
        Require(map.Level(at(192,202))==4 && map.Level(at(181,202))==0 &&
            map.Level(at(155,202))==4 && !map.HasFilledLevels(),"lost independent plateau or hollow");
        if (mode==JoinHigh) {
            Require(regions.size()==3 && map.Level(at(199,170))==4,"high passage did not join the lip");
        } else if (mode==JoinLow) {
            Require(regions.size()==3 && !regions[2].parent && map.Level(at(199,245))==0,
                "low passage changed the elevation of an inner hill");
        } else {
            Require(regions.size()==4 && regions[3].parent==2 &&
                RegionArea(map,MapInterior(map,regions[2].rims))==70*70,"independent hollow cut a second time");
        }
    }
}

// One basin with four unattached banks. A required support rests
// on the outer bank and its lower frames already touch the island.
// Each distinct approach may join without severing the other arms.
void CheckSupportedBanks(const CliffRules& rules)
{
    HeightField map(200,200);
    const auto at=[](int side,int u,int v) {
        const auto a=Direction[side],b=Direction[(side+1)%4];
        return Point{200+a.x*(45-u)+b.x*v,200+a.y*(45-u)+b.y*v};
    };
    const auto width=[](int side){return 7+side*2;};
    std::set<Point> islets;
    for (int side=0; side<4; ++side) for (int u=width(side); u<width(side)+10; ++u)
        for (int v=-6; v<=6; ++v) islets.insert(at(side,u,v));
    Spans pool;
    for (int y=155; y<=245; ++y) for (int x=155; x<=245; ++x)
        if (!islets.contains({x,y})) pool.push_back({y,x,x+1});
    auto water=Body(map,std::move(pool),WaterKind::Lake);
    water.target=water.area;
    PlanContacts(map,water,rules);
    std::vector<RegionGuide> regions{{}};
    std::vector<std::size_t> absorbed(1);
    auto banks=water.shores;
    for (int side=0; side<4; ++side) {
        const int gap=width(side);
        Spans core;
        std::vector<Point> foot;
        for (int v=-2; v<=2; ++v) {
            for (int u=-1; u<gap; ++u) {
                auto p=at(side,u,v);
                core.push_back({p.y,p.x,p.x+1});
            }
            foot.push_back(at(side,gap,v));
        }
        core=UnionRegionSpans(std::move(core));
        const auto before=water.regions.front().rims.size();
        const auto result=AddPlateau(map,water,rules,regions,absorbed,banks,core,core,0,1000,{{},{},{},foot,{},true});
        if (auto* issue=std::get_if<std::string>(&result)) throw std::runtime_error(*issue);
        const auto wet=DescribeWaterOwners(map,water);
        Require(before==water.regions.front().rims.size()+1 && WaterBodyConnected(map,water.regions.front()),
            "already seated landing pushed an independent channel through its supporting bank");
        for (int u=-1; u<gap+10; ++u) Require(!wet[map.Index(at(side,u,0))],"lost support under landing");
        DescribeRegionLevels(regions,map);
        Require(!map.HasFilledLevels() && map.Level(at(side,gap-1,0))==4 && !map.Level(at(side,gap,0)),
            "lost the high or low side of a seated bank");
    }
    std::cout<<"PASS four seated banks on one connected basin"<<std::endl;
}

// A long shelf touches a channel at its far end. The near socket
// has its own original face on the same bank, beyond the dry gap.
void CheckSeparatedArm(const CliffRules& rules,bool turn)
{
    HeightField map(200,200);
    const auto at=[&](int x,int y) {return turn ? Point{y,x} : Point{x,y};};
    auto water=Body(map,UnionBox(turn,1,200,399,4),WaterKind::River);
    water.target=water.area;
    water.regions.front().course={at(80,202),at(320,202)};
    PlanContacts(map,water,rules);
    auto core=UnionBox(turn,198,194,20,5);
    const auto tongue=UnionBox(turn,198,199,4,2);
    core.insert(core.end(),tongue.begin(),tongue.end());
    core=UnionRegionSpans(std::move(core));
    FixedSpace arm;
    arm.ReservePort(PortAtEdge({at(217,198),turn ? 2 : 1},turn),4,0);
    std::vector<RegionGuide> regions{{}};
    std::vector<std::size_t> absorbed(1);
    auto banks=water.shores;
    const auto result=AddPlateau(map,water,rules,regions,absorbed,banks,core,core,0,1000,{{},{},{},{},&arm,true});
    if (const auto* cause=std::get_if<std::string>(&result)) throw std::runtime_error(*cause);
    const auto wet=DescribeWaterOwners(map,water);
    for (auto [p,z] : arm.approaches.Cells()) Require(!wet[map.Index(p)],"separated socket submerged");
    Require(WaterBodyConnected(map,water.regions.front()) && wet[map.Index(at(217,204))] &&
        !map.HasFilledLevels(),"separated arm lost channel");
}

// A required strip spans an open channel. No bank or return shape
// is specified. Reverse the dry attachments and the input arc order.
bool CheckThroughSupport(const CliffRules& rules,bool turn,int bias,bool fixed,bool swap,bool landings=false)
{
    HeightField map(200,200);
    const auto at=[&](int x,int y) {return turn ? Point{y,x} : Point{x,y};};
    auto water=Body(map,UnionBox(turn,1,200,399,4),WaterKind::River);
    water.target=water.area;
    water.regions.front().course={at(80,202),at(320,202)};
    PlanContacts(map,water,rules);
    if (swap) std::ranges::reverse(water.shores);
    if (fixed) water.anchors.insert(at(200,202));
    const auto before=water.regions.front().rims.front().Edges();
    const int nearBank=bias<0 ? 5 : 2,farBank=bias>0 ? 5 : 2;
    const auto core=UnionBox(turn,198,200-nearBank,5,nearBank+4+farBank);
    std::vector<RegionGuide> regions{{}};
    std::vector<std::size_t> absorbed(1);
    auto banks=water.shores;
    std::vector<Point> seat;
    if (landings) for (int x=198; x<=202; ++x) for (int offset : {1,2}) {
        seat.push_back(at(x,200-nearBank-offset));
        seat.push_back(at(x,203+farBank+offset));
    }
    const auto result=AddPlateau(map,water,rules,regions,absorbed,banks,core,core,0,1000,{{},{},{},seat});
    if (fixed) {
        Require(std::holds_alternative<std::string>(result) && regions.size()==1
            && water.regions.front().rims.front().Edges()==before,"through support moved a fixed bank");
        return false;
    }
    if (const auto* cause=std::get_if<std::string>(&result)) throw std::runtime_error(*cause);
    const auto wet=DescribeWaterOwners(map,water);
    DescribeRegionLevels(regions,map);
    for (auto row : core) for (int x=row.first; x<row.past; ++x)
        Require(map.Level({x,row.y})==4 && !wet[map.Index({x,row.y})],"lost a required face in a through support");
    for (auto p : seat) Require(!map.Level(p) && !wet[map.Index(p)],"dry landing lost beyond the old bank");
    bool low=false,high=false;
    int width=0;
    for (int y=170; y<=230; ++y) if (wet[map.Index(at(200,y))]) {
        ++width;
        low|=y<200;
        high|=y>=204;
    }
    Require(low!=high && (!bias || low==(bias>0)) && WaterBodyConnected(map,water.regions.front()) &&
        !map.HasFilledLevels(),"channel did not stay connected around the shorter attachment");
    Require(width==4,"swept channel lost its original section");
    return low;
}

// A second edit can bind contacts before the source indices are compacted.
// Its active contours and child levels must already match the final owners.
void CheckUnionOwners(const CliffRules& rules,bool turn)
{
    HeightField map(200,200);
    const auto middle=UnionBox(turn,194,198,12,5);
    std::vector<RegionGuide> regions{{},
        {0,4,OutlineRegionSpans(UnionBox(turn,160,176,34,48),true)},
        {0,4,OutlineRegionSpans(UnionBox(turn,206,176,34,48),true)},
        {2,4,OutlineRegionSpans(UnionBox(turn,219,190,11,16),true),1,2}};
    auto banks=DescribeRegionLevels(regions,map);
    WaterPlan water;
    std::vector<std::size_t> absorbed(regions.size());
    const int cost=RegionArea(map,middle);
    const auto join=[&](int budget) {return AddPlateau(map,water,rules,regions,absorbed,banks,middle,middle,0,budget);};
    Require(std::holds_alternative<std::string>(join(cost-1)) && !absorbed[2] && !regions[2].rims.empty(),
        "early source retirement");
    const auto result=join(cost);
    Require(std::holds_alternative<RaisedPlateau>(result) && absorbed[2]==1 && regions[1].sourceCount==3,
        "missing union ancestry");
    const auto before=DescribeRegionLevels(regions,map);
    const auto child=turn ? Point{198,223} : Point{223,198};
    Require(before.size()==2 && map.Level(child)==8 && map.Level({200,200})==4 && !map.HasFilledLevels(),
        "duplicate retired contour in draft");
    const auto ids=CompactRegions(regions,absorbed);
    const auto after=DescribeRegionLevels(regions,map);
    Require(ids[2]==ids[1] && regions.at(ids[3]).parent==ids[1] && regions.at(ids[3]).source==ids[1]
        && std::ranges::equal(before,after,[](const auto& a,const auto& b) {
            return a.low==b.low && a.Edges()==b.Edges();
        }) && map.Level(child)==8,"compaction changed a live contour or source");
}

void CheckNestedUnion(const CliffRules& rules,bool turn,bool enough)
{
    HeightField map(200,200);
    const auto outer=UnionBox(turn,166,166,68,68),pit=UnionBox(turn,183,191,33,17);
    auto core=UnionBox(turn,196,189,3,21);
    std::vector<RegionGuide> regions{{},{0,4,OutlineRegionSpans(outer,true)},{1,-4,OutlineRegionSpans(pit,false)}};
    auto banks=DescribeRegionLevels(regions,map);
    std::vector<std::size_t> absorbed(regions.size());
    WaterPlan water;
    const auto original=regions[2].rims.front().Edges();
    const int area=3*17;
    const auto result=AddPlateau(map,water,rules,regions,absorbed,banks,core,core,0,area-!enough);
    if (!enough) {
        Require(std::holds_alternative<std::string>(result) && regions[2].rims.front().Edges()==original
            && regions[1].sourceCount==1,"refused merge changed nested region");
        return;
    }
    if (const auto* failure=std::get_if<std::string>(&result)) throw std::runtime_error(*failure);
    CompactRegions(regions,absorbed);
    DescribeRegionLevels(regions,map);
    Require(regions.size()==3 && regions[2].rims.size()==2 &&
        RegionArea(map,std::get<RaisedPlateau>(result).added)==area && !map.HasFilledLevels(),
        "lost nested return or miscounted merge");
    for (const auto& row : outer) for (int x=row.first; x<row.past; ++x) {
        const Point p{x,row.y};
        Require(map.Level(p)==(Covers(pit,p) && !Covers(core,p) ? 0 : 4),"incorrect nested union level");
    }
}

void CheckAnchoredCut(const CliffRules& rules,bool transpose,bool locked)
{
    HeightField map(200,200);
    const auto point=[&](int x,int y) { return transpose ? Point{y,x} : Point{x,y}; };
    const auto rectangle=[&](Spans& area,int x,int y,int w,int h) {
        auto a=point(x,y),b=point(x+w,y+h);
        for (int v=a.y; v<b.y; ++v) area.push_back({v,a.x,b.x});
    };
    Spans channel,proposal,anchor;
    rectangle(channel,195,130,12,140);
    rectangle(proposal,166,180,28,24);
    rectangle(proposal,194,191,14,4);
    rectangle(anchor,191,191,4,4);
    auto water=Body(map,channel,WaterKind::River);
    water.target=water.area;
    auto& course=water.regions.front().course;
    for (int y=132; y<=268; y+=4) course.push_back(point(201,y));
    PlanContacts(map,water,rules);
    if (locked) water.anchors.insert(point(195,192));
    std::vector<RegionGuide> regions{{0,0,{}}};
    std::vector<std::size_t> absorbed(1);
    auto original=water.shores;
    const auto count=water.area;
    auto result=AddPlateau(map,water,rules,regions,absorbed,original,
        UnionRegionSpans(proposal),anchor,0,1000);
    auto remaining=RegionInterior(water.regions.front().rims,map.Extent());
    const auto subset=[](const Spans& a,const Spans& b) {
        for (auto row : a) for (int x=row.first; x<row.past; ++x)
            if (!Covers(b,{x,row.y})) return false;
        return true;
    };
    if (locked) {
        Require(std::holds_alternative<std::string>(result) && count==water.area &&
            regions.size()==1 && water.junctions.empty() && water.sharedEdges.empty()
            && subset(channel,remaining) && subset(remaining,channel),
            "locked shore or rejected contact mutated");
        return;
    }
    Require(std::holds_alternative<RaisedPlateau>(result),"lost anchored plateau");
    const auto& added=std::get<RaisedPlateau>(result).added;
    Require(subset(anchor,added) && !Covers(added,point(207,192))
        && !RegionSpansMeet(remaining,added) && !Covers(remaining,point(195,192))
        && water.area==RegionArea(map,remaining) && count>water.area
        && std::ranges::all_of(water.regions.front().course,[&](Point p){ return Covers(remaining,p); }),
        "lost anchor, unrelated island, or changed water course");
}

// A wall can fit on its axis while a side lane occupies the dry
// return of the original shoreline. Such a ring is not an island.
void CheckIslandFaces(const CliffRules& rules,bool turn,bool reverse)
{
    HeightField map(200,200);
    const auto at=[&](int u,int v) {
        if (reverse) v=-v;
        return Point{200+(turn ? v : u),200+(turn ? u : v)};
    };
    const auto cells=[&](int size,int offset) {
        Spans rows;
        for (int v=-size; v<=size; ++v) for (int u=-size; u<=size; ++u) {
            if (u>0 && v==size && size>5) continue;
            const auto p=at(u,v+offset);
            rows.push_back({p.y,p.x,p.x+1});
        }
        return UnionRegionSpans(std::move(rows));
    };
    auto water=Body(map,cells(12,0),WaterKind::Lake);
    auto space=IslandRoom(map,water,0,IslandRange::LakesAndSea);
    space.KeepBankFaces(map,water.regions.front());
    Require(space.Contains(at(0,11)) && !space.Contains(at(1,11))
        && space.Contains(at(1,10)),"wrong exposed bank face");
    std::vector<RegionGuide> regions{{0,0,{}}};
    auto banks=water.shores;
    const auto count=banks.size();
    const auto area=water.area;
    auto close=cells(5,6);
    Require(AddIsland(map,water,rules,regions,banks,0,close,close,1000,1000)
        && banks.size()==count && water.area==area && water.islands.empty() && regions.size()==1,
        "opposing dry faces accepted");
    auto clear=cells(5,5);
    Require(!AddIsland(map,water,rules,regions,banks,0,clear,clear,1000,1000)
        && water.islands.size()==1 && WaterBodyConnected(map,water.regions.front()),
        "separate island lost its water face");
}

// A basin-only survey must still report the original mouth. A
// connected-water survey can separately use the adjoining river.
void CheckChannelIsland(const CliffRules& rules,bool turn,bool high)
{
    HeightField map(200,200);
    const auto p=[&](int x,int y){return turn ? Point{y,x} : Point{x,y};};
    const auto box=[&](int x,int y,int width,int height) {
        const auto a=p(x,y),b=p(x+width,y+height);
        Spans rows;
        for (int row=a.y; row<b.y; ++row) rows.push_back({row,a.x,b.x});
        return rows;
    };
    auto water=Body(map,box(184,120,32,160),WaterKind::River);
    water.regions.front().course={p(200,120),p(200,200),p(200,279)};
    water.target=water.area;
    const auto room=IslandRoom(map,water,0,IslandRange::ConnectedWater);
    Require(room.Contains(p(200,200)) && !room.Contains(p(200,120)) && !room.Contains(p(200,279)),
        "course samples locked as endpoints or lost a real river mouth");
    std::vector<RegionGuide> regions{{0,0,{}}};
    auto banks=water.shores;
    const auto cut=box(184,195,32,10);
    Require(AddIsland(map,water,rules,regions,banks,0,cut,high ? cut : Spans{},1000,1000)
        && water.area==water.target && water.islands.empty() && regions.size()==1,
        "detached island closed the channel or leaked a rejected footprint");
    const auto core=box(195,195,10,10);
    if (high) {
        std::vector<std::size_t> absorbed(1);
        const auto raised=AddPlateau(map,water,rules,regions,absorbed,banks,core,core,0,1000);
        if (const auto* error=std::get_if<std::string>(&raised)) throw std::runtime_error(*error);
    } else if (const char* error=AddIsland(map,water,rules,regions,banks,0,core,{},1000,1000))
        throw std::runtime_error(error);
    const auto remaining=RegionInterior(water.regions.front().rims,map.Extent());
    Require(WaterBodyConnected(map,water.regions.front()) && water.islands.size()==1 &&
        water.area+RegionArea(map,core)==water.target && RegionSpansMeet(remaining,core) &&
        std::ranges::all_of(core,[&](RegionSpan row) {
            for (int x=row.first; x<row.past; ++x) if (Covers(remaining,{x,row.y})) return false;
            return true;
        }) &&
        Covers(remaining,p(190,200)) && Covers(remaining,p(210,200)) && regions.size()==1+int(high) &&
        !map.HasFilledLevels(),"lost passage, footprint or tier beside a channel island");
}

void CheckReceivingLake(const CliffRules& rules,bool high)
{
    HeightField map(200,200);
    Spans lake,inlet,core;
    for (int y=180; y<220; ++y) lake.push_back({y,180,220});
    for (int y=130; y<180; ++y) inlet.push_back({y,195,205});
    for (int y=195; y<205; ++y) core.push_back({y,195,205});
    auto whole=inlet;
    whole.insert(whole.end(),lake.begin(),lake.end());
    auto plan=Body(map,whole,WaterKind::River);
    plan.target=plan.area;
    auto& river=plan.regions.front();
    const Point source{200,130},sample{200,200};
    river.course={source,{200,175},sample};
    river.lakeBasins=OutlineRegionSpans(lake,false);
    river.containsLake=true;
    river.lakeMouths={sample};
    std::vector<bool> locks(map.Extent()*map.Extent());
    ProtectWaterEndpoints(map,plan,locks);
    Require(locks[map.Index(source)] && !locks[map.Index(sample)] &&
        IslandRoom(map,plan,0,IslandRange::ConnectedWater).Contains(sample),
        "receiving lake treated as a fixed point");
    auto blocked=river;
    auto separated=whole;
    FitPlateau(separated,{},{{167,195,205}});
    blocked.rims=OutlineRegionSpans(separated,false);
    Require(!WaterBodyConnected(map,blocked),"lost the reach to the lake");
    blocked.rims=OutlineRegionSpans(inlet,false);
    Require(!WaterBodyConnected(map,blocked),"substituted the river for its receiving lake");
    auto banks=plan.shores;
    std::vector<RegionGuide> regions{{0,0,{}}};
    if (const char* error=AddIsland(map,plan,rules,regions,banks,0,core,high ? core : Spans{},1000,1000))
        throw std::runtime_error(error);
    const auto& after=plan.regions.front();
    const auto inside=RegionInterior(after.rims,map.Extent());
    Require(!Covers(inside,sample) && Covers(inside,source) && WaterBodyConnected(map,after)
        && plan.islands.size()==1 && !map.HasFilledLevels(),"lost the lake around an island");
}

void CheckWaterSupport(const CliffRules& rules)
{
    HeightField map(200,200);
    Spans sea,channel,island;
    for (int y=188; y<212; ++y) sea.push_back({y,188,212});
    for (int y=212; y<227; ++y) channel.push_back({y,196,204});
    for (int y=195; y<205; ++y) island.push_back({y,195,205});
    auto region=sea;
    region.insert(region.end(),channel.begin(),channel.end());
    auto water=Body(map,region,WaterKind::Coast);
    water.target=water.area;
    auto& body=water.regions.front();
    body.seaBasins=OutlineRegionSpans(sea,false);
    body.course={{200,225},{200,218},{200,211}};
    const auto room=IslandRoom(map,water,0,IslandRange::LakesAndSea);
    Require(room.Contains({198,199}) && !room.Contains({198,218})
        && IslandRoom(map,water,0,IslandRange::Lakes).room.empty(),
        "lost sea extent or authorized river island");
    auto cut=body;
    auto split=region;
    std::erase_if(split,[](auto row){ return row.y==217; });
    cut.rims=OutlineRegionSpans(split,false);
    Require(WaterBodyConnected(map,body) && !WaterBodyConnected(map,cut),"unnoticed river cut");
    auto lost=body;
    lost.tributaries={{{200,218},{205,218}}};
    Require(!WaterBodyConnected(map,lost),"lost tributary mouth");
    std::vector<RegionGuide> regions{{0,0,{}}};
    std::vector<std::size_t> absorbed(1);
    auto banks=water.shores;
    Spans detached{{218,198,202},{219,198,202}};
    auto denied=AddPlateau(map,water,rules,regions,absorbed,banks,detached,detached,0,1000);
    Require(std::holds_alternative<std::string>(denied) && water.islands.empty()
        && water.area==water.target && regions.size()==1,"detached river support admitted");
    Require(room.budget<RegionArea(map,island),"fixture must exceed the old water allocation");
    const auto raised=AddPlateau(map,water,rules,regions,absorbed,banks,island,island,0,1000);
    if (const auto* error=std::get_if<std::string>(&raised)) throw std::runtime_error(*error);
    Require(water.islands.size()==1 && regions.size()==2 && WaterBodyConnected(map,water.regions.front())
        && water.target-water.area==RegionArea(map,island),"wrong sea support or lost water");
}

// A single outer high ring may contain an existing lake. An excluded
// cell in the proposal must never be reclaimed along with a dry return.
void CheckInnerBank(const CliffRules& rules,bool excluded)
{
    HeightField map(200,200);
    Spans lake,proposal,anchors;
    for (int y=192; y<208; ++y) lake.push_back({y,192,208});
    for (int y=180; y<220; ++y) {
        if (excluded && y==187) {
            proposal.push_back({y,180,187});
            proposal.push_back({y,188,220});
        } else proposal.push_back({y,180,220});
    }
    for (int y=206; y<209; ++y) anchors.push_back({y,186,214});
    auto water=Body(map,lake,WaterKind::Lake);
    water.target=water.area;
    PlanContacts(map,water,rules);
    auto original=water.shores;
    std::vector<RegionGuide> regions{{0,0,{}}};
    std::vector<std::size_t> absorbed(1);
    const auto result=AddPlateau(map,water,rules,regions,absorbed,original,proposal,anchors,0,2000);
    if (excluded) {
        Require(std::holds_alternative<std::string>(result) && water.area==water.target
            && regions.size()==1,"restored an excluded hole");
        return;
    }
    Require(std::holds_alternative<RaisedPlateau>(result) && regions.size()==2 &&
        regions.back().rims.size()==2 && WaterBodyConnected(map,water.regions.front()),
        "lost inner lake or returned disconnected outer regions");
    const auto wet=RegionInterior(water.regions.front().rims,map.Extent());
    const auto high=RegionInterior(regions.back().rims,map.Extent());
    Require(Covers(wet,{200,200}) && !RegionSpansMeet(wet,high) && Covers(high,{200,206})
        && water.area==RegionArea(map,wet),"filled lake or lost landing");
}

PathGraph CrossedRoads(const HeightField& map,const CliffRules& rules,Point center)
{
    std::vector<PathDemand> roads;
    for (int axis : {0,1}) {
        DistrictLink line{axis,2,0,center};
        line.straight=true;
        auto road=CliffRules::Highway();
        road.fit=GuideFit::Follow;
        for (int end : {0,1}) {
            const int face=axis+2*end;
            const auto tip=PathEnd::ToBoundary(map,center,face,road.lanes);
            line.ends[end]={tip.terminal,face,CliffPort::Center};
        }
        roads.push_back({line,road});
    }
    return PathGraph::Plan(map,roads,rules.PathFixtures());
}

void CheckDirectedOutlets()
{
    // A physical one-cell mouth on a non-square map. Compare every
    // neighbour of an inner cell against the actual step across its
    // directed seam. A blank frame cannot lend a neighbouring exit.
    const MapDomain domain(12,17);
    const auto bounds=domain.Bounds();
    CliffShape shape{};
    shape.portWidth=1;
    shape.frames.push_back({{},0,0,0,0});
    std::array<int,8> reached{};
    for (int y=0;y<domain.Extent();++y) {
        const auto [first,last]=domain.AxisRange(y);
        for (int x=first;x<=last;++x) for (int facing=0;facing<8;++facing) {
            const Point cell{x,y};
            const CliffPort port{cell,facing,CliffPort::Center};
            const bool outside=!domain.Contains(cell+GridStep(facing));
            Require(shape.DirectExit(bounds,cell,port)==outside,"directed map step");
            Require(!shape.DirectExit(bounds,cell+Direction[0],port),"missing exit frame");
            if (bounds.PerimeterCell(cell)) continue;
            bool accepted=false;
            try {
                const auto recovered=PathEnd::AtBoundary(domain,port,shape,cell);
                accepted=true;
                if (outside) Require(recovered.terminal==cell && recovered.socket==port,"wrong physical terminal");
            } catch (const std::runtime_error&) {
                if (outside) throw;
            }
            Require(accepted==outside,"unconnected interior port accepted");
            if (outside) ++reached[facing];
        }
    }
    for (int d=0;d<8;++d) Require(bool(reached[d])==(d>=4),"directional exit coverage");
    std::cout<<"PASS four diagonal exits between exposed rows and interior controls"<<std::endl;
}

void CheckCrossingIntervals(const CliffRules& rules)
{
    const Point center{200,200};
    // A bridge selected after the main road batch must declare the same
    // movable contacts, even before it acquires a trail to either bank.
    for (bool turn : {false,true}) {
        const MapDomain map(200,200);
        const Point step=turn ? Point{0,1} : Point{1,0};
        PathBridge bridge{};
        bridge.span={center,center+Point{15*step.x,15*step.y},0};
        bridge.optional=true;
        bridge.waters={4,7};
        const auto plane=[](Point){return BoundarySurfaceCell{0,0};};
        const auto space=bridge.Declaration(rules,map,plane);
        Require(space.crossings.size()==3*bridge.waters.size(),"missing bridge lane declaration");
        // The last deck lane casts a view limit two cells away. Check
        // planning against the actual ceiling without reserving the cell.
        const auto ray=bridge.span.At(bridge.span.DeckPast()-1,1)+Point{2,2};
        SocketRoom below,touching;
        below.upper.Add(3,{ray});
        touching.upper.Add(4,{ray});
        PathBridges plan;
        plan.spans.push_back(bridge);
        std::vector<std::uint8_t> overhead;
        std::vector<FrameCeiling> limits;
        StageGroundBridges(plan,map,overhead,limits,{});
        Require(limits[map.Index(ray)].visible==4 && !bridge.span.CrowdsApproachView(map,below)
            && bridge.span.CrowdsApproachView(map,touching),"bridge view differs between survey and lock");
        for (int owner : bridge.waters) for (int lane=-1; lane<=1; ++lane) {
            const auto& span=bridge.span;
            Require(std::ranges::count_if(space.crossings,[&](const CurveCrossing& crossing) {
                return crossing.owner==std::size_t(owner) && crossing.side==BoundaryProfile::LeftLayer
                    && crossing.first==span.At(span.DeckFirst(),lane) && crossing.last==span.At(span.DeckPast()-1,lane);
            })==1,"bridge contact lost its water owner or deck interval");
        }
    }
    // Only the initial lake and the path endpoints are supplied.
    for (int reach : {3,21}) for (bool turn : {false,true}) {
        TerrainPlan land{HeightField(200,200)};
        auto& map=land.levels;
        land.regions={{0,0,{}}};
        land.water=Body(map,UnionBox(turn,200-reach,183,2*reach+1,35),WaterKind::Lake);
        land.wet=DescribeWaterOwners(map,land.water);
        auto graph=CrossedRoads(map,rules,center);
        graph.PlanJunctionSites(map,rules.PathFixtures(),{});
        graph.PlanIntervals(land,rules,{},42);
        graph.CheckRoadSpace(land,rules,{});
        Require(graph.Sections().size()==2 && graph.FixedNodes().empty() && map.fixtures.Items().empty()
            && land.regions.size()==1 && land.water.islands.empty() && !map.HasFilledLevels(),
            "a bridge or support was built before the crossing decision");
        for (const auto& line : graph.Sections()) {
            const auto& plan=line.Intervals();
            const int station=int(std::ranges::find(line.Guide(),center)-line.Guide().begin());
            const auto range=plan.Range(station);
            Require(plan.At(station)==PathRun{PathRun::Land,reach==3 ? 0 : 4},
                "two bridge runs cross without a common road");
            if (reach>3) Require(range.first>0 && range.last+1<plan.Size() &&
                plan.At(range.first-1).form==PathRun::HighBridge && plan.At(range.last+1).form==PathRun::HighBridge,
                "common land was not cut from the upper runs");
        }
        graph.DeclareSites(map);
        const auto& held=map.fixtures.All();
        Require(map.fixtures.Items().size()==1 && held.body.contains(center) && held.overhead.empty()
            && held.walls.empty() && held.mounted.empty(),"surveyed crossing took a physical seat too early");
    }
}

void CheckLongGuides()
{
    std::vector<MapGenMacroTerrain::Point> straight;
    for (int i=0;i<=2*MapGenMacroTerrain::MaximumSimpleReach;++i) straight.emplace_back(i,0);
    const auto witnesses=MapGenMacroTerrain::Scan(straight,false,0,false,false,MapGenMacroTerrain::ReachStarts::All);
    Require(MapGenMacroTerrain::Scan(straight,false).size()==1 && witnesses.size()==MapGenMacroTerrain::MaximumSimpleReach,
        "overlapping fit starts were hidden or a report counted the same run twice");
    for (std::size_t i=0;i<witnesses.size();++i)
        Require(witnesses[i].first==i,"a hidden station was skipped");
    // Frozen raw cliff and unsplit trail from 1332753218. Both have
    // local direction changes but very little lateral displacement.
    std::vector<MapGenMacroTerrain::Point> cliff{{0,0}},trail{{0,0}};
    for (char d : std::string_view("11111111111111211122211100111111111111122221111111111112222111111110000111111111111111111111111222211111111111112222111")) {
        const auto [x,y]=cliff.back();
        cliff.emplace_back(x+(d=='0')-(d=='2'),y+(d=='1'));
    }
    for (char d : std::string_view("00111110000011111100000011111000000111111000001111100000111110000001111")) {
        const auto [x,y]=trail.back();
        trail.emplace_back(x+(d=='1'),y-1);
    }
    for (const auto& line : {cliff,trail}) {
        const auto reaches=MapGenMacroTerrain::Scan(line,false,0,false,true);
        Require(std::ranges::any_of(reaches,[](const auto& r) { return r.length>=60; }),
            "short bends masked a long straight course");
    }
}

void CheckGuideSamples()
{
    // Both screen axes, with and without a hard support. The river
    // variant must preserve every original cross section.
    for (int direction : {-1,1}) for (bool restricted : {false,true}) {
        std::vector<RegionSpan> rows;
        for (int y=0; y<48; ++y) rows.push_back({y,64+y*direction,84+y*direction});
        const auto allowed=[](Point p) { return p.x>=28 && p.x<120; };
        if (restricted) VaryDiagonalRuns(rows,3103,allowed);
        else VaryDiagonalRuns(rows,3103);
        int moved=0;
        for (const auto row : rows) {
            const int first=64+row.y*direction,past=first+20;
            if (!restricted) Require(row.first<=first && row.past>=past,"narrowed river");
            for (int x=row.first; x<row.past; ++x)
                if (restricted && (x<first || x>=past)) Require(allowed({x,row.y}),"left support");
            moved+=row.first!=first || row.past!=past;
        }
        Require(moved>=12,"unbroken diagonal sampling staircase");
    }
    // A parallel ribbon one cell inside or outside any diagonal must
    // not acquire a mouth. A genuine opening must survive the styling.
    const HeightField diamond(96,96);
    for (int start : {24,112}) for (int inward : {-1,1}) for (int gap : {-6,-2,1}) {
        std::vector<GuideSection> strip;
        const auto edge=[&](int y) {
            const auto [lo,hi]=diamond.AxisRange(y);
            return inward>0 ? lo : hi;
        };
        for (int y=start;y<=start+48;++y) {
            const double left=edge(y)+inward*gap-(inward<0 ? 5 : 0);
            strip.push_back({{left,y+.5},{left+6,y+.5},6});
        }
        const auto rows=MapInterior(diamond,SectionRims(diamond,strip,3103,false));
        for (int y=start;y<start+48;++y) {
            Require(Covers(rows,{edge(y),y})==(gap==-2),"changed river mouth on a diagonal");
            if (gap==1) Require(Covers(rows,{edge(y)+inward,y}),"lost interior bank");
        }
    }
    // Two individually long clipped arcs can still share a single
    // cell of perimeter. Keep the wide return and exclude the pinch.
    const MapDomain map(64,64);
    for (int width : {1,8}) {
        std::vector<RegionSpan> rows;
        for (int y=10; y<60; ++y) {
            if (y>=47) rows.push_back({y,15,54});
            else {
                rows.push_back({y,15,32});
                rows.push_back({y,32+width,54});
            }
        }
        const auto rims=OutlineRegionSpans(rows,true);
        Require(rims.size()==1 && ClipContourToMap(map,rims.front()).size()==2 &&
            SeparatedExits(map,rims.front(),8)==(width==8),"neighboring exits of a clipped plateau");
    }
}

void CheckPlanningAreas()
{
    HeightField map(100,100);
    std::vector<RegionGuide> regions{{0,0,{}}};
    for (auto [tier,w,h] : {std::tuple{1,40,25},{2,36,22},{3,25,20}})
        regions.push_back({std::size_t(tier-1),4,OutlineRegionSpans(UnionBox(false,80+tier,85+tier,w,h),false)});
    const auto dry=MeasureRelief(map,regions,0);
    Require(dry.base==1000 && dry.second==792 && dry.third==500 && dry.Score()==19044,
        "weighted relief did not preserve lower tiers");
    const auto wet=MeasureRelief(map,regions,80);
    Require(wet.land==dry.land-80 && wet.Score()==dry.Score(),
        "upper water changed the footprint or remained in the denominator");
    WaterCoverage reaches;
    reaches.Add(0,10);
    reaches.Add(4,35);
    reaches.Add(8,25);
    reaches.Add(12,10);
    const auto exposed=wet.Dry(reaches);
    Require(reaches.area==80 && exposed.land==wet.land && exposed.base==930 &&
        exposed.second==757 && exposed.third==490,"water on raised tiers counted as dry ground");
    Require(ReliefCoverage{1000,500}.Deficit(100)==0 && ReliefCoverage{1000,499}.Deficit(100)==1 &&
        ReliefCoverage{3820,1000,800,500}.Score()==19100,
        "incorrect dense relief threshold");
}

void CheckUncutRoads(const CliffRules& rules)
{
    const Point center{200,200};
    for (int shift : {-9,0,7}) for (bool elevated : {false,true}) {
        TerrainPlan land{HeightField(200,200)};
        auto& map=land.levels;
        land.regions={{0,0,{}}};
        land.water=Body(map,elevated ? UnionBox(false,177+shift,175-shift,48,50) :
            UnionBox(false,187+shift,187-shift,26,26),WaterKind::Lake);
        land.wet=DescribeWaterOwners(map,land.water);
        const auto before=land.Boundaries();
        auto graph=CrossedRoads(map,rules,center);
        graph.PlanIntervals(land,rules,{},42);
        bool crossed=false;
        try { graph.CheckRoadSpace(land,rules,{}); }
        catch (const std::runtime_error& e) { crossed=std::string(e.what()).find(elevated ? "intersecting decks" : "fixed body")!=std::string::npos; }
        Require(crossed,elevated ? "unresolved elevated decks may not cross" : "unresolved ground decks may not cross");
        const auto after=land.Boundaries();
        Require(before.size()==after.size() && map.fixtures.Items().empty()
            && graph.Sections().size()==2 && graph.FixedNodes().empty() && !map.HasFilledLevels(),
            "interval planning built or cut a physical structure");
        for (std::size_t i=0; i<before.size(); ++i)
            Require(before[i].Edges()==after[i].Edges(),"interval planning moved a terrain boundary");
        for (const auto& line : graph.Sections()) {
            const auto& plan=line.Intervals();
            const auto guide=line.Guide();
            const auto station=int(std::ranges::find(guide,center)-guide.begin());
            if (elevated) {
                CheckRepairableIntervals(plan);
                continue;
            }
            Require(plan.Size()==int(guide.size()) && plan.Starts().size()==3 &&
                plan.At(station)==PathRun{PathRun::LowBridge,0},"water crossing not on the intact alignment");
            const auto cut=plan.Range(station);
            Require(cut.first>0 && cut.last+1<plan.Size() && plan.At(cut.first-1).form==PathRun::Land &&
                plan.At(cut.last+1).form==PathRun::Land,"missing exterior land reaches");
            for (int i=0; i<plan.Size(); ++i) if (map.Contains(guide[i]))
                Require((plan.At(i).form==PathRun::LowBridge)==bool(land.wet[map.Index(guide[i])]),
                    "wrong initial interval on a straight bank");
        }
    }
}

// A single fixed mouth, independent of the generated outline and
// whether the back of the island will ever carry another mouth.
void CheckInteriorLandings(const CliffRules& rules)
{
    const HeightField map(112,112);
    const WaterPlan water;
    const CurveRegionValues wet;
    for (int side=0; side<4; ++side) for (auto profile : {CliffRules::Highway(),CliffRules::Trail()}) {
        const Point center{110,110};
        const RimEdge bank{center,side};
        SupportSite site;
        site.FixHead(center,Direction[side]);
        Spans high;
        Require(site.LocateHeads({map,water,wet,{}},high,rules,0,profile),"missing support");
        const auto boundaries=OutlineRegionSpans(high,true);
        Require(boundaries.size()==1 && boundaries.front().closed,"landing lost the plateau");
        const auto& edges=boundaries.front().Edges();
        for (auto e : BridgeSpan::HeadWall(bank))
            Require(std::ranges::find(edges,e)!=edges.end(),"missing fixed bank");
        BridgeSpan::VisitHeadLanding(bank,[&](Point p) {
            Require(Covers(high,p) && std::ranges::none_of(edges,[&](auto e) {
                return e.high==p || e.Low()==p;
            }),"exposed landing row");
        });
    }
    std::cout<<"PASS interior landing rows with four orientations and two widths"<<std::endl;
}

// Move a single lake bank by one row. The last wet row may carry
// the overhang of a head but cannot become part of an island.
void CheckHeadFaces(const CliffRules& rules,int side,int reach)
{
    TerrainPlan landscape{HeightField(200,200)};
    auto& [map,regions,contours,water,wet,relays,banks]=landscape;
    const Point center{200,200};
    const auto d=Direction[side];
    Spans rows;
    for (int y=-18; y<=18; ++y) for (int x=-18; x<=18; ++x)
        if (x*d.x+y*d.y<=reach) rows.push_back({200+y,200+x,201+x});
    water=Body(map,std::move(rows),WaterKind::Lake);
    wet=DescribeWaterOwners(map,water);
    banks=water.shores;
    regions={{0,0,{}}};
    auto graph=CrossedRoads(map,rules,center);
    graph.PlanJunctionSites(map,rules.PathFixtures(),{});
    graph.PlanIntervals(landscape,rules,{},42);
    graph.DeclareSites(map);
    const auto seats=graph.PlanBridgeIslands(landscape,{},rules,{},42);
    const auto edge=center+Point{d.x*reach,d.y*reach};
    Require(wet[map.Index(edge)]==1 && WaterBodyConnected(map,water.regions.front())
        && !map.HasFilledLevels(),"junction removed the retained wet face");
    if (reach==6) {
        Require(seats.contains(center) && water.islands.size()==1 && map.Level(center)==4
            && map.Level(edge-d)==4 && map.Level(edge)==0
            && std::ranges::any_of(map.fixtures.Items().at(seats.at(center).Heads()).walls,
                [&](const FixedWall& w){ return w.Wet() && w.outline.contains(edge); }),"water face rejected a native overhang");
    } else {
        Require(map.Level(center)==0 && (seats.empty() || std::ranges::none_of(map.fixtures.Items().at(seats.at(center).Heads()).walls,&FixedWall::Wet)),
            "junction enclosed the original bank");
    }
}

// A corner approaches a lane from the side. The centerline and
// the axial wet face are undisturbed. A locked corner cannot be cut.
void CheckFlank(const CliffRules& rules,int side,bool reverse,bool locked)
{
    TerrainPlan landscape{HeightField(200,200)};
    auto& [map,regions,contours,water,wet,relays,banks]=landscape;
    const Point center{200,200};
    const auto d=Direction[side];
    const auto at=[&](int u,int v) {
        if (reverse) v=-v;
        return center+Point{u*d.x-v*d.y,u*d.y+v*d.x};
    };
    Spans cells;
    for (int u=-18; u<=18; ++u) for (int v=-18; v<=18; ++v) {
        if (u>=5 && v>=3) continue;
        const auto p=at(u,v);
        cells.push_back({p.y,p.x,p.x+1});
    }
    water=Body(map,std::move(cells),WaterKind::Lake);
    water.enforceDesignTargets=false;
    const auto corner=at(5,3);
    wet=DescribeWaterOwners(map,water);
    Require(!wet[map.Index(corner)] && wet[map.Index(at(5,2))],"missing bank corner");
    if (locked) water.anchors.insert(corner);
    banks=water.shores;
    regions={{0,0,{}}};
    auto graph=CrossedRoads(map,rules,center);
    graph.PlanJunctionSites(map,rules.PathFixtures(),{});
    graph.PlanIntervals(landscape,rules,{},42);
    graph.DeclareSites(map);
    const auto seats=graph.PlanBridgeIslands(landscape,{},rules,{},42);
    if (locked) {
        Require(!wet[map.Index(corner)] && water.islands.empty() && regions.size()==1
            && seats.empty() && water.shores.front().Edges()==banks.front().Edges(),"changed protected corner");
        return;
    }
    Require(seats.contains(center) && water.islands.size()==1 && map.Level(center)==4
        && wet[map.Index(corner)] && WaterBodyConnected(map,water.regions.front()),"lost water at the flank");
    Require(!map.HasFilledLevels(),"flank edit filled a surface");
    for (auto edge : water.islands.front().rim.Edges()) Require(wet[map.Index(edge.Low())],"missing water face");
}

// Only the original bank and the two axes are provided. The number
// and location of the new heights are outputs of the common planner.
void CheckNearBank(const CliffRules& rules,int side,bool both=false)
{
    TerrainPlan landscape{HeightField(200,200)};
    auto& [map,regions,contours,water,wet,relays,banks]=landscape;
    const Point center{200,200};
    const auto d=Direction[side];
    Spans basin,bank;
    for (int y=-30; y<=30; ++y) {
        basin.push_back({200+y,170,231});
        for (int x=-20; x<=20; ++x) {
            const int along=x*d.x+y*d.y,across=x*d.y-y*d.x;
            if (along>=6 && along<=20 && std::abs(across)<=8) bank.push_back({200+y,200+x,201+x});
        }
    }
    water=Body(map,std::move(basin),WaterKind::Lake);
    water.enforceDesignTargets=false;
    banks=water.shores;
    bank=UnionRegionSpans(std::move(bank));
    regions={{0,0,{}}};
    if (const auto* fault=AddIsland(map,water,rules,regions,banks,0,bank,bank,1000,1000))
        throw std::runtime_error(std::string("invalid original island ")+fault);
    if (both) {
        Spans peer;
        for (auto r : bank) peer.push_back({2*center.y-r.y,2*center.x+1-r.past,2*center.x+1-r.first});
        peer=UnionRegionSpans(std::move(peer));
        if (const auto* fault=AddIsland(map,water,rules,regions,banks,0,peer,peer,1000,1000))
            throw std::runtime_error(std::string("invalid second island ")+fault);
        Require(water.regions.front().rims.size()==3,"expected two separate islands");
        water.openContacts=true;
    }
    contours=BindRegionGuides(map,water,DescribeRegionLevels(regions,map),banks);
    wet=DescribeWaterOwners(map,water);
    Require(wet[map.Index(center)] && !map.Level(center),"crossing already above water");
    auto graph=CrossedRoads(map,rules,center);
    graph.PlanJunctionSites(map,rules.PathFixtures(),{});
    graph.PlanIntervals(landscape,rules,{},42);
    graph.DeclareSites(map);
    const auto seats=graph.PlanBridgeIslands(landscape,{},rules,{},42);
    Require(seats.contains(center) && regions.size()==2 && water.islands.size()==(both ? 2 : 1)
        && WaterBodyConnected(map,water.regions.front()),"missing bank union or disconnected basin");
    const auto& seat=map.fixtures.Items().at(seats.at(center).Heads());
    if (both) {
        Require(water.regions.front().rims.size()==2,"missed bank union");
        for (const auto& owner : water.islands) Require(owner.relief==1,"separate island reference");
    }
    for (int i=both ? -6 : 0; i<=6; ++i) {
        const auto p=center+Point{i*d.x,i*d.y};
        Require(!wet[map.Index(p)] && map.Level(p)==4 && !seat.body.contains(p),
            "bridge head inside a continuous plateau");
    }
    for (auto v : Direction) if (v!=d && (!both || v!=Point{}-d)) {
        bool found=false;
        for (int i=1; i<30; ++i) for (const auto& wall : seat.walls)
            if (wall.Wet() && wall.outline.contains(center+Point{i*v.x,i*v.y})) found=true;
        Require(found,"lost an independent bridge head");
    }
    Require(!map.HasFilledLevels(),"wrote levels before structure confirmation");
}

// A flat bank too close for a fourth high head leaves a low junction.
// The other bank already carries a raised plateau. Its opposing head
// must leave room for the complete transverse contact on the island.
void CheckLowSeat(const CliffRules& rules,int side)
{
    TerrainPlan landscape{HeightField(200,200)};
    auto& [map,regions,contours,water,wet,relays,banks]=landscape;
    constexpr Point center{200,200};
    const auto d=Direction[side];
    Spans basin,bank;
    for (int y=-42; y<=42; ++y) for (int x=-42; x<=42; ++x) {
        const int along=x*d.x+y*d.y,across=x*d.y-y*d.x;
        const RegionSpan row{200+y,200+x,201+x};
        // The transverse arm must fit a ground deck with two dry ends.
        if (along>=-5 && std::abs(across)<=14) basin.push_back(row);
        if (along>=20 && along<=35 && std::abs(across)<=8) bank.push_back(row);
    }
    water=Body(map,std::move(basin),WaterKind::Lake);
    water.enforceDesignTargets=false;
    banks=water.shores;
    bank=UnionRegionSpans(std::move(bank));
    regions={{0,0,{}}};
    if (const auto* fault=AddIsland(map,water,rules,regions,banks,0,bank,bank,1000,1000))
        throw std::runtime_error(std::string("invalid initial plateau ")+fault);
    contours=BindRegionGuides(map,water,DescribeRegionLevels(regions,map),banks);
    wet=DescribeWaterOwners(map,water);
    auto graph=CrossedRoads(map,rules,center);
    const auto limits=DryPlateauLimits(map,100,42,water.area);
    graph.PlanJunctionSites(map,rules.PathFixtures(),{});
    graph.PlanIntervals(landscape,rules,{},42);
    graph.DeclareSites(map);
    auto seats=graph.PlanBridgeIslands(landscape,{},rules,{},42);
    Require(seats.contains(center) && !wet[map.Index(center)] && !map.Level(center),"missing low junction");
    auto draft=graph.PlanSupports(landscape,rules,{},limits,limits.Capacity(),42);
    Require(draft.has_value(),"missing support plan");
    auto& a=*draft;
    auto spans=graph.PlanElevated(a,seats,rules,{},42);
    graph.ProjectJunctions(a,seats,spans,rules,{});
    Require(!a.levels.HasFilledLevels() && !a.levels.Level(center) && !a.wet[map.Index(center)]
        && !spans.spans.empty() && WaterBodyConnected(a.levels,a.water.regions.front()),"changed low junction");
}

// A district exit and a crossing leave no room for a physical ramp.
// The original high sliver reaches the boundary, clear of the intersection.
void CheckExitArm(const CliffRules& rules,int side,int distance)
{
    TerrainPlan landscape{HeightField(200,200)};
    auto& [map,regions,contours,water,wet,relays,banks]=landscape;
    const auto d=Direction[side];
    const auto end=PathEnd::ToBoundary(map,{200+60*d.y,200-60*d.x},side,3).terminal;
    const auto center=end-Point{distance*d.x,distance*d.y};
    Spans land;
    for (int y=-20; y<=20; ++y) for (int x=-20; x<=20; ++x) {
        const auto p=end+Point{x,y};
        if (x*d.x+y*d.y>=-1 && map.Contains(p)) land.push_back({p.y,p.x,p.x+1});
    }
    regions={{0,0,{}},{0,4,OutlineRegionSpans(UnionRegionSpans(std::move(land)),true)}};
    contours=BindRegionGuides(map,water,DescribeRegionLevels(regions,map),{});
    wet=DescribeWaterOwners(map,water);
    Require(map.Level(end)==4 && !map.Level(center),"invalid initial exit");
    auto graph=CrossedRoads(map,rules,center);
    BridgeIslands seats;
    PathBridges spans,planned;
    graph.ProjectJunctions(landscape,seats,spans,rules,{});
    graph.PlanLinks();
    if (graph.HasProposals()) graph.AttachBranches(map,rules.PathFixtures());
    graph.ClearJunctions(landscape,{},spans,rules,{});
    const auto pieces=graph.PlanAccess(landscape,{},planned,spans,rules,{});
    Require(!map.HasFilledLevels(),"painted exit");
    if (distance>6) {
        Require(map.Level(end)==4 && !map.Level(center) && pieces.size()==1 &&
            std::holds_alternative<PlannedRamp>(pieces.front().piece),"lost feasible exit grade");
        return;
    }
    Require(!map.Level(end) && !map.Level(center) && pieces.empty(),"unreachable short arm");
    graph.Confirm(map);
}

void CheckShortArm(const CliffRules& rules,int side,int reach,int expected,bool tip=false,bool pin=false)
{
    TerrainPlan landscape{HeightField(200,200)};
    auto& [map,regions,contours,water,wet,relays,banks]=landscape;
    const Point center{200,200};
    const auto d=Direction[side];
    Spans basin,near,far;
    for (int y=-48; y<=48; ++y) for (int x=-48; x<=48; ++x) {
        const int along=x*d.x+y*d.y,across=x*d.y-y*d.x;
        const RegionSpan row{200+y,200+x,201+x};
        if (along>=reach+(tip ? 2 : 6) && along<=reach+40 && std::abs(across)<=18) basin.push_back(row);
        if (along>=reach-1 && along<=reach-int(tip && across!=0) && std::abs(across)<=8) near.push_back(row);
        if (along>=reach+20 && along<=reach+35 && std::abs(across)<=8) far.push_back(row);
    }
    water=Body(map,std::move(basin),WaterKind::Lake);
    water.enforceDesignTargets=false;
    banks=water.shores;
    far=UnionRegionSpans(std::move(far));
    const auto dry=OutlineRegionSpans(UnionRegionSpans(std::move(near)),true);
    regions={{0,0,{}},{0,4,dry}};
    if (const auto* fault=AddIsland(map,water,rules,regions,banks,0,far,far,1000,1000))
        throw std::runtime_error(std::string("invalid input basin ")+fault);
    contours=BindRegionGuides(map,water,DescribeRegionLevels(regions,map),banks);
    wet=DescribeWaterOwners(map,water);
    Require(!map.Level(center) && !wet[map.Index(center)],"raised initial meeting");
    auto graph=CrossedRoads(map,rules,center);
    const auto limits=DryPlateauLimits(map,100,42,water.area);
    graph.PlanJunctionSites(map,rules.PathFixtures(),{});
    graph.PlanIntervals(landscape,rules,{},42);
    graph.DeclareSites(map);
    auto seats=graph.PlanBridgeIslands(landscape,{},rules,{},42);
    auto draft=graph.PlanSupports(landscape,rules,{},limits,limits.Capacity(),42);
    if (draft) landscape=std::move(*draft);
    auto spans=graph.PlanElevated(landscape,seats,rules,{},42);
    Require(!spans.spans.empty(),"not a bridge meeting");
    graph.ProjectJunctions(landscape,seats,spans,rules,{});
    graph.PlanLinks();
    if (graph.HasProposals()) graph.AttachBranches(map,rules.PathFixtures());
    const auto shoulder=[&](int lane) {
        return center+Point{(reach+2)*d.x+lane*d.y,(reach+2)*d.y-lane*d.x};
    };
    if (tip) for (int lane : {-1,0,1})
        Require(wet[map.Index(shoulder(lane))] && !map.Level(shoulder(lane)),"missing initial wet shore");
    if (pin) water.anchors.insert(shoulder(1));
    try {
        graph.ClearJunctions(landscape,{},spans,rules,{});
    } catch (const std::runtime_error& e) {
        if (!pin || !std::string_view(e.what()).starts_with("curve clearance blocked")) throw;
        for (int lane : {-1,0,1}) Require(wet[map.Index(shoulder(lane))] && !map.Level(shoulder(lane)),
            "changed protected bank");
        Require(!map.HasFilledLevels(),"painted protected bank");
        return;
    }
    Require(!pin,"moved protected bank");
    if (tip) {
        for (int lane : {-1,1}) Require(!wet[map.Index(shoulder(lane))] && !map.Level(shoulder(lane)),
            "could not clear the dry shoulder under the span");
        Require(WaterBodyConnected(map,water.regions.front()),"separated the water under the approach");
    }
    Require(map.Level(center)==expected && !map.HasFilledLevels() && !wet[map.Index(center)],
        "incorrect reach level");
    PathBridges planned;
    const auto pieces=graph.PlanAccess(landscape,{},planned,spans,rules,{});
    const auto along=[&](Point p) {
        const auto v=p-center;
        return v.x*d.y==v.y*d.x ? v.x*d.x+v.y*d.y : 0;
    };
    Require(std::ranges::any_of(pieces,[&](const auto& item) {
        const auto* deck=std::get_if<PathBridge>(&item.piece);
        return deck && deck->span.elevated &&
            (along(deck->span.first)==reach || along(deck->span.last)==reach);
    }),"lost fixed deck after junction projection");
    const auto grades=std::ranges::count_if(pieces,[&](const auto& item) {
        const auto station=along(item.hit.from);
        return std::holds_alternative<PlannedRamp>(item.piece) && station>0 && station<=reach;
    });
    Require(grades==(expected ? 0 : 1),"incorrect descent on the approach");
}

void CheckOpenContactCuts(int side,const CliffRules& rules)
{
    HeightField map(200,200);
    const auto d=Direction[side];
    const auto at=[&](int x,int y) { return Point{200+x*d.x-y*d.y,200+x*d.y+y*d.x}; };
    Spans basin,high;
    for (int i=-15; i<=23; ++i) for (int j=-15; j<=15; ++j) {
        if (i<0 && std::abs(j)>9) continue;
        const auto p=at(i,j);
        (i<0 ? high : basin).push_back({p.y,p.x,p.x+1});
    }
    auto water=Body(map,std::move(basin),WaterKind::Lake);
    std::vector<RegionGuide> regions{{0,0,{}},{0,4,OutlineRegionSpans(UnionRegionSpans(std::move(high)),true)}};
    const auto relief=DescribeRegionLevels(regions,map);
    std::set<RimEdge> original,seen;
    for (const auto& arc : relief) original.insert(arc.Edges().begin(),arc.Edges().end());
    for (const auto& rim : water.shores) for (auto edge : rim.Edges())
        if (!original.insert(edge).second) water.sharedEdges.insert(edge);
    Require(water.sharedEdges.size()==19,"missing common interval");
    water.openContacts=true;
    RebuildWaterGuides(map,water);
    auto split=BindRegionGuides(map,water,relief,{});
    Require(water.junctions.empty() && water.junctionOwner.empty() && std::ranges::none_of(water.FixtureLocks(map),std::identity{})
        && water.shores.size()==2 && split.size()==1,"open contact owns a fixed fixture");
    split.insert(split.end(),water.shores.begin(),water.shores.end());
    for (const auto& arc : split) {
        Require(!arc.closed && !arc.Edges().empty(),"missing open arm");
        for (auto edge : arc.Edges()) {
            Require(seen.insert(edge).second,"duplicate shared face");
            Require(bool(arc.heightStep && arc.waterRegion)==water.sharedEdges.contains(edge),"incorrect shared owner");
        }
    }
    Require(original==seen,"lost edges before transition placement");
    // Supply just an earlier wall with two actual ports, offset from
    // its parent. The two transitions and all three arms are unplanned.
    for (std::size_t id=0; id<split.size(); ++id) {
        auto draft=map;
        auto trial=water;
        auto owners=regions;
        const auto& arc=split[id];
        const auto& edges=arc.Edges();
        const int at=int(edges.size()/2);
        const auto crossing=edges.at(at);
        std::vector<RimEdge> seam;
        FixedSpace frame;
        for (int k=at-1; k<=at+1; ++k) {
            auto e=edges.at(k);
            Require(e.outward==crossing.outward,"non-straight test crossing");
            e.high=e.high-Direction[e.outward]-Direction[e.outward];
            seam.push_back(e);
            frame.Occupy(e.high);
        }
        const FixtureId owner{FixtureId::Bridge,0};
        const CurveConnection wall{id,arc.low,{at,at},{PortAtEdge(seam.front(),true),PortAtEdge(seam.back(),false)}};
        frame.ReservePorts(wall,arc.heightStep);
        draft.fixtures.Set(owner,frame);
        const auto install=[&](RimEdge anchor) {
            CurveRecord line{int(edges.size()),false};
            line.links.push_back({owner,0,wall,false,CurveBinding::Projection{anchor,seam}});
            draft.fixtures.Connect({{{CurveId::Boundary,id},std::move(line)}});
        };
        // A missing source must not publish half a junction or replace
        // either of the original endpoint indexes.
        auto lost=crossing;
        lost.high=lost.high+Point{55,55};
        install(lost);
        const auto banks=trial.shores;
        bool refused=false;
        try { BindBankContacts(draft,trial,owners,rules,frame,{},banks); }
        catch (const std::runtime_error&) { refused=true; }
        Require(refused && trial.openContacts && trial.junctions.empty() && trial.sharedEdges==water.sharedEdges
            && draft.fixtures.Items().size()==1 && draft.fixtures.Items().at(owner).ports.size()==2
            && draft.Curves().size()==1 && draft.Curves().begin()->second.links.front().projection->source==lost,
            "partial three-way connection leaked from rejected edit");
        install(crossing);
        auto bound=BindBankContacts(draft,trial,owners,rules,frame,{},banks);
        bound.insert(bound.end(),trial.shores.begin(),trial.shores.end());
        Require(!draft.HasFilledLevels() && !trial.openContacts && trial.junctions.size()==2 && draft.Curves().size()==bound.size()
            && WaterBodyConnected(draft,trial.regions.front()),"incomplete incident rim set");
        CheckBindings(draft,trial,owners);
        std::size_t sockets=0;
        for (const auto& [fixture,body] : draft.fixtures.Items()) for (const auto& [socket,tip] : body.ports) {
            const auto& link=draft.Curves().at(tip.curve).links.at(tip.binding);
            const auto& actual=bound.at(tip.curve.index);
            Require(!link.projection && link.owner==fixture && link.Socket(tip.side)==socket.port,
                "stale port after three-way re-index");
            ConfirmCurveConnection(draft,actual,link.arc);
            if (fixture==owner) Require(!std::ranges::search(actual.Edges(),seam).empty(),"lost through wall");
            ++sockets;
        }
        Require(sockets==8,"missing through wall or terminal");
    }
    auto owners=DescribeWaterOwners(map,water);
    auto banks=water.shores;
    const CurveFootprint dry{{at(22,0)},BankSide(banks,1,BoundaryProfile::RightLayer)};
    const auto edit=AvoidObstacles(map,std::span(banks),std::span(&dry,1),{},&owners);
    Require(edit.blocked.empty() && !edit.moved.empty(),"unrelated bank could not retreat");
    RejoinBankEdits(map,water,banks);
    Require(!DescribeWaterOwners(map,water)[map.Index(dry.body.front())] && water.sharedEdges.size()==19
        && water.regions.front().rims.size()==1 && water.regions.front().rims.front().closed,
        "split guides lost their original closed owner");
}

void CheckPendingReservation(const BoundaryJunction& joint)
{
    WaterPlan pending;
    pending.junctions={joint,joint};
    const auto site=joint.Space();
    Require(!site.body.empty() && !site.clearance.empty(),"transition without a physical footprint");
    for (auto p : {*site.body.begin(),*site.clearance.begin()}) {
        FixedSpace held;
        held.Occupy(p);
        std::set<std::size_t> hits;
        Require(TransitionConflict(pending,held,&hits)==p && hits==std::set<std::size_t>{0,1},
            "unbound fixtures must expose every actual reservation before remaking guides");
        pending.junctionOwner.emplace(p,0);
        const Point shift{40,40};
        for (auto& j : pending.junctions) j.origin=j.origin+shift;
        Require(!TransitionConflict(pending,held),"old index kept a released cell");
        for (auto& j : pending.junctions) j.origin=j.origin-shift;
    }
}

void CheckJoinedReturn(const CliffRules& rules,bool transpose)
{
    HeightField map(200,200);
    auto water=Body(map,UnionBox(transpose,120,180,160,80),WaterKind::Lake);
    water.openContacts=true;
    water.enforceDesignTargets=false;
    auto banks=water.shores;
    PlanContacts(map,water,rules);
    std::vector<RegionGuide> regions{{},{0,4,OutlineRegionSpans(UnionBox(transpose,157,143,78,32),true)}};
    DescribeRegionLevels(regions,map);
    std::vector<std::size_t> absorbed(regions.size());
    const auto pad=UnionBox(transpose,180,175,22,9);
    const auto raised=AddPlateau(map,water,rules,regions,absorbed,banks,pad,pad,0,10000);
    if (const auto* error=std::get_if<std::string>(&raised)) throw std::runtime_error("joined return "+*error);
    Require(water.junctions.empty() && regions.size()==2 && regions.back().sourceCount>1,
        "attached support must use its parent before binding");
    const auto relief=BindBankContacts(map,water,regions,rules,{}, {},banks);
    Require(!relief.empty() && water.junctions.size()==2 && WaterBodyConnected(map,water.regions.front()),
        "joined high ground did not retain its wet and dry sides");
    CheckBindings(map,water,regions);
}

void CheckContactUnion(const CliffRules& rules,bool transpose,bool merge)
{
    HeightField map(200,200);
    auto [lake,high]=Lake();
    const auto orient=[&](Spans rows) {
        if (!transpose) return rows;
        Spans result;
        for (auto row : rows) for (int x=row.first; x<row.past; ++x) result.push_back({x,row.y,row.y+1});
        return UnionRegionSpans(std::move(result));
    };
    auto water=Body(map,orient(lake),WaterKind::Lake);
    water.enforceDesignTargets=false;
    water.openContacts=true;
    auto banks=water.shores;
    PlanContacts(map,water,rules);
    auto parts=IntersectPlateau(map,water,rules,orient(high),{},0);
    Require(parts.size()==1 && water.junctions.empty() && water.junctionOwner.empty()
        && !water.sharedEdges.empty(),"fixed an editable contact before union");
    std::vector<RegionGuide> regions{{0,0,{}},std::move(parts.front())};
    const auto initial=BindRegionGuides(map,water,DescribeRegionLevels(regions,map),banks);
    const auto previous=water.sharedEdges;
    if (merge) {
        Spans core;
        for (int y=171; y<196; ++y) core.push_back({y,179,217});
        core=orient(std::move(core));
        std::vector<std::size_t> absorbed(regions.size());
        const auto raised=AddPlateau(map,water,rules,regions,absorbed,banks,core,core,0,10000);
        if (auto error=std::get_if<std::string>(&raised)) throw std::runtime_error("contact union "+*error);
        Require(regions.size()==2 && regions.back().sourceCount>1 && water.junctions.empty()
            && std::ranges::none_of(water.FixtureLocks(map),std::identity{}) && previous!=water.sharedEdges,"support did not join the existing bank");
        const auto inside=RegionInterior(regions.back().rims,map.Extent());
        for (auto row : core) for (int x=row.first; x<row.past; ++x)
            Require(Covers(inside,{x,row.y}),"required support lost in union");
    }
    const auto relief=BindBankContacts(map,water,regions,rules,{}, {},banks);
    Require(!relief.empty() && !initial.empty() && !water.openContacts
        && water.junctions.size()==(merge ? 2U : 4U) && !std::ranges::none_of(water.FixtureLocks(map),std::identity{})
        && WaterBodyConnected(map,water.regions.front()),"wrong surviving contact count");
    for (const auto& joint : water.junctions) {
        Require(joint.sources.size()==3,"unbound transition source");
        CheckPendingReservation(joint);
    }
    CheckBindings(map,water,regions);
}

void CheckSupportBank(const CliffRules& rules,bool transpose,bool wet)
{
    HeightField map(200,200);
    const auto xy=[&](int u,int v) { return transpose ? Point{v,u} : Point{u,v}; };
    const auto rect=[&](int x0,int x1,int y0,int y1) {
        Spans rows;
        const auto a=xy(x0,y0),b=xy(x1,y1);
        for (int y=a.y; y<b.y; ++y) rows.push_back({y,a.x,b.x});
        return rows;
    };
    auto water=Body(map,rect(195,212,0,401),WaterKind::River);
    auto& course=water.regions.front().course;
    for (int v=20; v<=380; v+=5) course.push_back(xy(201,v));
    water.openContacts=true;
    water.enforceDesignTargets=false;
    PlanContacts(map,water,rules);
    auto banks=water.shores;
    const auto original=RegionInterior(water.regions.front().rims,map.Extent());
    std::vector<RegionGuide> regions{{0,0,{}}};
    std::vector<std::size_t> absorbed(1);
    const auto proposal=rect(164,wet ? 202 : 186,179,215);
    const auto core=rect(174,180,194,198);
    const auto added=AddPlateau(map,water,rules,regions,absorbed,banks,proposal,core,0,10000);
    if (auto error=std::get_if<std::string>(&added)) throw std::runtime_error("bank support "+*error);
    Require(regions.size()==2 && water.junctions.empty() && water.junctionOwner.empty()
        && std::ranges::none_of(water.FixtureLocks(map),std::identity{}),"early support transition");
    const auto accepted=RegionInterior(regions[1].rims,map.Extent());
    const auto natural=xy(201,195);
    Require(Covers(original,natural) && Covers(accepted,natural)==wet
        && water.sharedEdges.empty()!=wet,"lost natural wet arm or forced a dry contact into water");
    const auto relief=BindBankContacts(map,water,regions,rules,{}, {},banks);
    Require(!relief.empty() && water.junctions.size()==(wet ? 2U : 0U)
        && WaterBodyConnected(map,water.regions.front()),"changed river connectivity or wet contact");
    if (wet) CheckBindings(map,water,regions);
}

void CheckPhysicalClaims()
{
    for (bool wet : {false,true}) {
        const Point center{8,8};
        FixedSpace joint,arms,declared;
        arms.Occupy({6,8});
        arms.Occupy({10,8});
        joint.landings.Add(4,{center});
        joint.Add(arms);
        declared.Add(joint);
        Require(declared.Free(center,4) && !declared.Free(center,0)
            && !declared.Free({6,8},4) && declared.Free({8,9},4),
            "compound site lost a physical body or its height");
        declared.Occupy({8,14});
        Require(declared.Free(center,4) && !declared.Free({8,14},4),"grew an independent claim");

        FixedSpace fixtures,other;
        const std::array native{RampFrame{}};
        fixtures.mounted.push_back({{7,5},native,0,wet});
        fixtures.mounted.push_back({{19,9},native,0,!wet});
        fixtures.Occupy({7,5});
        fixtures.Occupy({19,9});
        fixtures.clearance.insert({21,9});
        other.Occupy({20,9});
        Require(other.Fits(fixtures) && fixtures.Fits(other) && !fixtures.Free({21,9},0)
            && !fixtures.Blocks({27,9}),"grew the physical footprint beyond a declared socket");
        const auto claims=fixtures.Claims();
        Require(claims.size()==3 && std::ranges::count(fixtures.mounted,true,&FixedTerrainPiece::onWater)==1,"physical and wet bodies conflated");
        for (int y=-3; y<=18; ++y) for (int x=-1; x<=27; ++x) {
            const Point p{x,y};
            Require(claims.contains(p)==fixtures.Blocks(p),"projected and queried claims differ");
        }
        other.Occupy({21,9});
        Require(!other.Fits(fixtures) && !fixtures.Fits(other),"overwrote a socket clearance");
    }
}

void CheckContactWidth()
{
    const int width=ProfileFor(BoundaryFamily::Shore).ContactWidth();
    for (int side=0; side<4; ++side) {
        const RimEdge wall{{36,41},side};
        FixedSpace held;
        held.walls.push_back({wall,{wall},BoundaryFamily::WaterCliff,0});
        const auto step=Direction[side];
        const auto check=[&](int distance,int level,bool wet,bool expected) {
            const Point at=wall.Low()+Point{distance*step.x,distance*step.y};
            auto port=PortAtEdge({at+step,side^2},false);
            port.cell=port.cell-GridStep(port.facing);
            FixedSpace arm;
            arm.ReservePort(port,level+4,level,{},false,0,wet);
            Require(arm.approaches.contains(at),"missing actual low face");
            Require(held.AllowsApproaches(arm)==expected && arm.AllowsApproaches(held)==expected,
                "wrong width between a fixed wet wall and a socket");
            FixedSpace combined;
            combined.Add(arm);
            Require(held.AllowsApproaches(combined)==expected,"aggregate forgot the required medium");
        };
        check(width,0,false,false);
        check(width+1,0,false,true);
        check(width,4,false,true);
        check(width,0,true,true);
        held.walls.front().family=BoundaryFamily::Cliff;
        check(width,0,false,true);
    }
}

void CheckNestedPerimeter(bool swap,bool flip)
{
    HeightField map(96,96);
    const auto region=[&](int start,int end) {
        Spans cells;
        for (int y=1;y<map.Extent();++y) {
            const auto [a,b]=map.AxisRange(y);
            for (int x=a;x<=b;++x) {
                const int across=swap ? x : y;
                const int along=swap ? y : x;
                if (std::abs(across-96)<=end && (flip ? along>=2*96-start : along<=start))
                    cells.push_back({y,x,x+1});
            }
        }
        return OutlineRegionSpans(UnionRegionSpans(std::move(cells)),true);
    };
    std::vector<RegionGuide> regions{{},{0,4,region(40,20)},{1,4,region(27,12)}};
    const auto visible=DescribeRegionLevels(regions,map);
    Require(visible.size()==2 && !visible.front().closed && !visible.back().closed,"missing nested open cliffs");
    WaterPlan water;
    RejoinRegionEdits(map,regions,water,visible,visible,{});
    Require(map.Level(swap ? Point{96,flip ? 180 : 12} : Point{flip ? 180 : 12,96})==8 && !map.HasFilledLevels(),
        "perimeter closure lost a level or painted terrain");
}

void CheckTurnBesideLanding(const CliffRules& rules,int side)
{
    const auto run=[&](int bend) {
        TerrainPlan landscape{HeightField(96,96)};
        auto& [map,regions,contours,water,wet,relays,banks]=landscape;
        const auto d=Direction[side];
        const auto at=[&](int row,int lane) {
            return Point{96+d.x*row-d.y*lane,96+d.y*row+d.x*lane};
        };
        Spans basin;
        for (int lane=-18;lane<=18;++lane) {
            for (int row=-4;row<=4+int(lane>=bend);++row) {
                const auto p=at(row,lane);
                basin.push_back({p.y,p.x,p.x+1});
            }
        }
        water=Body(map,std::move(basin),WaterKind::Lake);
        water.enforceDesignTargets=false;
        banks=water.shores;
        regions={{0,0,{}}};
        contours=BindRegionGuides(map,water,DescribeRegionLevels(regions,map),banks);
        wet=DescribeWaterOwners(map,water);
        auto graph=CrossedRoads(map,rules,at(-26,0));
        BridgeIslands seats;
        PathBridges spans,planned;
        graph.ProjectJunctions(landscape,seats,spans,rules,{});
        graph.PlanLinks();
        if (graph.HasProposals()) graph.AttachBranches(map,rules.PathFixtures());
        graph.ClearJunctions(landscape,{},spans,rules,{});
        const auto pieces=graph.PlanAccess(landscape,{},planned,spans,rules,{});
        Require(pieces.size()==1 && std::holds_alternative<PathBridge>(pieces.front().piece),"missing low crossing");
        const auto span=std::get<PathBridge>(pieces.front().piece).span;
        Require(!map.HasFilledLevels() && !span.elevated && span.LaneIntersects(0,[&](Point p){return p==at(0,0);}),
            "moved route or filled ground to fit a transverse turn");
        return span;
    };
    const int width=ProfileFor(BoundaryFamily::Shore).ContactWidth();
    const auto flat=run(19),near=run(width),beyond=run(width+1);
    Require(flat==beyond && near.Length()==flat.Length()+1,"lost turn at the outer lane or extended for a remote turn");
    Require((near.first==flat.first && near.last==flat.last+Direction[side])
        || (near.last==flat.last && near.first==flat.first+Direction[side]),"moved the other landing");
}

void CheckPathIntervals()
{
    const PathRun ground{PathRun::Land,0},upper{PathRun::Land,4};
    const PathRun viaduct{PathRun::HighBridge,4},low{PathRun::LowBridge,0};
    for (bool reverse : {false,true}) {
        PathIntervals road(37,ground);
        const auto at=[&](int i){return reverse ? road.Size()-1-i : i;};
        const auto edit=[&](int a,int b,PathRun run) {
            road.Set({std::min(at(a),at(b)),std::max(at(a),at(b))},run);
        };
        edit(1,36,viaduct);
        edit(9,14,upper);
        Require(road.Starts().size()==4 && road.At(at(0))==ground && road.At(at(8))==viaduct &&
            road.At(at(9))==upper && road.At(at(14))==upper && road.At(at(15))==viaduct,
            "a junction cut lost the outside deck or its level");
        edit(8,15,viaduct);
        Require(road.Starts().size()==2,"restored neighbours did not coalesce");
        edit(0,36,low);
        edit(12,20,ground);
        edit(17,20,low);
        Require(road.Starts().size()==3 && road.At(at(16))==ground && road.At(at(17))==low,
            "a movable bank lost its ground reach");
        edit(12,16,low);
        Require(road.Starts().size()==1 && road.At(at(0))==low && road.At(at(36))==low,
            "incomplete interval after deleting an interior cut");
        const auto slice=[&](int a,int b) { return CurveCut{std::min(at(a),at(b)),std::max(at(a),at(b))}; };
        road.Anchor(slice(12,14),ground);
        road.Anchor(slice(21,23),viaduct);
        Require(road.NextLand(at(27),reverse ? 1 : -1)==at(14) &&
            !road.AllowsDeck(slice(6,22).first,slice(6,22).last) &&
            road.AllowsDeck(slice(15,24).first,slice(15,24).last),"lost a lower crossing under a passing deck");
        auto part=road.Slice(slice(10,28));
        Require(part.Size()==19 && part.At(at(13)-slice(10,28).first)==ground &&
            !part.AllowsDeck(0,18) && part.At(at(22)-slice(10,28).first)==viaduct,
            "a trimmed exit changed the surviving contacts");
        bool blocked=false;
        try { edit(11,36,viaduct); }
        catch (const std::logic_error&) { blocked=true; }
        Require(blocked && road.At(at(13))==ground && road.At(at(17))==low,"a deck displaced a road anchor");
        try { road.Set({-1,0},ground); }
        catch (const std::out_of_range&) { continue; }
        throw std::runtime_error("accepted a station outside the guide");
    }
}

void CheckAnchoredFaces()
{
    HeightField map(80,80);
    for (const auto d : Direction) {
        const Point center{80,80}, next=center+d;
        const FixtureId id{FixtureId::Ramp,1};
        FixedSpace site;
        site.landings.Add(0,{center});
        map.fixtures.Set(id,site);
        const auto select=[&] {
            Spans anchor;
            const auto& held=map.fixtures.All().body;
            // Independent mandatory rows surround the gap. Only the
            // cells in the gap are available for optional growth.
            for (int y=-2; y<=2; ++y) for (int x=-2; x<=2; ++x) {
                const auto p=center+Point{x,y};
                if (p!=center && p!=next) anchor.push_back({p.y,p.x,p.x+1});
            }
            return SelectAnchoredPlateau(map,UnionRegionSpans(std::move(anchor)),
                {73,73},{87,87},42,{},0,0,[&](Point p) {
                    return (p==center || p==next) && !held.contains(p);
                });
        };
        const auto free=select();
        Require(Covers(free,center) && Covers(free,next) && !map.fixtures.All().Free(center,4),
            "projected landing cut a hole or lost its exclusion");
        site.Occupy(center);
        map.fixtures.Set(id,site);
        const auto held=select();
        Require(!Covers(held,center) && !Covers(held,next) && Covers(held,center-d),
            "filled a reserved lower face or only part of a hole");
        map.fixtures.Erase(id);
        const auto restored=select();
        Require(Covers(restored,center) && Covers(restored,next) && !map.HasFilledLevels(),"released seat stayed in the contour");
    }
}

// One visible step of a returning boundary. A low native face supplies
// the wall, but its bare high neighbour also meets the back of a fixture.
void CheckExposedHeights()
{
    const MapDomain map(64,64);
    const auto size=map.Extent()*map.Extent();
    const CliffFrame face{};
    for (int side=0;side<4;++side) for (bool wet : {false,true}) {
        const RimEdge edge{{64,64},side};
        const std::array contours{Contour{0,false,{edge},std::size_t(wet),4}};
        const auto& course=contours[0].Edges();
        TerrainDraft fixed{};
        fixed.cells.resize(size);
        for (auto mask : {&fixed.keyFrames,&fixed.walkableFrames,&fixed.boundaryFrames}) mask->resize(size);
        const auto i=map.Index(edge.high-Direction[side]);
        fixed.keyFrames[i]=fixed.walkableFrames[i]=true;
        BoundaryFrames art;
        art.cells[edge.Low()]={&face,0,BoundaryProfile::LeftLayer};
        art.pathOrder.push_back(edge.Low());
        RetainedArc retained;
        retained.Hold({edge.Low(),side});
        const auto fits=[&] {
            return ProjectNativeArc(map,fixed,contours,0,course,course,art,
                [](Point){return BoundaryFrameClaim{};},retained).has_value();
        };
        Require(!fits(),"a walkable low flat cannot cover a height jump");
        fixed.cells[i].elevation=4;
        Require(fits(),"matching flat wing lost its exposed face");
        fixed.cells[i].slope=std::uint8_t(side+1);
        Require(!fits(),"a bare face must meet both vertices of a grade");
        fixed.cells[i].slope=0;
        fixed.cells[i].elevation=0;
        fixed.walkableFrames[i]=false;
        Require(fits(),"impassable frame treated as a walkable surface");
        fixed.walkableFrames[i]=true;
        art.cells[edge.high]={&face,0,BoundaryProfile::RightLayer};
        art.pathOrder.push_back(edge.high);
        Require(fits(),"native face cannot supply its own seam");
    }
}

void CheckSurfaceSeat(const CliffRules& rules)
{
    MapDomain map(64,64);
    const Point at{64,64};
    const auto i=map.Index(at);
    const auto size=map.Extent()*map.Extent();
    TerrainDraft fixed{};
    fixed.cells.resize(size);
    for (auto mask : {&fixed.keyFrames,&fixed.clearLandings,&fixed.boundaryFrames,&fixed.supportsShoreApron})
        mask->resize(size);
    fixed.keyFrames[i]=true;
    fixed.cells[i].tile=rules.BeachTile();
    const FixtureId owner{FixtureId::Bridge,0};
    FixedSpace wet;
    wet.Occupy(at);
    const std::array frame{RampFrame{{},rules.BeachTile(),0,0,0}};
    wet.mounted.push_back({at,frame,0,true});
    const auto lake=OutlineRegionSpans(UnionBox(false,60,60,10,10),false);
    const std::array sources{CurveRegionSource{1,lake}};
    const CurveRegionValues owners(map.Extent(),sources);
    map.fixtures.Set(owner,std::move(wet));
    const auto other=map;
    Require(fixed.HoldsSurface(i) && fixed.SupportsFixedFrame(map,at,{0,1},owners)
        && !fixed.SupportsFixedFrame(map,at,{0,0},owners) && !fixed.SupportsFixedFrame(map,at,{0,2},owners)
        && !fixed.SupportsFixedFrame(map,at,{4,1},owners),"standalone surface changed side, owner or level");
    for (bool horizontal : {false,true}) {
        const auto frames=rules.BridgePier(horizontal);
        const auto top=std::ranges::find_if(frames,[](const auto& f){return f.elevation>0;});
        Require(top!=frames.end(),"missing raised support frame");
        auto raised=other;
        FixedSpace pier;
        pier.mounted.push_back({at-top->offset,frames,0,true});
        for (const auto& f : frames) pier.Occupy(at-top->offset+f.offset);
        raised.fixtures.Set(owner,std::move(pier));
        auto draft=fixed;
        draft.cells[i].elevation=static_cast<std::uint8_t>(top->elevation);
        Require(draft.SupportsFixedFrame(raised,at,{0,1},owners)
            && !draft.SupportsFixedFrame(raised,at,{top->elevation,1},owners)
            && !draft.SupportsFixedFrame(raised,at,{0,2},owners),"confused the pier deck with its base");
    }
    map.fixtures.Erase(owner);
    Require(fixed.SupportsFixedFrame(map,at,{0,0},owners) && !fixed.SupportsFixedFrame(map,at,{0,1},owners)
        && fixed.SupportsFixedFrame(other,at,{0,1},owners),"withdrawal affected the wrong surface");
    const CliffFrame water{{},0,0,0,9},dry{};
    for (const auto d : Direction) {
        const auto near=at+d;
        Require(HasFlatApron(other,rules,fixed,near,0,water)
            && !HasFlatApron(other,rules,fixed,near,0,dry)
            && !HasFlatApron(map,rules,fixed,near,0,water),"wet and dry contacts were interchangeable");
    }
    fixed.boundaryFrames[i]=true;
    Require(!fixed.HoldsSurface(i) && fixed.SupportsFixedFrame(other,at,{0,0},owners),"boundary member became a standalone seat");
}

// An isolated ordinary interval can consist of a single cross-section.
// Changing the surrounding contours must never set a new plane on it.
void CheckRoadStrips(const CliffRules& rules)
{
    for (int axis : {0,1}) for (const auto& profile : {CliffRules::Highway(),CliffRules::Trail()}) {
        HeightField map(96,96);
        const Point center{96,96};
        DistrictLink link{axis,2,0,center};
        link.straight=true;
        for (int i : {0,1}) link.ends[i]=PathEnd::ToBoundary(map,center,axis+2*i,profile.lanes).socket;
        const auto graph=PathGraph::Plan(map,std::array{PathDemand{link,profile}},rules.PathFixtures());
        const auto& path=graph.Sections().front();
        const auto line=path.Guide();
        const auto middle=line.size()/2;
        std::set<Point> row,expected;
        path.VisitFootprint(rules,[&](Point p){row.insert(p);},line.subspan(middle,1));
        const auto direction=line[middle]-line[middle-1];
        for (auto offset : rules.CrossSection(profile.family,direction)) expected.insert(line[middle]+offset);
        Require(!expected.empty() && row==expected,"lost the width of a one-station road interval");
        FixturePlanes strips;
        strips.Add(4,{row.begin(),row.end()});
        FixedSpace contact;
        DeclareRoadApproaches(contact,map,{},strips);
        Require(contact.landings.Parts().size()==1 && contact.landings.size()==row.size()
            && contact.approaches.empty(),"split a flat road into separate ground assignments");
        for (auto p : row) Require(contact.Matches(p,4) && !contact.Matches(p,0) && map.Level(p)==0,
            "mixed the physical road plane with the surrounding contour");
        FixedSpace clearance;
        clearance.overhead.Add(8,{row.begin(),row.end()});
        clearance.overhead.Add(4,{row.begin(),row.end()});
        contact.Add(clearance);
        for (auto p : row) Require(contact.HitsOverhead(p,4) && !contact.HitsOverhead(p,3)
            && contact.overhead.Meets(p,8) && !contact.overhead.Meets(p,6),"lost one of two independent planes");
    }
    std::cout<<"PASS single-station road strips, both profiles and axes, independent decks"<<std::endl;
}

void CheckOpenRows(const CliffRules& rules)
{
    for (int axis : {0,1}) {
        HeightField map(96,96);
        const Point center{96,96};
        const auto profile=CliffRules::Trail();
        DistrictLink link{axis,2,0,center};
        link.straight=true;
        for (int end : {0,1}) {
            const int side=axis+2*end;
            link.ends[end]=PathEnd::ToBoundary(map,center,side,profile.lanes).socket;
        }
        const std::array demand{PathDemand{link,profile}};
        const auto graph=PathGraph::Plan(map,demand,rules.PathFixtures());
        const auto free=graph.OpenShoulders(map,rules);
        for (const auto& port : link.ends) {
            const auto step=GridStep(port.facing);
            const auto at=port.cell-step-step;
            const auto offsets=rules.CrossSection(profile.family,step);
            Require(offsets.size()>1 && std::ranges::all_of(offsets,[&](Point d) { return free.contains(at+d); }),
                "free terminal lost its editable shoulder");
            FixedSpace space;
            space.landings.Add(0,{at});
            const FixtureId owner{FixtureId::PathNode,0};
            map.fixtures.Set(owner,std::move(space));
            const auto held=graph.OpenShoulders(map,rules);
            for (auto d : offsets) Require(!held.contains(at+d),"native contact row offered to another feature");
            map.fixtures.Erase(owner);
            Require(graph.OpenShoulders(map,rules)==free,"withdrawn landing left a stale shoulder");
        }
    }
}

void CheckEdgeSupport(const CliffRules& rules,int x,int side,bool design)
{
    TerrainPlan landscape{HeightField(200,200)};
    auto& [map,regions,contours,water,wet,relays,banks]=landscape;
    const auto end=PathEnd::ToBoundary(map,{x,200},side,1).terminal;
    const auto dir=Direction[side];
    const auto at=end-Point{4*dir.x,4*dir.y};
    Spans basin;
    for (int y=at.y-20; y<=at.y+20; ++y) for (int u=at.x-20; u<=at.x+20; ++u)
        if (map.Contains({u,y})) basin.push_back({y,u,u+1});
    water=Body(map,std::move(basin),WaterKind::Coast);
    water.enforceDesignTargets=design;
    wet=DescribeWaterOwners(map,water);
    banks=water.shores;
    regions={{0,0,{}}};
    auto graph=CrossedRoads(map,rules,at);
    graph.PlanJunctionSites(map,rules.PathFixtures(),{});
    graph.PlanIntervals(landscape,rules,{},42);
    graph.DeclareSites(map);
    const auto seats=graph.PlanBridgeIslands(landscape,{},rules,{},42);
    Require(seats.contains(at) && map.Level(at)==4 && map.Level(end)==4 && !wet[map.Index(end)]
        && !map.HasFilledLevels(),"missing land exit on the junction site");
    Require(WaterBodyConnected(map,water.regions.front()) && water.regions.front().rims.size()==1,
        "edge site counted as an independent water hole");
    for (const auto edge : water.sharedEdges)
        Require(map.Contains(edge.high) && map.Contains(edge.Low()),"hidden edge registered as a shared shore");
    for (const auto& line : graph.Sections()) for (int k : {0,1})
        Require(line.EndLevel(k)==map.Level(line.Ends()[k].terminal),"stale road end on new ground");
}

// An immovable cut splits two equally small lobes from the same basin.
// One still has an open route through free space. The other can retreat
// only when it has no retained reach, native lock, hole or basin of its own.
void CheckSeparatedBanks(bool transpose)
{
    const HeightField map(84,84);
    const auto point=[&](int x,int y) { return transpose ? Point{y,x} : Point{x,y}; };
    const auto spans=[&](const std::set<Point>& cells) {
        Spans rows;
        for (auto p : cells) rows.push_back({p.y,p.x,p.x+1});
        return UnionRegionSpans(std::move(rows));
    };
    const auto rims=[&](const std::set<Point>& cells) {return OutlineRegionSpans(spans(cells),false);};
    std::set<Point> main;
    for (int x=80; x<=84; ++x) for (int y=79; y<=85; ++y) main.insert(point(x,y));
    const auto loose=point(86,84),reachable=point(86,81);
    auto split=main;
    split.insert({loose,reachable});
    auto open=split;
    open.insert(point(85,81));
    auto initial=open;
    initial.insert(point(85,84));
    auto original=rims(initial);
    WaterBody body{WaterKind::Lake,{},rims(split)};
    body.lakeBasins=original;
    std::vector<bool> pins(map.Extent()*map.Extent());
    const auto contacts=spans({point(80,81)});
    const auto isolated=[&] {
        return MapInterior(map,IsolatedBankReturns(map,body,original,rims(open),contacts,pins));
    };
    const auto fragment=isolated();
    Require(Covers(fragment,loose) && !Covers(fragment,reachable) && fragment.size()==1
        && fragment.front().past-fragment.front().first==1,"lost the repairable bank or kept the sealed tip");
    Require(IsolatedBankReturns(map,body,original,rims(open),{},pins).empty(),"invented a required contact");
    pins[map.Index(loose)]=true;
    Require(isolated().empty(),"retired a pinned bank");
    pins[map.Index(loose)]=false;
    body.tributaries={{loose}};
    Require(isolated().empty(),"retired a reach");
    body.tributaries.clear();
    body.lakeBasins=rims({loose});
    Require(isolated().empty(),"retired a complete basin");
    body.lakeBasins.clear();
    initial.erase(point(85,84));
    original=rims(initial);
    Require(isolated().empty(),"retired an original component");
    original=rims(main);
    Require(isolated().empty(),"retired a new projection");
    initial.insert(point(85,84));
    for (int x=86; x<92; ++x) for (int y=84; y<90; ++y) {
        const auto p=point(x,y);
        initial.insert(p);
        split.insert(p);
        open.insert(p);
    }
    original=rims(initial);
    body.rims=rims(split);
    Require(isolated().empty(),"retired an ordinary detached lobe");
}

int wmain(int argc,wchar_t** argv)
try {
    for (bool transpose : {false,true}) CheckSeparatedBanks(transpose);
    std::cout<<"PASS reachable and sealed returns, basins, reaches and fixed claims on both axes"<<std::endl;
    Require(argc==3,"expected theater and tiles");
    const auto rules=CliffRules::Load(argv[1],argv[2],false,true);
    CheckRiverBasinDrop(rules);
    CheckTerraceBank();
    CheckReturnWitness();
    for (bool shore : {false,true}) CheckInteriorTouch(shore);
    std::cout<<"PASS waterfall terrace shared bank and independent touching bends"<<std::endl;
    int turned=0,divides=0;
    for (int i=0; i<4; ++i) {
        CheckOpenDrop(rules,i,6+2*i,i==2);
        int single=0,paired=0;
        for (int width : {12,14,16,18,20}) {
            single+=CheckOpenDrop(rules,i,width,false);
            paired+=CheckOpenDrop(rules,i,width,true);
            divides+=3;
        }
        Require(single>0 && paired>0,"one orientation or tier never bent around a wide divider");
        turned+=single+paired;
    }
    Require(turned<divides,"short divider lost its straight projection");
    std::cout<<"PASS "<<turned<<" turned and "<<divides-turned
        <<" straight dividers, six sockets per opening, four directions and two tiers"<<std::endl;
    for (int d=0; d<4; ++d) for (bool above : {false,true}) CheckHeldBank(rules,d,above);
    std::cout<<"PASS late drop on a held bank, both reaches and four directions"<<std::endl;
    for (int direction=0; direction<4; ++direction) {
        CheckReservedDrop(rules,direction);
        for (int width=16;width<=20;++width) CheckDividerClearance(rules,direction,width);
    }
    std::cout<<"PASS 20 divided rivers with a free bend and a straight seat behind a fixed crossing"<<std::endl;
    std::cout<<"PASS fixed crossing, wet clearance, six sockets and both river ends on four orientations"<<std::endl;
    for (int direction=0; direction<4; ++direction) CheckWaterJoins(direction);
    for (int side=0; side<4; ++side) CheckOpeningFaces(side);
    std::cout<<"PASS retained outlet across two moving arms, four sides"<<std::endl;
    CheckOutletLocks();
    for (int side=0; side<4; ++side) CheckOutletTip(side);
    std::cout<<"PASS narrow outlets with moving and pinned opposite arms on four sides"<<std::endl;
    std::cout<<"PASS covered and retained ends with empty outlet fragments on four sides"<<std::endl;
    std::cout<<"PASS outlet tips, fixed mouths, protected cells, tributaries and lakes on four edges"<<std::endl;
    for (int side=0; side<4; ++side) CheckGeneratedMouth(side);
    std::cout<<"PASS generated river exits, locked and lake ends, dry notches on all four edges"<<std::endl;
    std::cout<<"PASS confluences, fixed mouths and occupied parent reaches"<<std::endl;
    for (bool turn : {false,true}) for (bool reverse : {false,true})
        for (int gap : {0,1,2}) CheckEndpointFaces(turn,reverse,gap);
    std::cout<<"PASS retained endpoint and both native faces, 0/1/2 cells, both axes and directions"<<std::endl;
    for (bool turn : {false,true}) for (int gap : {1,2}) CheckBoundaryMouth(turn,gap);
    std::cout<<"PASS connected diagonal mouths and conflicting footprints"<<std::endl;
    for (bool turn : {false,true}) for (bool reverse : {false,true}) CheckBayProjection(rules,turn,reverse);
    std::cout<<"PASS dry returns and bay behind an anchored contact"<<std::endl;
    for (bool turn : {false,true}) {
        CheckContactRings(rules,turn,false);
        for (bool locked : {false,true}) CheckContactRings(rules,turn,true,locked);
    }
    std::cout<<"PASS dry holes and shared cut tips, both axes, open and locked"<<std::endl;
    CheckMainlandSpans();
    CheckMovableCoast();
    std::cout<<"PASS movable bank fringe, physical mainland and disconnected controls"<<std::endl;
    CheckContactAtBoundary();
    for (int side=0; side<4; ++side) CheckStraightArm(side);
    std::cout<<"PASS declared straight joins and direct landings, three lengths in four directions"<<std::endl;
    for (int side=0; side<4; ++side) CheckSocketPlanes(side);
    std::cout<<"PASS socket upper and lower planes with translated decks, four directions"<<std::endl;
    for (bool river : {false,true}) CheckProjection(rules,river);
    std::cout<<"PASS projected dry seats and transverse strips, lake and valley"<<std::endl;
    for (bool turn : {false,true}) for (bool reverse : {false,true}) for (bool lock : {false,true})
        CheckFacingBank(rules,turn,reverse,lock);
    std::cout<<"PASS facing banks with dry seats and locked peers in four directions"<<std::endl;
    for (int side=0; side<4; ++side) for (bool fixed : {false,true}) CheckReturnArm(rules,side,fixed);
    for (int side=0; side<4; ++side) CheckReturnArm(rules,side,false,true);
    std::cout<<"PASS dry arms across a channel, facing cliff free and locked, separate inland wall, four rotations"<<std::endl;
    CheckSupportedBanks(rules);
    for (bool turn : {false,true}) CheckSeparatedArm(rules,turn);
    std::cout<<"PASS separated bank faces at a second fixed arm, both axes"<<std::endl;
    for (bool turn : {false,true}) for (int bias : {-1,0,1}) for (bool fixed : {false,true}) {
        const bool side=CheckThroughSupport(rules,turn,bias,fixed,false);
        Require(side==CheckThroughSupport(rules,turn,bias,fixed,true),"bank chosen by input order");
    }
    std::cout<<"PASS across both banks, free and fixed, four orientations and both arc orders"<<std::endl;
    for (bool turn : {false,true}) for (int bias : {-1,1})
        CheckThroughSupport(rules,turn,bias,false,false,true);
    std::cout<<"PASS flat seats beyond both banks, four directions"<<std::endl;
    for (bool turn : {false,true}) CheckUnionOwners(rules,turn);
    std::cout<<"PASS single active union, child, source and rejected edit on both axes"<<std::endl;
    for (bool turn : {false,true}) for (bool enough : {false,true}) CheckNestedUnion(rules,turn,enough);
    std::cout<<"PASS both sides of nested valley, merge area and rollback"<<std::endl;
    for (bool turn : {false,true}) for (bool lock : {false,true}) CheckAnchoredCut(rules,turn,lock);
    std::cout<<"PASS anchored cuts, both axes and protected banks"<<std::endl;
    for (bool excluded : {false,true}) CheckInnerBank(rules,excluded);
    std::cout<<"PASS inner lake, mandatory return and exclusion"<<std::endl;
    for (bool turn : {false,true}) for (bool reverse : {false,true}) CheckIslandFaces(rules,turn,reverse);
    std::cout<<"PASS adjacent and opposing island faces, both axes and directions"<<std::endl;
    const auto roads=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    CheckContactWidth();
    std::cout<<"PASS space for an intervening contact, both orders, four rotations and shared medium"<<std::endl;
    for (bool swap : {false,true}) for (bool flip : {false,true}) CheckNestedPerimeter(swap,flip);
    std::cout<<"PASS nested visible arcs with shared perimeter closures, four sectors"<<std::endl;
    for (int side=0;side<4;++side) CheckTurnBesideLanding(roads,side);
    std::cout<<"PASS turn beside an outer lane, straight and remote controls, four directions"<<std::endl;
    CheckDirectedOutlets();
    CheckCrossingIntervals(roads);
    CheckLongGuides();
    CheckGuideSamples();
    CheckPlanningAreas();
    CheckUncutRoads(roads);
    CheckPathIntervals();
    std::cout<<"PASS directed bridge intervals, partial cuts and adjacent landings"<<std::endl;
    CheckAnchoredFaces();
    std::cout<<"PASS anchor union retains only acquired faces, four directions"<<std::endl;
    CheckExposedHeights();
    std::cout<<"PASS exposed flat and sloping fixed seams, covered faces and rock on both cliffs, four rotations"<<std::endl;
    CheckSurfaceSeat(roads);
    std::cout<<"PASS standalone surface identity and four native contact directions"<<std::endl;
    CheckRoadStrips(roads);
    CheckOpenRows(roads);
    std::cout<<"PASS free ends retain the full declared native contact and release it with its owner"<<std::endl;
    CheckDistrictSwitches(roads);
    std::cout<<"PASS automatic highway density and genuine outlets"<<std::endl;
    for (int side=0; side<4; ++side) for (bool raised : {false,true}) CheckHeadReturn(roads,side,raised);
    std::cout<<"PASS mixed abutments, retained opposite walls and raised neighbours, four rotations"<<std::endl;
    for (int side=0; side<4; ++side) {
        for (bool paved : {false,true}) for (bool wet : {false,true}) CheckHeadSpan(roads,side,paved,wet);
        CheckAdjacentHeads(roads,side,false,false);
        CheckAdjacentHeads(roads,side,true,false);
        CheckAdjacentHeads(roads,side,true,true);
    }
    std::cout<<"PASS physical walls, mixed banks, exact and one-row-short spans, four rotations"<<std::endl;
    std::cout<<"PASS mixed heads, free, displaced and obstructed sockets on one island, four rotations"<<std::endl;
    for (int side=0; side<4; ++side) for (bool declared : {false,true}) CheckLowerAccess(roads,side,declared);
    std::cout<<"PASS dry approach beyond upper growth, four rotations and undeclared controls"<<std::endl;
    for (int side=0; side<4; ++side) CheckInlet(side);
    std::cout<<"PASS joint return, open inlet and transferable channel, four rotations"<<std::endl;
    for (int side=0; side<4; ++side) for (bool narrow : {true,false}) CheckBankSweep(roads,side,narrow);
    std::cout<<"PASS third face, yielding bank and level arm, four rotations"<<std::endl;
    std::cout<<"PASS disjoint exposure of two banks of the same river, four rotations and two widths"<<std::endl;
    for (int side=0; side<4; ++side) for (int n : {4,6,16}) CheckExitArm(roads,side,n);
    std::cout<<"PASS short and long arms to map exits, four rotations"<<std::endl;
    CheckInteriorLandings(roads);
    for (int side=0; side<4; ++side) for (int reach : {5,6}) CheckHeadFaces(roads,side,reach);
    std::cout<<"PASS four junction approaches, retained first water row and missing low face"<<std::endl;
    for (int side=0; side<4; ++side) for (bool reverse : {false,true}) for (bool locked : {false,true})
        CheckFlank(roads,side,reverse,locked);
    std::cout<<"PASS four lateral bank directions, both sides and a protected corner"<<std::endl;
    for (int side=0; side<4; ++side) CheckOpenContactCuts(side,roads);
    std::cout<<"PASS 12 incident walls and 12 rejected source edits, eight bidirectional sockets"<<std::endl;
    std::cout<<"PASS three editable arms, retained level and bank ownership, four rotations"<<std::endl;
    for (bool swap : {false,true}) CheckJoinedReturn(roads,swap);
    std::cout<<"PASS dry neighbour joins before transition binding, two orientations"<<std::endl;
    for (bool swap : {false,true}) for (bool merge : {false,true}) CheckContactUnion(roads,swap,merge);
    std::cout<<"PASS pending transition bodies, socket clearance and released cells"<<std::endl;
    std::cout<<"PASS delayed contact union, two orientations and unmerged controls"<<std::endl;
    for (bool swap : {false,true}) for (bool wet : {false,true}) CheckSupportBank(roads,swap,wet);
    std::cout<<"PASS natural mixed river supports and dry controls on both axes"<<std::endl;
    for (bool turn : {false,true}) for (bool far : {false,true}) for (bool pinned : {false,true})
        CheckWallPocket(roads,turn,far,pinned);
    std::cout<<"PASS newly exposed corners and existing dry pockets, four directions, pinned and free"<<std::endl;
    for (bool turn : {false,true}) CheckNestedWalls(turn);
    for (bool turn : {false,true}) for (bool reverse : {false,true}) CheckIndependentWalls(roads,turn,reverse);
    std::cout<<"PASS separate depression and terrace, both deck axes and owner orders"<<std::endl;
    CheckPhysicalClaims();
    std::cout<<"PASS direct footprints on both media and reserved socket clearance"<<std::endl;
    for (int side=0; side<4; ++side) CheckNearBank(roads,side);
    for (int side=0; side<2; ++side) CheckNearBank(roads,side,true);
    std::cout<<"PASS two existing islands united by a crossing on either axis"<<std::endl;
    std::cout<<"PASS three bridge heads and a shared existing bank, four rotations"<<std::endl;
    for (int side=0; side<4; ++side) CheckLowSeat(roads,side);
    std::cout<<"PASS transverse junction on a low island, four rotations"<<std::endl;
    for (int side=0; side<4; ++side) {
        CheckShortArm(roads,side,5,4);
        CheckShortArm(roads,side,12,0);
        for (bool pin : {false,true}) CheckShortArm(roads,side,12,0,true,pin);
    }
    std::cout<<"PASS short and long approaches, displaced and pinned banks under a deck, four rotations"<<std::endl;
    for (bool design : {false,true}) {
        for (int x : {120,280}) for (int side : {0,2}) CheckEdgeSupport(roads,x,side,design);
        std::cout<<"PASS open junction shores in all four sectors, design="<<design<<std::endl;
    }
    for (bool high : {false,true}) CheckReceivingLake(rules,high);
    std::cout<<"PASS receiving lake with low and high islands, missing lake and severed inlet"<<std::endl;
    for (bool turn : {false,true}) for (bool high : {false,true}) CheckChannelIsland(rules,turn,high);
    std::cout<<"PASS connected river islands, both levels and axes, protected mouths and rejected cut"<<std::endl;
    CheckWaterSupport(rules);
    std::cout<<"PASS sea support, area accounting, isolated river, river cut and mouth"<<std::endl;
    for (int i=0; i<4; ++i) {
        CheckDrop(rules,i,6+2*i,i==2);
        CheckDrop(rules,i,14,false);
    }
    CheckContact(rules,true);
    CheckContact(rules,false);
    CheckSharedWaterAllowance(rules);
    CheckIslands(rules);
    return 0;
} catch (const std::exception& error) {
    std::cerr<<error.what()<<std::endl;
    return 1;
}

#else
// Supply frozen input polygons to a separate test build of the normal CLI.
// The production planning operations, port confirmation and all later stages
// run unchanged. No testing switch is compiled into the distributed CLI.
namespace NewGenerator {
WaterPlan FrozenWater(const HeightField& map,int,int,std::uint32_t,std::span<const StartPlan::Slot>,int)
{
#if defined(FROZEN_UPPER_LAKE)
    return UpperLake(map);
#elif defined(FROZEN_ISLAND)
    // Original directed curves from the archived 871115102 case. Only
    // invisible outer joins close the open banks outside the map diamond.
    std::ifstream input(std::filesystem::path(__FILEW__).parent_path()/"Fixtures"/"river-island-curves.txt");
    input.exceptions(std::ios::failbit|std::ios::badbit);
    WaterPlan plan;
    int count;
    input>>count>>plan.target;
    const auto path=[&]() {
        std::size_t size;
        input>>size;
        std::vector<Point> points(size);
        for (auto& p : points) input>>p.x>>p.y;
        return points;
    };
    for (int i=0; i<count; ++i) {
        WaterBody body{};
        body.course=path();
        body.kind=body.course.empty() ? WaterKind::Lake : WaterKind::River;
        int branches,rims;
        input>>branches;
        while (branches--) body.tributaries.push_back(path());
        input>>rims;
        while (rims--) body.rims.push_back(ReadFixtureRing(input));
        Require(PlanBody(map,plan,std::move(body))>0,"invalid frozen water region");
    }
    return plan;
#else
#if defined(FROZEN_VALLEY)
    auto original=Body(map,Valley().first,WaterKind::River);
    for (int v=104; v<300; v+=16) original.regions.front().course.push_back({v,v});
#elif defined(FROZEN_LAKE)
    auto original=Body(map,Lake().first,WaterKind::Lake);
#else
    auto original=CrossMapRiver(map,2,10);
#endif
    WaterPlan checked;
    checked.target=original.area;
#ifdef FROZEN_RIVER_BANKS
    // The divider fixture specifies a ten-cell wet cross-section.
    // Retain the authored banks. The companion survey fixture also
    // runs the ordinary macro-shaping step on the very same input.
    checked=std::move(original);
#else
    Require(PlanBody(map,checked,std::move(original.regions.front()))>0,"invalid frozen bank");
#endif
#ifdef FROZEN_TIERS_LAKE
    WaterBody lake{};
    lake.kind=WaterKind::Lake;
    lake.rims=PlanLakeRims({102,200},86,84,4);
    Require(PlanBody(map,checked,std::move(lake))>0,"lake beside the tiered river");
    checked.target=checked.area-200;
#endif
    return checked;
#endif
}

// Both planning entry points must see the same frozen polygons.
WaterPlan FrozenWater(const HeightField& map,int density,int cliffs,std::uint32_t seed,
    StartPlan& settlement,int area,RegionalPlan&,int)
{
    return FrozenWater(map,density,cliffs,seed,settlement.slots,area);
}

#if defined(FROZEN_VALLEY) || defined(FROZEN_LAKE) || defined(FROZEN_UPPER_LAKE)
std::vector<RegionGuide> FrozenRelief(HeightField&,int,std::uint32_t,int,
    std::vector<RegionGuide> initial,const ContactPlanner& contacts,FreeComposition*)
{
#if defined(FROZEN_UPPER_LAKE)
    std::vector<RegionGuide> fragments{UpperSupport()};
#elif defined(FROZEN_VALLEY)
    auto fragments=contacts(Valley().second);
    Require(fragments.size()==2,"river must split the plateau");
#else
    auto fragments=contacts(Lake().second);
    Require(fragments.size()==1,"lost the plateau between lake inlets");
#endif
    for (auto& fragment : fragments) fragment.source=initial.size();
    initial.insert(initial.end(),fragments.begin(),fragments.end());
    return initial;
}
#endif
}
#endif
