// Directed planning fixtures. Link against Release objects except the CLI entry.
#include "JunctionPlan.h"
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

WaterPlan Body(const HeightField& map,Spans spans,WaterKind kind)
{
    WaterPlan result;
    result.reserve.resize(map.Extent()*map.Extent());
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
    plan.reserve.resize(map.Extent()*map.Extent());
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
    CheckBindings(map,water,levels);
}

void CheckContact(const CliffRules& rules,bool river)
{
    HeightField map(200,200);
    auto [spans,high]=river ? Valley() : Lake();
    auto input=Body(map,std::move(spans),river ? WaterKind::River : WaterKind::Lake);
    WaterPlan water;
    water.reserve.resize(map.Extent()*map.Extent());
    Require(PlanBody(map,water,std::move(input.regions.front()))>0,"invalid source for contact");
    auto plan=PlanContacts(map,water,rules);
    if (!river) {
        Spans narrow,excess;
        for (int y=140; y<200; ++y) narrow.push_back({y,177,185});
        for (int y=140; y<232; ++y) excess.push_back({y,159,229});
        Require(plan(narrow).empty() && plan(excess).empty(),"short or excessive incursion");
        Require(water.junctions.empty() && water.sharedEdges.empty(),"rejected cut changed the plan");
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
    Require(water.junctions.size()==(nested ? 2u : 1u),"wrong tier count");
    for (std::size_t i=0; i<water.junctions.size(); ++i) {
        const auto& structure=water.junctions[i];
        Require(structure.shape->direction==direction && structure.shape->width==width+2,"wrong native shape");
        Require(terraces[i+1].parent==i && terraces[i+1].heightDifference==4,"incorrect nesting");
        Require(water.regions[i+1].level==4*int(i+1) && water.regions[i+1].system==1,"lost system");
    }
    CheckBindings(map,water,terraces);
}

int wmain(int argc,wchar_t** argv)
try {
    Require(argc==3,"expected theater and tiles");
    const auto rules=CliffRules::Load(argv[1],argv[2],false,true);
    for (int i=0; i<4; ++i) CheckDrop(rules,i,6+2*i,i==2);
    CheckContact(rules,true);
    CheckContact(rules,false);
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
WaterPlan FrozenWater(const HeightField& map,int,int,std::uint32_t)
{
#if defined(FROZEN_UPPER_LAKE)
    return UpperLake(map);
#elif defined(FROZEN_ISLAND)
    // Original directed curves from the archived 871115102 case. Only
    // invisible outer joins close the open banks outside the map diamond.
    std::ifstream input(std::filesystem::path(__FILEW__).parent_path()/"Fixtures"/"river-island-curves.txt");
    input.exceptions(std::ios::failbit|std::ios::badbit);
    WaterPlan plan;
    plan.reserve.resize(map.Extent()*map.Extent());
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
        while (rims--) {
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
            Require(at==edges.front().Start(),"open frozen ring");
            body.rims.emplace_back(0,true,std::move(edges));
        }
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
    checked.reserve.resize(map.Extent()*map.Extent());
    checked.target=original.area;
    Require(PlanBody(map,checked,std::move(original.regions.front()))>0,"invalid frozen bank");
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

#if defined(FROZEN_VALLEY) || defined(FROZEN_LAKE) || defined(FROZEN_UPPER_LAKE)
std::vector<RegionGuide> FrozenRelief(const HeightField&,int,std::uint32_t,const std::vector<bool>&,int,
    std::vector<RegionGuide> initial,const ContactPlanner& contacts)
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
