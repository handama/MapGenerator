// Clearance at a flat bank is shared. Hold the road and project the
// divider, then hold the divider and project the end of a road instead.
#include "IslandHighways.cpp"
#include "FixedSpaceProjection.h"
#include "JunctionPlan.h"
#include <iostream>
#include <cmath>

using namespace NewGenerator;
namespace {
Point Shift(Point step,int n) { return {step.x*n,step.y*n}; }

int Gap(const FixedSpace& bank,const std::set<Point>& lane) {
    int gap=100;
    for (auto p:bank.room.flatArms) for (auto q:lane)
        gap=std::min(gap,std::abs(p.x-q.x)+std::abs(p.y-q.y));
    return gap;
}

struct Results {
    int total=0,fail=0,changed=0,controls=0;
    void Require(bool ok,bool moved,bool control) {
        ++total;
        fail+=!ok;
        changed+=moved;
        controls+=control;
    }
    bool Report(const char* name) {
        std::cout<<name<<" checked="<<total<<" failed="<<fail<<" moved="<<changed<<" controls="<<controls<<"\n";
        return !fail && changed && controls;
    }
};

void FixedBank(const CliffRules& rules,Results& results)
{
    TerrainPlan land{HeightField(110,110)};
    DescribeRegionLevels({{}},land.levels);
    const Point at{110,110};
    for (int axis=0;axis<4;++axis) for (int wing:{-1,1})
        for (int length:{BankApproach::ArmRows,14,27,40}) for (int distance:{4,5,6,8}) {
            const auto along=Direction[axis],cross=Direction[(axis+wing+4)%4];
            const CliffPort mouth{at,axis,CliffPort::Center};
            std::set<Point> limit;
            for (int i=-2;i<=2;++i) limit.insert(at+Shift(along,length+1)+Shift(cross,i));
            const auto open=ProjectBankStop(land,mouth,0,{},limit,rules);
            if (!open) throw std::runtime_error("missing baseline stop");
            const auto root=open->terminal+Shift(along,CliffPortApproach)+Shift(cross,distance);
            CliffPort port{root,axis^2,1};
            if (Direction[CliffOutward(port)]==cross) port.side=2;
            FixedSpace fixed;
            fixed.Occupy(root);
            fixed.ReservePort(port,0,0,{},true);
            const auto stop=ProjectBankStop(land,mouth,0,fixed,limit,rules);
            if (!stop) throw std::runtime_error("dropped the road");
            const auto gap=[&](const PathEnd& end){
                std::set<Point> cells;
                for (const auto& frame:end.fixed->frames) cells.insert(end.Origin()+frame.offset);
                return Gap(fixed,cells);
            };
            const int original=gap(*open);
            const int available=length-BankApproach::ArmRows;
            // The complete width of the cap is translated away from
            // the corner. Stop at the furthest clear station if one fits.
            const int needed=std::max(0,FixedSpaceProjection::TurnReach+1-original);
            const int move=needed<=available ? needed : 0;
            results.Require(stop->terminal==open->terminal-Shift(along,move)
                    && (move==0 || gap(*stop)>FixedSpaceProjection::TurnReach),
                stop->terminal!=open->terminal,move==0);
        }
}

WaterPlan Channel(const HeightField& map,int side,int width)
{
    std::vector<RegionSpan> channel;
    const auto xy=[&](int u,int v) {
        const int across=200+int(std::round(3*std::sin(v*.045)))+u;
        return side%2 ? Point{v,across} : Point{across,v};
    };
    for (int v=0;v<=400;++v) for (int u=0;u<width;++u) {
        auto p=xy(u-width/2,v);
        channel.push_back({p.y,p.x,p.x+1});
    }
    WaterPlan water;
    auto& body=water.regions.emplace_back();
    body.kind=WaterKind::River;
    body.system=1;
    body.rims=OutlineRegionSpans(UnionRegionSpans(std::move(channel)),false);
    for (int v=2;v<=398;v+=5) body.course.push_back(xy(0,v));
    if (side==0 || side==3) std::ranges::reverse(body.course);
    RebuildWaterGuides(map,water);
    water.target=water.area;
    return water;
}

void FixedRoad(const CliffRules& rules,Results& results)
{
    const HeightField map(200,200);
    for (int side=0;side<4;++side) for (int width:{6,8,10}) {
        const auto source=Channel(map,side,width);
        auto reference=source;
        PlanWaterfalls(map,reference,rules,100,2);
        if (reference.junctions.empty()) throw std::runtime_error("missing reference divider "+std::to_string(side)+"/"+std::to_string(width));
        const auto& site=reference.junctions.front();
        const auto space=site.Space();
        if (space.room.flatArms.empty()) throw std::runtime_error("missing exposed sockets");
        // A three-lane perpendicular road ends beside one of the banks.
        // Its last row is free to abut an ordinary reach beyond the turn.
        for (int sign:{-1,1}) for (int gap:{2,3,4,6}) {
            const auto step=Direction[side];
            const auto wing=Direction[(side+sign+4)%4];
            const auto rank=[&](Point p){return std::pair{p.x*step.x+p.y*step.y,p.x*wing.x+p.y*wing.y};};
            const auto last=*std::ranges::max_element(space.room.flatArms,{},rank);
            std::set<Point> lane;
            for (int i=0;i<3;++i) for (int j=0;j<4;++j) lane.insert(last+Shift(step,gap+i)+Shift(wing,j));
            FixedSpace road;
            road.landings.Add(site.datum,{lane.begin(),lane.end()});
            auto proposal=source;
            auto levels=PlanWaterfalls(map,proposal,rules,100,2,road);
            if (proposal.junctions.size()!=reference.junctions.size() || levels.size()!=2) throw std::runtime_error("lost a contact");
            const auto& result=*std::ranges::min_element(proposal.junctions,{},[&](const auto& j) {
                const auto delta=j.origin-site.origin;
                return (j.shape!=site.shape ? map.Extent() : 0)+std::abs(delta.x)+std::abs(delta.y);
            });
            if (result.shape!=site.shape || !road.Fits(result.Space())) throw std::runtime_error("bad footprint");
            const bool far=Gap(space,lane)>FixedSpaceProjection::TurnReach;
            const bool moved=result.origin!=site.origin;
            HeightField check=map;
            auto cliffs=ReliefArcs(DescribeRegionLevels(levels,check),proposal);
            BindJunctions(check,proposal.junctions,cliffs,proposal.shores);
            if (result.bindings.size()!=site.shape->sockets.size()) throw std::runtime_error("dropped port");
            results.Require(Gap(result.Space(),lane)>FixedSpaceProjection::TurnReach && (!far || !moved),moved,far);
        }
    }
}
}

int wmain(int argc,wchar_t** argv)
try {
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    Results bank,road;
    FixedBank(rules,bank);
    const bool ok=bank.Report("bank stop");
    FixedRoad(rules,road);
    return !(road.Report("divider") && ok);
} catch (const std::exception& e) {
    std::cerr<<"invalid exercise: "<<e.what()<<"\n";
    return 2;
}
