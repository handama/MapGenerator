#include "MapCurves.h"

#include <stdexcept>

namespace NewGenerator
{
const Contour& MapCurves::Boundary(std::size_t id) const
{
    if (paved) return paved->contours.at(id);
    const auto count=terrain.relief.size();
    return id<count ? terrain.relief[id] : terrain.water.shores.at(id-count);
}

CurveArrangement MapCurves::Arrangement() const
{
    const auto& water=terrain.water;
    if (paved) return {terrain.levels,paved->contours,water.BoundarySeams()};
    return {terrain.levels,terrain.Boundaries(),water.BoundarySeams(),{},water.RetainedEndpoints(terrain.levels)};
}

static void RefreshCut(CurveConnection& link,const Contour& line)
{
    if (link.Through()) link.cut=LocateFixedCurveCut(line,link.ports);
    else {
        const int station=link.Uses(1) ? -1 : int(line.Edges().size());
        link.cut={station,station};
    }
}

PavingPlan& MapCurves::Accept(PavingPlan result)
{
    auto& map=terrain.levels;
    auto curves=map.Curves();
    for (auto& [key,line] : curves) if (key.family==CurveId::Boundary) {
        const auto& actual=result.contours.at(key.index);
        line.stations=int(actual.Edges().size());
        line.closed=actual.closed;
        for (auto& link : line.links) {
            RefreshCut(link.arc,actual);
            ConfirmCurveConnection(map,actual,link.arc);
        }
    }
    map.fixtures.Connect(std::move(curves));
    return paved.emplace(std::move(result));
}

void MapCurves::Connect(const RampPlan& plan,const PathBridges& spans,std::span<const WaterBridgePlacement> bridges)
{
    auto& map=terrain.levels;
    const auto& water=terrain.water;
    FixtureLayout::Curves curves;
    for (std::size_t i=0; i<terrain.relief.size()+water.shores.size(); ++i) {
        const auto& guide=Boundary(i);
        curves[{CurveId::Boundary,i}]={int(guide.Edges().size()),guide.closed};
    }
    const auto bind=[&](FixtureId id,std::size_t port,CurveConnection arc) {
        if (paved) RefreshCut(arc,Boundary(arc.contour));
        ConfirmCurveConnection(map,Boundary(arc.contour),arc);
        curves.at({CurveId::Boundary,arc.contour}).links.push_back({id,port,arc});
    };
    // A passage and its two wall sockets belong to the same physical
    // object. A node number is only an address within the path graph.
    std::map<std::size_t,FixtureId> passages;
    const auto passage=[&](std::size_t node,FixtureId owner) {
        if (!passages.emplace(node,owner).second) throw std::logic_error("two fixtures own a path node");
    };
    for (std::size_t i=0; i<plan.ramps.size(); ++i) {
        const auto& ramp=plan.ramps[i];
        const FixtureId id{FixtureId::Ramp,i};
        if (ramp.pathNode) passage(*ramp.pathNode,id);
        bind(id,0,RampConnection(ramp));
    }
    for (std::size_t i=0; i<bridges.size(); ++i) for (std::size_t bank : {0u,1u}) {
        auto arc=bridges[i].banks[bank];
        arc.contour+=terrain.relief.size();
        bind({FixtureId::WaterBridge,i},2*bank,arc);
    }
    for (const auto& span : spans.spans) {
        const auto owner=span.fixture.value();
        passage(span.node,owner);
        if (span.span.elevated) for (std::size_t bank=0; bank<span.banks.size(); ++bank)
            bind(owner,2*bank,spans.heads.at(span.firstHead.value()+bank).arc.connection);
    }
    for (std::size_t i=0; i<water.junctions.size(); ++i) {
        const auto& junction=water.junctions[i];
        for (std::size_t port=0; port<junction.bindings.size(); ++port)
            bind({FixtureId::Junction,i},port,junction.bindings[port]);
    }
    if (paths) for (const auto& path : paths->Sections()) {
        const auto section=path.Section();
        auto& curve=curves[{CurveId::Path,path.Id()}];
        curve.stations=int(path.Guide().size());
        curve.closed=path.Closed();
        for (int i : {0,1}) if (const auto& end=section.ends[i]; end.fixed) {
            const auto node=section.nodes[i];
            const auto found=passages.find(node);
            const auto id=found==passages.end() ? FixtureId{FixtureId::PathNode,node} : found->second;
            const auto mouth=end.Mouth();
            const int cut=i ? curve.stations : 0;
            const auto side=i ? CurveConnection::End::Finish : CurveConnection::End::Start;
            curve.links.push_back({id,end.port,{path.Id(),path.EndLevel(i),{cut,cut},{mouth,mouth},0,0,side},end.IsStop()});
        }
    }
    map.fixtures.Connect(std::move(curves));
}
}
