#include "WalkConnectivity.h"
#include "BoundaryRules.h"
#include "../ContourSolver.h"

#include <algorithm>
#include <fstream>
#include <functional>
#include <ostream>
#include <queue>

namespace NewGenerator
{
template<class ReadLevel>
LocalWalkGraph::LocalWalkGraph(const MapDomain& domain,std::span<const RampPlacement> ramps,ReadLevel readLevel)
    : domain_(domain),levels_(static_cast<std::size_t>(domain.Extent())*domain.Extent(),MapDomain::Outside),
      neighbors_(levels_.size()),crossings_(levels_.size())
{
    for (int y=0; y<domain_.Extent(); ++y) for (int x=0; x<domain_.Extent(); ++x) {
        const Point at{x,y};
        if (!domain_.Contains(at)) continue;
        const auto index=Index(at);
        levels_[index]=PlayableLevel(at,readLevel(at,index));
        for (std::size_t d=0; d<Direction.size(); ++d) {
            const auto near=at+Direction[d];
            neighbors_[index][d]=domain_.Contains(near) ? Index(near) : -1;
        }
    }
    for (const auto& ramp : ramps) if (const auto length=RampWalkLength(domain_,ramp)) {
        // Winding ramps can have walkable clear tiles between their landings.
        // Split the crossing there so their flats also join the correct region.
        int previous=Index(ramp.origin+ramp.shape->upperLanding),level=ramp.datum+4,first=0;
        const auto connect=[&](Point at,int elevation,int station) {
            const int next=Index(at);
            if (previous!=next) {
                crossings_[previous].push_back({next,station-first,level,elevation});
                crossings_[next].push_back({previous,station-first,elevation,level});
            }
            previous=next;
            level=elevation;
            first=station;
        };
        const auto& shape=*ramp.shape;
        for (int i=1; i<*length && !shape.walk.empty(); ++i) {
            const auto frame=std::ranges::find(shape.frames,shape.walk[i],&RampFrame::offset);
            if (frame!=shape.frames.end() && !frame->tile && !frame->slope)
                connect(ramp.origin+frame->offset,ramp.datum+frame->elevation,i);
        }
        connect(ramp.origin+shape.lowerLanding,ramp.datum,*length);
    }
}

LocalWalkGraph::LocalWalkGraph(const HeightField& ground,const CurveRegionValues& wet,std::span<const RampPlacement> ramps)
    : LocalWalkGraph(ground,ramps,[&](Point at,int index) { return GroundLevel({ground.Level(at),wet.empty() ? 0 : wet[index]}); })
{
    // The fixed tread replaces the projected dry region. Only native clear
    // flats can also be reached laterally from the surrounding ground.
    for (const auto& ramp : ramps) for (const auto& frame : ramp.shape->frames)
        SetLevel(ramp.origin+frame.offset,!frame.tile && !frame.slope
            ? ramp.datum+frame.elevation : MapDomain::Outside);
}

LocalWalkGraph::LocalWalkGraph(const MapDomain& domain,std::span<const int> walkable,std::span<const RampPlacement> ramps)
    : LocalWalkGraph(domain,ramps,[&](Point,int index) { return walkable[index]; })
{
}

int LocalWalkGraph::PlayableLevel(Point at,int level) const
{
    return domain_.InsideLocalSize(at,level) ? level : MapDomain::Outside;
}

void LocalWalkGraph::SetLevel(Point at,int level)
{
    if (domain_.Contains(at)) levels_[Index(at)]=PlayableLevel(at,level);
}

int LocalWalkGraph::GroundLevel(BoundarySurfaceCell cell)
{
    return cell.waterOwner ? MapDomain::Outside : cell.level;
}

int LocalWalkGraph::FrameLevel(const CliffFrame& frame,int datum)
{
    return IsWalkableBoundaryFrame(frame) ? datum+frame.elevation : MapDomain::Outside;
}

int LocalWalkGraph::Distance(std::span<const Point> starts,std::span<const Point> goals,int limit,std::span<const int> blocked)
{
    reached_.resize(Size());
    distances_.resize(Size());
    if (++traversal_==0) {
        std::ranges::fill(reached_,0);
        ++traversal_;
    }
    using Visit=std::pair<int,int>;
    std::priority_queue<Visit,std::vector<Visit>,std::greater<>> queue;
    const auto visit=[&](int at,int distance) {
        if ((limit>=0 && distance>limit) || std::ranges::find(blocked,at)!=blocked.end()) return;
        if (reached_[at]==traversal_ && distances_[at]<=distance) return;
        reached_[at]=traversal_;
        distances_[at]=distance;
        queue.emplace(distance,at);
    };
    for (const auto start : starts)
        if (domain_.Contains(start) && Level(Index(start))!=MapDomain::Outside) visit(Index(start),0);
    while (!queue.empty()) {
        const auto [distance,at]=queue.top();
        queue.pop();
        if (distance!=distances_[at]) continue;
        if (std::ranges::any_of(goals,[&](Point goal) { return domain_.Contains(goal) && Index(goal)==at; })) return distance;
        if (distance==limit) continue;
        VisitOpenSteps(at,[&](Step step) { visit(step.peer,distance+step.length); return false; });
    }
    return -1;
}

WalkConnectivity::WalkConnectivity(const HeightField& ground,const CurveRegionValues& wet,const TerrainDraft& fixed,
    std::span<const RampPlacement> ramps,
    std::span<const WaterBridgePlacement> bridges)
    : fixed_(fixed)
{
    if (bridges.empty()) return;
    auto& graph=graph_.emplace(ground,wet,ramps);
    for (int y=0; y<ground.Extent(); ++y) for (int x=0; x<ground.Extent(); ++x) {
        const Point at{x,y};
        if (!ground.Contains(at)) continue;
        const auto index=graph.Index(at);
        if (!fixed.keyFrames[index]) continue;
        const auto& cell=fixed.cells[index];
        const int level=(!cell.tile && !cell.slope) || (fixed.supportsShoreApron[index] && fixed.walkableFrames[index])
            ? cell.elevation : MapDomain::Outside;
        graph.SetLevel(at,level);
    }
    for (const auto& bridge : bridges) {
        WaterBridgeRoute route(ground,bridge);
        const auto issue=route.Issue(graph);
        if (issue.empty()) bridgeRoutes_.push_back(route);
        else bridgeIssuesAtStart_.push_back({route.FirstLanding(),route.LastLanding(),issue});
    }
}

void WalkConnectivity::AddGroundChange(Changes& proposed,Point at,BoundarySurfaceCell cell) const
{
    if (!fixed_.keyFrames[graph_->Index(at)]) proposed[at]=LocalWalkGraph::GroundLevel(cell);
}

std::optional<WalkRejection> WalkConnectivity::Accept(const Changes& proposed,Changes& previous)
{
    auto& graph=*graph_;
    for (const auto& [at,level] : proposed) {
        const auto index=graph.Index(at);
        const int next=graph.PlayableLevel(at,level);
        if (next==graph.Level(index)) continue;
        previous.emplace(at,graph.Level(index));
        graph.SetLevel(at,next);
    }
    for (const auto& bridge : bridgeRoutes_) {
        if (std::ranges::none_of(previous,[&](const auto& entry) { return bridge.CouldChangeAt(entry.first); })) continue;
        ++bridgeChecks_;
        const auto issue=bridge.Issue(graph);
        if (issue.empty()) continue;
        ++bridgeRejections_;
        Undo(previous);
        previous.clear();
        return WalkRejection{bridge.FirstLanding(),bridge.LastLanding(),issue};
    }
    return {};
}

void WalkConnectivity::Undo(const Changes& previous)
{
    for (const auto& [at,level] : previous) graph_->SetLevel(at,level);
}

void WalkConnectivity::Report(std::ostream& output) const
{
    output << "water-bridge-checks\t" << bridgeChecks_ << "\nrejected-water-bridge-routes\t" << bridgeRejections_ << '\n';
    for (const auto& bridge : bridgeIssuesAtStart_)
        output << "confirmed-water-bridge-issue\t" << bridge.first.x << '\t' << bridge.first.y
            << '\t' << bridge.last.x << '\t' << bridge.last.y << '\t' << bridge.reason << '\n';
}

ConnectivityReport ReportConnectivity(const MapDomain& domain,std::span<const int> walkable,
    std::span<const RampPlacement> ramps,std::span<const MainCliffAccess> targets,const std::filesystem::path& stages)
{
    // Count walkable flats only. Sloping treads contribute connections.
    LocalWalkGraph graph(domain,walkable,ramps);
    ConnectivityReport result;
    std::ofstream regions,links;
    if (!stages.empty()) {
        regions.exceptions(std::ios::failbit|std::ios::badbit);
        links.exceptions(std::ios::failbit|std::ios::badbit);
        regions.open(stages/"walk-regions.tsv");
        links.open(stages/"walking-connectivity.tsv");
        regions << "component\tflat-cells\tx\ty\tlevel\n";
        links << "contour\tupper-x\tupper-y\tlower-x\tlower-y\tupper-component\tlower-component\tstatus\n";
    }
    std::vector<std::size_t> label(graph.Size());
    std::vector<int> queue;
    for (int at=0; at<static_cast<int>(graph.Size()); ++at) {
        if (graph.Level(at)==MapDomain::Outside || label[at]) continue;
        label[at]=++result.components;
        queue.assign(1,at);
        for (std::size_t i=0; i<queue.size(); ++i)
            graph.VisitOpenSteps(queue[i],[&](LocalWalkGraph::Step step) {
                if (!label[step.peer]) {
                    label[step.peer]=result.components;
                    queue.push_back(step.peer);
                }
                return false;
            });
        const auto flats=queue.size();
        if (flats>=MinimumConnectedRegionArea) ++result.majorComponents;
        if (regions.is_open()) regions << result.components << '\t' << flats << '\t'
            << at%domain.Extent() << '\t' << at/domain.Extent() << '\t' << graph.Level(at) << '\n';
    }
    for (const auto& link : targets) {
        const auto a=label[graph.Index(link.upper)],b=label[graph.Index(link.lower)];
        const char* status="connected";
        if (!a || !b) { ++result.unavailable; status="endpoint-blocked"; }
        else if (a!=b) { ++result.disconnected; status="disconnected"; }
        if (links.is_open()) links << link.contour << '\t' << link.upper.x << '\t' << link.upper.y
            << '\t' << link.lower.x << '\t' << link.lower.y << '\t' << a << '\t' << b << '\t' << status << '\n';
    }
    return result;
}
}
