#include "WalkConnectivity.h"
#include "BoundaryRules.h"
#include "RampGeometry.h"
#include "../ContourSolver.h"

#include <algorithm>
#include <fstream>
#include <functional>
#include <ostream>
#include <queue>

namespace NewGenerator
{
LocalWalkGraph::LocalWalkGraph(const MapDomain& domain,std::span<const RampPlacement> ramps)
    : domain_(domain),neighbors_(static_cast<std::size_t>(domain.Extent())*domain.Extent()),
      crossings_(neighbors_.size(),-1)
{
    for (int y=0; y<domain_.Extent(); ++y) for (int x=0; x<domain_.Extent(); ++x) {
        const Point at{x,y};
        if (!domain_.Contains(at)) continue;
        const auto index=Index(at);
        for (std::size_t d=0; d<Direction.size(); ++d) {
            const auto near=at+Direction[d];
            neighbors_[index][d]=domain_.Contains(near) ? Index(near) : -1;
        }
    }
    for (const auto& ramp : ramps) if (const auto length=RampWalkLength(domain_,ramp)) {
        // Winding ramps can have walkable clear tiles between their landings.
        // Split the crossing there so their flats also join the correct region.
        Point previous=ramp.origin+ramp.shape->upperLanding;
        int level=ramp.datum+4,first=0;
        const auto connect=[&](Point at,int elevation,int station) {
            Connect(previous,level,at,elevation,station-first);
            previous=at;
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
    : LocalWalkGraph(ground,ramps)
{
    guides_.emplace(Guides{ground,wet,{}});
    for (const auto& ramp : ramps)
        guides_->frames.AddSections(ramp.origin,ramp.shape->frames,[&](const RampFrame& f) {
            return !f.tile && !f.slope ? ramp.datum+f.elevation : MapDomain::Outside;
        });
}

int LocalWalkGraph::Guides::At(Point at,int index) const
{
    if (const auto frame=frames.Plane(at)) return *frame;
    return GroundLevel({land.Level(at),water.empty() ? 0 : water[index]});
}

int LocalWalkGraph::Level(int index) const
{
    if (!guides_) return actual_[index];
    if (const auto moved=paving_.find(index); moved!=paving_.end()) return moved->second;
    const Point at{index%domain_.Extent(),index/domain_.Extent()};
    if (!domain_.Contains(at)) return MapDomain::Outside;
    return PlayableLevel(at,guides_->At(at,index));
}

void LocalWalkGraph::Attach(const WaterBridgePlacement& bridge)
{
    guides_.value().frames.AddSections(bridge.origin,bridge.shape->frames,
        [&](const CliffFrame& f) { return FrameLevel(f,bridge.datum); });
}

LocalWalkGraph::LocalWalkGraph(const MapDomain& domain,std::span<const int> walkable,std::span<const RampPlacement> ramps)
    : LocalWalkGraph(domain,ramps)
{
    actual_.resize(Size(),MapDomain::Outside);
    for (int y=0; y<domain.Extent(); ++y) for (int x=0; x<domain.Extent(); ++x) {
        const Point at{x,y};
        if (domain.Contains(at)) SetLevel(at,walkable[Index(at)]);
    }
}

LocalWalkGraph::LocalWalkGraph(const MapDomain& domain,std::span<const Contact> surface)
    : LocalWalkGraph(domain,std::span<const RampPlacement>{})
{
    actual_.resize(Size(),MapDomain::Outside);
    for (int y=0; y<domain.Extent(); ++y) for (int x=0; x<domain.Extent(); ++x) {
        const Point p{x,y};
        if (!domain.Contains(p)) continue;
        const int i=Index(p);
        const auto a=surface[i];
        if (!domain.InsideLocalSize(p,a.level,a.slope)) continue;
        actual_[i]=a.level;
        for (int dir=0; dir<4; ++dir) {
            auto& j=neighbors_[i][dir];
            if (j<0) continue;
            const auto b=surface[j];
            if (b.level==MapDomain::Outside || b.sourceOnly) { j=-1; continue; }
            if (!a.slope && !b.slope) continue;
            if (RampEdge(a.level,a.slope,dir)==RampEdge(b.level,b.slope,dir^2))
                AddLink(i,{j,1,a.level,b.level});
            j=-1;
        }
    }
}

int LocalWalkGraph::PlayableLevel(Point at,int level) const
{
    return domain_.InsideLocalSize(at,level) ? level : MapDomain::Outside;
}

void LocalWalkGraph::SetLevel(Point at,int level)
{
    if (guides_) throw std::logic_error("direct write to a curve-based walking graph");
    if (domain_.Contains(at)) actual_[Index(at)]=PlayableLevel(at,level);
}

void LocalWalkGraph::ApplyPavingContact(Point at,int level)
{
    const auto i=Index(at);
    const int z=PlayableLevel(at,level);
    if (z==PlayableLevel(at,guides_.value().At(at,i))) paving_.erase(i);
    else paving_.insert_or_assign(i,z);
}

void LocalWalkGraph::Connect(Point from,int fromLevel,Point to,int toLevel,int length)
{
    if (from==to) return;
    const int a=Index(from),b=Index(to);
    gridMetric_&=length>=std::abs(from.x-to.x)+std::abs(from.y-to.y);
    AddLink(a,{b,length,fromLevel,toLevel});
    AddLink(b,{a,length,toLevel,fromLevel});
}

void LocalWalkGraph::RestrictToAxis(std::vector<Point> deck,int level,bool alongX)
{
    for (auto at : deck) {
        if (!guides_) SetLevel(at,level);
        for (int d=alongX ? 0 : 1; d<4; d+=2) {
            auto& peer=neighbors_[Index(at)][d];
            if (peer>=0) neighbors_[peer][d^2]=-1;
            peer=-1;
        }
    }
    if (guides_) guides_->frames.Add(level,std::move(deck));
}

int LocalWalkGraph::GroundLevel(BoundarySurfaceCell cell)
{
    return cell.waterOwner ? MapDomain::Outside : cell.level;
}

int LocalWalkGraph::FrameLevel(const CliffFrame& frame,int datum)
{
    return IsWalkableBoundaryFrame(frame) ? datum+frame.elevation : MapDomain::Outside;
}

LocalWalkGraph::Trip LocalWalkGraph::Measure(Point first,Point last,int limit)
{
    for (const auto at : {first,last})
        if (!domain_.Contains(at) || Level(Index(at))==MapDomain::Outside) return {Status::Blocked,-1};
    const int length=Distance(std::array{first},std::array{last},limit);
    if (length>=0) return {Status::Reached,length};
    return {limit<0 ? Status::Disconnected : Status::Limited,-1};
}

int LocalWalkGraph::Distance(std::span<const Point> starts,std::span<const Point> goals,int limit,std::span<const int> blocked,
    std::vector<int>* trace)
{
    if (trace) { trace->clear(); parents_.resize(Size()); }
    reached_.resize(Size());
    distances_.resize(Size());
    if (++traversal_==0) {
        std::ranges::fill(reached_,0);
        ++traversal_;
    }
    // When every crossing costs at least its L1 displacement, that
    // distance is a consistent lower bound. Keep trace tie order intact.
    // Trail endpoints query the entire existing network. Index its
    // playable cells once instead of scanning every road per vertex.
    std::vector<bool> destinations;
    if (goals.size()>8) {
        destinations.resize(Size());
        for (auto p : goals) if (domain_.Contains(p)) destinations[Index(p)]=true;
    }
    const bool directed=gridMetric_ && goals.size()==1 && !trace;
    const int extent=domain_.Extent();
    const auto bound=[&](int at) {
        return directed ? std::abs(at%extent-goals[0].x)+std::abs(at/extent-goals[0].y) : 0;
    };
    // A settled cell already has an open arrival. Carry that contact
    // with the queue entry and only query the regional curves when an
    // edge could improve the label. The graph is immutable during a trip.
    struct Visit {
        int estimate,remaining,at,level;
        auto operator<=>(const Visit&) const = default;
    };
    std::priority_queue<Visit,std::vector<Visit>,std::greater<>> queue;
    const auto visit=[&](Step step,int distance,int parent,int from) {
        const int at=step.peer;
        if (reached_[at]==traversal_ && distances_[at]<=distance) return;
        const int remaining=bound(at);
        const int estimate=distance+remaining;
        if ((limit>=0 && estimate>limit) || std::ranges::find(blocked,at)!=blocked.end()) return;
        const int level=Level(at);
        if (parent<0 ? level==MapDomain::Outside : !step.Open(from,level)) return;
        reached_[at]=traversal_;
        distances_[at]=distance;
        if (trace) parents_[at]=parent;
        queue.push({estimate,remaining,at,level});
    };
    for (const auto start : starts)
        if (domain_.Contains(start)) visit({Index(start)},0,-1,MapDomain::Outside);
    while (!queue.empty()) {
        const auto [estimate,remaining,at,level]=queue.top();
        queue.pop();
        const int distance=distances_[at];
        if (estimate!=distance+remaining) continue;
        if (!destinations.empty() ? destinations[at] :
            std::ranges::any_of(goals,[&](Point goal) { return domain_.Contains(goal) && Index(goal)==at; })) {
            if (trace) {
                for (int p=at; p>=0; p=parents_[p]) trace->push_back(p);
                std::ranges::reverse(*trace);
            }
            return distance;
        }
        if (distance==limit) continue;
        VisitSteps(at,[&](Step step) { visit(step,distance+step.length,at,level); return false; });
    }
    return -1;
}

WalkConnectivity::WalkConnectivity(const HeightField& ground,const CurveRegionValues& wet,const TerrainDraft& fixed,
    std::span<const RampPlacement> ramps,
    std::span<const WaterBridgePlacement> bridges)
    : fixed_(fixed)
{
    if (bridges.empty() && fixed.walkLandings.empty()) return;
    auto& graph=graph_.emplace(ground,wet,ramps);
    for (int y=0; y<ground.Extent(); ++y) for (int x=0; x<ground.Extent(); ++x) {
        const Point at{x,y};
        if (!ground.Contains(at)) continue;
        const auto index=graph.Index(at);
        if (!fixed.keyFrames[index]) continue;
        const auto& cell=fixed.cells[index];
        const int level=(!cell.tile && !cell.slope) || ((fixed.supportsShoreApron[index] || !fixed.boundaryFrames[index]) && fixed.walkableFrames[index])
            ? cell.elevation : MapDomain::Outside;
        graph.ApplyPavingContact(at,level);
    }
    for (const auto& bridge : bridges) {
        WaterBridgeRoute route(ground,bridge);
        const auto issue=route.CrossingIssue(graph);
        if (issue.empty()) bridgeRoutes_.push_back(route);
        else bridgeIssuesAtStart_.push_back({route.FirstLanding(),route.LastLanding(),issue});
    }
}

bool WalkConnectivity::Active() const
{
    return !bridgeRoutes_.empty() || !fixed_.walkLandings.empty();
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
        graph.ApplyPavingContact(at,next);
    }
    if (!previous.empty()) for (const auto& [at,level,destination] : fixed_.walkLandings) {
        if (graph.Level(graph.Index(at))==level && (!destination
            || graph.Measure(at,*destination).status==LocalWalkGraph::Status::Reached)) continue;
        Undo(previous);
        previous.clear();
        return WalkRejection{at,destination.value_or(at),"blocked landing"};
    }
    for (const auto& bridge : bridgeRoutes_) {
        if (std::ranges::none_of(previous,[&](const auto& entry) { return bridge.CouldChangeAt(entry.first); })) continue;
        ++bridgeChecks_;
        const auto issue=bridge.CrossingIssue(graph);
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
    for (const auto& [at,level] : previous) graph_->ApplyPavingContact(at,level);
}

void WalkConnectivity::Report(std::ostream& output) const
{
    output << "water-bridge-checks\t" << bridgeChecks_ << "\nrejected-water-bridge-routes\t" << bridgeRejections_ << '\n';
    for (const auto& bridge : bridgeIssuesAtStart_)
        output << "confirmed-water-bridge-issue\t" << bridge.first.x << '\t' << bridge.first.y
            << '\t' << bridge.last.x << '\t' << bridge.last.y << '\t' << bridge.reason << '\n';
}

LocalWalkGraph::Regions LocalWalkGraph::Components() const
{
    Regions result;
    auto& label=result.label;
    label.resize(Size());
    // A labelled neighbour is already accounted for. Carry the
    // actual contact in the frontier so a connected plain needs one
    // curve query per new vertex, independent of its degree.
    std::vector<std::pair<int,int>> queue;
    for (int at=0; at<static_cast<int>(Size()); ++at) {
        if (label[at]) continue;
        const int first=Level(at);
        if (first==MapDomain::Outside) continue;
        label[at]=result.flats.size()+1;
        queue.assign(1,{at,first});
        for (std::size_t i=0; i<queue.size(); ++i) {
            const auto [cell,from]=queue[i];
            VisitSteps(cell,[&](LocalWalkGraph::Step step) {
                if (label[step.peer]) return false;
                const int to=Level(step.peer);
                if (step.Open(from,to)) {
                    label[step.peer]=label[at];
                    queue.emplace_back(step.peer,to);
                }
                return false;
            });
        }
        result.flats.emplace_back(at,queue.size());
    }
    return result;
}

ConnectivityReport ReportConnectivity(const LocalWalkGraph& graph,
    std::span<const MainCliffAccess> targets,const std::filesystem::path& stages)
{
    // Count walkable flats only. Sloping treads contribute connections.
    const auto& domain=graph.Domain();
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
    const auto [label,flats]=graph.Components();
    for (const auto& [at,count] : flats) {
        ++result.components;
        if (count>=MinimumConnectedRegionArea) ++result.majorComponents;
        if (regions.is_open()) regions << label[at] << '\t' << count << '\t'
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
