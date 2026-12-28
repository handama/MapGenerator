#include "WalkConnectivity.h"
#include "AccessGroups.h"
#include "Footprint.h"
#include "BoundaryRules.h"
#include "RampGeometry.h"
#include "../ContourSolver.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <ostream>
#include <queue>
#include <set>

namespace NewGenerator
{
namespace
{
bool WalkableTreadFlat(const RampFrame& frame)
{
    return !frame.wing && !frame.slope && (!frame.tile || frame.terrain==11 || frame.terrain==12);
}
}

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
            if (frame!=shape.frames.end() && WalkableTreadFlat(*frame))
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
            return WalkableTreadFlat(f) ? ramp.datum+f.elevation : MapDomain::Outside;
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

void LocalWalkGraph::ExcludeFoundations(std::vector<Point> footprint)
{
    if (footprint.empty()) return;
    if (guides_) guides_->frames.Add(MapDomain::Outside,std::move(footprint));
    else for (auto p : footprint) SetLevel(p,MapDomain::Outside);
}

void LocalWalkGraph::Attach(const WaterBridgePlacement& bridge)
{
    guides_.value().frames.AddSections(bridge.origin,bridge.shape->frames,
        [&](const CliffFrame& f) { return FrameLevel(f,bridge.datum); });
}

LocalWalkGraph::LocalWalkGraph(const MapDomain& domain,std::span<const int> walkable,std::span<const RampPlacement> ramps,
    std::span<const std::uint8_t> slopes)
    : LocalWalkGraph(domain,ramps)
{
    actual_.resize(Size(),MapDomain::Outside);
    for (int y=0; y<domain.Extent(); ++y) for (int x=0; x<domain.Extent(); ++x) {
        const Point at{x,y};
        if (!domain.Contains(at)) continue;
        const int i=Index(at);
        if (slopes.empty() || !slopes[i]) SetLevel(at,walkable[i]);
        else if (domain.InsideLocalSize(at,walkable[i],slopes[i])) actual_[i]=walkable[i];
    }
    if (slopes.empty()) return;
    for (int i=0; i<static_cast<int>(Size()); ++i) if (slopes[i]) {
        for (int d=0; d<4; ++d) {
            const int j=neighbors_[i][d];
            if (j<0) continue;
            neighbors_[i][d]=neighbors_[j][d^2]=-1;
            if (actual_[i]!=MapDomain::Outside && actual_[j]!=MapDomain::Outside &&
                RampEdge(actual_[i],slopes[i],d)==RampEdge(actual_[j],slopes[j],d^2)) {
                AddLink(i,{j,1,actual_[i],actual_[j]});
                AddLink(j,{i,1,actual_[j],actual_[i]});
            }
        }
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
        if (a.sourceOnly) reciprocal_=false;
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
    // A grade stores its shared edge as a typed link instead of a grid
    // neighbour. Remove the same physical contact in either representation,
    // on both sides. Non-local crossings and other lanes stay intact.
    const auto cut=[&](int from,int dir,int to) {
        neighbors_[from][dir]=-1;
        auto* slot=&crossings_[from];
        while (*slot>=0) {
            auto& link=links_[*slot];
            if (link.step.peer==to && link.step.length==1) *slot=link.next;
            else slot=&link.next;
        }
    };
    for (auto at : deck) {
        if (!guides_) SetLevel(at,level);
        for (int d=alongX ? 0 : 1; d<4; d+=2) {
            const auto peer=at+Direction[d];
            if (!domain_.Contains(peer)) continue;
            cut(Index(at),d,Index(peer));
            cut(Index(peer),d^2,Index(at));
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
    std::vector<int>* trace,int floor,std::span<const int> originalFloor,std::span<const std::vector<int>> landmarks)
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
    const bool directed=gridMetric_ && goals.size()==1 && (!trace || floor!=MapDomain::Outside);
    const int extent=domain_.Extent();
    if (trace || goals.size()!=1 || !domain_.Contains(goals[0])) landmarks={};
    const int target=landmarks.empty() ? 0 : Index(goals[0]);
    const auto bound=[&](int at) {
        int lower=directed ? std::abs(at%extent-goals[0].x)+std::abs(at/extent-goals[0].y) : 0;
        for (const auto& row : landmarks) lower=std::max(lower,std::abs(row[at]-row[target]));
        return lower;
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
        if (floor!=MapDomain::Outside && (originalFloor.empty() ? level : originalFloor[at])!=floor) return;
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

WalkRegions::WalkRegions(const MapDomain& map)
    : extent_(map.Extent()),side_(static_cast<int>(std::ceil(std::sqrt(extent_)))),
      stride_((extent_+side_-1)/side_),local_(extent_*extent_,-1),parent_(local_.size()),sectors_(stride_*stride_)
{
    // Balance the area rebuilt per change against the number of sectors.
    std::iota(parent_.begin(),parent_.end(),0);
}

void WalkRegions::Invalidate(Point at)
{
    if (at.x<0 || at.y<0 || at.x>=extent_ || at.y>=extent_) return;
    sectors_[SectorOf(at)].dirty=pending_=true;
}

std::size_t WalkRegions::Refresh(const MapDomain& map,std::span<const int> regions,const std::vector<bool>& occupied)
{
    if (regions.size()!=local_.size() || occupied.size()!=local_.size())
        throw std::logic_error("inconsistent planning region extent");
    return Update(map,[&](int i){return occupied[i] ? MapDomain::Outside : regions[i];},
        [&](Point at,int,const auto& emit) {
            for (auto direction : Direction) {
                const auto p=at+direction;
                if (map.Contains(p)) emit(LocalWalkGraph::Step{static_cast<int>(map.Index(p))});
            }
        });
}

std::size_t WalkRegions::Refresh(const LocalWalkGraph& walk)
{
    if (!walk.reciprocal_) throw std::logic_error("directed walk cannot use undirected regions");
    return Update(walk.Domain(),[&](int i){return walk.Level(i);},[&](Point,int i,const auto& emit) {
        walk.VisitSteps(i,[&](auto step){emit(step); return false;});
    });
}

template<class Read,class Visit>
std::size_t WalkRegions::Update(const MapDomain& map,Read read,Visit visit)
{
    if (map.Extent()!=extent_) throw std::logic_error("inconsistent walk extent");
    if (!pending_) return 0;
    // A deletion can split the old forest. Only representatives that
    // participated in a cross-sector union have parents to reset.
    for (const auto& sector : sectors_) for (const auto& [a,b] : sector.joins) {
        parent_[a]=a;
        parent_[b]=b;
    }
    std::size_t rebuilt=0;
    for (int id=0;id<static_cast<int>(sectors_.size());++id) {
        auto& sector=sectors_[id];
        if (!sector.dirty) continue;
        ++rebuilt;
        sector.relink=true;
        sector.exits.clear();
        const int x0=(id%stride_)*side_,y0=(id/stride_)*side_;
        for (int y=y0;y<std::min(y0+side_,extent_);++y)
            for (int x=x0;x<std::min(x0+side_,extent_);++x) {
                const Point at{x,y};
                if (!map.Contains(at)) continue;
                const int i=static_cast<int>(map.Index(at));
                const int value=read(i);
                local_[i]=value==MapDomain::Outside ? -1 : i;
                visit(at,i,[&](LocalWalkGraph::Step step) {
                    const int j=step.peer;
                    const int other=SectorOf({j%extent_,j/extent_});
                    if (other!=id) {
                        // The lower numbered sector owns the seam. Mark it
                        // even when this endpoint just became unwalkable.
                        // Ramp links can skip several intervening sectors.
                        if (other<id) sectors_[other].relink=true;
                        else sector.exits.emplace_back(i,step);
                    } else if (j<i && local_[i]>=0 && local_[j]>=0 && step.Open(value,read(j))) {
                        local_[ComponentRoot(local_,i)]=ComponentRoot(local_,j);
                    }
                });
            }
        // The interior of a large bank rarely changes. Only recompute
        // population on edited sectors, but reconnect *all* contributions
        // below: cutting one seam may split a remote part of the same bank.
        sector.shares.clear();
        for (const auto& [area,i,floor] : sector.observed) {
            if (local_[i]<0 || (floor!=MapDomain::Outside && read(i)!=floor)) continue;
            const int root=ComponentRoot(local_,i);
            if (sector.shares.empty() || sector.shares.back().area!=area
                || sector.shares.back().local.component!=root)
                sector.shares.push_back({area,{root,0,Point{i%extent_,i/extent_}}});
            ++sector.shares.back().local.size;
        }
        sector.dirty=false;
    }
    for (auto& sector : sectors_) {
        if (sector.relink) {
            sector.joins.clear();
            for (const auto& [i,step] : sector.exits) {
                const int j=step.peer;
                if (local_[i]<0 || local_[j]<0 || !step.Open(read(i),read(j))) continue;
                const auto pair=std::pair{ComponentRoot(local_,i),ComponentRoot(local_,j)};
                if (sector.joins.empty() || sector.joins.back()!=pair) sector.joins.push_back(pair);
            }
            sector.relink=false;
        }
        for (const auto& [a,b] : sector.joins)
            parent_[ComponentRoot(parent_,a)]=ComponentRoot(parent_,b);
    }
    pending_=false;
    return rebuilt;
}

std::size_t WalkRegions::Observe(std::span<const Point> sites,int floor)
{
    const auto id=areaCount_++;
    for (const auto p : sites) {
        auto& sector=sectors_[SectorOf(p)];
        sector.observed.push_back({id,p.y*extent_+p.x,floor});
        sector.dirty=pending_=true;
    }
    return id;
}

std::vector<WalkRegions::Population> WalkRegions::DominantComponents()
{
    if (pending_) throw std::logic_error("unrefreshed walk regions");
    // Most sites of a stable floor share one root. Only the smaller
    // set of additional roots requires associative storage.
    std::vector<Population> result(areaCount_);
    std::map<std::pair<std::size_t,int>,Population> extra;
    for (const auto& sector : sectors_) for (const auto& [area,part] : sector.shares) {
        const int root=ComponentRoot(parent_,part.component);
        auto& first=result[area];
        auto& total=!first.size || first.component==root ? first : extra[{area,root}];
        if (!total.size || part.witness<total.witness) total.witness=part.witness;
        total.component=root;
        total.size+=part.size;
    }
    for (auto& [key,total] : extra) {
        auto& best=result[key.first];
        if (total.size>best.size || (total.size==best.size && total.witness<best.witness)) {
            std::swap(best.component,total.component);
            std::swap(best.size,total.size);
            std::swap(best.witness,total.witness);
        }
        // The largest detached piece can be a projected cliff apron.
        // Keep witnesses for every substantial piece behind it as well.
        best.split=true;
        if (total.size>=MinimumConnectedRegionArea) best.otherMajor.push_back(total.witness);
    }
    return result;
}

std::vector<int> WalkRegions::AreaSites(std::size_t area) const
{
    std::vector<int> out;
    for (const auto& sector : sectors_)
        for (const auto& site : sector.observed)
            if (site.area==area) out.push_back(site.index);
    std::ranges::sort(out);
    return out;
}

int WalkRegions::Component(int i)
{
    return local_[i]<0 ? -1 : ComponentRoot(parent_,ComponentRoot(local_,i));
}

bool WalkRegions::Connected(Point first,Point last)
{
    if (pending_) throw std::logic_error("unrefreshed walk regions");
    const auto label=[&](Point at) {
        if (at.x<0 || at.y<0 || at.x>=extent_ || at.y>=extent_) return -1;
        return Component(at.y*extent_+at.x);
    };
    const int a=label(first);
    return a>=0 && a==label(last);
}

// Contract every surviving component. Each lost contact is an optional
// vertex carrying its former incident steps. This contains every old
// walk, and may also contain bypasses opened by the rejected arc.
// From either bank, stop on the fringe of the other bank (Bessiere
// et al., Reasoning about Connectivity Constraints, section 3.2).
// A dead end on a bank is not an explanation for separating the banks.
std::vector<Point> WalkRegions::LostContacts(const LocalWalkGraph& graph,
    const std::map<Point,int>& previous,Point first,Point last)
{
    if (pending_) throw std::logic_error("unrefreshed walk regions");
    if (!graph.Domain().Contains(first) || !graph.Domain().Contains(last)) return {};
    const int a=Component(graph.Index(first)),b=Component(graph.Index(last));
    if (a<0 || b<0 || a==b) return {};
    std::map<int,std::vector<int>> edges;
    const auto point=[&](int i) { return Point{i%extent_,i/extent_}; };
    // Negative ids are the lost contacts. Non-negative ids are live roots.
    for (const auto& [at,level] : previous) {
        if (level==MapDomain::Outside) continue;
        const auto i=graph.Index(at);
        graph.VisitSteps(i,[&](LocalWalkGraph::Step step) {
            const auto j=step.peer;
            const auto it=previous.find(point(j));
            const int priorPeer=it!=previous.end() ? it->second : graph.Level(j);
            // Prior openness uses both prior levels. Link to the surviving
            // component only if the peer still has a walk level now.
            if (graph.Level(j)!=MapDomain::Outside && step.Open(level,priorPeer)) {
                const auto root=Component(j);
                edges[root].push_back(~i);
                edges[~i].push_back(root);
            }
            if (it!=previous.end() && step.Open(level,it->second)) edges[~i].push_back(~j);
            return false;
        });
    }
    const auto fringe=[&](int from,int to) {
        std::vector<Point> cut;
        const std::set<int> border(edges[to].begin(),edges[to].end());
        std::vector<int> queue{from};
        std::set<int> seen{from};
        for (std::size_t i=0;i<queue.size();++i) {
            for (int peer : edges[queue[i]]) if (seen.insert(peer).second) {
                if (border.contains(peer)) cut.push_back(point(~peer));
                else queue.push_back(peer);
            }
        }
        std::ranges::sort(cut);
        return cut;
    };
    auto left=fringe(a,b),right=fringe(b,a);
    return left.size()<=right.size() ? std::move(left) : std::move(right);
}

namespace
{
// Start on the real ramp landings after locking all fixed contacts. A
// one-cell neck does not make every side pocket of a terrace a required
// destination. Follow equal-height steps, then peel from all open edges
// to identify the floor's broadest interior. A whole depth band is kept
// together so the result does not depend on which landing is visited first.
template<class Record>
void ObserveApproaches(const LocalWalkGraph& graph,const MapSymmetry& layout,std::span<const Point> landings,
    std::map<Point,std::vector<Point>>& room,Record record)
{
    const auto& domain=graph.Domain();
    std::vector<int> depth(graph.Size());
    std::vector<Point> surface,front;
    for (const auto landing : landings) {
        const int start=graph.Index(landing),level=graph.Level(start);
        if (level==MapDomain::Outside) continue;
        record(std::vector<Point>{landing},level,0);
        if (depth[start]) continue;
        surface.assign(1,landing);
        depth[start]=-1;
        front.clear();
        for (std::size_t k=0;k<surface.size();++k) {
            const auto at=surface[k];
            bool rim=false;
            for (auto d : Direction) {
                const auto p=at+d;
                if (!domain.Contains(p) || graph.Level(graph.Index(p))!=level) { rim=true; continue; }
                auto& value=depth[graph.Index(p)];
                if (!value) { value=-1; surface.push_back(p); }
            }
            if (rim) front.push_back(at);
        }
        for (auto p : front) depth[graph.Index(p)]=1;
        for (std::size_t k=0;k<front.size();++k) {
            const auto at=front[k];
            const int next=depth[graph.Index(at)]+1;
            for (auto d : Direction) {
                const auto p=at+d;
                if (domain.Contains(p) && depth[graph.Index(p)]==-1) {
                    depth[graph.Index(p)]=next;
                    front.push_back(p);
                }
            }
        }
        if (front.size()<MinimumConnectedRegionArea) continue;
        // Use the same scale as the definition of a main walk region,
        // excluding the band that can be consumed by native shoulders.
        const int cutoff=std::max(CliffPortApproach,depth[graph.Index(front[front.size()-MinimumConnectedRegionArea])]);
        const auto atDepth=[&](int value) {
            return std::ranges::lower_bound(front,value,{},[&](Point p){return depth[graph.Index(p)];});
        };
        const auto inner=atDepth(cutoff);
        if (front.end()-inner>1) {
            const int radius=depth[graph.Index(front.back())];
            const auto center=atDepth(radius);
            // At the minimum viable thickness the floor can accommodate
            // a cardinal approach but lose it to diagonal corner frames.
            // Offer the square envelope to the free arc of the incident
            // fixture. The walk test below still uses only real contacts.
            if (radius==CliffPortApproach) {
                std::set<Point> envelope;
                for (auto it=center;it!=front.end();++it)
                    for (int y=1-radius; y<radius; ++y)
                        for (int x=1-radius; x<radius; ++x) {
                            const auto p=*it+Point{x,y};
                            if (domain.Contains(p)) envelope.insert(p);
                        }
                room[landing].assign(envelope.begin(),envelope.end());
            }
            record(std::vector<Point>(inner,front.end()),level,std::size_t(front.end()-center));
        }
        // The deep band can stay on one side while most of the usable
        // floor is cut off on the other. Observe the entire original
        // floor as well. A thin rim peeling away is not a new main area.
        // A declared landing district is a playable floor; its long
        // double wall can have a one-cell fringe on the drawing. That
        // fringe is still traversable in the graph, but cannot by itself
        // constitute a second platform. Retain every deep site, every
        // explicit destination and all contacts inside the district.
        for (const auto& face:layout.fronts) {
            if (!face.approachRadius || level!=face.low+(face.hill ? 4 : 0)) continue;
            const auto within=[&](Point p) {
                const auto d=p-face.goal;
                return std::hypot(d.x,d.y)<=face.approachRadius;
            };
            if (!std::ranges::any_of(front,within)) continue;
            std::erase_if(front,[&](Point p) {
                return depth[graph.Index(p)]<CliffPortApproach && !within(p);
            });
            break;
        }
        record(front,level,0);
    }
}
}

int MinimumClearLevel(const MapDomain& domain,const CliffRules& rules,std::span<const MapCell> cells,Point p)
{
    if (!rules.CliffBacks().enabled) return 0;
    int floor=0;
    for (const auto d : BackProbes) {
        const auto q=p+d;
        if (domain.Contains(q))
            floor=std::max(floor,int(cells[domain.Index(q)].elevation)-CliffOcclusionRise+1);
    }
    return floor;
}

std::optional<Point> CoveringCliff(const MapDomain& domain,const CliffRules& rules,
    std::span<const MapCell> cells,Point p)
{
    if (!domain.Contains(p)) return {};
    const auto& low=cells[domain.Index(p)];
    const auto face=rules.Surface(low.tile,low.subTile);
    // Water and Beach can also convert, but were never walk vertices.
    if (!face.Wheel()) return {};
    return CliffShadow(p,low.elevation,rules.CliffBacks().Converts(face.terrain,low.overlay),[&](Point at) {
        return domain.Contains(at) ? int(cells[domain.Index(at)].elevation) : MapDomain::Outside;
    });
}

bool CoveredClear(const MapDomain& domain,const CliffRules& rules,std::span<const MapCell> cells,Point p)
{
    return CoveringCliff(domain,rules,cells,p).has_value();
}

void ExcludeCliffBacks(const MapDomain& domain,const CliffRules& rules,std::span<const MapCell> cells,
    std::span<int> walkable)
{
    for (int y=1;y<domain.Extent();++y) {
        const auto [lo,hi]=domain.AxisRange(y);
        for (int x=lo;x<=hi;++x) {
            const Point p{x,y};
            auto& z=walkable[domain.Index(p)];
            if (z!=MapDomain::Outside && CoveredClear(domain,rules,cells,p)) z=MapDomain::Outside;
        }
    }
}

void PlaceBackAccess(const MapDomain& domain,const CliffRules& rules,std::span<MapCell> cells,
    std::span<const Point> openings,const std::filesystem::path& stages)
{
    std::ofstream log;
    if (!stages.empty()) {
        log.open(stages/"cliff-back-access.tsv");
        log.exceptions(std::ios::failbit|std::ios::badbit);
        log<<"x\ty\tlevel\ttile\tterrain\trock-x\trock-y\trock-level\n";
    }
    for (const auto p : openings) {
        auto& cell=cells[domain.Index(p)];
        // A committed road or beach can already provide the selected
        // material. Never overwrite a native subcell or a water surface.
        const auto rock=CoveringCliff(domain,rules,cells,p);
        if (!rock) continue;
        if (cell.tile || cell.subTile || cell.slope || cell.overlay!=255 || !rules.BackAccessTile())
            throw std::runtime_error("no editable cliff-back ground at ("+std::to_string(p.x)+","+std::to_string(p.y)+")");
        cell.tile=rules.BackAccessTile();
        if (log.is_open()) log<<p.x<<'\t'<<p.y<<'\t'<<int(cell.elevation)<<'\t'<<cell.tile<<'\t'
            <<rules.Surface(cell.tile,0).terrain<<'\t'<<rock->x<<'\t'<<rock->y<<'\t'
            <<int(cells[domain.Index(*rock)].elevation)<<'\n';
    }
}

WalkConnectivity::Contact::Contact(int access,int terrain,int elevation)
    : walk(access),height(elevation),
      susceptible(access!=MapDomain::Outside && CliffBackRules::Susceptible(terrain)),ordinary(false)
{}

WalkConnectivity::Contact WalkConnectivity::GuideContact(Point at) const
{
    const auto& guide=*graph_->guides_;
    const auto index=graph_->Index(at);
    const int level=guide.At(at,index);
    if (level==MapDomain::Outside && !guide.water.empty() && guide.water[index])
        return {level,9,guide.land.Level(at)};
    return level;
}

WalkConnectivity::Contact WalkConnectivity::Raw(Point at) const
{
    if (const auto it=contacts_.find(at);it!=contacts_.end()) return it->second;
    return GuideContact(at);
}

bool WalkConnectivity::CanSurface(Point at,const Contact& cell) const
{
    if (!allowBackAccess_ || !cell.ordinary) return false;
    const auto i=graph_->Index(at);
    // A flat landing reserves its height and approach. Ordinary ground
    // there can still carry the dry walking surface, after paths have
    // claimed their frames. Never change a fixed tread or a bridge deck.
    return !fixed_.keyFrames[i] && (fixed_.overhead.empty() || !fixed_.overhead[i]);
}

std::optional<Point> WalkConnectivity::Shadow(Point at,const Contact& cell) const
{
    const auto& map=graph_->Domain();
    return CliffShadow(at,cell.height,heightCheck_ && cell.susceptible && !CanSurface(at,cell),
        [&](Point p){return map.Contains(p) ? Raw(p).height : MapDomain::Outside;});
}

// Apply an entire change in native material space before projecting its
// walking effects. A change on a remote cliff can close or reopen a cell
// whose own surface has not changed at all. Undo uses the same operation.
void WalkConnectivity::Apply(const Changes& changes,Changes* previous,std::map<Point,int>* displaced)
{
    auto& graph=*graph_;
    const auto& domain=graph.Domain();
    std::vector<Point> affected;
    for (const auto& [at,next] : changes) {
        const auto old=Raw(at);
        if (old==next) continue;
        if (previous) previous->emplace(at,old);
        if (next==GuideContact(at)) contacts_.erase(at);
        else contacts_.insert_or_assign(at,next);
        affected.push_back(at);
        if (heightCheck_ && old.height!=next.height && std::max(old.height,next.height)>=CliffOcclusionRise)
            for (auto offset : BackProbes)
                if (domain.Contains(at-offset)) affected.push_back(at-offset);
    }
    std::ranges::sort(affected);
    affected.erase(std::unique(affected.begin(),affected.end()),affected.end());
    for (const auto at : affected) {
        const auto raw=Raw(at);
        const int prior=graph.Level(graph.Index(at));
        const bool hidden=raw.walk!=MapDomain::Outside && Shadow(at,raw).has_value();
        const int level=hidden ? MapDomain::Outside : graph.PlayableLevel(at,raw.walk);
        if (level==prior) continue;
        if (displaced) displaced->emplace(at,prior);
        graph.ApplyPavingContact(at,level);
        if (regions_) regions_->Invalidate(at);
        for (auto& t : transfers_) if (!t.dirty && std::ranges::binary_search(t.certificate,graph.Index(at)))
            t.dirty=true;
        for (auto& c : circuits_) {
            const int i=graph.Index(at);
            if (!c.dirty && std::ranges::binary_search(c.members,i)) c.dirty=true;
            if (c.turns.empty() || c.turns[i]!=std::numeric_limits<int>::max()) continue;
            if (level==c.level) c.added.insert(i);
            else if (prior==c.level) c.added.erase(i);
        }
        for (auto& c : crossings_) if (!c.dirty && std::ranges::find(c.certificate,graph.Index(at))!=c.certificate.end())
            c.dirty=true;
    }
}

WalkConnectivity::WalkConnectivity(const HeightField& ground,const CurveRegionValues& wet,const TerrainDraft& fixed,
    std::span<const RampPlacement> ramps,
    std::span<const WaterBridgePlacement> bridges,const CliffRules* rules)
    : fixed_(fixed)
{
    if (ground.symmetry.descentLevels<=1 && bridges.empty() && fixed.walkLandings.empty()
        && fixed.walkInteriors.empty() && fixed.walkEntrances.empty() && fixed.walkWindows.empty()) return;
    heightCheck_=!rules || rules->CliffBacks().enabled;
    allowBackAccess_=heightCheck_ && rules && rules->BackAccessTile();
    auto& graph=graph_.emplace(ground,wet,ramps);
    // Match the actual low deck topology while retaining separate bank
    // components. Through travel on a bridge cannot prove bank access.
    for (int axis=0;axis<2;++axis)
        graph.RestrictToAxis(fixed.groundDecks[axis],MapDomain::Outside,axis!=0);
    Changes locked;
    std::set<Point> trailShelves;
    for (const auto& ramp : ramps) if (ramp.shape->passage)
        for (const auto& f : ramp.shape->frames) if (f.tile && WalkableTreadFlat(f))
            trailShelves.insert(ramp.origin+f.offset);
    if (std::ranges::any_of(fixed.walkLandings,[](const auto& end){return end.destination.has_value();}))
        regions_.emplace(ground);
    for (int y=0; y<ground.Extent(); ++y) for (int x=0; x<ground.Extent(); ++x) {
        const Point at{x,y};
        if (!ground.Contains(at)) continue;
        const auto index=graph.Index(at);
        if (!fixed.keyFrames[index]) continue;
        const auto& cell=fixed.cells[index];
        const int level=(!cell.slope && (!cell.tile || trailShelves.contains(at))) ||
            ((fixed.supportsShoreApron[index] || !fixed.boundaryFrames[index]) && fixed.walkableFrames[index])
            ? cell.elevation : MapDomain::Outside;
        locked.emplace(at,Contact{level,rules ? rules->Surface(cell.tile,cell.subTile).terrain : 0,cell.elevation});
    }
    Apply(locked,nullptr,nullptr);
    if (!ground.trips.empty() && !fixed.walkEntrances.empty()) BindTransfers(ground,ramps);
    if (!fixed.walkInteriors.empty() || !fixed.walkEntrances.empty()) {
        const auto parts=graph.Components();
        struct Interior { std::vector<Point> sites; int floor=MapDomain::Outside; std::size_t deepest=0; };
        std::map<std::size_t,std::vector<Interior>> groups;
        for (const auto& core : fixed.walkInteriors) {
            std::map<std::size_t,int> sizes;
            const auto label=[&](Point p){ return parts.label[graph.Index(p)]; };
            for (auto p : core) if (auto id=label(p)) ++sizes[id];
            if (sizes.empty()) continue;
            // Use only sites on the original principal floor. An unrelated
            // shelf in the same geographic interior cannot satisfy a link.
            const auto id=std::ranges::max_element(sizes,{},[](auto entry){ return entry.second; })->first;
            auto& sites=groups[id].emplace_back().sites;
            for (auto p : core) if (label(p)==id) sites.push_back(p);
        }
        if (!fixed.walkEntrances.empty())
            ObserveApproaches(graph,ground.symmetry,fixed.walkEntrances,approachRoom_,[&](std::vector<Point> sites,int floor,std::size_t deepest) {
                const auto id=parts.label[graph.Index(sites.front())];
                groups[id].push_back({std::move(sites),floor,deepest});
            });
        for (const auto& [id,cores] : groups) {
            if (cores.size()<2) continue;
            if (!regions_) regions_.emplace(ground);
            const auto first=origins_.size();
            for (const auto& [sites,floor,deepest] : cores) {
                const auto index=regions_->Observe(sites,floor);
                origins_.push_back({sites.front(),floor,{sites.end()-deepest,sites.end()}});
                if (index!=first) passages_.emplace_back(first,index);
            }
        }
    }
    for (const auto& bridge : bridges) {
        WaterBridgeRoute route(ground,bridge);
        const auto issue=route.Issue(graph);
        if (issue.empty()) bridgeRoutes_.push_back(route);
        else bridgeIssuesAtStart_.push_back({route.FirstLanding(),route.LastLanding(),issue});
    }
    if (ground.symmetry.descentLevels>1) {
        for (int level=4; level<4*ground.symmetry.descentLevels; level+=4) {
            Circuit circuit;
            circuit.level=level;
            if (graph.TerraceCircuit(level,circuit.members)) circuits_.push_back(std::move(circuit));
        }
    }
    for (std::size_t i=0;i<fixed.walkWindows.size();++i) {
        Crossing crossing{i,{}};
        if (fixed.walkWindows[i].Trace(graph,crossing.certificate)) crossings_.push_back(std::move(crossing));
    }
}

bool WalkWindow::Trace(const LocalWalkGraph& graph,std::vector<int>& certificate,
    std::span<const int> blocked) const
{
    constexpr int outside=-1,unseen=-2,goal=-3,removed=-4;
    std::vector<int> parent(graph.Size(),outside);
    for (int i:interior) parent[i]=unseen;
    for (int i:target) parent[i]=goal;
    for (int i:blocked) parent[i]=removed;
    std::vector<int> queue;
    for (int i:source) if (parent[i]!=removed && graph.Level(i)!=MapDomain::Outside) queue.push_back(i);
    for (std::size_t head=0;head<queue.size();++head) {
        const int at=queue[head];
        if (graph.VisitOpenSteps(at,[&](LocalWalkGraph::Step step) {
            auto& prior=parent[step.peer];
            if (prior==goal) {
                certificate.clear();
                certificate.push_back(step.peer);
                for (int i=at;i!=outside;i=parent[i]) certificate.push_back(i);
                return true;
            }
            if (prior==unseen) {
                prior=at;
                queue.push_back(step.peer);
            }
            return false;
        })) return true;
    }
    return false;
}

// Find one closed walk at the given level with non-zero winding around the
// symmetry pivot. Certificates only speed up checks; no route is reserved.
bool LocalWalkGraph::TerraceCircuit(int level,std::vector<int>& cycle,std::span<const int> floors,
    std::span<const int> blocked,std::vector<Point>* gaps,std::vector<int>* absence) const
{
    cycle.clear();
    if (absence) absence->clear();
    bool consistent=absence && reciprocal_ && floors.empty() && blocked.empty();
    const auto& graph=*this;
    const auto& domain=Domain();
    const int extent=domain.Extent(),unseen=std::numeric_limits<int>::max();
    // A winding traversal sees each face from several directions. Resolve
    // the live surface once per cell, never across two candidate exchanges.
    std::vector<int> contact;
    if (guides_) contact.assign(graph.Size(),unseen);
    const auto plane=[&](int i) {
        if (contact.empty()) return actual_[i];
        if (contact[i]==unseen) contact[i]=Level(i);
        return contact[i];
    };
    const auto eligible=[&](int i,int z) {
        return z!=MapDomain::Outside && (floors.empty() ? z : floors[i])==level;
    };
    std::vector<int> turns(graph.Size(),unseen),parent(graph.Size(),-1),queue;
    for (int i : blocked) { turns[i]=0; parent[i]=-2; }
    for (int start=0; start<int(graph.Size()) && cycle.empty(); ++start) {
        if (turns[start]!=unseen || !eligible(start,plane(start))) continue;
        queue.assign(1,start);
        turns[start]=0;
        parent[start]=-1;
        for (std::size_t head=0; head<queue.size() && cycle.empty(); ++head) {
            const int a=queue[head];
            const Point pa{a%extent,a/extent};
            const int from=plane(a);
            graph.VisitSteps(a,[&](LocalWalkGraph::Step step) {
                const int b=step.peer;
                const int to=plane(b);
                if (!step.Open(from,to) || !eligible(b,to) || parent[b]==-2) return false;
                const Point pb{b%extent,b/extent};
                const int w=turns[a]+WindingStep(pa,pb,domain.symmetry.center);
                if (turns[b]==unseen) {
                    turns[b]=w;
                    parent[b]=a;
                    queue.push_back(b);
                    return false;
                }
                if (turns[b]==w) return false;
                consistent=false;
                std::vector<int> pathA,pathB,candidate;
                for (int u=a; u>=0; u=parent[u]) pathA.push_back(u);
                for (int u=b; u>=0; u=parent[u]) pathB.push_back(u);
                std::size_t i=pathA.size(),j=pathB.size();
                while (i>0 && j>0 && pathA[i-1]==pathB[j-1]) { --i; --j; }
                if (i==pathA.size()) return false;
                for (std::size_t k=0; k<=i; ++k) candidate.push_back(pathA[k]);
                for (std::size_t k=j; k>0; --k) candidate.push_back(pathB[k-1]);
                // A directed crossing need not allow the return leg.
                if (candidate.size()<4) return false;
                for (std::size_t k=0;k<candidate.size();++k)
                    if (!VisitOpenSteps(candidate[k],[&](Step s) { return s.peer==candidate[(k+1)%candidate.size()]; }))
                        return false;
                cycle=std::move(candidate);
                std::ranges::sort(cycle);
                return true;
            });
            if (!cycle.empty()) return true;
        }
    }
    // The failed traversal already labelled every approach with a
    // winding number. A missing cell can close a circuit exactly when
    // two approaches in the same tree reach it with distinct windings.
    // Check both directions along the tree and across the gap. This
    // only identifies movable obstructions, never accepts a crossing.
    if (gaps) {
        const auto reverse=[&](int at,int to) {
            return VisitSteps(at,[&](Step s){ return s.peer==to && s.Open(level,level); });
        };
        std::vector<std::pair<int,int>> arrivals;
        std::erase_if(*gaps,[&](Point p) {
            arrivals.clear();
            const int gap=Index(p);
            return !VisitSteps(gap,[&](Step step) {
                int i=step.peer;
                if (turns[i]==unseen || parent[i]==-2 || !step.Open(level,level) || !reverse(i,gap)) return false;
                const int w=turns[i]+WindingStep({i%extent,i/extent},p,domain.symmetry.center);
                while (parent[i]>=0) {
                    if (!reverse(i,parent[i])) return false;
                    i=parent[i];
                }
                for (auto [root,turn]:arrivals) if (root==i && turn!=w) return true;
                arrivals.emplace_back(i,w);
                return false;
            });
        });
    }
    if (consistent) *absence=std::move(turns);
    return false;
}

// On a reciprocal level graph the winding increments of every circuit
// sum to zero if each edge is a difference of vertex labels. Removing
// vertices preserves this property. Check just the added vertices and
// their incident edges. An arbitrary starting label may be too strict
// when two components join, so a conflict always falls back to the full
// traversal. No positive route is ever inferred from this test.
bool WalkConnectivity::Circuit::ProvesNoCircuit(const LocalWalkGraph& graph,std::span<const Point> gaps)
{
    if (turns.empty()) return false;
    const auto& map=graph.Domain();
    const int extent=map.Extent(),unseen=std::numeric_limits<int>::max();
    const auto extend=[&](int i,int& value) {
        const Point p{i%extent,i/extent};
        value=unseen;
        const bool mismatch=graph.VisitSteps(i,[&](LocalWalkGraph::Step step) {
            const int j=step.peer;
            if (turns[j]==unseen || !step.Open(level,level) || graph.Level(j)!=level) return false;
            const int w=turns[j]+WindingStep({j%extent,j/extent},p,map.symmetry.center);
            if (value==unseen) value=w;
            return w!=value;
        });
        if (value==unseen) value=0;
        return !mismatch;
    };
    // Each added-to-added edge is checked when its second end is
    // labelled. Each possible shadow opening must be harmless alone.
    const bool proved=std::ranges::all_of(added,[&](int i){return extend(i,turns[i]);}) &&
        std::ranges::all_of(gaps,[&](Point p) {
            int value;
            return extend(graph.Index(p),value);
        });
    for (int i : added) turns[i]=unseen;
    return proved;
}

// Consecutive legs with a shared waypoint describe a transfer on one
// floor. Bind the demand to the actual two mouths, after their footprints
// are fixed. A trip via another floor is not a continuation on this one.
void WalkConnectivity::BindTransfers(const HeightField& ground,std::span<const RampPlacement> ramps)
{
    auto& graph=*graph_;
    std::set<int> through;
    for (auto [from,at,extra] : ground.trips) {
        if (extra) continue;
        for (auto next : ground.trips) if (next.from==at && !next.shortcut) {
            const int z=ground.Level(at);
            if ((ground.Level(from)-z)*(ground.Level(next.to)-z)<0) through.insert(z);
        }
    }
    for (int level : through) {
        std::vector<Point> arrivals,departures;
        for (const auto& ramp : ramps) {
            if (ramp.datum+4!=level && ramp.datum!=level) continue;
            if (!RampWalkLength(ground,ramp)) continue;
            const auto hi=ramp.origin+ramp.shape->upperLanding,lo=ramp.origin+ramp.shape->lowerLanding;
            const bool rising=ramp.datum+4==level;
            const Point p=rising ? hi : lo;
            if (graph.Level(graph.Index(p))==level) (rising ? arrivals : departures).push_back(p);
        }
        // Compare with the next usable exit on this same shelf. Without
        // competition or a strict advantage normal reachability suffices.
        if (arrivals.empty() || departures.empty()) continue;
        struct Near {
            int first=INT_MAX,second=INT_MAX,site=-1;
            void Add(int index,int distance) {
                if (distance<0) return;
                if (distance<first) {
                    second=first;
                    first=distance;
                    site=index;
                } else second=std::min(second,distance);
            }
        };
        std::vector<Near> onward(arrivals.size()),back(departures.size());
        for (int i=0;i<int(arrivals.size());++i) for (int j=0;j<int(departures.size());++j) {
            const int length=graph.Distance({&arrivals[i],1},{&departures[j],1},-1,{},nullptr,level);
            onward[i].Add(j,length);
            back[j].Add(i,length);
        }
        for (int i=0;i<int(arrivals.size());++i) {
            const auto [distance,other,j]=onward[i];
            if (j<0 || back[j].site!=i) continue;
            const int limit=std::min(other,back[j].second);
            if (limit==INT_MAX || limit<=distance) continue;
            transfers_.push_back({{arrivals[i],departures[j],level,distance,limit}});
        }
    }
}

std::span<const Point> WalkConnectivity::Entrances() const
{
    return fixed_.walkEntrances;
}

std::span<const Point> WalkConnectivity::ApproachRoom(Point landing) const
{
    if (const auto it=approachRoom_.find(landing);it!=approachRoom_.end()) return it->second;
    return {};
}

bool WalkConnectivity::Active() const
{
    return !bridgeRoutes_.empty() || !fixed_.walkLandings.empty() || !passages_.empty() || !transfers_.empty()
        || !circuits_.empty() || !crossings_.empty();
}

void WalkConnectivity::AddGroundChange(Changes& proposed,Point at,BoundarySurfaceCell cell) const
{
    if (!fixed_.keyFrames[graph_->Index(at)])
        proposed[at]=cell.waterOwner ? Contact{MapDomain::Outside,9,cell.level} : Contact{cell.level};
}

void WalkConnectivity::AddArcChange(Changes& proposed,Point at,BoundarySurfaceCell cell,
    std::size_t contour,int side) const
{
    if (fixed_.keyFrames[graph_->Index(at)]) return;
    const auto prior=Raw(at);
    auto delta=prior.sweep;
    if (!delta.winding || delta.contour!=contour) delta={contour,0,prior.walk,prior.height};
    const int change=side==BoundaryProfile::RightLayer ? 1 : -1;
    delta.winding+=change;
    // Compose oriented geometric differences. In particular, a sweep
    // over a still-unpaved return arm can leave the visible level
    // unchanged. Its inverse must then recover the original floor too.
    if (!delta.winding) {
        auto& original=proposed[at];
        original=Contact{delta.baseWalk};
        original.height=delta.baseHeight;
        return;
    }
    if ((delta.winding>0)==(change>0)) AddGroundChange(proposed,at,cell);
    else proposed[at]=prior;
    proposed[at].sweep=delta;
}

std::vector<Point> WalkConnectivity::SelectBackAccess()
{
    std::vector<Point> openings;
    if (!allowBackAccess_ || !Active()) return openings;
    const auto& graph=*graph_;
    std::set<Point> available;
    // Both ends may be ordinary ground on the closed curve. Include
    // high shelves even when no native frame occupies the sampled point.
    const auto& map=graph.Domain();
    for (int y=1;y<map.Extent();++y) {
        const auto [first,last]=map.AxisRange(y);
        for (int x=first;x<=last;++x) {
            const Point p{x,y};
            const auto low=Raw(p);
            if (!CanSurface(p,low) || graph.Level(graph.Index(p))==MapDomain::Outside) continue;
            const auto high=CliffShadow(p,low.height,low.susceptible,[&](Point q) {
                return map.Contains(q) ? Raw(q).height : MapDomain::Outside;
            });
            if (high) available.insert(p);
        }
    }
    // Decide each patch once, against all previously accepted removals.
    // Two touching shadow rows can run for hundreds of cells. Keep the
    // decision local to the width of a native approach so one crossing
    // cannot cause an otherwise unrelated bank to be resurfaced.
    while (!available.empty()) {
        std::vector<Point> strip{*available.begin()};
        available.erase(available.begin());
        Changes plain,previous;
        for (std::size_t k=0;k<strip.size();++k) {
            const auto p=strip[k];
            auto cell=Raw(p);
            cell.ordinary=false;
            plain.emplace(p,cell);
            for (int y=-1;y<=1;++y) for (int x=-1;x<=1;++x) {
                const auto next=p+Point{x,y};
                const auto span=next-strip.front();
                if (std::max(std::abs(span.x),std::abs(span.y))<=CliffPortApproach && available.erase(next))
                    strip.push_back(next);
            }
        }
        if (Accept(plain,previous)) openings.insert(openings.end(),strip.begin(),strip.end());
    }
    return openings;
}

// A few fringe sites may peel away. Retain each main part of
// a landing's floor and every surviving deepest site. Report two
// genuinely separated witnesses even for a split within one bank.
// A cliff back and its projected shadow can enclose a long ribbon
// of clear contacts. It remains walkable, but is not a second floor
// if the *entire* component fits inside the actual projection band.
// Never exempt an entrance, destination or an independent bank.
std::optional<Point> WalkConnectivity::Detached(std::size_t i,const WalkRegions::Population& live)
{
    const auto& graph=*graph_;
    const auto apronOnly=[&](Point seed,int level) {
        const int extent=graph.Domain().Extent();
        std::vector<int> queue{graph.Index(seed)};
        std::set<int> seen{queue.front()};
        bool shadow=false;
        for (std::size_t head=0;head<queue.size();++head) {
            const int i=queue[head];
            const Point p{i%extent,i/extent};
            if (graph.Level(i)!=level || !Raw(p).susceptible) return false;
            bool under=false;
            for (int y=0;y<=BackProbe.y;++y) for (int x=0;x<=BackProbe.x;++x) {
                const auto rock=p+Point{x,y};
                if (!graph.Domain().Contains(rock) || Raw(rock).height<level+CliffOcclusionRise) continue;
                under=true;
                const auto back=rock-BackProbe;
                if (graph.Domain().Contains(back) && Raw(back).walk==level && Raw(back).susceptible &&
                    graph.Level(graph.Index(back))==MapDomain::Outside) shadow=true;
            }
            if (!under) return false;
            graph.VisitOpenSteps(i,[&](LocalWalkGraph::Step step) {
                if (seen.insert(step.peer).second) queue.push_back(step.peer);
                return false;
            });
        }
        return shadow;
    };
    if (!live.split) return {};
    const auto& origin=origins_[i];
    if (origin.floor!=MapDomain::Outside)
        for (auto p : live.otherMajor)
            if (!apronOnly(p,origin.floor)) return p;
    for (auto p : origin.deepest)
        if (graph.Level(graph.Index(p))==origin.floor && !regions_->Connected(p,live.witness)
            && !apronOnly(p,origin.floor))
            return p;
    return {};
}

std::optional<WalkRejection> WalkConnectivity::Accept(const Changes& proposed,Changes& previous,
    std::vector<Point>* cut,WalkPassageEvidence* evidence,std::vector<WalkSample>* samples)
{
    if (samples) samples->clear();
    if (cut) cut->clear();
    if (evidence) *evidence={};
    auto& graph=*graph_;
    static const bool detailRequested=[] {
        char* value=nullptr;
        std::size_t size=0;
        const bool enabled=_dupenv_s(&value,&size,"NG_WALK_DETAIL")==0 && value;
        std::free(value);
        return enabled;
    }();
    std::vector<WalkRegions::Population> beforeLive;
    if (evidence && regions_ && detailRequested) { regions_->Refresh(graph); beforeLive=regions_->DominantComponents(); }
    std::map<Point,int> displaced;
    Apply(proposed,&previous,&displaced);
    if (displaced.empty()) return {};
    // Capture from the still-applied walk graph; restore() rewrites *cut to
    // the rock cell and rolls the graph back, so evidence must be built first.
    const auto capture=[&](Point from,Point to,std::vector<Point> contacts) {
        if (!evidence) return;
        evidence->first=from;
        evidence->last=to;
        const auto beforeLevelAt=[&](Point p,std::map<Point,int>& disp) {
            if (!graph.Domain().Contains(p)) return MapDomain::Outside;
            if (const auto it=disp.find(p); it!=disp.end()) return it->second;
            return graph.Level(graph.Index(p));
        };
        const auto levelAfter=[&](Point p) {
            return graph.Domain().Contains(p) ? graph.Level(graph.Index(p)) : MapDomain::Outside;
        };
        const auto levelBefore=[&](Point p) -> int {
            if (!graph.Domain().Contains(p)) return MapDomain::Outside;
            if (const auto it=displaced.find(p); it!=displaced.end()) return it->second;
            return graph.Level(graph.Index(p));
        };
        if (samples && !displaced.empty()) {
            const auto live=graph.Components();
            const auto label=[&](Point p) -> std::size_t {
                return graph.Domain().Contains(p) ? live.label[graph.Index(p)] : 0;
            };
            Point lo=displaced.begin()->first,hi=lo;
            for (const auto& [p,z] : displaced) {
                lo.x=std::min(lo.x,p.x); lo.y=std::min(lo.y,p.y);
                hi.x=std::max(hi.x,p.x); hi.y=std::max(hi.y,p.y);
            }
            std::size_t wide=0;
            getenv_s(&wide,nullptr,0,"NG_WALK_WIDE");
            const int margin=wide ? graph.Domain().Extent() : 10;
            for (int y=std::max(0,lo.y-margin);y<=std::min(graph.Domain().Extent()-1,hi.y+margin);++y)
            for (int x=std::max(0,lo.x-margin);x<=std::min(graph.Domain().Extent()-1,hi.x+margin);++x) {
                const Point p{x,y};
                if (!graph.Domain().Contains(p)) continue;
                const auto raw=Raw(p);
                samples->push_back({p,levelBefore(p),levelAfter(p),raw.walk,raw.height,label(p),label(from),label(to)});
            }
        }
        evidence->cuts.clear();
        evidence->changed.clear();
        const auto fill=[&](Point at) {
            if (!graph.Domain().Contains(at)) return WalkCutLevel{at};
            WalkCutLevel row;
            row.at=at;
            row.beforeLevel=levelBefore(at);
            row.afterLevel=levelAfter(at);
            row.proposalChanged=proposed.contains(at) || std::ranges::any_of(BackProbes,
                [&](Point d){ return proposed.contains(at+d); });
            return row;
        };
        for (const Point at : contacts) {
            if (!graph.Domain().Contains(at)) continue;
            evidence->cuts.push_back(fill(at));
        }
        for (const auto& [at,level] : displaced) evidence->changed.push_back(fill(at));
        // A walk step's openness depends only on its endpoint levels, so an
        // edge that was open before and is closed now must touch a displaced
        // cell. Capture those lost connections while the graph is applied.
        std::map<std::pair<Point,Point>,WalkLostEdge> lost;
        for (const auto& [at,prior] : displaced) {
            if (!graph.Domain().Contains(at)) continue;
            const int after=graph.Level(graph.Index(at));
            graph.VisitSteps(graph.Index(at),[&](LocalWalkGraph::Step step) {
                const Point peer{step.peer%graph.Domain().Extent(),step.peer/graph.Domain().Extent()};
                if (!graph.Domain().Contains(peer)) return false;
                int priorPeer=graph.Level(step.peer);
                if (const auto it=displaced.find(peer); it!=displaced.end()) priorPeer=it->second;
                const int afterPeer=graph.Level(step.peer);
                if (step.Open(prior,priorPeer) && !step.Open(after,afterPeer)) {
                    const auto pair=std::minmax(at,peer);
                    auto& row=lost[pair];
                    row.a=pair.first; row.b=pair.second;
                    if (pair.first==at) {
                        row.aBefore=prior; row.aAfter=after; row.bBefore=priorPeer; row.bAfter=afterPeer;
                    } else {
                        row.aBefore=priorPeer; row.aAfter=afterPeer; row.bBefore=prior; row.bAfter=after;
                    }
                }
                return false;
            });
        }
        for (const auto& [key,row] : lost) evidence->lostEdges.push_back(row);
        if (regions_ && detailRequested) {
            regions_->Refresh(graph);
            const auto afterLive=regions_->DominantComponents();
            const auto levelAfterOf=[&](Point p) {
                return graph.Domain().Contains(p) ? graph.Level(graph.Index(p)) : MapDomain::Outside;
            };
            const auto fillOrigin=[&](std::size_t index) {
                PassageOriginSnapshot snap;
                snap.area=index;
                snap.center=origins_[index].center;
                snap.floor=origins_[index].floor;
                snap.deepestCount=origins_[index].deepest.size();
                if (index<beforeLive.size()) {
                    snap.beforeSize=beforeLive[index].size;
                    snap.beforeComponent=beforeLive[index].component;
                    snap.beforeWitness=beforeLive[index].witness;
                    snap.beforeSplit=beforeLive[index].split;
                }
                if (index<afterLive.size()) {
                    snap.afterSize=afterLive[index].size;
                    snap.afterComponent=afterLive[index].component;
                    snap.afterWitness=afterLive[index].witness;
                    snap.afterSplit=afterLive[index].split;
                }
                const auto sites=regions_->AreaSites(index);
                snap.sitesCount=sites.size();
                const int extent=graph.Domain().Extent();
                for (const int idx : sites) {
                    const Point p{idx%extent,idx/extent};
                    PassageOriginSite s;
                    s.at=p;
                    s.beforeLevel=beforeLevelAt(p,displaced);
                    s.afterLevel=levelAfterOf(p);
                    s.floor=snap.floor;
                    s.direct=proposed.contains(p) && proposed.find(p)->second.walk==MapDomain::Outside;
                    if (s.beforeLevel!=MapDomain::Outside && s.afterLevel==MapDomain::Outside)
                        s.shadow=Shadow(p,Raw(p)).has_value();
                    if (s.afterLevel!=MapDomain::Outside) s.category="walk-after";
                    else if (s.direct) s.category="direct";
                    else if (s.shadow) s.category="shadow";
                    else if (s.beforeLevel!=MapDomain::Outside) s.category="level-change";
                    else s.category="unwalked";
                    snap.sites.push_back(s);
                }
                evidence->origins.push_back(std::move(snap));
            };
            if (evidence->firstAreaIndex>=0) fillOrigin(static_cast<std::size_t>(evidence->firstAreaIndex));
            if (evidence->lastAreaIndex>=0 && evidence->lastAreaIndex!=evidence->firstAreaIndex)
                fillOrigin(static_cast<std::size_t>(evidence->lastAreaIndex));
        }
    };
    // A cut should point to the responsible rock in the proposed chain,
    // so that the shared native search can prune that contact.
    const auto captureLandingPairsAfter=[&] {
        if (!evidence || !regions_) return;
        if (!detailRequested) return;
        std::vector<Point> probes={evidence->first,evidence->last};
        std::vector<std::pair<int,Point>> landings;
        for (const Point at : fixed_.walkEntrances) {
            const int d=std::abs(at.x-evidence->last.x)+std::abs(at.y-evidence->last.y);
            landings.push_back({d,at});
        }
        std::ranges::sort(landings,{},[](const auto& a){ return a.first; });
        for (const auto& [d,at] : landings) {
            (void)d;
            if (probes.size()<6 && std::ranges::find(probes,at)==probes.end()) probes.push_back(at);
        }
        for (std::size_t i=0;i<probes.size();++i) for (std::size_t j=i+1;j<probes.size();++j) {
            WalkPassageEvidence::LandingPair lp;
            lp.from=probes[i]; lp.to=probes[j];
            lp.fromAfter=graph.Domain().Contains(lp.from) ? graph.Level(graph.Index(lp.from)) : MapDomain::Outside;
            lp.toAfter=graph.Domain().Contains(lp.to) ? graph.Level(graph.Index(lp.to)) : MapDomain::Outside;
            lp.after=lp.fromAfter!=MapDomain::Outside && lp.toAfter!=MapDomain::Outside
                && regions_->Connected(lp.from,lp.to);
            evidence->landingPairs.push_back(lp);
        }
    };
    const auto completeAfterRollback=[&] {
        if (!evidence || !detailRequested || !regions_) return;
        if (!evidence->landingPairs.empty()) regions_->Refresh(graph);
        for (auto& lp : evidence->landingPairs) {
            lp.fromBefore=graph.Domain().Contains(lp.from) ? graph.Level(graph.Index(lp.from)) : MapDomain::Outside;
            lp.toBefore=graph.Domain().Contains(lp.to) ? graph.Level(graph.Index(lp.to)) : MapDomain::Outside;
            lp.before=lp.fromBefore!=MapDomain::Outside && lp.toBefore!=MapDomain::Outside
                && regions_->Connected(lp.from,lp.to);
        }
        for (const auto& snap : evidence->origins) {
            if (snap.afterSize==0 && snap.beforeSize>0) evidence->rejectionKind="vanished-origin";
            else if (snap.afterSplit || snap.beforeSplit) {
                if (evidence->rejectionKind.empty()) evidence->rejectionKind="detached-major";
            }
        }
        if (evidence->rejectionKind.empty()) evidence->rejectionKind="separated-components";
    };
    const auto restore=[&] {
        if (evidence) {
            const auto remember=[&](Point p) {
                if (graph.Domain().Contains(p) && graph.Level(graph.Index(p))==MapDomain::Outside)
                    if (const auto source=Shadow(p,Raw(p))) evidence->coveredBy.emplace(p,*source);
            };
            for (const auto& c : evidence->cuts) remember(c.at);
            for (const auto& c : evidence->changed) remember(c.at);
            for (const auto p : evidence->shadowGaps) remember(p);
            for (const auto& edge : evidence->lostEdges) { remember(edge.a); remember(edge.b); }
        }
        if (cut) for (auto& p : *cut) {
            if (const auto q=Shadow(p,Raw(p))) {
                const auto low=Raw(p);
                if (const auto it=previous.find(*q);it!=previous.end() && !CastsCliffShadow(low.height,it->second.height))
                    p=*q;
            }
        }
        Undo(previous);
        previous.clear();
        completeAfterRollback();
    };
    if (regions_) regions_->Refresh(graph);
    for (const auto& [at,level,destination] : fixed_.walkLandings) {
        if (graph.Level(graph.Index(at))==level && (!destination
            || regions_->Connected(at,*destination))) continue;
        if (cut || evidence) {
            if (graph.Level(graph.Index(at))!=level) {
                if (cut) cut->push_back(at);
                capture(at,destination.value_or(at),{at});
            } else if (destination) {
                auto contacts=regions_->LostContacts(graph,displaced,at,*destination);
                if (cut) *cut=contacts;
                capture(at,*destination,contacts);
            }
            captureLandingPairsAfter();
        }
        restore();
        return WalkRejection{at,destination.value_or(at),"blocked landing"};
    }
    if (!passages_.empty()) {
        const auto live=regions_->DominantComponents();
        for (const auto& [first,last] : passages_) {
            const auto& a=live[first];
            const auto& b=live[last];
            auto from=a.size ? a.witness : origins_[first].center;
            auto to=b.size ? b.witness : origins_[last].center;
            if (a.size && a.component==b.component) {
                if (auto p=Detached(first,live[first])) from=*p;
                else if (auto q=Detached(last,live[last])) to=*q;
                else continue;
            }
            ++passageRejections_;
            if (evidence && detailRequested) {
                evidence->firstAreaIndex=static_cast<long long>(first);
                evidence->lastAreaIndex=static_cast<long long>(last);
                evidence->firstAreaHadSize=a.size!=0;
                evidence->lastAreaHadSize=b.size!=0;
            }
            if ((cut || evidence) && a.size && b.size) {
                auto contacts=regions_->LostContacts(graph,displaced,from,to);
                if (cut) *cut=contacts;
                capture(from,to,contacts);
            } else if (evidence) {
                capture(from,to,{});
            }
            captureLandingPairsAfter();
            restore();
            return WalkRejection{from,to,"separated playable banks"};
        }
    }
    for (auto& c : crossings_) if (c.dirty) {
        if (!fixed_.walkWindows[c.window].Trace(graph,c.certificate)) {
            const int extent=graph.Domain().Extent();
            const auto point=[&](int i) { return Point{i%extent,i/extent}; };
            // All possible routes have just been tested. Report only
            // changed contacts of the previously valid crossing.
            std::vector<Point> contacts;
            for (int i:c.certificate) if (displaced.contains(point(i))) contacts.push_back(point(i));
            const auto from=point(c.certificate.back()),to=point(c.certificate.front());
            if (cut) *cut=contacts;
            capture(from,to,contacts);
            captureLandingPairsAfter();
            restore();
            return WalkRejection{from,to,"lost local crossing"};
        }
        c.dirty=false;
    }
    for (auto& c : circuits_) if (c.dirty) {
        std::vector<int> replacement;
        // A previous arm can hide the very cell beside the lost
        // contact. Its owner did not change in this proposal, so it
        // will never appear among the displaced endpoints themselves.
        std::vector<Point> gaps;
        if (evidence) for (const auto& [at,prior]:displaced) if (prior==c.level)
            for (int dy=-1;dy<=1;++dy) for (int dx=-1;dx<=1;++dx) {
                const auto p=at+Point{dx,dy};
                if (!graph.Domain().Contains(p) || proposed.contains(p) || graph.Level(graph.Index(p))!=MapDomain::Outside)
                    continue;
                const auto cell=Raw(p);
                const auto q=Shadow(p,cell);
                if (q && !proposed.contains(*q) && cell.walk==c.level && graph.PlayableLevel(p,cell.walk)==c.level &&
                    std::ranges::find(gaps,p)==gaps.end())
                    gaps.push_back(p);
            }
        if (c.ProvesNoCircuit(graph,gaps)) {
            ++circuitProofs_;
            gaps.clear();
        } else {
            ++circuitTraversals_;
            c.added.clear();
            graph.TerraceCircuit(c.level,replacement,{},{},&gaps,&c.turns);
        }
        if (replacement.empty()) {
            std::vector<Point> contacts;
            for (const auto& [at,prior] : displaced)
                if (prior==c.level || graph.Level(graph.Index(at))==c.level) contacts.push_back(at);
            if (cut) *cut=contacts;
            const int extent=graph.Domain().Extent();
            const int a=c.members.front(),b=c.members[c.members.size()/2];
            capture({a%extent,a/extent},{b%extent,b/extent},contacts);
            if (evidence) evidence->shadowGaps=std::move(gaps);
            captureLandingPairsAfter();
            restore();
            return WalkRejection{{a%extent,a/extent},{b%extent,b/extent},"lost terrace circuit"};
        }
        c.members=std::move(replacement);
        c.dirty=false;
    }
    for (auto& t : transfers_) if (t.dirty) {
        if (t.Length(graph,{},&t.certificate)<0) {
            ++transferRejections_;
            // On a failed bounded search every possible old route has
            // a first lost contact next to the reached side. Limit the
            // feedback to this frontier. Subsequent arcs can open an
            // entirely different way through the same shelf.
            std::vector<Point> contacts;
            for (const auto& [at,z] : displaced) {
                if (z!=t.floor) continue;
                const auto d=t.last-at;
                const auto least=graph.gridMetric_ ? std::abs(d.x)+std::abs(d.y) : 0;
                const auto touches=[&](LocalWalkGraph::Step step) {
                    return graph.reached_[step.peer]==graph.traversal_ && step.Open(z,z) &&
                        graph.distances_[step.peer]+step.length+least<=t.limit;
                };
                if (at==t.first || graph.VisitSteps(graph.Index(at),touches)) contacts.push_back(at);
            }
            if (cut) *cut=contacts;
            capture(t.first,t.last,contacts);
            captureLandingPairsAfter();
            restore();
            return WalkRejection{t.first,t.last,"lost direct transfer"};
        }
        std::ranges::sort(t.certificate);
        t.dirty=false;
    }
    for (const auto& bridge : bridgeRoutes_) {
        if (std::ranges::none_of(displaced,[&](const auto& entry) { return bridge.CouldChangeAt(entry.first); })) continue;
        ++bridgeChecks_;
        const auto issue=bridge.Issue(graph);
        if (issue.empty()) continue;
        ++bridgeRejections_;
        capture(bridge.FirstLanding(),bridge.LastLanding(),{});
        captureLandingPairsAfter();
        restore();
        return WalkRejection{bridge.FirstLanding(),bridge.LastLanding(),issue};
    }
    return {};
}

void WalkConnectivity::Undo(const Changes& previous)
{
    Apply(previous,nullptr,nullptr);
}

std::vector<WalkConnectivity::StateRow> WalkConnectivity::Inspect()
{
    std::vector<StateRow> rows;
    if (!graph_ || !regions_) return rows;
    auto& graph=*graph_;
    regions_->Refresh(graph);
    for (std::size_t i=0; i<fixed_.walkLandings.size(); ++i) {
        const auto& [at,level,destination]=fixed_.walkLandings[i];
        const bool ok=graph.Level(graph.Index(at))==level && (!destination || regions_->Connected(at,*destination));
        rows.push_back({"landing",i,at,destination.value_or(at),ok,ok ? std::string_view{} : "blocked landing"});
    }
    if (!passages_.empty()) {
        const auto live=regions_->DominantComponents();
        for (std::size_t k=0; k<passages_.size(); ++k) {
            const auto [first,last]=passages_[k];
            const auto& a=live[first];
            const auto& b=live[last];
            auto from=a.size ? a.witness : origins_[first].center;
            auto to=b.size ? b.witness : origins_[last].center;
            bool ok=a.size && b.size && a.component==b.component;
            if (ok) {
                if (auto p=Detached(first,live[first])) { ok=false; from=*p; }
                else if (auto q=Detached(last,live[last])) { ok=false; to=*q; }
            }
            rows.push_back({"passage",k,from,to,ok,ok ? std::string_view{} : "separated playable banks"});
        }
    }
    const int extent=graph.Domain().Extent();
    for (const auto& c:crossings_) if (c.dirty) {
        std::vector<int> replacement;
        const bool ok=fixed_.walkWindows[c.window].Trace(graph,replacement);
        const int a=c.certificate.back(), b=c.certificate.front();
        rows.push_back({"window",c.window,{a%extent,a/extent},{b%extent,b/extent},ok,
            ok ? std::string_view{} : "lost local crossing"});
    }
    for (std::size_t i=0; i<circuits_.size(); ++i) if (circuits_[i].dirty) {
        std::vector<int> replacement;
        const bool ok=graph.TerraceCircuit(circuits_[i].level,replacement);
        const int a=circuits_[i].members.front(), b=circuits_[i].members[circuits_[i].members.size()/2];
        rows.push_back({"circuit",i,{a%extent,a/extent},{b%extent,b/extent},ok,
            ok ? std::string_view{} : "lost terrace circuit"});
    }
    for (std::size_t i=0; i<transfers_.size(); ++i) if (transfers_[i].dirty) {
        const bool ok=transfers_[i].Length(graph,{},&transfers_[i].certificate)>=0;
        rows.push_back({"transfer",i,transfers_[i].first,transfers_[i].last,ok,
            ok ? std::string_view{} : "lost direct transfer"});
    }
    for (std::size_t i=0; i<bridgeRoutes_.size(); ++i) {
        const bool ok=bridgeRoutes_[i].Issue(graph).empty();
        rows.push_back({"bridge",i,bridgeRoutes_[i].FirstLanding(),bridgeRoutes_[i].LastLanding(),ok,
            ok ? std::string_view{} : "bridge route blocked"});
    }
    return rows;
}

std::size_t WalkConnectivity::OptimisticFailures(std::span<const Point> blocked,
    std::span<const Point> retained) const
{
    if (passages_.empty()) return 0;
    const auto& graph=*graph_;
    const auto& domain=graph.Domain();
    std::vector<int> component(graph.Size(),0);
    for (auto p:blocked) if (domain.Contains(p)) component[graph.Index(p)]=-1;
    for (auto p:retained) if (domain.Contains(p) && Raw(p).walk==MapDomain::Outside)
        component[graph.Index(p)]=-1;
    std::vector<int> queue;
    int count=0;
    const auto include=[&](int i) {
        if (component[i]) return;
        const Point p{i%domain.Extent(),i/domain.Extent()};
        // LocalSize is a vertical interval. Level 0 gives its lowest
        // projection, level 12 its highest. Retain any intermediate fit.
        if (!domain.InsideLocalSize(p,0) && !domain.InsideLocalSize(p,12)) {
            int z=1;
            while (z<12 && !domain.InsideLocalSize(p,z)) ++z;
            if (z==12) { component[i]=-1; return; }
        }
        component[i]=count;
        queue.push_back(i);
    };
    std::vector<std::set<int>> possible(origins_.size());
    for (std::size_t id=0;id<origins_.size();++id) {
        for (int site:regions_->AreaSites(id)) {
            if (!component[site]) {
                ++count;
                queue.clear();
                include(site);
                for (std::size_t head=0;head<queue.size();++head)
                    graph.VisitSteps(queue[head],[&](auto step) { include(step.peer); return false; });
            }
            if (component[site]>0) possible[id].insert(component[site]);
        }
    }
    return std::ranges::count_if(passages_,[&](auto pair) {
        return std::ranges::none_of(possible[pair.first],[&](int c){return possible[pair.second].contains(c);});
    });
}

std::optional<std::size_t> WalkConnectivity::OriginId(Point at) const
{
    for (std::size_t i=0; i<origins_.size(); ++i) {
        if (origins_[i].center==at) return i;
        if (std::ranges::find(origins_[i].deepest,at)!=origins_[i].deepest.end()) return i;
    }
    return {};
}

std::optional<std::size_t> WalkConnectivity::PassageId(Point first,Point last) const
{
    const auto a=OriginId(first), b=OriginId(last);
    if (!a || !b) return {};
    for (std::size_t k=0; k<passages_.size(); ++k) {
        const auto [x,y]=passages_[k];
        if ((x==*a && y==*b) || (x==*b && y==*a)) return k;
    }
    return {};
}

void WalkConnectivity::Report(std::ostream& output,bool statistics) const
{
    if (statistics && !circuits_.empty())
        output<<"terrace-traversals\t"<<circuitTraversals_<<"\nterrace-absence-proofs\t"<<circuitProofs_<<'\n';
    output << "water-bridge-checks\t" << bridgeChecks_ << "\nrejected-water-bridge-routes\t" << bridgeRejections_ << '\n';
    output << "rejected-bank-cuts\t" << passageRejections_ << '\n';
    if (!transfers_.empty()) output<<"rejected-transfer-cuts\t"<<transferRejections_<<'\n';
    for (const auto& t : transfers_) output<<"shelf-transfer\t"<<t.first.x<<'\t'<<t.first.y<<'\t'
        <<t.last.x<<'\t'<<t.last.y<<'\t'<<t.floor<<'\t'<<t.initial<<'\t'<<t.limit<<'\n';
    for (const auto& [a,b] : passages_) {
        const auto first=origins_[a].center,last=origins_[b].center;
        output << (origins_[b].floor==MapDomain::Outside ? "bank-passage\t" : "access-passage\t") << first.x << '\t' << first.y << '\t' << last.x << '\t' << last.y << '\n';
    }
    for (const auto& bridge : bridgeIssuesAtStart_)
        output << "confirmed-water-bridge-issue\t" << bridge.first.x << '\t' << bridge.first.y
            << '\t' << bridge.last.x << '\t' << bridge.last.y << '\t' << bridge.reason << '\n';
}

bool LocalWalkGraph::AllowsRemoval(std::span<const Point> sites) const
{
    if (!reciprocal_) throw std::logic_error("bypass requires bidirectional contacts");
    const int pitch=domain_.Extent();
    return HasBypass(sites,[&](Point p,const auto& offer) {
        VisitOpenSteps(Index(p),[&](Step step) {
            offer(Point{step.peer%pitch,step.peer/pitch});
            return false;
        });
    });
}

// Update the live graph only after all surviving incident edges have
// a replacement route. Outside LocalSize no playable vertex is removed.
bool LocalWalkGraph::TryRemove(std::span<const Point> sites)
{
    if (!AllowsRemoval(sites)) return false;
    for (const auto p : sites) SetLevel(p,MapDomain::Outside);
    return true;
}

bool LocalWalkGraph::TryBlock(Point at)
{
    return Level(Index(at))==MapDomain::Outside || TryRemove(std::array{at});
}

std::vector<int> LocalWalkGraph::Distances(Point origin,int unreachable) const
{
    return DistancesFrom(std::span(&origin,1),unreachable);
}

std::vector<int> LocalWalkGraph::DistancesFrom(std::span<const Point> starts,int unreachable) const
{
    std::vector<int> dist(Size(),unreachable);
    using Visit=std::pair<int,int>;
    std::priority_queue<Visit,std::vector<Visit>,std::greater<>> frontier;
    for (auto p : starts) {
        const int start=Index(p);
        if (!dist[start]) continue;
        dist[start]=0;
        frontier.emplace(0,start);
    }
    while (!frontier.empty()) {
        const auto [steps,at]=frontier.top();
        frontier.pop();
        if (dist[at]!=steps) continue;
        VisitOpenSteps(at,[&](auto step) {
            const int length=steps+step.length;
            if (dist[step.peer]>length) {
                dist[step.peer]=length;
                frontier.emplace(length,step.peer);
            }
            return false;
        });
    }
    return dist;
}

LocalWalkGraph::Regions LocalWalkGraph::Components(std::span<const Point> omitted) const
{
    Regions result;
    auto& label=result.label;
    label.resize(Size());
    for (auto p : omitted) label[Index(p)]=Size()+1;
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
    for (auto p : omitted) label[Index(p)]=0;
    return result;
}

ConnectivityReport ReportConnectivity(const LocalWalkGraph& graph,
    std::span<const MainCliffAccess> targets,const std::filesystem::path& stages,
    std::span<const std::uint8_t> slopes)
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
        regions << "component\tflat-cells\tx\ty\tlevel" << (slopes.empty() ? "\n" : "\tslope-cells\n");
        links << "contour\tupper-x\tupper-y\tlower-x\tlower-y\tupper-component\tlower-component\tstatus\n";
    }
    const auto [label,flats]=graph.Components();
    std::vector<std::size_t> graded(flats.size()+1);
    for (std::size_t i=0; i<slopes.size(); ++i) if (slopes[i]) ++graded[label[i]];
    for (const auto& [at,total] : flats) {
        const auto count=total-graded[label[at]];
        ++result.components;
        if (count>=MinimumConnectedRegionArea) ++result.majorComponents;
        if (regions.is_open()) {
            regions << label[at] << '\t' << count << '\t'
                << at%domain.Extent() << '\t' << at/domain.Extent() << '\t' << graph.Level(at);
            if (!slopes.empty()) regions << '\t' << graded[label[at]];
            regions << '\n';
        }
    }
    for (const auto& link : targets) {
        const auto a=label[graph.Index(link.upper)],b=label[graph.Index(link.lower)];
        const char* status="connected";
        if (!a || !b) { ++result.unavailable; status="endpoint-blocked"; }
        else if (a!=b) { ++result.disconnected; status="disconnected"; }
        if ((!a || !b || a!=b) && !result.firstFailure) result.firstFailure=link;
        if (links.is_open()) links << link.contour << '\t' << link.upper.x << '\t' << link.upper.y
            << '\t' << link.lower.x << '\t' << link.lower.y << '\t' << a << '\t' << b << '\t' << status << '\n';
    }
    return result;
}
}
