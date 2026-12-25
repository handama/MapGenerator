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
    std::vector<int>* trace,int floor,std::span<const int> originalFloor)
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
    const Point q=p+BackProbe;
    if (!domain.Contains(q)) return 0;
    const auto& high=cells[domain.Index(q)];
    if (high.elevation<CliffOcclusionRise || !MapGenHills::IsCliffBack(rules.Surface(high.tile,high.subTile).terrain))
        return 0;
    return high.elevation-CliffOcclusionRise+1;
}

bool CoveredClear(const MapDomain& domain,const CliffRules& rules,std::span<const MapCell> cells,Point p)
{
    if (!domain.Contains(p)) return false;
    const auto& low=cells[domain.Index(p)];
    return low.elevation<MinimumClearLevel(domain,rules,cells,p) &&
        MapGenHills::CanBeCoveredByCliff(rules.Surface(low.tile,low.subTile).terrain);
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

WalkConnectivity::Contact::Contact(int access,int terrain,int elevation)
    : walk(access),rock(MapGenHills::IsCliffBack(terrain) ? elevation : MapDomain::Outside),
      clear(access!=MapDomain::Outside && MapGenHills::CanBeCoveredByCliff(terrain))
{}

WalkConnectivity::Contact WalkConnectivity::Raw(Point at) const
{
    if (const auto it=contacts_.find(at);it!=contacts_.end()) return it->second;
    return graph_->guides_->At(at,graph_->Index(at));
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
        if (next==Contact{graph.guides_->At(at,graph.Index(at))}) contacts_.erase(at);
        else contacts_.insert_or_assign(at,next);
        affected.push_back(at);
        if (old.rock!=next.rock && domain.Contains(at-BackProbe)) affected.push_back(at-BackProbe);
    }
    for (const auto at : affected) {
        const auto raw=Raw(at);
        const int prior=graph.Level(graph.Index(at));
        const auto q=at+BackProbe;
        const bool hidden=raw.clear && domain.Contains(q) && Raw(q).rock>=raw.walk+CliffOcclusionRise;
        const int level=hidden ? MapDomain::Outside : graph.PlayableLevel(at,raw.walk);
        if (level==prior) continue;
        if (displaced) displaced->emplace(at,prior);
        graph.ApplyPavingContact(at,level);
        if (regions_) regions_->Invalidate(at);
        for (auto& t : transfers_) if (!t.dirty && std::ranges::binary_search(t.certificate,graph.Index(at)))
            t.dirty=true;
        for (auto& c : circuits_) if (!c.dirty && std::ranges::binary_search(c.members,graph.Index(at)))
            c.dirty=true;
    }
}

WalkConnectivity::WalkConnectivity(const HeightField& ground,const CurveRegionValues& wet,const TerrainDraft& fixed,
    std::span<const RampPlacement> ramps,
    std::span<const WaterBridgePlacement> bridges,const CliffRules* rules)
    : fixed_(fixed)
{
    if (ground.symmetry.descentLevels<=1 && bridges.empty() && fixed.walkLandings.empty()
        && fixed.walkInteriors.empty() && fixed.walkEntrances.empty()) return;
    auto& graph=graph_.emplace(ground,wet,ramps);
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
}

// Find one closed walk at the given level with non-zero winding around the
// symmetry pivot. Certificates only speed up checks; no route is reserved.
bool LocalWalkGraph::TerraceCircuit(int level,std::vector<int>& cycle,std::span<const int> floors,
    std::span<const int> blocked) const
{
    cycle.clear();
    const auto& graph=*this;
    const auto& domain=Domain();
    const auto eligible=[&](int i) {
        return Level(i)!=MapDomain::Outside && (floors.empty() ? Level(i) : floors[i])==level;
    };
    const int extent=domain.Extent(),unseen=std::numeric_limits<int>::max();
    std::vector<int> turns(graph.Size(),unseen),parent(graph.Size(),-1),queue;
    for (int i : blocked) { turns[i]=0; parent[i]=-2; }
    for (int start=0; start<int(graph.Size()) && cycle.empty(); ++start) {
        if (turns[start]!=unseen || !eligible(start)) continue;
        queue.assign(1,start);
        turns[start]=0;
        parent[start]=-1;
        for (std::size_t head=0; head<queue.size() && cycle.empty(); ++head) {
            const int a=queue[head];
            const Point pa{a%extent,a/extent};
            graph.VisitOpenSteps(a,[&](LocalWalkGraph::Step step) {
                const int b=step.peer;
                if (!eligible(b) || parent[b]==-2) return false;
                const Point pb{b%extent,b/extent};
                const int w=turns[a]+WindingStep(pa,pb,domain.symmetry.center);
                if (turns[b]==unseen) {
                    turns[b]=w;
                    parent[b]=a;
                    queue.push_back(b);
                    return false;
                }
                if (turns[b]==w) return false;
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
    return false;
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
        || !circuits_.empty();
}

void WalkConnectivity::AddGroundChange(Changes& proposed,Point at,BoundarySurfaceCell cell) const
{
    if (!fixed_.keyFrames[graph_->Index(at)]) proposed[at]=LocalWalkGraph::GroundLevel(cell);
}

std::optional<WalkRejection> WalkConnectivity::Accept(const Changes& proposed,Changes& previous,
    std::vector<Point>* cut,WalkPassageEvidence* evidence)
{
    if (cut) cut->clear();
    if (evidence) *evidence={};
    auto& graph=*graph_;
    char* detailEnvCheck=nullptr; std::size_t detailLenCheck=0;
    const bool detailRequested=_dupenv_s(&detailEnvCheck,&detailLenCheck,"NG_WALK_DETAIL")==0 && detailEnvCheck!=nullptr;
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
        evidence->cuts.clear();
        evidence->changed.clear();
        const auto fill=[&](Point at) {
            if (!graph.Domain().Contains(at)) return WalkCutLevel{at};
            WalkCutLevel row;
            row.at=at;
            row.beforeLevel=levelBefore(at);
            row.afterLevel=levelAfter(at);
            row.proposalChanged=proposed.contains(at) ||
                (graph.Domain().Contains(at+BackProbe) && proposed.contains(at+BackProbe));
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
        static const bool detailWalk=[] { char* v=nullptr; std::size_t n=0; return _dupenv_s(&v,&n,"NG_WALK_DETAIL")==0 && v!=nullptr; }();
        if (regions_ && detailWalk) {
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
                    const Point q=p+BackProbe;
                    if (proposed.contains(q) && proposed.find(q)->second.rock!=MapDomain::Outside
                        && s.beforeLevel!=MapDomain::Outside && proposed.find(q)->second.rock>=s.beforeLevel+CliffOcclusionRise
                        && s.afterLevel==MapDomain::Outside) s.shadow=true;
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
        static const bool detailWalk=[] { char* v=nullptr; std::size_t n=0; return _dupenv_s(&v,&n,"NG_WALK_DETAIL")==0 && v!=nullptr; }();
        if (!detailWalk) return;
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
        static const bool detailWalk=[] { char* v=nullptr; std::size_t n=0; return _dupenv_s(&v,&n,"NG_WALK_DETAIL")==0 && v!=nullptr; }();
        if (!evidence || !detailWalk || !regions_) return;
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
        if (cut) for (auto& p : *cut) {
            const auto q=p+BackProbe;
            if (const auto it=previous.find(q);it!=previous.end() && Raw(p).clear &&
                Raw(q).rock>=Raw(p).walk+CliffOcclusionRise && it->second.rock<Raw(p).walk+CliffOcclusionRise) p=q;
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
        // A few fringe sites may peel away. Retain each main part of
        // a landing's floor and every surviving deepest site. Report two
        // genuinely separated witnesses even for a split within one bank.
        // A cliff back and its projected shadow can enclose a long ribbon
        // of clear contacts. It remains walkable, but is not a second floor
        // if the *entire* component fits inside the actual projection band.
        // Never exempt an entrance, destination or an independent bank.
        const auto apronOnly=[&](Point seed,int level) {
            const int extent=graph.Domain().Extent();
            std::vector<int> queue{graph.Index(seed)};
            std::set<int> seen{queue.front()};
            bool shadow=false;
            for (std::size_t head=0;head<queue.size();++head) {
                const int i=queue[head];
                const Point p{i%extent,i/extent};
                if (graph.Level(i)!=level || !Raw(p).clear) return false;
                bool under=false;
                for (int y=0;y<=BackProbe.y;++y) for (int x=0;x<=BackProbe.x;++x) {
                    const auto rock=p+Point{x,y};
                    if (!graph.Domain().Contains(rock) || Raw(rock).rock<level+CliffOcclusionRise) continue;
                    under=true;
                    const auto back=rock-BackProbe;
                    if (graph.Domain().Contains(back) && Raw(back).walk==level && Raw(back).clear &&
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
        const auto detached=[&](std::size_t i) -> std::optional<Point> {
            if (!live[i].split) return {};
            const auto& origin=origins_[i];
            if (origin.floor!=MapDomain::Outside)
                for (auto p : live[i].otherMajor)
                    if (!apronOnly(p,origin.floor)) return p;
            for (auto p : origin.deepest)
                if (graph.Level(graph.Index(p))==origin.floor && !regions_->Connected(p,live[i].witness)
                    && !apronOnly(p,origin.floor))
                    return p;
            return {};
        };
        for (const auto& [first,last] : passages_) {
            const auto& a=live[first];
            const auto& b=live[last];
            auto from=a.size ? a.witness : origins_[first].center;
            auto to=b.size ? b.witness : origins_[last].center;
            if (a.size && a.component==b.component) {
                if (auto p=detached(first)) from=*p;
                else if (auto q=detached(last)) to=*q;
                else continue;
            }
            ++passageRejections_;
            char* detailEnv=nullptr; std::size_t detailLen=0;
            if (evidence && _dupenv_s(&detailEnv,&detailLen,"NG_WALK_DETAIL")==0 && detailEnv) {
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
    for (auto& c : circuits_) if (c.dirty) {
        std::vector<int> replacement;
        if (!graph.TerraceCircuit(c.level,replacement)) {
            std::vector<Point> contacts;
            for (const auto& [at,prior] : displaced)
                if (prior==c.level || graph.Level(graph.Index(at))==c.level) contacts.push_back(at);
            if (cut) *cut=contacts;
            const int extent=graph.Domain().Extent();
            const int a=c.members.front(),b=c.members[c.members.size()/2];
            capture({a%extent,a/extent},{b%extent,b/extent},contacts);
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
        const auto apronOnly=[&](Point seed,int level) {
            const int extent=graph.Domain().Extent();
            std::vector<int> queue{graph.Index(seed)};
            std::set<int> seen{queue.front()};
            bool shadow=false;
            for (std::size_t head=0;head<queue.size();++head) {
                const int i=queue[head];
                const Point p{i%extent,i/extent};
                if (graph.Level(i)!=level || !Raw(p).clear) return false;
                bool under=false;
                for (int y=0;y<=BackProbe.y;++y) for (int x=0;x<=BackProbe.x;++x) {
                    const auto rock=p+Point{x,y};
                    if (!graph.Domain().Contains(rock) || Raw(rock).rock<level+CliffOcclusionRise) continue;
                    under=true;
                    const auto back=rock-BackProbe;
                    if (graph.Domain().Contains(back) && Raw(back).walk==level && Raw(back).clear &&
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
        const auto detached=[&](std::size_t i) -> std::optional<Point> {
            if (!live[i].split) return {};
            const auto& origin=origins_[i];
            if (origin.floor!=MapDomain::Outside)
                for (auto p : live[i].otherMajor)
                    if (!apronOnly(p,origin.floor)) return p;
            for (auto p : origin.deepest)
                if (graph.Level(graph.Index(p))==origin.floor && !regions_->Connected(p,live[i].witness)
                    && !apronOnly(p,origin.floor))
                    return p;
            return {};
        };
        for (std::size_t k=0; k<passages_.size(); ++k) {
            const auto [first,last]=passages_[k];
            const auto& a=live[first];
            const auto& b=live[last];
            auto from=a.size ? a.witness : origins_[first].center;
            auto to=b.size ? b.witness : origins_[last].center;
            bool ok=a.size && b.size && a.component==b.component;
            if (ok) {
                if (auto p=detached(first)) { ok=false; from=*p; }
                else if (auto q=detached(last)) { ok=false; to=*q; }
            }
            rows.push_back({"passage",k,from,to,ok,ok ? std::string_view{} : "separated playable banks"});
        }
    }
    const int extent=graph.Domain().Extent();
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

void WalkConnectivity::Report(std::ostream& output) const
{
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
