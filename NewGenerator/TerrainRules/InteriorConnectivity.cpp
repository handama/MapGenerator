#include "InteriorConnectivity.h"

#include <algorithm>
#include <numeric>
#include <unordered_map>

namespace NewGenerator
{
PendingPassages::PendingPassages(const MapDomain& map) : map_(map),
    blocked_(std::size_t(map.Extent())*map.Extent()),parent_(blocked_.size(),blocked_.size())
{}

void PendingPassages::Add(std::size_t id,int step,const std::array<std::vector<Point>,2>& ends,
    std::span<const Point> hint)
{
    if (step<1 || ends[0].empty() || ends[1].empty()) return;
    Link link{step,ends,{}};
    const auto near=[](Point a,Point b) {
        return std::max(std::abs(a.x-b.x),std::abs(a.y-b.y));
    };
    for (auto p : hint) if (map_.Contains(p)) {
        if (blocked_[map_.Index(p)] || (!link.proof.empty() && near(link.proof.back(),p)>step)) {
            link.proof.clear();
            break;
        }
        link.proof.push_back(p);
    }
    if (link.proof.empty() ||
        std::ranges::find(ends[0],link.proof.front())==ends[0].end() ||
        std::ranges::find(ends[1],link.proof.back())==ends[1].end()) {
        // Only attribute a separation to a candidate if a passage
        // actually existed before it. The pending solver diagnoses
        // an already impossible pair at its own ports.
        if (!Connected(link)) return;
    }
    pending_.emplace(id,std::move(link));
}

bool PendingPassages::Connected(Link& link)
{
    const auto none=blocked_.size();
    queue_.clear();
    const auto visit=[&](Point p,std::size_t prev) {
        const auto i=map_.Index(p);
        if (blocked_[i] || parent_[i]!=none) return;
        parent_[i]=prev;
        queue_.push_back(p);
    };
    for (auto p : link.ends[0]) visit(p,queue_.size());
    bool found=false;
    for (std::size_t head=0;head<queue_.size();++head) {
        const auto p=queue_[head];
        if (std::ranges::find(link.ends[1],p)!=link.ends[1].end()) {
            link.proof.clear();
            for (auto k=head;;) {
                const auto q=queue_[k];
                link.proof.push_back(q);
                auto prev=parent_[map_.Index(q)];
                if (prev==k) break;
                k=prev;
            }
            found=true;
            break;
        }
        for (int y=p.y-link.step;y<=p.y+link.step;++y) {
            const auto [left,right]=map_.AxisRange(y);
            for (int x=std::max(left,p.x-link.step);x<=std::min(right,p.x+link.step);++x)
                visit({x,y},head);
        }
    }
    for (auto p : queue_) parent_[map_.Index(p)]=none;
    return found;
}

std::optional<std::size_t> PendingPassages::Take(std::span<const Point> cells)
{
    std::vector<std::size_t> added;
    for (auto p : cells) {
        const auto i=map_.Index(p);
        if (!blocked_[i]) {
            added.push_back(i);
            blocked_[i]=true;
        }
    }
    for (auto& [id,link] : pending_) {
        if (std::ranges::none_of(link.proof,[&](Point p){return blocked_[map_.Index(p)];})) continue;
        if (Connected(link)) continue;
        // Other surviving proofs remain valid under a release.
        for (auto i : added) blocked_[i]=false;
        return id;
    }
    return {};
}

namespace
{
// Flood from all contacts at once. Once all but one front have
// finished, the last only needs to establish its minimum area. A long
// detour may reconnect several fronts and is always allowed.
template<class Inside>
std::vector<std::size_t> Partition(const MapDomain& domain,std::vector<Point> queue,
    Inside inside,std::span<const Point> footprint,std::size_t minimumArea,std::span<const Point> landings={})
{
    const auto count=queue.size();
    std::vector<std::size_t> parent(count),pending(count,1),area(count,1);
    std::iota(parent.begin(),parent.end(),0);
    std::unordered_map<std::size_t,std::size_t> owner;
    for (std::size_t i=0; i<count; ++i) owner.emplace(domain.Index(queue[i]),i);
    const auto root=[&](std::size_t id) {
        while (parent[id]!=id) {
            parent[id]=parent[parent[id]];
            id=parent[id];
        }
        return id;
    };
    std::size_t active=count;
    for (std::size_t i=0; i<queue.size(); ++i) {
        const auto at=queue[i];
        const auto group=root(owner.at(domain.Index(at)));
        if (active==1 && area[group]>=minimumArea) break;
        for (auto step : Direction) {
            const auto next=at+step;
            if (!inside(next)) continue;
            const auto [it,added]=owner.try_emplace(domain.Index(next),group);
            if (added) {
                ++area[group];
                ++pending[group];
                queue.push_back(next);
            } else if (const auto other=root(it->second); other!=group) {
                parent[other]=group;
                pending[group]+=pending[other];
                area[group]+=area[other];
                --active;
            }
        }
        if (!--pending[group]) --active;
    }
    // The region limit counts floor cells, not centres of footprints.
    // Recover each small component's support by taking the union of
    // its translates of the same footprint. Never join centres
    // across components just because their footprints overlap.
    std::vector<std::size_t> labels(count,count);
    if (minimumArea>1) {
        bool separate=false;
        const auto first=root(0);
        for (std::size_t i=1; i<count; ++i) if (root(i)!=first) { separate=true; break; }
        if (!separate) return labels;  // No split, regardless of size.
        std::unordered_map<std::size_t,std::set<std::size_t>> extent;
        for (auto p : queue) {
            const auto group=root(owner.at(domain.Index(p)));
            if (area[group]>=minimumArea) continue;
            auto& cells=extent[group];
            cells.insert(domain.Index(p));
            for (auto d : footprint) cells.insert(domain.Index(p+d));
            area[group]=cells.size();
        }
        // A narrow landing can have far fewer cells than an ordinary
        // plateau, yet cutting it off still destroys an actual connection.
        for (const auto& [group,cells] : extent) {
            if (std::ranges::any_of(landings,[&](Point p) {
                return domain.Contains(p) && cells.contains(domain.Index(p));
            })) area[group]=minimumArea;
        }
    }
    for (std::size_t i=0; i<count; ++i) {
        const auto group=root(i);
        if (area[group]>=minimumArea) labels[i]=group;
    }
    return labels;
}

template<class Before,class After>
bool KeepsContacts(const MapDomain& domain,const std::set<Point>& contacts,Before before,After after,
    std::span<const Point> footprint,std::size_t minimumArea,std::span<const Point> landings)
{
    if (contacts.size()<2) return true;
    const std::vector<Point> points(contacts.begin(),contacts.end());
    const auto now=Partition(domain,points,after,footprint,minimumArea,landings);
    const auto none=points.size();
    const auto first=std::ranges::find_if(now,[&](auto id) { return id!=none; });
    if (first==now.end() || std::ranges::all_of(now,[&](auto id) { return id==none || id==*first; })) return true;

    // Separate old components need not be joined. Compare the
    // entire edit at once, including simultaneous gains and losses.
    const auto old=Partition(domain,points,before,footprint,1);
    std::vector<std::size_t> remaining(points.size(),none);
    for (std::size_t i=0; i<points.size(); ++i) if (now[i]!=none) {
        auto& to=remaining[old[i]];
        if (to!=none && to!=now[i]) return false;
        to=now[i];
    }
    return true;
}
}

// Only the neighbours of the lost cells can be separated by this
// footprint. Compare their components with and without the new frames
// so an earlier division of a floor does not veto an unrelated seat.
bool RetainsFloorLinks(const MapDomain& domain,std::span<const int> labels,
    const std::vector<bool>& occupied,const std::set<Point>& frames,std::size_t minimumArea)
{
    const auto floor=[&](Point p) {
        if (!domain.Contains(p)) return -1;
        const auto i=domain.Index(p);
        return occupied[i] ? -1 : labels[i];
    };
    std::map<int,std::set<Point>> frontier;
    for (auto p:frames) {
        const int id=floor(p);
        if (id<0) continue;
        for (auto d:Direction) if (floor(p+d)==id && !frames.contains(p+d))
            frontier[id].insert(p+d);
    }
    for (const auto& [id,contacts]:frontier) {
        const auto before=[&](Point p){return floor(p)==id;};
        const auto after=[&](Point p){return before(p) && !frames.contains(p);};
        if (!KeepsContacts(domain,contacts,before,after,{},minimumArea,{})) return false;
    }
    return true;
}

std::vector<bool> MainFloorCuts(const MapDomain& domain,std::span<const int> labels,
    std::span<const int> sizes,int minimumArea)
{
    // Iterative low-link DFS. Subtrees have consecutive visit numbers,
    // so we know their full area when returning to a parent. A grid walk
    // can be as deep as the board is large.
    struct Visit { int order=0,low=0,detached=0,large=0; };
    struct Frame { Point at; int next=0; };
    std::vector<Visit> visits(labels.size());
    std::vector<bool> cuts(labels.size());
    std::vector<Frame> stack;
    int clock=0;
    for (int y=0;y<domain.Extent();++y) for (int x=0;x<domain.Extent();++x) {
        const Point root{x,y};
        const auto start=domain.Index(root);
        const auto id=labels[start];
        if (id<0 || sizes[id]<=2*minimumArea || visits[start].order) continue;
        visits[start].order=visits[start].low=++clock;
        stack.push_back({root});
        while (!stack.empty()) {
            auto& frame=stack.back();
            const auto index=domain.Index(frame.at);
            auto& v=visits[index];
            if (frame.next<4) {
                const auto p=frame.at+Direction[frame.next++];
                if (!domain.Contains(p) || (stack.size()>1 && p==stack[stack.size()-2].at)) continue;
                const auto j=domain.Index(p);
                if (labels[j]!=id) continue;
                auto& w=visits[j];
                if (w.order) v.low=std::min(v.low,w.order);
                else {
                    w.order=w.low=++clock;
                    stack.push_back({p});
                }
                continue;
            }
            const int remainder=sizes[id]-1-v.detached;
            cuts[index]=v.large+(remainder>=minimumArea)>=2;
            stack.pop_back();
            if (stack.empty()) continue;
            auto& parent=visits[domain.Index(stack.back().at)];
            parent.low=std::min(parent.low,v.low);
            if (v.low>=parent.order) {
                const int area=clock-v.order+1;
                parent.detached+=area;
                parent.large+=area>=minimumArea;
            }
        }
    }
    return cuts;
}

bool RetainsMainInteriors(const MapDomain& domain,const std::set<Point>& sweep,
    const std::function<InteriorSides(Point)>& sides,std::size_t minimumArea,std::span<const Point> landings)
{
    // Memoize only the local incidence queries needed by this edit.
    std::unordered_map<std::size_t,InteriorSides> cache;
    const auto at=[&](Point p) -> InteriorSides {
        if (!domain.Contains(p)) return {};
        const auto [it,fresh]=cache.try_emplace(domain.Index(p));
        if (fresh) it->second=sides(p);
        return it->second;
    };
    const auto survives=[&](std::span<const Point> footprint) {
        const auto interior=[&](Point p,int side,auto field) {
            return at(p).*field==side && std::ranges::all_of(footprint,[&](Point d) {
                return at(p+d).*field==side;
            });
        };
        // Only a footprint touching a swept cell can leave the
        // interior. Every severed old path has surviving contacts here.
        std::array<std::set<Point>,2> lost;
        const auto consider=[&](Point p) {
            const auto side=at(p).before;
            if (side>=0 && interior(p,side,&InteriorSides::before) && !interior(p,side,&InteriorSides::after))
                lost[side].insert(p);
        };
        for (Point p : sweep) {
            consider(p);
            for (Point d : footprint) consider(p-d);
        }
        for (int side=0; side<2; ++side) {
            const auto before=[&](Point p) { return interior(p,side,&InteriorSides::before); };
            const auto after=[&](Point p) { return interior(p,side,&InteriorSides::after); };
            std::set<Point> contacts;
            for (Point p : lost[side]) for (Point d : Direction)
                if (!lost[side].contains(p+d) && before(p+d)) contacts.insert(p+d);
            if (!KeepsContacts(domain,contacts,before,after,footprint,minimumArea,landings)) return false;
        }
        return true;
    };
    // A two-cell throat can carry a 2x2 opening without ever containing
    // a full cardinal neighbourhood. Test cell and vertex centres.
    constexpr std::array square{Point{0,1},Point{1,0},Point{1,1}};
    return survives(Direction) && survives(square);
}
}
