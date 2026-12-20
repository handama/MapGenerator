#include "Gameplay.h"
#include "BankLinks.h"
#include "../MapGenerator/MapGenConnectionAudit.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <fstream>
#include <queue>
#include <stdexcept>

namespace NewGenerator
{
namespace
{
int Squared(Point d) { return d.x*d.x+d.y*d.y; }
int Radius2(Point p,Point start)
{
    const auto d=p-start;
    return Squared({d.x*2-1,d.y*2-1});
}

struct Prefer {
    bool hidden;
    int distance;
    Point cell;
    auto operator<=>(const Prefer&) const = default;
};
struct Base {
    Point center;
    int group,region;
    std::vector<Point> area;
    std::priority_queue<Prefer,std::vector<Prefer>,std::greater<>> next;
    int transfers=0;
};

// Plot growth is an allocation on the buildable shelf. Each increment
// claims exactly one free cell. At a blocked frontier, look for a chain
// of neighbouring plots which can pass a boundary cell back to the one
// in need. No core is transferable and every donor must stay connected.
struct PlotGrowth {
    const MapDomain& domain;
    std::span<const int> level;
    std::span<const std::uint8_t> hidden;
    std::span<int> owner;
    std::vector<Base>& bases;
    std::vector<unsigned> visits;
    unsigned stamp=0;

    int Owner(Point p) const { return domain.Contains(p) ? owner[domain.Index(p)] : -1; }
    Prefer Rank(int a,Point p) const
    {
        return {bool(hidden[domain.Index(p)]),Radius2(p,bases[a].center),p};
    }
    void Take(int a,Point p)
    {
        const auto i=domain.Index(p);
        owner[i]=a;
        bases[a].area.push_back(p);
        for (auto d : Direction) {
            const auto q=p+d;
            if (!domain.Contains(q)) continue;
            const auto j=domain.Index(q);
            if (level[j]==level[i] && owner[j]==-1) bases[a].next.push(Rank(a,q));
        }
    }
    bool Removable(int a,Point leave)
    {
        const auto& plot=bases[a];
        const Point offset=leave-plot.center;
        if (offset.x>=-2 && offset.x<=3 && offset.y>=-2 && offset.y<=3) return false;
        if (visits.empty()) visits.resize(owner.size());
        ++stamp;
        visits[domain.Index(leave)]=visits[domain.Index(plot.center)]=stamp;
        std::vector<Point> queue{plot.center};
        for (std::size_t k=0;k<queue.size();++k) for (auto d : Direction) {
            const auto q=queue[k]+d;
            if (Owner(q)!=a) continue;
            auto& mark=visits[domain.Index(q)];
            if (mark!=stamp) { mark=stamp; queue.push_back(q); }
        }
        return queue.size()+1==plot.area.size();
    }
    bool Extend(int start)
    {
        // Transfers can invalidate a queued neighbour. Recheck adjacency
        // before using it, including entries added by the original core.
        auto& queue=bases[start].next;
        while (!queue.empty()) {
            const auto p=queue.top().cell;
            queue.pop();
            if (Owner(p)==-1 && std::ranges::any_of(Direction,[&](Point d){return Owner(p+d)==start;})) {
                Take(start,p);
                return true;
            }
        }
        std::vector<int> parent(bases.size(),-1),order{start};
        std::vector<Point> leave(bases.size());
        parent[start]=start;
        for (std::size_t k=0;k<order.size();++k) {
            const int a=order[k];
            std::vector<Prefer> border;
            std::optional<Prefer> free;
            for (auto p : bases[a].area) {
                if (a!=start && p==leave[a]) continue;
                for (auto d : Direction) {
                    const auto q=p+d;
                    if (!domain.Contains(q) || level[domain.Index(q)]!=level[domain.Index(p)]) continue;
                    const int b=Owner(q);
                    if (b>=0 && parent[b]>=0) continue;
                    auto candidate=Rank(a,q);
                    if (b<0) {
                        if (!free || candidate<*free) free=candidate;
                    } else {
                        // Minimise the change in squared distance to both cores.
                        candidate.distance-=Radius2(q,bases[b].center);
                        border.push_back(candidate);
                    }
                }
            }
            if (free) {
                Point gain=free->cell;
                for (int b=a;;b=parent[b]) {
                    Take(b,gain);
                    if (b==start) return true;
                    gain=leave[b];
                    std::erase(bases[b].area,gain);
                    ++bases[b].transfers;
                }
            }
            std::ranges::sort(border);
            for (const auto& seat : border) {
                const int b=Owner(seat.cell);
                if (parent[b]!=-1 || !Removable(b,seat.cell)) continue;
                parent[b]=a;
                leave[b]=seat.cell;
                order.push_back(b);
            }
        }
        return false;
    }

    // Exterior capacity can truncate every plot at a common area. Rebuild
    // the connected prefix order for donors on their final membership.
    void OrderDonor(int a)
    {
        auto& plot=bases[a];
        if (!plot.transfers) return;
        constexpr int core=MapGenControls::MinimumStartingArea;
        const auto count=plot.area.size();
        for (auto p : std::span(plot.area).subspan(core)) owner[domain.Index(p)]=-2;
        plot.area.resize(core);
        decltype(plot.next) next;
        for (std::size_t i=0;i<plot.area.size();++i) {
            for (auto d : Direction) {
                const auto q=plot.area[i]+d;
                if (Owner(q)==-2) next.push(Rank(a,q));
            }
            if (i+1<core) continue;
            while (!next.empty() && Owner(next.top().cell)!=-2) next.pop();
            if (next.empty()) break;
            const auto p=next.top().cell;
            next.pop();
            owner[domain.Index(p)]=a;
            plot.area.push_back(p);
        }
        if (plot.area.size()!=count) throw std::logic_error("disconnected starting plot after boundary transfer");
    }
};

// Count same-shelf floor in the requested growth disk. A component
// may be large but have little room beside a particular core. Prefix
// counts are local to its bounding box, not a terrain reservation.
void MeasureShelf(const MapDomain& domain,std::span<const Point> group,int radius,std::vector<int>& room)
{
    const auto [x0,x1]=std::ranges::minmax(group,{},&Point::x);
    const auto [y0,y1]=std::ranges::minmax(group,{},&Point::y);
    const int w=x1.x-x0.x+1,h=y1.y-y0.y+1;
    std::vector<int> sums((w+1)*h);
    const auto row=[&](int y) {return sums.data()+(w+1)*y;};
    for (auto p : group) row(p.y-y0.y)[p.x-x0.x+1]=1;
    for (int y=0;y<h;++y) for (int x=0;x<w;++x) row(y)[x+1]+=row(y)[x];
    // Core offsets are -2..3. The actual centre is half a cell past
    // the waypoint on both axes, as in Radius2().
    std::vector<int> half(radius);
    for (int j=0;j<radius;++j)
        half[j]=(1+int(std::sqrt(4*radius*radius-(2*j+1)*(2*j+1))))/2;
    for (auto p : group) {
        const int x=p.x-x0.x,y=p.y-y0.y;
        int total=0;
        for (int j=0;j<radius;++j) {
            const int a=std::max(0,x+1-half[j]),b=std::min(w,x+1+half[j]);
            if (y>=j) total+=row(y-j)[b]-row(y-j)[a];
            if (y+j+1<h) total+=row(y+j+1)[b]-row(y+j+1)[a];
        }
        room[domain.Index(p)]=total;
    }
}

// Assign whole connectivity groups to the actual walk components.
// Every component is priced only once, including when several teams
// can use it. Each transition covers a subset of the remaining groups.
struct Landing {
    static constexpr int MaxPlayers=MapGenControls::MaximumPlayers;
    std::array<int,MaxPlayers> room{},loss{};
    void Consider(int a,int space,int cost)
    {
        if (!room[a] || cost<loss[a]) loss[a]=cost;
        room[a]=std::max(room[a],space);
    }
};

std::vector<int> AssignLandings(const StartPlan& layout,std::span<const int> required,
    const std::map<int,Landing>& choices,std::span<const int> capacity,
    std::span<const std::size_t> principal,int envelope)
{
    std::vector<int> groups;
    for (int group : required)
        if (group && std::ranges::find(groups,group)==groups.end()) groups.push_back(group);
    const unsigned full=(1u<<groups.size())-1;
    std::vector<unsigned> bits;
    for (int group : required) bits.push_back(group ?
        1u<<(std::ranges::find(groups,group)-groups.begin()) : 0);
    struct State {
        long long deficit=0;
        int other=0,displacement=0;
        std::array<int,Landing::MaxPlayers> ids{};
        auto operator<=>(const State&) const = default;
    };
    std::vector<std::optional<State>> plans(full+1);
    plans[0].emplace();
    for (const auto& [id,sites] : choices) {
        auto next=plans;
        for (unsigned take=1;take<=full;++take) {
            int limit=envelope,people=0;
            State extra;
            for (int a=0;a<int(bits.size());++a) if (take&bits[a]) {
                const int island=layout.slots[a].island;
                limit=std::min(limit,sites.room[a]);
                extra.displacement+=sites.loss[a];
                extra.other+=island && principal[island-1]!=std::size_t(id);
                ++people;
            }
            limit=std::min(limit,capacity[id]/people);
            if (limit<MapGenControls::MinimumStartingArea) continue;
            const long long lack=envelope-limit;
            extra.deficit=people*lack*lack;
            for (unsigned prior=full^take;;prior=(prior-1)&(full^take)) {
                if (plans[prior]) {
                    auto candidate=*plans[prior];
                    candidate.deficit+=extra.deficit;
                    candidate.other+=extra.other;
                    candidate.displacement+=extra.displacement;
                    for (int a=0;a<int(bits.size());++a) if (take&bits[a]) candidate.ids[a]=id;
                    auto& best=next[prior|take];
                    if (!best || candidate<*best) best=candidate;
                }
                if (!prior) break;
            }
        }
        plans=std::move(next);
    }
    if (!plans[full]) throw std::runtime_error("no compatible walk components for starting groups");
    const auto& result=plans[full]->ids;
    return {result.begin(),result.begin()+required.size()};
}

// Terrain can force a planned centre onto the other side of a region.
// Solve the complete assignment on the actual centres, forbidding each
// incompatible island or walk component. With eight players there are at
// most 256 subsets. Nothing changes a contour, a core, or a required link.
void MatchTargets(const StartPlan& layout,std::vector<Base>& bases,std::span<const int> required)
{
    const int count=int(bases.size());
    const unsigned full=(1u<<count)-1;
    const auto infinity=std::numeric_limits<int>::max();
    std::vector<int> cost(full+1,infinity),last(full+1,-1);
    cost[0]=0;
    for (unsigned used=0;used<full;++used) {
        if (cost[used]==infinity) continue;
        const int player=std::popcount(used);
        const auto& request=layout.slots[player];
        for (unsigned bits=full^used;bits;bits&=bits-1) {
            const int b=std::countr_zero(bits);
            if (request.island!=layout.slots[b].island || (required[player] && required[player]!=bases[b].region))
                continue;
            const auto next=used|(1u<<b);
            const int value=cost[used]+Squared(bases[b].center-request.target);
            if (value<cost[next]) { cost[next]=value; last[next]=b; }
        }
    }
    if (last[full]<0) throw std::logic_error("lost initial player assignment");
    auto original=std::move(bases);
    bases.resize(count);
    unsigned mask=full;
    for (int player=count-1;player>=0;--player) {
        const auto b=last[mask];
        bases[player]=std::move(original[b]);
        bases[player].group=layout.slots[player].team;
        mask^=1u<<b;
    }
}

std::vector<int> Lowest(const LocalWalkGraph::Regions& components,std::span<const int> levels)
{
    std::vector<int> low(components.flats.size()+1,std::numeric_limits<int>::max());
    for (std::size_t i=0;i<levels.size();++i) if (const auto id=components.label[i])
        low[id]=std::min(low[id],levels[i]);
    return low;
}
}

LocalWalkGraph PlayableMap::Walking(std::span<const std::uint8_t> slopes) const
{
    return Traffic(slopes,damage);
}

bool PlayableMap::Visible(Point p,int level) const
{
    return !MapGenConnections::TerrainViewBlocked({p.x,p.y},level,[&](MapGenConnections::XY xy) -> int {
        const Point q{xy.first,xy.second};
        return domain.Contains(q) ? cells[domain.Index(q)].elevation : -1;
    });
}

void PlayableMap::ProtectView(Point p,int level)
{
    MapGenConnections::ForEachTerrainViewHeightLimit({p.x,p.y},level,12,[&](MapGenConnections::XY xy,int) {
        const Point q{xy.first,xy.second};
        if (domain.Contains(q) && !occupied[domain.Index(q)]) Reserve(q);
    });
}

PlayableMap::AccessCosts PlayableMap::ChooseStarts(const PlayOptions& options,int connectivity)
{
    owner.assign(cells.size(),-1);
    const auto count=options.players;
    if (!count) return {};
    const auto& layout=hydrology.settlement;
    if (layout.connectivity!=connectivity || int(layout.slots.size())!=count)
        throw std::logic_error("inconsistent starting relationship plan");
    const bool separate=hydrology.primary.size()>1;
    std::vector<CurveRegionSource> sources;
    for (const auto& island : hydrology.primary)
        sources.push_back({int(sources.size()+1),island.rims});
    const CurveRegionValues origin(domain.Extent(),sources);
    const auto regions=Walking().Components();
    const auto lowest=Lowest(regions,walkable);
    const auto banks=BankNetwork::Survey(domain,hydrology,[&](Point p) {
        const auto i=domain.Index(p);
        return BoundarySurfaceCell{cells[i].elevation,paving.wet.empty() ? 0 : paving.wet[i]};
    });
    const auto main=banks.Check(domain,regions.label,stages.empty() ? stages : stages/"starting-banks.tsv");
    const auto principal=banks.Representatives(domain,regions.label);
    const int minimum=MapGenControls::MinimumStartingArea;
    const int demand=std::min(options.area,int(cells.size())/count);
    const int targetClearance=MapGenControls::StartingPlotGrowRadius(demand);
    // The same reserve that keeps the grow radius buildable also
    // provides room around the plot for production and neutral lots.
    // Prefer independent catchments when a second centre would consume
    // all the usable space on a shelf.
    const int envelope=StartingEnvelope(demand);
    const int side=domain.Extent();
    std::vector<int> floor(cells.size(),-1),clearance(cells.size()),piece(cells.size(),-1);
    std::vector<std::uint8_t> hidden(cells.size());
    std::vector<Point> frontier;
    int bottom=12;
    Each([&](Point p,std::size_t i) {
        if (!regions.label[i]) return;
        const int z=walkable[i];
        bottom=std::min(bottom,z);
        // Require a visible 6x6 core, while capacity counts the entire
        // connected buildable shelf. A cliff may hide its outer fringe.
        if (FreeFlat(p,z) && domain.InsideLocalSize(p,z)) {
            floor[i]=z;
            hidden[i]=!Visible(p,z);
        }
    });
    baseFloor=bottom;
    const auto level=[&](Point p) { return domain.Contains(p) ? floor[domain.Index(p)] : -1; };
    std::vector<int> room,nearby(cells.size());
    Each([&](Point p,std::size_t i) {
        const int z=floor[i];
        if (z<0) return;
        if (std::ranges::any_of(Direction,[&](Point d){return level(p+d)!=z;})) {
            clearance[i]=1;
            frontier.push_back(p);
        }
        if (piece[i]>=0) return;
        const int id=static_cast<int>(room.size());
        std::vector<Point> group{p};
        piece[i]=id;
        for (std::size_t next=0;next<group.size();++next) for (Point d : Direction) {
            const auto q=group[next]+d;
            if (level(q)!=z) continue;
            auto& peer=piece[domain.Index(q)];
            if (peer!=-1) continue;
            peer=id;
            group.push_back(q);
        }
        room.push_back(static_cast<int>(group.size()));
        if (int(group.size())>=minimum) MeasureShelf(domain,group,targetClearance,nearby);
    });
    std::vector<Point> possible;
    std::vector<int> capacity(lowest.size());
    for (std::size_t j=0;j<frontier.size();++j) {
        const Point p=frontier[j];
        const auto i=domain.Index(p);
        for (Point d : Direction) {
            const auto q=p+d;
            if (level(q)!=floor[i]) continue;
            auto& neighbor=clearance[domain.Index(q)];
            if (neighbor) continue;
            neighbor=clearance[i]+1;
            frontier.push_back(q);
        }
        const auto id=regions.label[i];
        if (room[piece[i]]<minimum || (floor[i]>=bottom+4 && lowest[id]>=floor[i])) continue;
        ++capacity[id];
        if (clearance[i]<3) continue;
        bool clear=true;
        for (int y=-2;clear && y<=3;++y) for (int x=-2; x<=3;++x)
            if (const auto q=p+Point{x,y};level(q)!=floor[i] || hidden[domain.Index(q)]) { clear=false; break; }
        if (clear) possible.push_back(p);
    }
    std::vector<Base> bases;
    std::vector<int> used(room.size());
    // Compare a player's final plot with the capacity of its connected
    // buildable shelf, and with all the other eligible shelves on the island.
    std::vector<int> largest(sources.size()+1);
    for (const auto p : possible) {
        const auto i=domain.Index(p);
        auto& maximum=largest[sources.empty() ? 0 : origin[i]];
        maximum=std::max(maximum,room[piece[i]]);
    }
    PlotGrowth plots{domain,floor,hidden,owner,bases,{}};
    std::vector<int> groups;
    for (int a=0;a<count;++a) groups.push_back(layout.RequiredGroup(a,!hydrology.regions.empty()));
    std::map<int,Landing> landings;
    for (auto p : possible) {
        const auto i=domain.Index(p);
        const auto id=static_cast<int>(regions.label[i]);
        if (main && std::size_t(id)!=main) continue;
        for (int a=0;a<count;++a) {
            const auto& slot=layout.slots[a];
            if (!groups[a] || (slot.island && origin[i]!=slot.island)) continue;
            landings[id].Consider(a,room[piece[i]],Squared(p-slot.target));
        }
    }
    const auto assignment=AssignLandings(layout,groups,landings,capacity,principal,envelope);
    // A two-sided formation has a preferred half-plane even if a
    // plateau displaces the first player. Compare group centroids in
    // integer coordinates, leaving component and space constraints first.
    const bool halves=!separate && layout.mode==MapGenControls::StartDistribution::Teams;
    std::array<Point,2> goals{};
    if (halves) for (const auto& slot : layout.slots)
        goals.at(slot.team-1)=goals.at(slot.team-1)+slot.target;
    for (int a=0;a<count;++a) {
        const auto& place=layout.slots[a];
        const int source=place.island,team=place.team,required=assignment[a];
        int reach=1;
        if (required) for (int b=0;b<count;++b)
            if (a!=b && assignment[b]==required && layout.slots[b].island==source) ++reach;
        const auto target=place.target;
        const auto remaining=team && !separate ? int(std::ranges::count_if(std::span(layout.slots).subspan(a),
            [&](const auto& slot){return slot.team==team;})) : 1;
        std::tuple<bool,int,int,int,bool,int,int,std::uint32_t> best;
        std::optional<Point> choice;
        for (const auto p : possible) {
            const auto i=domain.Index(p);
            const int id=static_cast<int>(regions.label[i]);
            if ((source && origin[i]!=source) || (required && id!=required)) continue;
            const int available=room[piece[i]]/(used[piece[i]]+1);
            if (available<minimum) continue;
            int separation=side*side;
            for (const auto& b : bases) {
                const auto delta=b.center-p;
                if (std::max(std::abs(delta.x),std::abs(delta.y))<6) { separation=0; break; }
                separation=std::min(separation,Squared(delta));
            }
            if (!separation) continue;
            const int headroom=std::min({envelope,available,capacity[id]/reach});
            const int radius=std::min(targetClearance,clearance[i]);
            const int spacing=std::min(separation,4*targetClearance*targetClearance);
            const bool served=separate && connectivity>=WaterPlan::FullConnectivity &&
                principal[source-1]==regions.label[i];
            // A named coast already carries the spatial relationship:
            // use its best clear landing. On unrestricted land account
            // for the rest of a team before choosing the first centre.
            const int support=std::min(demand,room[piece[i]]/(used[piece[i]]+remaining));
            const int loss=std::max(0,headroom-nearby[i]);
            const int shortfall=targetClearance-radius;
            int cost=Squared(p-target)+loss+shortfall*shortfall;
            if (!separate && team) for (int k=0;k<a;++k) if (bases[k].group==team) {
                // A team's formation can translate to a nearby plateau,
                // while the relative displacement of its members matters.
                cost+=Squared((p-bases[k].center)-(target-layout.slots[k].target));
            }
            const Point scaled{p.x*(count/2),p.y*(count/2)};
            const bool own=!halves || Squared(scaled-goals[team-1])<=Squared(scaled-goals[2-team]);
            const auto rank=std::tuple{served,headroom,spacing,support,own,separate ? radius : -cost,
                separate ? -cost : radius,CoordinateHash(p.x,p.y,seed)};
            if (!choice || rank>best) { choice=p; best=rank; }
        }
        if (!choice) throw std::runtime_error("no connected buildable 6x6 core for player "+std::to_string(a+1)+
            ", eligible centers="+std::to_string(possible.size())+" required component="+std::to_string(required));
        const auto p=*choice;
        const auto i=domain.Index(p);
        ++used[piece[i]];
        bases.push_back({p,team,static_cast<int>(regions.label[i]),{},{}});
        for (int y=-2;y<=3;++y) for (int x=-2;x<=3;++x) plots.Take(a,p+Point{x,y});
    }
    MatchTargets(layout,bases,assignment);
    for (int a=0;a<count;++a) for (auto q : bases[a].area) owner[domain.Index(q)]=a;
    // Grow all plots at the same rate. The first exhausted connected
    // catchment sets the common area. No smaller-area reroll is needed.
    int shared=minimum;
    if (!stages.empty()) {
        std::ofstream shelves;
        shelves.exceptions(std::ios::failbit|std::ios::badbit);
        shelves.open(stages/"starting-shelves.tsv");
        shelves<<"shelf\tregion\tx\ty\tlevel\tarea\tcenters\tassigned\n";
        std::vector<int> candidates(room.size());
        for (auto p : possible) ++candidates[piece[domain.Index(p)]];
        for (auto p : possible) {
            const auto i=domain.Index(p);
            const int id=piece[i];
            if (const int centers=std::exchange(candidates[id],0))
                shelves<<id<<'\t'<<regions.label[i]<<'\t'<<p.x<<'\t'<<p.y<<'\t'<<floor[i]<<'\t'
                    <<room[id]<<'\t'<<centers<<'\t'<<used[id]<<'\n';
        }
    }
    int allotment=demand;
    for (int i=0;i<int(room.size());++i)
        if (used[i]) allotment=std::min(allotment,room[i]/used[i]);
    while (shared<allotment) {
        bool full=true;
        for (int a=0;a<count;++a) {
            if (!plots.Extend(a)) { full=false; break; }
        }
        if (!full) break;
        ++shared;
    }
    for (int a=0;a<count;++a) plots.OrderDonor(a);
    // Only the order of provisional claims is needed to measure how
    // much useful exterior will survive a common prefix of this growth.
    // No object, changed tile or path exclusion has been written here.
    for (const auto& base : bases) objects.starts.push_back({base.center,base.group,{}});
    AccessCosts vacant;
    const int grown=shared;
    if (options.ore || options.technology) {
        vacant=PlayerDistances();
        std::vector<int> until(cells.size(),shared);
        for (const auto& base : bases) for (int i=0;i<shared;++i)
            until[domain.Index(base.area[i])]=i;
        shared=GrowthLimit(vacant,until,shared,options);
    }
    std::ofstream log;
    if (!stages.empty()) {
        log.exceptions(std::ios::failbit|std::ios::badbit);
        log.open(stages/"starting-areas.tsv");
        log<<"player\tx\ty\tlevel\tteam\tlayout\trequested\tarea\tregion\tisland\tshelf\ton-shelf\tlargest-shelf\tgrown\tmode\troll\tgoal-x\tgoal-y\tgroup\tconnectivity\tnearby\tclearance\ttransfers\n";
    }
    for (int a=0;a<count;++a) {
        auto& b=bases[a];
        while (int(b.area.size())>shared) {
            owner[domain.Index(b.area.back())]=-1;
            b.area.pop_back();
        }
        const auto p=b.center;
        for (auto q : b.area) Reserve(q);
        MapGenConnections::ForEachStartingViewCell({p.x,p.y},[&](auto xy){ProtectView({xy.first,xy.second},level(p));});
        std::ranges::sort(b.area);
        objects.starts[a].ground=std::move(b.area);
        log<<a<<'\t'<<p.x<<'\t'<<p.y<<'\t'<<level(p)<<'\t'<<b.group<<'\t'<<int(layout.mode)<<'\t'
            <<options.area<<'\t'<<shared<<'\t'<<b.region<<'\t'<<layout.slots[a].island<<'\t'
            <<room[piece[domain.Index(p)]]<<'\t'<<used[piece[domain.Index(p)]]<<'\t'
            <<largest[layout.slots[a].island]<<'\t'<<grown<<'\t'
            <<layout.Name()<<'\t'<<layout.roll<<'\t'<<layout.slots[a].target.x<<'\t'<<layout.slots[a].target.y<<'\t'
            <<layout.RequiredGroup(a,!hydrology.regions.empty())<<'\t'<<connectivity<<'\t'
            <<nearby[domain.Index(p)]<<'\t'<<clearance[domain.Index(p)]<<'\t'<<b.transfers<<'\n';
    }
    return vacant;
}

void PlayableMap::CheckStarts(const MapObjects& actual,std::span<const MapCell> decoded,
    std::span<const std::uint8_t> slopes) const
{
    if (actual.starts!=objects.starts) throw std::runtime_error("YRM start assignment mismatch");
    if (actual.starts.empty() && hydrology.primary.empty() &&
        (hydrology.settlement.connectivity<=50 || hydrology.regions.empty())) return;
    const auto regions=Walking(slopes).Components();
    const auto banks=BankNetwork::Survey(domain,hydrology,[&](Point p) {
        const auto i=domain.Index(p);
        return BoundarySurfaceCell{decoded[i].elevation,paving.wet.empty() ? 0 : paving.wet[i]};
    });
    const auto main=banks.Check(domain,regions.label,stages.empty() ? stages : stages/"mainland-access.tsv");
    if (actual.starts.empty()) return;
    const auto low=Lowest(regions,walkable);
    std::map<int,std::size_t> required;
    std::map<std::size_t,int> distinct;
    std::set<Point> assigned;
    const auto& plan=hydrology.settlement;
    std::size_t player=0;
    for (const auto& base : actual.starts) {
        const auto p=base.at;
        const auto i=domain.Index(p);
        const auto region=regions.label[i];
        const int z=decoded[i].elevation;
        const auto error=[&](const char* text,Point q) { throw std::runtime_error(std::string(text)+
            " at ("+std::to_string(q.x)+","+std::to_string(q.y)+")"); };
        const auto& slot=plan.slots.at(player);
        const int group=plan.RequiredGroup(player,!hydrology.regions.empty());
        if (slot.team!=base.team) error("incorrect player team",p);
        if (slot.island && !Covers(hydrology.primary.at(slot.island-1).rims,p)) error("start on wrong island",p);
        ++player;
        if (!region || base.ground.size()!=actual.starts.front().ground.size() ||
            base.ground.size()<MapGenControls::MinimumStartingArea) error("unusable starting point",p);
        if (group && main && region!=main) error("player disconnected from main banks",p);
        if (group && !required.try_emplace(group,region).second && required.at(group)!=region)
            error("required player link missing",p);
        if (slot.island && hydrology.independentCoasts) {
            const int link=plan.coasts.at(slot.island-1).link;
            if (!distinct.try_emplace(region,link).second && distinct.at(region)!=link)
                error("independent islands connected by a walkable crossing",p);
        }
        if (z>=baseFloor+4 && low[region]>=z) error("no descent from starting crest",p);
        std::set<Point> remaining;
        for (auto q : base.ground) {
            const auto j=domain.Index(q);
            const auto& c=decoded[j];
            if (!assigned.insert(q).second || (c.tile && rules.MaterialOf(c.tile)!=Cover::Pavement) ||
                c.slope || c.elevation!=z || !domain.InsideLocalSize(q,z))
                error("invalid buildable starting area",q);
            remaining.insert(q);
        }
        for (int y=-2;y<=3;++y) for (int x=-2;x<=3;++x) {
            const auto q=p+Point{x,y};
            const auto j=domain.Index(q);
            if (!remaining.contains(q) || !Visible(q,z) || regions.label[j]!=region ||
                ((base.ground.size()>=70 || (x>=0 && x<=1 && y>=0 && y<=1)) && decoded[j].overlay!=255))
                error("blocked starting core",q);
        }
        std::vector<Point> queue{p};
        remaining.erase(p);
        for (std::size_t j=0;j<queue.size();++j) for (Point d : Direction) {
            const auto q=queue[j]+d;
            if (remaining.erase(q)) queue.push_back(q);
        }
        if (!remaining.empty()) error("split starting area",*remaining.begin());
    }
}
}
